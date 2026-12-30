# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Known-size planar PnP and independent physical-size checks, in millimeters."""
import json
from pathlib import Path

from rgb_features import BoardFeatures
from rgb_width import opposing_side_distance
from center_distance import target_center

import cv2
import numpy as np


def load_dimensions(path):
    with open(path, encoding="utf-8") as stream:
        config = json.load(stream)
    if config.get("units") != "mm" or not isinstance(config.get("classes"), dict):
        raise ValueError("dimensions must declare units=mm and classes")
    for label, entry in config["classes"].items():
        thickness = entry.get("thickness_mm", {})
        if thickness and (not np.isfinite([thickness["min"], thickness["max"]]).all()
                          or not 0 < thickness["min"] <= thickness["max"]):
            raise ValueError(f"invalid thickness for {label}")
        for reference in ("body", "including_pins"):
            if reference in entry:
                size = np.array([entry[reference]["length_mm"], entry[reference]["width_mm"]], float)
                if not np.isfinite(size).all() or np.min(size) <= 0:
                    raise ValueError(f"invalid dimensions for {label}/{reference}")
    return config


def load_rgb_calibration(path):
    with open(path, encoding="utf-8") as stream:
        data = json.load(stream)
    return (np.asarray(data["camera_matrix"], float), np.asarray(data["distortion"], float),
            (int(data["image_width"]), int(data["image_height"])))


def _chip_body(image, box, allow_partial=False):
    """Prefer a dark rectangular package body over silver lead tips."""
    h, w = image.shape[:2]
    left, top, right, bottom = np.rint(box).astype(int)
    short_box = min(right-left,bottom-top)
    pad = max(6, int(short_box*.20))
    left, top, right, bottom = max(0, left-pad), max(0, top-pad), min(w, right+pad), min(h, bottom+pad)
    crop = image[top:bottom, left:right]
    if min(crop.shape[:2], default=0) < 8:
        return None
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    threshold, dark = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    if not 8 < threshold < 190 or float(gray.max())-float(gray.min()) < 25:
        return None
    # Remove thin connected leads before filling package markings. The round
    # kernel is independent of package rotation and leaves straight body sides.
    opening_size = min(21,max(3,int(short_box*.15)//2*2+1))
    dark = cv2.morphologyEx(dark,cv2.MORPH_OPEN,
                            cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(opening_size,opening_size)))
    dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    center = ((crop.shape[1]-1)*.5, (crop.shape[0]-1)*.5)
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < max(24, crop.shape[0]*crop.shape[1]*.10) or area > crop.shape[0]*crop.shape[1]*.92:
            continue
        if cv2.pointPolygonTest(contour, center, True) < -2:
            continue
        x, y, cw, ch = cv2.boundingRect(contour)
        touches_crop = (x < 2 or y < 2 or x+cw >= crop.shape[1]-1 or y+ch >= crop.shape[0]-1)
        touches_artificial_crop = ((x < 2 and left > 0) or (y < 2 and top > 0)
                                   or (x+cw >= crop.shape[1]-1 and right < w)
                                   or (y+ch >= crop.shape[0]-1 and bottom < h))
        if touches_crop and (not allow_partial or touches_artificial_crop):
            continue  # A merged dark background is not a complete package body.
        candidates.append(contour)
    if not candidates:
        return None
    contour = max(candidates, key=cv2.contourArea).copy()
    contour[:, 0] += [left, top]
    return contour


def _dense_hull(hull):
    # Each candidate fits the same hull. Sample each edge just once.
    vertices = hull.reshape(-1, 2).astype(float)
    edges = np.roll(vertices, -1, axis=0) - vertices
    counts = np.maximum(2, np.linalg.norm(edges, axis=1).astype(int))
    index = np.repeat(np.arange(len(vertices)), counts)
    offset = np.arange(len(index)) - (counts.cumsum() - counts)[index]
    ratio = offset / (counts[index] - 1)
    return vertices[index] + ratio[:, None] * edges[index]


def _fit_boundary_lines(hull, quad, allow_rounded_short_sides=False, *, dense=None):
    """Intersect four fitted boundary lines to accommodate rounded/chamfered corners.

    Unlike minAreaRect this preserves perspective: no right-angle constraint is
    imposed in image space. Every side must have observed boundary support.
    """
    if dense is None:
        dense = _dense_hull(hull)
    initial = quad.copy()
    for _ in range(3):
        lines = []
        longest = np.max(np.linalg.norm(np.roll(quad, -1, axis=0)-quad, axis=1))
        for a, b in zip(quad, np.roll(quad, -1, axis=0)):
            vector = b-a
            length = np.linalg.norm(vector)
            along = (dense-a)@vector/(length*length)
            distance = np.abs((dense[:, 0]-a[0])*vector[1]-(dense[:, 1]-a[1])*vector[0])/length
            points = dense[(along >= .15) & (along <= .85) & (distance <= max(2, min(10, length*.08)))]
            if len(points) < 6:
                return None
            span = np.ptp((points-a)@vector/length)/length
            # Rounded narrow packages can have short end caps after lead
            # removal. Only retry these caps with strong, straight support;
            # long sides still need the original observed extent.
            rounded_cap = (allow_rounded_short_sides and length <= longest*.75
                           and span >= .30)
            if span < .45 and not rounded_cap:
                return None
            vx, vy, x, y = cv2.fitLine(points.astype(np.float32), cv2.DIST_HUBER, 0, .01, .01).ravel()
            normal = np.array([-vy, vx], float)
            residual = np.sqrt(np.mean(((points-[x,y])@normal)**2))
            if residual > (0.65 if span < .45 else 1.5):
                return None
            lines.append((normal, float(normal@np.array([x,y]))))
        fitted = []
        for index in range(4):
            matrix = np.array([lines[index-1][0], lines[index][0]])
            if abs(np.linalg.det(matrix)) < .15:
                return None
            fitted.append(np.linalg.solve(matrix, [lines[index-1][1], lines[index][1]]))
        quad = np.asarray(fitted)
    if np.max(np.linalg.norm(quad-initial, axis=1)) > np.min(np.linalg.norm(np.roll(initial,-1,axis=0)-initial,axis=1))*.25+2:
        return None
    return quad


def _refine_intensity_edges(gray, quad):
    """Locate the package transition between leads, rather than their root hull.

    Sample normal intensity profiles and robustly fit their gradient peaks.
    Lead locations with no nearby transition do not vote for the body edge.
    """
    lines = []
    for a,b in zip(quad,np.roll(quad,-1,axis=0)):
        vector=b-a
        length=np.linalg.norm(vector)
        normal=np.array([vector[1],-vector[0]])/length
        samples=a+np.linspace(.15,.85,48)[:,None]*vector
        radius=min(3.,length*.18)
        offsets=np.linspace(-radius,radius,25)
        grid=samples[:,None,:]+offsets[None,:,None]*normal
        profiles=cv2.remap(gray,grid[:,:,0].astype(np.float32),grid[:,:,1].astype(np.float32),
                           cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE).astype(float)
        # A two-offset difference keeps the peak broad enough for interpolation.
        gradient=profiles[:,2:]-profiles[:,:-2]
        strengths=np.abs(gradient)
        peak=np.argmax(strengths,axis=1)
        strength=strengths[np.arange(len(samples)),peak]
        selected=strength>=max(4.,float(strength.max())*.25)
        if np.count_nonzero(selected)<12:
            return None
        # Same three-point weighted peak as the scalar version. The two
        # out-of-profile neighbours have zero weight, never a repeated vote.
        rows = np.flatnonzero(selected)
        indices = peak[rows, None] + np.array([-1, 0, 1])
        valid = (indices >= 0) & (indices < strengths.shape[1])
        np.clip(indices, 0, strengths.shape[1]-1, out=indices)
        weights = strengths[rows[:, None], indices] * valid
        shifts = (offsets[indices+1]*weights).sum(1) / weights.sum(1)
        positions = samples[rows] + shifts[:, None]*normal
        if np.ptp((positions-a)@vector/length)<length*.45:
            return None
        vx,vy,x,y=cv2.fitLine(positions.astype(np.float32),cv2.DIST_HUBER,0,.01,.01).ravel()
        n=np.array([-vy,vx],float)
        residual=np.abs((positions-[x,y])@n)
        good=residual<1.
        if good.mean()<.65:
            return None
        if good.sum()>=12:
            vx,vy,x,y=cv2.fitLine(positions[good].astype(np.float32),cv2.DIST_HUBER,0,.01,.01).ravel()
            n=np.array([-vy,vx],float)
        lines.append((n,float(n@np.array([x,y]))))
    corners=[]
    for index in range(4):
        matrix=np.array([lines[index-1][0],lines[index][0]])
        if abs(np.linalg.det(matrix))<.15:
            return None
        corners.append(np.linalg.solve(matrix,[lines[index-1][1],lines[index][1]]))
    corners=np.asarray(corners)
    if np.max(np.linalg.norm(corners-quad,axis=1))>4.:
        return None
    return corners


def measurement_boundary(image, box, outline, label, reference):
    if label.startswith("chip") and reference == "including_pins":
        if outline is None or outline.get("reference") != "including_pins":
            return None, "lead-tip boundary unavailable"
    contour = _chip_body(image, box) if label.startswith("chip") and reference == "body" else None
    if contour is None and label.startswith("chip") and reference == "body":
        return None, "body boundary unavailable"
    if contour is None:
        if outline is None:
            return None, "outline unavailable"
        contour = outline["contour"]
    return np.asarray(contour,np.float32).reshape(-1,1,2),None


def quadrilateral(image, box, outline, label, reference, min_edge_px, boundary=None):
    height, width = image.shape[:2]
    if boundary is None:
        boundary,reason=measurement_boundary(image,box,outline,label,reference)
        if boundary is None:
            return None,reason
    points = np.asarray(boundary, np.float32).reshape(-1, 1, 2)
    if len(points) < 4:
        return None, "too few boundary points"
    # A crop/image edge is not evidence of the object's actual physical edge.
    flat = points.reshape(-1, 2)
    if np.min(flat) < 3 or np.max(flat[:, 0]) >= width-3 or np.max(flat[:, 1]) >= height-3:
        return None, "object clipped"
    hull = cv2.convexHull(points)
    hull_area = cv2.contourArea(hull)
    if hull_area < min_edge_px**2:
        return None, "target too small"
    seeds = []
    for fraction in (.008, .012, .018, .025, .035, .045, .06, .08):
        candidate = cv2.approxPolyDP(hull, cv2.arcLength(hull, True)*fraction, True)
        if len(candidate) == 4 and cv2.isContourConvex(candidate):
            if cv2.contourArea(candidate)/hull_area >= .70:
                seeds.append(candidate.reshape(4, 2).astype(np.float64))
    # This is only an orientation seed. Four independently observed boundary
    # lines must still fit; the enclosing rectangle is never a measurement.
    seeds.append(cv2.boxPoints(cv2.minAreaRect(hull)).astype(float))
    x0, y0 = np.maximum(np.floor(flat.min(0)).astype(int)-8, 0)
    x1, y1 = np.minimum(np.ceil(flat.max(0)).astype(int)+9, [width, height])
    edges = cv2.Canny(cv2.GaussianBlur(image[y0:y1, x0:x1], (3, 3), 0), 45, 110)
    gray = cv2.cvtColor(image[y0:y1,x0:x1],cv2.COLOR_BGR2GRAY).astype(np.float32)
    distances = cv2.distanceTransform(255-edges, cv2.DIST_L2, 3)
    accepted = []
    attempted = []
    dense = _dense_hull(hull)
    strict_fits = set()
    reason = "four boundary lines unavailable"
    attempts = [(quad, False) for quad in seeds]
    if label.startswith("chip"):
        attempts += [(quad, True) for quad in seeds]
    for quad, rounded_retry in attempts:
        # Preserve every old solution: use the rounded-cap retry only when
        # no strict candidate passed all subsequent image/geometry checks.
        if rounded_retry and accepted and not accepted[0][2]:
            break
        key = quad.tobytes()
        if rounded_retry and key in strict_fits:
            # Relaxation only changes failed line fits. Repeating a successful
            # strict fit after a later rejection would give identical corners.
            continue
        center = np.mean(quad, axis=0)
        quad = quad[np.argsort(np.arctan2(quad[:, 1]-center[1], quad[:, 0]-center[0]))]
        if any(flag == rounded_retry and np.max(np.linalg.norm(quad-other,axis=1))<.5
               for other,flag in attempted):
            continue
        attempted.append((quad,rounded_retry))
        refined = _fit_boundary_lines(hull, quad, rounded_retry, dense=dense)
        if refined is None:
            continue
        if not rounded_retry:
            strict_fits.add(key)
        quad = refined
        if label.startswith("chip"):
            refined = _refine_intensity_edges(gray,quad-[x0,y0])
            if refined is None:
                reason = "body edge unclear"
                continue
            quad = refined+[x0,y0]
        if (np.min(quad) < 3 or np.max(quad[:,0]) >= width-3 or np.max(quad[:,1]) >= height-3
                or not cv2.isContourConvex(quad.astype(np.float32))
                or not .85 <= cv2.contourArea(quad.astype(np.float32))/hull_area <= 1.20):
            reason = "corner fit rejected"
            continue
        lengths = np.linalg.norm(np.roll(quad, -1, axis=0)-quad, axis=1)
        if np.min(lengths) < min_edge_px:
            reason = "target too small"
            continue
        support, error = [], []
        for first, second in zip(quad, np.roll(quad, -1, axis=0)):
            samples = np.rint(first[None]+np.linspace(.12, .88, 40)[:, None]*(second-first)[None]).astype(int)
            xs, ys = samples[:,0]-x0, samples[:,1]-y0
            if xs.min()<0 or ys.min()<0 or xs.max()>=distances.shape[1] or ys.max()>=distances.shape[0]:
                break
            edge_dist = distances[ys, xs]
            support.append(np.mean(edge_dist <= 2.0))
            error.append(float(np.mean(edge_dist)))
        if len(support)!=4 or min(support)<.65:
            reason = "weak corner boundary"
            continue
        accepted.append((np.mean(error), quad, rounded_retry))
    if not accepted:
        return None, reason
    return min(accepted, key=lambda item:item[0])[1], None


class RGBMetrology:
    def __init__(self, dimensions, camera_matrix, distortion, image_size=(640, 480),
                 reference="body", min_edge_px=8, max_reprojection_px=1.5, reference_dir="auto",rough_distance=True,
                 width_distance=True):
        self.features = (BoardFeatures(Path(__file__).parent / "model/rgb_references" if reference_dir == "auto" else reference_dir)
                         if reference_dir is not None else None)
        self.dimensions = dimensions["classes"]
        self.k = np.asarray(camera_matrix, float).reshape(3, 3)
        self.distortion = np.asarray(distortion, float).reshape(-1)
        self.image_size = tuple(image_size)
        self.reference = reference
        self.min_edge_px = min_edge_px
        self.max_reprojection_px = max_reprojection_px
        self.rough_distance = rough_distance
        self.width_distance = width_distance
        if (not np.isfinite(self.k).all() or not np.isfinite(self.distortion).all()
                or self.k[0, 0] <= 1 or self.k[1, 1] <= 1 or min(self.image_size) <= 0
                or self.distortion.size not in (4, 5, 8, 12, 14)):
            raise ValueError("invalid RGB calibration")

    def camera_matrix(self, shape):
        k = self.k.copy()
        k[0] *= shape[1]/self.image_size[0]
        k[1] *= shape[0]/self.image_size[1]
        return k

    def expected_size(self, label):
        entry = self.dimensions.get(label, {})
        reference = self.reference if self.reference in entry else "body"
        dimensions = entry.get(reference)
        return (np.array([dimensions["length_mm"], dimensions["width_mm"]], float), reference) if dimensions else (None, reference)

    def _fit_pose(self, object_points, matched, shape):
        k = self.camera_matrix(shape)
        candidates = []
        try:
            output = cv2.solvePnPGeneric(object_points, matched, k, self.distortion, flags=cv2.SOLVEPNP_IPPE)
            seeds = list(zip(output[1], output[2]))
        except cv2.error:
            seeds = []
        # A symmetric fronto-parallel square can yield NaNs from IPPE.
        try:
            ok, rv, tv = cv2.solvePnP(object_points, matched, k, self.distortion, flags=cv2.SOLVEPNP_ITERATIVE)
            if ok:
                seeds.append((rv, tv))
        except cv2.error:
            pass
        for rotation_vector, translation in seeds:
            if not np.isfinite(rotation_vector).all() or not np.isfinite(translation).all():
                continue
            # IPPE becomes unstable close to fronto-parallel. Refine both
            # solutions against the actual four corners before judging them.
            try:
                rotation_vector, translation = cv2.solvePnPRefineLM(
                    object_points, matched, k, self.distortion, rotation_vector.copy(), translation.copy())
            except cv2.error:
                continue
            rotation = cv2.Rodrigues(rotation_vector)[0]
            camera_points = object_points@rotation.T+translation.reshape(1, 3)
            if np.min(camera_points[:, 2]) <= 10 or not 20 <= translation[2, 0] <= 5000:
                continue
            projected = cv2.projectPoints(object_points, rotation_vector, translation, k, self.distortion)[0].reshape(-1, 2)
            error = float(np.sqrt(np.mean(np.sum((projected-matched)**2, axis=1))))
            tilt = float(np.degrees(np.arccos(np.clip(abs(rotation[2, 2]), 0, 1))))
            if error > self.max_reprojection_px or tilt > 75:
                continue
            candidates.append(dict(valid=True, reason=None, rvec=rotation_vector, tvec=translation,
                                   rotation=rotation, distance_m=float(translation[2, 0]/1000),
                                   range_m=float(np.linalg.norm(translation)/1000), tilt_deg=tilt,
                                   reprojection_px=error))
        return candidates

    def _rough_body_distance(self,image,boundary,label,confidence):
        """Extent estimate with an explicit near-frontal assumption, not a pose.

        Use only a complete, dark package body. Never use detector dimensions,
        lead-tip outlines, clipped objects or a fabricated plane as its scale.
        """
        if (not self.rough_distance or confidence is None or confidence<.70 or boundary is None
                or not label.startswith("chip") or self.expected_size(label)[1]!="body"):
            return {}
        points=np.asarray(boundary,np.float32).reshape(-1,1,2)
        flat=points.reshape(-1,2);h,w=image.shape[:2]
        if len(points)<4 or np.min(flat)<3 or flat[:,0].max()>=w-3 or flat[:,1].max()>=h-3:
            return {}
        hull=cv2.convexHull(points)
        area=cv2.contourArea(points);hull_area=cv2.contourArea(hull)
        if hull_area<32 or area/hull_area<.88:
            return {}
        pixel_rect=cv2.minAreaRect(hull)
        if min(pixel_rect[1])<max(8,self.min_edge_px):
            return {}
        k=self.camera_matrix(image.shape)
        normalized=cv2.undistortPoints(points.astype(float),k,self.distortion).astype(np.float32)
        normalized_rect=cv2.minAreaRect(normalized)
        sides=np.sort(normalized_rect[1])[::-1]
        expected=np.sort(self.expected_size(label)[0])[::-1]
        if min(sides)<=0 or cv2.contourArea(normalized)/np.prod(sides)<.86:
            return {}
        # A nonmatching aspect is not evidence for a frontal body of this class.
        if abs(np.log((sides[0]/sides[1])/(expected[0]/expected[1])))>np.log(1.30):
            return {}
        x0,y0=np.maximum(np.floor(flat.min(0)).astype(int)-4,0)
        x1,y1=np.minimum(np.ceil(flat.max(0)).astype(int)+5,[w,h])
        crop=image[y0:y1,x0:x1]
        gray=cv2.cvtColor(crop,cv2.COLOR_BGR2GRAY)
        edges=cv2.Canny(gray,25,60)
        distance=cv2.distanceTransform(255-edges,cv2.DIST_L2,3)
        perimeter=np.zeros(gray.shape,np.uint8)
        cv2.polylines(perimeter,[np.rint(flat-[x0,y0]).astype(np.int32)],True,255,1)
        if np.mean(distance[perimeter!=0]<=2.)<.70:
            return {}
        z=float(np.sqrt(np.prod(expected)/np.prod(sides)))
        if not 20<=z<=5000:
            return {}
        return dict(rough_distance_m=z/1000,rough_assumption="near-frontal body",rough_reference="body")

    def estimate(self, image, box, outline, label, confidence=None, *, boundary=None, mask_only=False):
        size, reference = self.expected_size(label)
        invalid = dict(valid=False, reason="unknown dimensions", corners=None)
        if size is None:
            return invalid
        if boundary is None:
            boundary,_=measurement_boundary(image,box,outline,label,reference)
        invalid["measurement_contour"]=boundary
        quad, reason = quadrilateral(image, box, outline, label, reference, self.min_edge_px,boundary=boundary)
        invalid.update(reason=reason, corners=quad)
        if quad is None:
            feature_pose = None if mask_only else self._feature_pose(image, box, label, size, reference)
            invalid.update(self._rough_body_distance(image,boundary,label,confidence) if mask_only else
                           self._conditional_distance(image,box,boundary,label,confidence))
            return feature_pose if feature_pose is not None else invalid
        length, width = size
        object_points = np.array([[-length/2, -width/2, 0], [length/2, -width/2, 0],
                                  [length/2, width/2, 0], [-length/2, width/2, 0]], np.float64)
        candidates = []
        for shift in (0, 1):
            matched = np.roll(quad, -shift, axis=0).copy()
            for pose in self._fit_pose(object_points, matched, image.shape):
                short_edge = float(np.min(np.linalg.norm(np.roll(matched,-1,axis=0)-matched,axis=1)))
                pose.update(corners=matched, object_points=object_points, reference=reference, method="edges",
                            short_edge_px=short_edge, tilt_reliable=short_edge>=24,measurement_contour=boundary)
                candidates.append(pose)
        if not candidates:
            invalid["reason"] = "pose fit rejected"
            feature_pose = None if mask_only else self._feature_pose(image, box, label, size, reference)
            invalid.update(self._rough_body_distance(image,boundary,label,confidence) if mask_only else
                           self._conditional_distance(image,box,boundary,label,confidence))
            return feature_pose if feature_pose is not None else invalid
        candidates.sort(key=lambda c: c["reprojection_px"])
        best = candidates[0]
        if any(c["reprojection_px"] <= best["reprojection_px"]+.30 and
               abs(c["distance_m"]-best["distance_m"])/best["distance_m"] > .10 for c in candidates[1:]):
            feature_pose = None if mask_only else self._feature_pose(image,box,label,size,reference)
            if feature_pose is not None:
                return feature_pose
            invalid["reason"] = "ambiguous distance"
            alternatives = [c["distance_m"] for c in candidates
                            if c["reprojection_px"]<=best["reprojection_px"]+.30]
            invalid["distance_candidates_m"] = [min(alternatives),max(alternatives)]
            return invalid
        return best

    def _conditional_distance(self,image,box,boundary,label,confidence):
        rough = self._rough_body_distance(image,boundary,label,confidence)
        if rough:
            return rough
        if (not self.rough_distance or not self.width_distance or confidence is None
                or confidence < .70 or not label.startswith('chip')
                or self.expected_size(label)[1] != 'body'):
            return {}
        partial = _chip_body(image,box,allow_partial=True)
        return opposing_side_distance(image,partial,self.expected_size(label)[0],
                                      self.camera_matrix(image.shape),self.distortion,self.min_edge_px)

    def _feature_pose(self, image, box, label, size, reference):
        if self.features is None or not label.startswith("board"):
            return None
        matched = self.features.match(image, box, label, size, self.camera_matrix(image.shape), self.distortion)
        if matched is None:
            return None
        poses = self._fit_pose(matched["object_points"], matched["image_points"], image.shape)
        if not poses:
            return None
        best = min(poses, key=lambda pose:pose["reprojection_px"])
        if any(pose["reprojection_px"] <= best["reprojection_px"]+.25 and
               abs(pose["distance_m"]-best["distance_m"])/best["distance_m"]>.10 for pose in poses):
            return None
        length, width = size
        corners_mm = np.array([[-length/2,-width/2,0],[length/2,-width/2,0],
                               [length/2,width/2,0],[-length/2,width/2,0]],float)
        camera_points = corners_mm@best["rotation"].T+best["tvec"].ravel()
        if np.min(camera_points[:,2])<=10:
            return None
        corners = cv2.projectPoints(corners_mm,best["rvec"],best["tvec"],
                                    self.camera_matrix(image.shape),self.distortion)[0].reshape(4,2)
        # Compare homography in the undistorted image to the physically valid pose.
        corrected = cv2.undistortPoints(corners[:,None,:],self.camera_matrix(image.shape),
                                        self.distortion,P=self.camera_matrix(image.shape)).reshape(4,2)
        short_edge = np.min(np.linalg.norm(np.roll(corrected,-1,axis=0)-corrected,axis=1))
        if np.max(np.linalg.norm(corrected-matched["homography_corners"],axis=1))>max(3.,short_edge*.03):
            return None
        h,w = image.shape[:2]
        clipped = bool(np.any(corners<3) or np.any(corners[:,0]>=w-3) or np.any(corners[:,1]>=h-3))
        best.update(corners=corners,object_points=corners_mm,reference=reference,method="features",
                    feature_inliers=matched["inliers"],feature_coverage=matched["feature_coverage"],clipped=clipped,
                    tilt_reliable=True)
        return best

    def size_on_plane(self, corners, normal, center, shape):
        rays_xy = cv2.undistortPoints(np.asarray(corners, float).reshape(-1, 1, 2),
                                     self.camera_matrix(shape), self.distortion).reshape(-1, 2)
        rays = np.column_stack((rays_xy, np.ones(len(rays_xy))))
        normal, center = np.asarray(normal, float), np.asarray(center, float)
        denominator = rays@normal
        if np.min(np.abs(denominator)) < .1:
            return None
        z = float(center@normal)/denominator
        if not np.isfinite(z).all() or np.min(z) <= 10:
            return None
        points = rays*z[:, None]
        edges = np.linalg.norm(np.roll(points, -1, axis=0)-points, axis=1)
        return np.sort([(edges[0]+edges[2])*.5, (edges[1]+edges[3])*.5])[::-1]

    def center_on_pcb(self, label, box, boards, shape, confidence=0,
                      contour=None, clearance_mm=2., own_depth=None):
        """Conditional chip-center distance, NOT a measured chip pose.

        Image containment does not prove mounting. Keep the assumption and
        reference source explicit; never mark the chip's own RGB pose valid.
        Standalone chips can opt out through --rgb-pcb-center-distance off.
        """
        if not label.startswith('chip') or confidence < .70 or label not in self.dimensions:
            return None
        box = np.asarray(box, float)
        if box.shape != (4,) or not np.isfinite(box).all() or min(box[2:] - box[:2]) < 3:
            return None
        pixel = target_center(box, contour)
        ray = np.r_[cv2.undistortPoints(pixel.reshape(1, 1, 2),
                     self.camera_matrix(shape), self.distortion).ravel(), 1.]
        # Require the whole detector box, not just its center, inside the PCB.
        extent = np.array([[box[0], box[1]], [box[2], box[1]],
                           [box[2], box[3]], [box[0], box[3]]])
        thickness = self.dimensions[label].get('thickness_mm', {'min': 1., 'max': 1.5})
        heights = (thickness['min'], thickness['max'] + clearance_mm)
        candidates = []
        for board in boards:
            pose = board['pose']
            polygon = pose.get('corners')
            if (board.get('confidence', 0) < .70 or board.get('rejected')
                    or board.get('size_check', {}).get('status') == 'mismatch'
                    or polygon is None
                    or (pose.get('clipped', False) and not
                        (pose.get('valid') and pose.get('method') == 'features'))):
                continue
            polygon = np.asarray(polygon, np.float32).reshape(-1, 2)
            if (len(polygon) != 4 or not np.isfinite(polygon).all()
                    or not cv2.isContourConvex(polygon)
                    or not all(cv2.pointPolygonTest(polygon, tuple(p), True) >= 2 for p in extent)):
                continue
            # Prefer independent, low-residual ToF support if available.
            depth = board.get('depth')
            if (depth is not None and depth.get('plane_normal') is not None
                    and depth.get('plane_rms_mm', 99) <= 5):
                normal = np.asarray(depth['plane_normal'], float).copy()
                center = np.asarray(depth['plane_center_mm'], float).reshape(3)
                source = 'IR'
            elif (pose.get('valid') and pose.get('tilt_reliable', False)
                    and pose.get('rotation') is not None and pose.get('tvec') is not None):
                normal = np.asarray(pose['rotation'], float)[:, 2].copy()
                center = np.asarray(pose['tvec'], float).reshape(3)
                source = 'RGB'
            else:
                continue
            if not np.isfinite(normal).all() or not np.isfinite(center).all():
                continue
            norm = np.linalg.norm(normal)
            if norm < .5:
                continue
            normal /= norm
            if normal[2] > 0:
                normal = -normal
            denominator = float(ray @ normal)
            if abs(denominator) < .25:
                continue
            depths = np.array([float((center + normal * height) @ normal) / denominator
                               for height in heights])
            if not np.isfinite(depths).all() or not 20 <= min(depths) <= max(depths) <= 5000:
                continue
            # Detector extent is only a broad plausibility guard, never the
            # metric scale. Include pins and rotation slack in this check.
            observed = self.size_on_plane(extent, normal, center, shape)
            dimensions = self.dimensions[label].get('including_pins', self.dimensions[label]['body'])
            expected = np.sort([dimensions['length_mm'], dimensions['width_mm']])[::-1]
            if observed is None or not np.all((observed >= expected * .35) & (observed <= expected * 2.5)):
                continue
            distance_mm = float(np.mean(depths))
            if own_depth is not None and abs(own_depth['distance_m'] * 1000 - distance_mm) > max(10., distance_mm * .08):
                continue
            candidates.append(dict(valid=True, distance_m=distance_mm / 1000,
                distance_range_m=sorted((depths / 1000).tolist()), center_pixel=pixel,
                point_mm=ray * distance_mm, method='pcb-center', source=source,
                board_label=board['label'], assumption='chip mounted on PCB',
                thickness_range_mm=list(heights), tilt_deg=None))
        if not candidates:
            return None
        distances = [c['distance_m'] for c in candidates]
        if np.ptp(distances) > max(.005, np.median(distances) * .05):
            return None  # Overlapping boards at different depths are ambiguous.
        return candidates[0]

    def check_size(self, label, pose, depth_measurement, shape, tolerance=.40,
                   boards=(), confidence=0, clearance_mm=2.0):
        """Only ToF is trusted for automatic rejection; PCB support is assumed."""
        expected, _ = self.expected_size(label)
        unknown = dict(status="unchecked", source=None, trusted=False, dimensions_mm=None)
        if expected is None or pose.get("corners") is None or pose.get("clipped", False):
            return unknown
        expected = np.sort(expected)[::-1]
        observed, source, trusted = None, None, False
        if depth_measurement and depth_measurement.get("plane_normal") is not None:
            if depth_measurement.get("plane_rms_mm", 99) <= 5:
                observed = self.size_on_plane(pose["corners"], depth_measurement["plane_normal"],
                                              depth_measurement["plane_center_mm"], shape)
                source, trusted = "ToF plane", True
        if observed is None and label.startswith("chip"):
            for board in boards:
                board_pose = board["pose"]
                if (not board_pose.get("valid") or board["confidence"] < .65 or board.get("rejected")
                        or board.get("size_check", {}).get("status") == "mismatch"):
                    continue
                polygon = board_pose["corners"].astype(np.float32)
                if not all(cv2.pointPolygonTest(polygon, tuple(map(float, corner)), True) >= 2 for corner in pose["corners"]):
                    continue
                normal = board_pose["rotation"][:, 2].copy()
                if normal[2] > 0:
                    normal = -normal
                thickness = self.dimensions[label].get("thickness_mm", {"min":1, "max":1.5})
                estimates = []
                for offset in (thickness["min"], thickness["max"]+clearance_mm):
                    size = self.size_on_plane(pose["corners"], normal,
                                              board_pose["tvec"].ravel()+normal*offset, shape)
                    if size is not None:
                        estimates.append(size)
                if estimates:
                    observed = min(estimates, key=lambda s: np.max(np.abs(s-expected)/expected))
                    source, trusted = "PCB plane assumed", False
                    break
        if observed is None:
            return unknown
        # Absolute margin accounts for pixel localization and depth noise.
        error = np.abs(observed-expected)
        mismatch = bool(np.any(error > tolerance*expected+1.0))
        return dict(status="mismatch" if mismatch else "consistent", source=source,
                    trusted=trusted, dimensions_mm=observed.tolist(),
                    expected_mm=expected.tolist(), relative_error=(error/expected).tolist())
