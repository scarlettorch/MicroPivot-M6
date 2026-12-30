"""Offline CAD vertex displacements at sampled M6 joint positions."""

import mujoco
import numpy as np


def _part_sweep(vertices, rotations, positions):
    """Use the same vertex as the reference throughout each rigid motion."""
    points = np.ascontiguousarray(vertices.T, dtype=np.float64) * 1000.0
    start_z = rotations[0, 2] @ points + positions[0, 2]
    start = float(start_z.min())
    path_min = start
    drop = xy_squared = 0.0
    if np.all(rotations == rotations[0]) and np.all(positions == positions[0]):
        return start, start, start, drop, xy_squared

    # Bound temporary arrays even for the detailed motor and coupler meshes.
    batch = max(1, 131072 // points.shape[1])
    for i in range(1, len(positions), batch):
        window = slice(i, i + batch)
        delta = (rotations[window] - rotations[0]) @ points
        delta += (positions[window] - positions[0])[:, :, None]
        drop = max(drop, -float(delta[:, 2].min()))
        xy_squared = max(xy_squared, float((delta[:, 0] ** 2 + delta[:, 1] ** 2).max()))
        z = start_z + delta[:, 2]
        path_min = min(path_min, float(z.min()))
    return start, float(z[-1].min()), path_min, drop, xy_squared


def _transforms(model, qs_deg, *, minimum=2):
    qs = np.asarray(qs_deg, dtype=np.float64)
    if qs.ndim != 2 or qs.shape[1] != 6 or not minimum <= len(qs) <= 1500:
        raise ValueError(
            f"expected {minimum} to 1500 samples of six joint angles in degrees"
        )
    if model.nq != 6 or not np.isfinite(qs).all():
        raise ValueError("expected a six-axis model and finite joint angles")

    data = mujoco.MjData(model)
    rotations = np.empty((len(qs), model.ngeom, 3, 3))
    positions = np.empty((len(qs), model.ngeom, 3))
    for i, q in enumerate(np.deg2rad(qs)):
        data.qpos[:] = q
        mujoco.mj_fwdPosition(model, data)
        rotations[i] = data.geom_xmat.reshape(-1, 3, 3)
        positions[i] = data.geom_xpos * 1000.0
    return rotations, positions


def coupler_height(model, start_deg, groups_rad, count):
    """Compare complete commands and asynchronous corners to the aligned mesh."""
    groups = np.asarray(groups_rad, dtype=np.float64)
    if groups.shape != (601, 6) or not 0 < count <= len(groups) * 63:
        raise ValueError("快换座编码采样异常")
    # Use the same float32 angle conversion as the decoded C samples.
    scale = np.float32(np.pi / 180)
    start = np.asarray(start_deg, dtype=np.float32) * scale
    qs = np.vstack([start, groups])
    changed = qs[1:] != qs[:-1]
    times = np.flatnonzero(changed.any(axis=1))
    corners = []
    for k in times:
        axes = np.flatnonzero(changed[k])
        masks = np.arange(1, 1 << len(axes))[:, None]
        block = np.tile(qs[k], (len(masks), 1))
        block[:, axes] = np.where(
            masks & (1 << np.arange(len(axes))), qs[k + 1, axes], qs[k, axes]
        )
        corners.append(block)
    if sum(map(len, corners)) != count:
        raise ValueError("快换座混合端点数量与控制库不符")
    mixed = np.vstack(corners)
    mesh = model.mesh("coupler")
    (geom,) = np.flatnonzero(
        (model.geom_bodyid == model.body("link6").id)
        & (model.geom_type == mujoco.mjtGeom.mjGEOM_MESH)
        & (model.geom_dataid == mesh.id)
    )
    first, nverts = int(mesh.vertadr[0]), int(mesh.vertnum[0])
    vertices = model.mesh_vert[first : first + nverts]
    points = np.ascontiguousarray(vertices.T, dtype=np.float64) * 1000
    complete = np.cumsum([len(b) for b in corners]) - 1
    low = np.empty(count + 1)
    samples = np.rad2deg(np.vstack([start, mixed]))
    for i in range(0, len(samples), 512):
        chunk = samples[i : i + 512]
        rot, pos = _transforms(model, chunk, minimum=1)
        for j in range(0, len(chunk), 12):
            z = rot[j : j + 12, geom, 2] @ points
            low[i + j : i + j + len(z)] = z.min(axis=1) + pos[j : j + 12, geom, 2]
    grouped = min(low[0], low[complete + 1].min())
    return float(grouped), float(grouped - low[0]), float(low.min() - low[0])


def sweep(model, qs_deg):
    """Return sampled world-frame extrema in mm for the six bare M6 links.

    Each displacement is measured from the corresponding vertex in the first
    sample. Only supplied samples and CAD meshes are evaluated. This does not
    check contacts, tool attachments or motion between samples.
    """
    rotations, positions = _transforms(model, qs_deg)
    report = []
    for axis in range(1, 7):
        link = f"link{axis}"
        body_id = model.body(link).id
        parts = []
        for geom in np.flatnonzero(model.geom_bodyid == body_id):
            if model.geom_type[geom] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            mesh = model.mesh(int(model.geom_dataid[geom]))
            first, count = int(mesh.vertadr[0]), int(mesh.vertnum[0])
            vertices = model.mesh_vert[first : first + count]
            extrema = _part_sweep(vertices, rotations[:, geom], positions[:, geom])
            parts.append((mesh.name, *extrema))
        if not parts:
            raise ValueError(f"missing CAD mesh on {link}")
        lowest = min(parts, key=lambda p: p[1])
        worst = max(parts, key=lambda p: p[4])
        report.append(
            dict(
                link=link,
                lowest_part=lowest[0],
                start_min_z_mm=lowest[1],
                end_min_z_mm=min(p[2] for p in parts),
                min_z_mm=min(p[3] for p in parts),
                worst_part=worst[0],
                max_drop_mm=worst[4],
                max_xy_mm=max(p[5] for p in parts) ** 0.5,
            )
        )
    return report
