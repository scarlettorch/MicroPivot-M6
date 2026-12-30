"""Rebuild visual OBJ assets from the original Shapr3D assembly (optional)."""

import hashlib
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

from generate import CAD_MM

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1] / "step" / "V01(1).step"
SHA256 = "fe78f7ae05c47151f9da4b59e5cf981decfe2163d9b7237f0bd50f828dba052a"
CENTRES = np.array(CAD_MM)


def explore(shape, kind):
    it = TopExp_Explorer(shape, kind)
    while it.More():
        yield it.Current()
        it.Next()


def triangulate(solid):
    BRepMesh_IncrementalMesh(solid, 0.08, False, 0.28, False)
    triangles = []
    for shape in explore(solid, TopAbs_FACE):
        face = TopoDS.Face(shape)
        loc = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, loc)
        if not mesh:
            raise RuntimeError("Unable to tessellate selected STEP face")
        tr = loc.Transformation()
        pts = [mesh.Node(i+1).Transformed(tr).Coord() for i in range(mesh.NbNodes())]
        idx = [mesh.Triangle(i+1).Get() for i in range(mesh.NbTriangles())]
        faces = np.array(pts)[np.array(idx) - 1]
        triangles.append(faces[:, ::-1] if face.Orientation() == TopAbs_REVERSED else faces)
    return np.concatenate(triangles)


def save(name, tris):
    # One vertex per distinct position, 1 um resolution. MJCF scales mm to m.
    v, ids = np.unique(tris.reshape(-1, 3).round(3), axis=0, return_inverse=True)
    ids = ids.reshape(-1, 3)
    a, b, c = v[ids].transpose(1, 0, 2)
    keep = np.linalg.norm(np.cross(b-a, c-a), axis=1) > 1e-7
    with (HERE / "meshes" / (name + ".obj")).open("w", encoding="ascii") as obj:
        np.savetxt(obj, v, fmt="v %.3f %.3f %.3f")
        np.savetxt(obj, ids[keep] + 1, fmt="f %d %d %d")


def export(top):
    solids = list(explore(top, TopAbs_SOLID))
    if len(solids) != 159:
        raise ValueError("Unexpected assembly order")
    (HERE / "meshes").mkdir(exist_ok=True)

    def mesh(joint, *indices):
        return np.concatenate([triangulate(solids[i]) for i in indices]) - CENTRES[joint]

    # Base, brackets, master plate and latch. No tools mounted in this assembly.
    for joint, index in enumerate([153, 157, 158, 156, 155, 154]):
        save(f"link{joint}", mesh(joint, index))
    save("coupler", mesh(6, 1, 2))
    save("latch", mesh(6, 0))

    # Use one instance per motor type (J3 and J6), neglecting internal PCB and screws.
    # The output disc and housing share one solid. Split the visible output face.
    for joint, name, index, cover, rear, radius in [
        (3, "j4340p", 81, 92, 91, 18.9),
        (6, "j4310", 3, 4, 7, 17.7),
    ]:
        housing = mesh(joint, index)
        axial = 1 if joint == 3 else 2
        radial = np.linalg.norm(np.delete(housing, axial, axis=2), axis=2)
        disc = (radial.max(axis=1) < radius) & (housing[:, :, axial].min(axis=1) > -9)
        save(name, housing[~disc])
        save(name + "_output", housing[disc])
        save(name + "_cover", mesh(joint, cover))
        save(name + "_rear", mesh(joint, index + 1 if joint == 3 else 5, rear))


if __name__ == "__main__":
    # Solid indices are unique to this export and to the pinned OCCT version.
    if hashlib.sha256(SOURCE.read_bytes()).hexdigest() != SHA256:
        raise ValueError("Recheck motor centres and solid indices before using new CAD")
    reader = STEPControl_Reader()
    reader.ReadFile(str(SOURCE))
    reader.TransferRoots()
    export(reader.OneShape())
