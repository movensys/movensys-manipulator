#!/usr/bin/env python3
"""Split the gripper mesh of the Dobot CR3A model into the parts ../gripper.xacro uses.

Run:  python3 make_gripper_meshes.py [--source FILE] [--out DIR]

Reads   ../../dobot_cr3a/assets/gripper.STL    (one mesh of the whole gripper, opened, in mm)
Writes  visual/gripper_body.stl                (housing and linkage, which stay still)
        visual/gripper_finger.stl              (one finger: the block the links end in, and its pad)
        collision/gripper_palm.stl             (convex hull of the housing)
        collision/gripper_linkage.stl          (convex hull of the linkage of one side)
        collision/gripper_finger.stl           (convex hull of the finger block, without the pad)

and prints the numbers ../gripper.xacro takes from the mesh: frames, pad size, inertias.
Needs numpy and scipy only.

The source mesh is a CAD export of 72 separate parts in the CAD's own frame. The files written
here are in metres, in the frame of the link they belong to:

  gripper frame  origin at the centre of the mounting face, Z along the gripper towards the
                 fingers, X the direction the fingers move in
  finger frame   parallel to the gripper frame, origin at the centre of the pad's gripping face;
                 the pad lies on +X. gripper_finger.stl is the +X finger

The two sides of the gripper are the same parts turned half a turn about Z, so the -X side
uses the same files with a yaw of 180 degrees. That, the number of parts and the size of the
opening are checked below: a different source mesh stops the script instead of being split wrongly.
"""

import argparse
import os
import struct
import sys

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree, ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))

# Isaac Sim turns a collision mesh into a convex hull of at most 64 corners, the default limit
# of PhysX. The hulls are reduced to that here, so MoveIt and Isaac Sim collide with the same shapes.
MAX_HULL_VERTICES = 64
# The gripper weighs 1 kg. A finger (block, pad and pins, 13 cm3) is given the weight of
# that volume in aluminium with steel pins, rounded up; the housing has the rest.
MASS_TOTAL = 1.0
MASS_FINGER = 0.05
OPENING = 0.095  # between the gripping faces of the opened gripper, m

STL_RECORD = np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("attribute", "<u2")])


def read_stl(path):
    """Corners of the triangles of a binary STL, shape (n, 3, 3)."""
    with open(path, "rb") as f:
        data = f.read()
    (count,) = struct.unpack("<I", data[80:84])
    if 84 + count * STL_RECORD.itemsize != len(data):
        sys.exit(f"{path}: not a binary STL")
    return np.frombuffer(data, STL_RECORD, count, 84)["corners"].astype(np.float64)


def write_stl(path, triangles):
    triangles = np.asarray(triangles, dtype=np.float32)
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    length = np.linalg.norm(normals, axis=1, keepdims=True)
    records = np.zeros(len(triangles), STL_RECORD)
    records["normal"] = np.divide(normals, length, out=np.zeros_like(normals), where=length > 0)
    records["corners"] = triangles
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(b"gripper part, metres; see make_gripper_meshes.py".ljust(80, b" "))
        f.write(struct.pack("<I", len(triangles)))
        f.write(records.tobytes())


def split_into_parts(triangles):
    """Label every triangle with the part it belongs to: triangles that share corners."""
    points = triangles.reshape(-1, 3)
    _, first, index = np.unique(np.round(points * 1e4).astype(np.int64), axis=0,
                                return_index=True, return_inverse=True)
    faces = index.reshape(-1, 3)
    rows = np.concatenate([faces[:, 0], faces[:, 1]])
    cols = np.concatenate([faces[:, 1], faces[:, 2]])
    graph = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(len(first),) * 2)
    count, label = connected_components(graph, directed=False)
    return count, label[faces[:, 0]]


def outward_triangles(points):
    """Triangles of the convex hull of points, wound so that their normals point outwards."""
    hull = ConvexHull(points)
    triangles = hull.points[hull.simplices]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    flip = np.einsum("ij,ij->i", normals, hull.equations[:, :3]) < 0
    triangles[flip] = triangles[flip][:, ::-1]
    return triangles


def small_hull(points, limit=MAX_HULL_VERTICES):
    """Convex hull with at most `limit` corners, and how far the full hull reaches beyond it.

    Starts from the six extreme corners and keeps adding the corner of the full hull that
    lies furthest outside, which is the corner whose loss would cost the most.
    """
    corners = points[ConvexHull(points).vertices]
    if len(corners) <= limit:
        return outward_triangles(corners), 0.0
    chosen = list({int(i) for axis in range(3) for i in (corners[:, axis].argmin(),
                                                         corners[:, axis].argmax())})
    while True:
        hull = ConvexHull(corners[chosen])
        outside = (corners @ hull.equations[:, :3].T + hull.equations[:, 3]).max(axis=1)
        if len(chosen) == limit:
            return outward_triangles(corners[chosen]), float(outside.max())
        chosen.append(int(outside.argmax()))


def mass_properties(triangles, mass):
    """Centre of mass and inertia about it of a closed surface filled evenly with `mass`."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    six_volumes = np.einsum("ij,ij->i", a, np.cross(b, c))
    volume = six_volumes.sum() / 6.0
    centre = ((a + b + c) * six_volumes[:, None]).sum(axis=0) / (24.0 * volume)
    total = a + b + c
    second = sum(
        np.einsum("i,ij,ik->jk", six_volumes, v, v) for v in (total, a, b, c)) / 120.0
    second = second / volume * mass - mass * np.outer(centre, centre)
    return volume, centre, np.trace(second) * np.eye(3) - second


def same_shape(first, second, tolerance):
    """Whether two point sets describe the same surface to within `tolerance`."""
    return max(cKDTree(first).query(second)[0].max(),
               cKDTree(second).query(first)[0].max()) < tolerance


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--source", default=os.path.join(HERE, "..", "..", "dobot_cr3a", "assets", "gripper.STL"))
    parser.add_argument("--out", default=HERE, help="folder that holds visual/ and collision/")
    args = parser.parse_args()

    source = read_stl(args.source)  # mm, CAD frame: fingers along +Y, moving along X
    count, label = split_into_parts(source)
    parts = [source[label == k] for k in range(count)]
    low = np.array([p.reshape(-1, 3).min(axis=0) for p in parts])
    high = np.array([p.reshape(-1, 3).max(axis=0) for p in parts])

    # The pads are the two parts that reach furthest along the gripper. Their gripping faces
    # are the faces that look at each other, and the gripper's axis runs midway between them.
    pads = np.argsort(high[:, 1])[-2:]
    pads = pads[np.argsort(low[pads, 0])]
    faces_x = (high[pads[0], 0], low[pads[1], 0])
    axis_x = round(float(np.mean(faces_x)), 2)
    axis_z = round(float((low[pads, 2].min() + high[pads, 2].max()) / 2), 2)
    # The mounting face is the largest flat face that looks away from the fingers.
    normals = np.cross(source[:, 1] - source[:, 0], source[:, 2] - source[:, 0])
    area = np.linalg.norm(normals, axis=1) / 2
    back = normals[:, 1] < -0.999 * 2 * area
    levels, index = np.unique(np.round(source[back][:, :, 1].mean(axis=1), 2), return_inverse=True)
    mount_y = float(levels[np.bincount(index, weights=area[back]).argmax()])
    if abs((faces_x[1] - faces_x[0]) / 1000 - OPENING) > 1e-5:
        sys.exit(f"the pads are {faces_x[1] - faces_x[0]:.2f} mm apart, not {OPENING * 1000} mm")

    def in_gripper_frame(triangles):
        x, y, z = triangles[..., 0], triangles[..., 1], triangles[..., 2]
        return np.stack([x - axis_x, axis_z - z, y - mount_y], axis=-1) / 1000.0

    parts = [in_gripper_frame(p) for p in parts]
    low = np.array([p.reshape(-1, 3).min(axis=0) for p in parts])
    high = np.array([p.reshape(-1, 3).max(axis=0) for p in parts])
    middle = (low + high) / 2
    housing = int(np.argmax([len(p) for p in parts]))
    palm_top = high[housing, 2]

    # A finger is everything beyond the housing that is far from the axis: its pad, the block
    # the links end in, their pins and the pad's screws. The linkage is what else stands clear
    # of the axis above the housing's waist. Everything that is left belongs to the housing.
    kinds = {}
    for k in range(count):
        side = "+" if middle[k, 0] > 0 else "-"
        if low[k, 2] > palm_top - 0.005 and abs(middle[k, 0]) > 0.040:
            kinds.setdefault("finger" + side, []).append(k)
        elif k != housing and middle[k, 2] > 0.060 and abs(middle[k, 0]) > 0.025:
            kinds.setdefault("linkage" + side, []).append(k)
        else:
            kinds.setdefault("palm", []).append(k)
    found = {name: len(members) for name, members in sorted(kinds.items())}
    expected = {"finger+": 8, "finger-": 8, "linkage+": 6, "linkage-": 6, "palm": 44}
    if found != expected:
        sys.exit(f"the parts of {args.source} are not the expected ones: {found}")

    def gather(name, skip=()):
        return np.concatenate([parts[k] for k in kinds[name] if k not in skip])

    half_turn = np.array([-1.0, -1.0, 1.0])
    for name, tolerance in (("finger", 5e-4), ("linkage", 5e-5)):
        if not same_shape(gather(name + "+").reshape(-1, 3),
                          gather(name + "-").reshape(-1, 3) * half_turn, tolerance):
            sys.exit(f"the two {name}s are not the same part turned half a turn about the axis")

    pad = int(pads[1])
    pad_low, pad_high = low[pad], high[pad]
    face = np.array([OPENING / 2, 0.0, (pad_low[2] + pad_high[2]) / 2])
    if abs(pad_low[0] - face[0]) > 1e-5 or abs(pad_low[1] + pad_high[1]) > 1e-5:
        sys.exit("the pad is not where the frames expect it")

    body = np.concatenate([gather("palm"), gather("linkage+"), gather("linkage-")])
    finger = gather("finger+") - face
    block = gather("finger+", skip=(pad,)) - face
    hulls = {
        "gripper_palm": small_hull(gather("palm").reshape(-1, 3)),
        "gripper_linkage": small_hull(gather("linkage+").reshape(-1, 3)),
        "gripper_finger": small_hull(block.reshape(-1, 3)),
    }
    write_stl(os.path.join(args.out, "visual", "gripper_body.stl"), body)
    write_stl(os.path.join(args.out, "visual", "gripper_finger.stl"), finger)
    for name, (triangles, _) in hulls.items():
        write_stl(os.path.join(args.out, "collision", f"{name}.stl"), triangles)

    print(f"source: {len(source)} triangles in {count} parts; axis at x={axis_x} z={axis_z} mm, "
          f"mounting face at y={mount_y} mm in the CAD frame")
    print(f"visual/gripper_body.stl    {len(body):6d} triangles")
    print(f"visual/gripper_finger.stl  {len(finger):6d} triangles")
    for name, (triangles, gap) in hulls.items():
        corners = len(np.unique(np.round(triangles.reshape(-1, 3), 7), axis=0))
        print(f"collision/{name}.stl".ljust(30) + f"{len(triangles):4d} triangles, "
              f"{corners} corners, within {gap * 1000:.2f} mm of the full hull")

    np.set_printoptions(precision=5, suppress=True)
    whole = np.concatenate([body, gather("finger+"), gather("finger-")]).reshape(-1, 3)
    print("\nin the gripper frame, metres:")
    print("  outline (opened)        ", whole.min(axis=0), "to", whole.max(axis=0))
    print("  housing                 ", low[housing], "to", high[housing])
    print("  pad, +X finger          ", pad_low, "to", pad_high)
    print("  gripping face centre, +X", face)
    print("  pad box in the finger frame: size", pad_high - pad_low,
          "centre", (pad_low + pad_high) / 2 - face)

    np.set_printoptions(formatter={"float_kind": lambda value: f"{value:.3e}"})
    print("\ninertia about the centre of mass, each as a solid of even density:")
    solids = (
        ("gripper (its housing's hull)", hulls["gripper_palm"][0], MASS_TOTAL - 2 * MASS_FINGER),
        ("finger (hull of block and pad)", outward_triangles(finger.reshape(-1, 3)), MASS_FINGER),
    )
    for name, triangles, mass in solids:
        volume, centre, inertia = mass_properties(triangles, mass)
        print(f"  {name}: mass {mass} kg, volume {volume * 1e6:.1f} cm3")
        print("    centre of mass", centre)
        print("    ixx iyy izz   ", inertia[[0, 1, 2], [0, 1, 2]])
        print("    ixy ixz iyz   ", inertia[[0, 0, 1], [1, 2, 2]])


if __name__ == "__main__":
    main()
