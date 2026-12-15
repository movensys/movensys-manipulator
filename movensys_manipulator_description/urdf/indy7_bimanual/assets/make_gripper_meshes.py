#!/usr/bin/env python3
"""Split the gripper mesh of the Dobot CR3A model into the parts ../gripper.xacro uses.

Run:  python3 make_gripper_meshes.py [--source FILE] [--out DIR]

Reads   ../../dobot_cr3a/assets/gripper.STL    (one mesh of the whole gripper, opened, in mm)
Writes  visual/gripper_body.stl                (housing)
        visual/gripper_finger.stl              (one finger: the block the bars end in, and its pad)
        visual/gripper_<bar>.stl               (the five bars of one side, see BARS)
        collision/gripper_palm.stl             (convex hull of the housing)
        collision/gripper_finger.stl           (convex hull of the finger block, without the pad)
        collision/gripper_<bar>.stl            (convex hulls of the three bars that reach outwards)

and prints the numbers ../gripper.xacro takes from the mesh: frames, pivots, how far each bar
turns, pad size, masses and inertias. Needs numpy and scipy only.

The source mesh is a CAD export of 72 separate parts in the CAD's own frame. The files written
here are in metres, in the frame of the link they belong to:

  gripper frame  origin at the centre of the mounting face, Z along the gripper towards the
                 fingers, X the direction the fingers move in
  finger frame   parallel to the gripper frame, origin on the axis of the pin that joins the
                 finger to the inner link (P1). gripper_finger.stl is the +X finger
  bar frames     parallel to the gripper frame while the gripper is open, origin on the axis
                 of the pivot the bar turns about

The two sides of the gripper are the same parts turned half a turn about Z, so the -X side
uses the same files with a yaw of 180 degrees. That, the number of parts, the size of the
opening and the bore of every pivot are checked below: a different source mesh stops the
script instead of being split wrongly.

The linkage of one side, seen along Y. All pivot axes are parallel to Y.

  inner_link and outer_link   two parallel bars of equal length from the housing (pivots A, B)
                              to the finger (P1, P3). They carry the finger, which therefore
                              keeps its direction and moves on a circle about A.
  rocker                      from A to C
  coupler                     from C to the finger (P2). It turns the rocker's motion into
                              the swing of the two parallel bars.
  push_rod                    from C to D, a nut that the motor moves along the gripper

With the angle of the parallel bars as the one coordinate, rocker, coupler and push rod turn
by amounts that are not exactly proportional to it. URDF can only couple joints in proportion,
so the proportions are fitted here, and the script prints how far the pins of C and D end up
from the bores they belong in.
"""

import argparse
import os
import struct
import sys

import numpy as np
from scipy.optimize import minimize
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree, ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))

# Isaac Sim turns a collision mesh into a convex hull of at most 64 corners, the default limit
# of PhysX. The hulls are reduced to that here, so MoveIt and Isaac Sim collide with the same
# shapes.
MAX_HULL_VERTICES = 64
# The gripper weighs 1 kg. A finger (block, pad and pins, 13 cm3) is given the weight of
# that volume in aluminium with steel pins, rounded up; the bars are weighed below and the
# housing has the rest.
MASS_TOTAL = 1.0
MASS_FINGER = 0.05
OPENING = 0.095  # between the gripping faces of the opened gripper, m

# Pivots that the housing and the bars share, in mm in the gripper frame (x, z), read from the
# bores of the opened gripper. Which bars have a bore at which pivot is checked against them.
PIVOT_A = np.array([15.896, 105.856])
PIVOT_C = np.array([45.261, 83.347])
PIVOT_D = np.array([21.306, 54.223])
# name: the pivots its bores are found at, whether it gets a collision shape
BARS = {
    "inner_link": ("A", "P1", True),
    "outer_link": ("P3", None, True),
    "rocker": ("A", "C", False),
    "coupler": ("C", "P2", True),
    "push_rod": ("C", "D", False),
}
# Aluminium, for the weight of the bars.
BAR_DENSITY = 2700.0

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


def has_bore(triangles, pivot):
    """Whether at least eight corners of a part lie on one circle about a pivot (mm, x and z)."""
    corners = np.unique(np.round(triangles.reshape(-1, 3)[:, [0, 2]], 3), axis=0)
    radius = np.linalg.norm(corners - pivot, axis=1)
    radius = np.sort(radius[radius < 7.0])
    return len(radius) >= 8 and (radius[7:] - radius[:-7]).min() < 0.02


def direction(angle):
    """Unit vector in the x-z plane at an angle from +Z towards +X."""
    return np.array([np.sin(angle), np.cos(angle)])


def angle_of(vector):
    return float(np.arctan2(vector[0], vector[1]))


def solve_linkage(pivots, steps=400):
    """How the bars of one side move, and the proportions that come closest to it.

    Returns the angle the parallel bars turn through to close the gripper, and for rocker,
    coupler and push rod the share of that angle they turn by (positive in the same sense),
    with the largest distance in mm that this leaves at the pins of C and D.
    """
    a, c, d, p1, p2 = (pivots[k] for k in ("A", "C", "D", "P1", "P2"))
    bar, rocker = np.linalg.norm(p1 - a), np.linalg.norm(c - a)
    coupler, rod = np.linalg.norm(p2 - c), np.linalg.norm(c - d)
    open_bar, open_rocker, open_coupler, open_rod = (
        angle_of(p1 - a), angle_of(c - a), angle_of(p2 - c), angle_of(c - d))
    closing = open_bar - np.arcsin((p1[0] - OPENING * 500 - a[0]) / bar)
    turned = np.linspace(0.0, closing, steps)
    # The finger does not turn, so P2 keeps its place on it.
    held = a + bar * np.stack([direction(open_bar - q) for q in turned]) + (p2 - p1)

    def rocker_end(share):
        return a + rocker * np.stack([direction(open_rocker - share * q) for q in turned])

    def gap_at_c(shares):
        coupler_end = held - coupler * np.stack(
            [direction(open_coupler - shares[1] * q) for q in turned])
        return np.linalg.norm(rocker_end(shares[0]) - coupler_end, axis=1).max()

    def gap_at_d(share, rocker_share):
        rod_end = rocker_end(rocker_share) - rod * np.stack(
            [direction(open_rod - share[0] * q) for q in turned])
        return np.abs(rod_end[:, 0] - d[0]).max()  # the nut moves along Z

    options = {"xatol": 1e-9, "fatol": 1e-9, "maxiter": 20000}
    at_c = minimize(gap_at_c, [0.7, 1.0], method="Nelder-Mead", options=options)
    at_d = minimize(gap_at_d, [-0.4], args=(at_c.x[0],), method="Nelder-Mead", options=options)
    rod_end = rocker_end(at_c.x[0])[-1] - rod * direction(open_rod - at_d.x[0] * closing)
    return {
        "closing": float(closing), "bar": float(bar), "open_bar": open_bar,
        "rocker": float(at_c.x[0]), "coupler": float(at_c.x[1]), "push_rod": float(at_d.x[0]),
        "gap_c": float(at_c.fun), "gap_d": float(at_d.fun), "nut": float(rod_end[1] - d[1]),
    }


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

    # The pivots on the finger are its pins: two that run through it, and beyond them a
    # pair of short ones that share an axis.
    in_mm = {k: parts[k] * 1000.0 for k in kinds["finger+"] + kinds["linkage+"]}
    through = sorted((k for k in kinds["finger+"] if high[k, 1] - low[k, 1] > 0.025),
                     key=lambda k: middle[k, 0])
    outer = sorted(kinds["finger+"], key=lambda k: middle[k, 0])[-2:]
    if len(through) != 2 or abs(middle[outer[0], [0, 2]] - middle[outer[1], [0, 2]]).max() > 1e-5:
        sys.exit("the pins of the finger are not the expected ones")
    pivots = {"A": PIVOT_A, "C": PIVOT_C, "D": PIVOT_D,
              "P1": middle[through[0], [0, 2]] * 1000.0, "P2": middle[through[1], [0, 2]] * 1000.0,
              "P3": middle[outer[0], [0, 2]] * 1000.0}
    # The two parallel bars are equally long, which places the housing's second pivot.
    pivots["B"] = pivots["P3"] - (pivots["P1"] - pivots["A"])
    bars = {}
    for name, (first, second, _) in BARS.items():
        found = [k for k in kinds["linkage+"]
                 if has_bore(in_mm[k], pivots[first])
                 and (second is None or has_bore(in_mm[k], pivots[second]))
                 and (second is not None or not has_bore(in_mm[k], pivots["P2"]))]
        if len(found) != 1:
            sys.exit(f"expected one bar with bores at {first} and {second}, found {len(found)}")
        bars[name] = found
    # What is left is the rod that lies in the outer link.
    spare = [k for k in kinds["linkage+"] if not any(k in found for found in bars.values())]
    if len(spare) != 1 or not (low[spare[0]] >= low[bars["outer_link"][0]] - 1e-6).all() \
            or not (high[spare[0]] <= high[bars["outer_link"][0]] + 1e-6).all():
        sys.exit("the linkage has parts that belong to none of its bars")
    bars["outer_link"] += spare
    origin_of = {"inner_link": "A", "outer_link": "B", "rocker": "A", "coupler": "P2",
                 "push_rod": "C"}

    def in_metres(pivot):
        return np.array([pivots[pivot][0], 0.0, pivots[pivot][1]]) / 1000.0

    motion = solve_linkage(pivots)
    body = gather("palm")
    finger = gather("finger+") - in_metres("P1")
    block = gather("finger+", skip=(pad,)) - in_metres("P1")
    bar_meshes = {name: np.concatenate([parts[k] for k in members]) - in_metres(origin_of[name])
                  for name, members in bars.items()}
    hulls = {
        "gripper_palm": small_hull(body.reshape(-1, 3)),
        "gripper_finger": small_hull(block.reshape(-1, 3)),
    }
    for name, (_, _, collides) in BARS.items():
        if collides:
            hulls[f"gripper_{name}"] = small_hull(bar_meshes[name].reshape(-1, 3))
    write_stl(os.path.join(args.out, "visual", "gripper_body.stl"), body)
    write_stl(os.path.join(args.out, "visual", "gripper_finger.stl"), finger)
    for name, triangles in bar_meshes.items():
        write_stl(os.path.join(args.out, "visual", f"gripper_{name}.stl"), triangles)
    for name, (triangles, _) in hulls.items():
        write_stl(os.path.join(args.out, "collision", f"{name}.stl"), triangles)

    print(f"source: {len(source)} triangles in {count} parts; axis at x={axis_x} z={axis_z} mm, "
          f"mounting face at y={mount_y} mm in the CAD frame")
    print("visual/gripper_body.stl".ljust(34) + f"{len(body):6d} triangles")
    print("visual/gripper_finger.stl".ljust(34) + f"{len(finger):6d} triangles")
    for name, triangles in bar_meshes.items():
        print(f"visual/gripper_{name}.stl".ljust(34) + f"{len(triangles):6d} triangles")
    for name, (triangles, gap) in hulls.items():
        corners = len(np.unique(np.round(triangles.reshape(-1, 3), 7), axis=0))
        print(f"collision/{name}.stl".ljust(34) + f"{len(triangles):6d} triangles, "
              f"{corners} corners, within {gap * 1000:.2f} mm of the full hull")

    np.set_printoptions(precision=5, suppress=True)
    whole = np.concatenate([parts[k] for k in range(count)]).reshape(-1, 3)
    print("\nin the gripper frame, metres:")
    print("  outline (opened)        ", whole.min(axis=0), "to", whole.max(axis=0))
    print("  housing                 ", low[housing], "to", high[housing])
    print("  pad, +X finger          ", pad_low, "to", pad_high)
    print("  gripping face centre, +X", face)
    print("  pad box in the finger frame: size", pad_high - pad_low,
          "centre", (pad_low + pad_high) / 2 - in_metres("P1"))
    print("  gripping face centre in the finger frame", face - in_metres("P1"))
    for name in ("A", "B", "C", "D", "P1", "P2", "P3"):
        print(f"  pivot {name}".ljust(26), in_metres(name))

    closing, rise = motion["closing"], motion["bar"] * (
        np.cos(motion["open_bar"] - motion["closing"]) - np.cos(motion["open_bar"])) / 1000.0
    print("\nthe linkage of the +X side; angles are about -Y, positive as the gripper closes:")
    print(f"  the parallel bars are {motion['bar']:.3f} mm long, stand "
          f"{np.degrees(motion['open_bar']):.3f} deg from Z when open and turn {closing:.5f} rad "
          "to close")
    print(f"  closed, the gripping faces are {rise * 1000:.2f} mm further from the housing than "
          f"open: z = {face[2] + rise:.5f}")
    print(f"  the nut moves {motion['nut']:.2f} mm")
    print("  joint                parent       origin in the parent's frame   turns by")
    joints = (
        ("inner_link", "gripper", in_metres("A"), 1.0),
        ("finger", "inner_link", in_metres("P1") - in_metres("A"), -1.0),
        ("outer_link", "gripper", in_metres("B"), 1.0),
        ("rocker", "gripper", in_metres("A"), motion["rocker"]),
        ("coupler", "finger", in_metres("P2") - in_metres("P1"), motion["coupler"]),
        ("push_rod", "rocker", in_metres("C") - in_metres("A"),
         motion["push_rod"] - motion["rocker"]),
    )
    for name, parent, origin, share in joints:
        print(f"  {name:20s} {parent:12s} {origin}   {share:+.4f} x")
    print(f"  that leaves the pin of C up to {motion['gap_c']:.2f} mm from the rocker's bore "
          f"and the pin of D up to {motion['gap_d']:.2f} mm beside the nut's path")

    np.set_printoptions(formatter={"float_kind": lambda value: f"{value:.3e}"})
    print("\ninertia about the centre of mass, each as a solid of even density:")
    bar_solids, bars_mass = [], 0.0
    for name, triangles in bar_meshes.items():
        # Weighed by the volume of the bar itself, and spread over its hull for the inertia.
        mass = round(mass_properties(triangles, 1.0)[0] * BAR_DENSITY, 3)
        bar_solids.append((f"{name} (its hull)", outward_triangles(triangles.reshape(-1, 3)), mass))
        bars_mass += 2 * mass
    solids = [
        ("gripper (its housing's hull)", hulls["gripper_palm"][0],
         round(MASS_TOTAL - 2 * MASS_FINGER - bars_mass, 3)),
        ("finger (hull of block and pad)", outward_triangles(finger.reshape(-1, 3)), MASS_FINGER),
    ] + bar_solids
    for name, triangles, mass in solids:
        volume, centre, inertia = mass_properties(triangles, mass)
        print(f"  {name}: mass {mass} kg, volume {volume * 1e6:.1f} cm3")
        print("    centre of mass", centre)
        print("    ixx iyy izz   ", inertia[[0, 1, 2], [0, 1, 2]])
        print("    ixy ixz iyz   ", inertia[[0, 0, 1], [1, 2, 2]])


if __name__ == "__main__":
    main()
