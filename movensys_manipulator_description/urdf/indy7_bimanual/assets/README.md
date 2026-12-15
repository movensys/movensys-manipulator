# Indy7 v3 meshes

These meshes are not original to this repository.

| | |
|---|---|
| Source | `indy_description/meshes/indy7_v3/` in <https://github.com/neuromeka-robotics/indy-ros2> |
| Commit | `ca0353f077620c877c1edff2e26c8cd976773f27` (2026-09-17) |
| Licence | BSD-3-Clause, as declared in `indy_description/package.xml` |

- `collision/` is copied unchanged.
- `visual/` is reduced from 265,840 to 53,674 triangles (13.3 MB to 2.6 MB). Links 1 to 4 keep
  15% of their triangles, links 5 and 6 are cut to 6,000, and link 0 is unchanged. Bounding boxes
  move by less than 0.05 mm and no vertex is further than 0.9 mm from the original surface.
- The `Indy7_v3_eye_6.stl` variant (flange with camera) is not included.

The kinematics, inertias and joint limits in `../indy7_v3.xacro` come from
`indy_description/urdf_files/indy7_v3.urdf` of the same commit.

## Regenerating `visual/`

With `pymeshlab` (2025.7 was used) in any Python environment, from this directory:

```bash
python3 - /path/to/indy_description/meshes/indy7_v3/visual visual <<'EOF'
import sys
import pymeshlab

src, dst = sys.argv[1], sys.argv[2]
# Share of triangles to keep (float) or triangle count (int) per link.
targets = {0: 6000, 1: 0.15, 2: 0.15, 3: 0.15, 4: 0.15, 5: 6000, 6: 6000}
for link, target in targets.items():
    name = f"Indy7_v3_{link}.stl"
    ms = pymeshlab.MeshSet()
    ms.load_new_mesh(f"{src}/{name}")
    faces = ms.current_mesh().face_number()
    count = int(faces * target) if isinstance(target, float) else target
    if faces > count:
        ms.meshing_decimation_quadric_edge_collapse(
            targetfacenum=count, qualitythr=0.5, preserveboundary=True, preservenormal=True,
            preservetopology=True, optimalplacement=True, planarquadric=True, autoclean=True)
    ms.save_current_mesh(f"{dst}/{name}", binary=True, save_face_color=False)
EOF
```

## Gripper meshes

`visual/gripper_*.stl` and `collision/gripper_*.stl` are made from
`../../dobot_cr3a/assets/gripper.STL`, the gripper mesh of this repository's Dobot CR3A model.
No source or licence is recorded for that mesh. Its outline is that of the DH-Robotics
AG-160-95.

| File | Triangles | Content |
|---|---|---|
| `visual/gripper_body.stl` | 7,728 | Housing |
| `visual/gripper_finger.stl` | 1,132 | One finger: the block the bars end in, and its pad |
| `visual/gripper_inner_link.stl` | 1,144 | Inner of the two parallel bars that carry a finger |
| `visual/gripper_outer_link.stl` | 682 | Outer of the two parallel bars |
| `visual/gripper_rocker.stl` | 554 | Bar from the housing to the pin it shares with coupler and push rod |
| `visual/gripper_coupler.stl` | 588 | Bar from that pin to the finger |
| `visual/gripper_push_rod.stl` | 414 | Bar from that pin to the nut that the motor moves |
| `collision/gripper_palm.stl` | 124 | Convex hull of the housing |
| `collision/gripper_finger.stl` | 124 | Convex hull of the finger block, without the pad |
| `collision/gripper_inner_link.stl` | 124 | Convex hull of the inner bar |
| `collision/gripper_outer_link.stl` | 124 | Convex hull of the outer bar |
| `collision/gripper_coupler.stl` | 88 | Convex hull of the coupler |

- The source is one mesh of the opened gripper, in millimetres and in the frame of its CAD.
  The files here are in metres and in the frame of the link they belong to.
- The two sides of the gripper are the same parts turned half a turn, so one file of each
  part serves both.
- A bar's file has its origin on the pivot the bar turns about, and the finger's on the pin
  that joins it to the inner bar.
- The rocker and the push rod lie within the outline of the other parts and have no
  collision shape.
- Each hull is reduced to 64 corners, the most Isaac Sim keeps, so that MoveIt and Isaac Sim
  collide with the same shapes. No corner of the full hull is further than 0.8 mm outside.

## Regenerating the gripper meshes

With `numpy` and `scipy`, from this directory:

```bash
python3 make_gripper_meshes.py
```

The script also prints the numbers `../gripper.xacro` takes from the mesh: pivots, the share
of the driven joint's angle each bar turns by, pad size, masses and inertias. It stops if the source mesh is not the one it was written for.
