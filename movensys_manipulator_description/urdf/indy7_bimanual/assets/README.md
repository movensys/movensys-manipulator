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
| `visual/gripper_body.stl` | 14,492 | Housing and linkage, which stay still |
| `visual/gripper_finger.stl` | 1,132 | One finger: the block the links end in, and its pad |
| `collision/gripper_palm.stl` | 124 | Convex hull of the housing |
| `collision/gripper_linkage.stl` | 124 | Convex hull of the linkage of one side |
| `collision/gripper_finger.stl` | 124 | Convex hull of the finger block, without the pad |

- The source is one mesh of the opened gripper, in millimetres and in the frame of its CAD.
  The files here are in metres and in the frame of the link they belong to.
- The two sides of the gripper are the same parts turned half a turn, so one finger file and
  one linkage file serve both.
- Each hull is reduced to 64 corners, the most Isaac Sim keeps, so that MoveIt and Isaac Sim
  collide with the same shapes. No corner of the full hull is further than 0.8 mm outside.

## Regenerating the gripper meshes

With `numpy` and `scipy`, from this directory:

```bash
python3 make_gripper_meshes.py
```

The script also prints the numbers `../gripper.xacro` takes from the mesh: frames, pad size
and inertias. It stops if the source mesh is not the one it was written for.
