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
