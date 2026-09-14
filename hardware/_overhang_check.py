"""_overhang_check.py -- diagnostic: report >45deg-from-vertical downward-
facing area per part (the printable local frame -- z=0 is the build plate,
+Z is print-up, per generate.py's own docstring). The face that actually
rests on the print bed is excluded (that's support, not an overhang).

    python hardware/generate.py          # first, to (re)build the STLs
    python hardware/_overhang_check.py

Not a pass/fail gate (no CI-style threshold) -- read the per-part percentage
and the worst-offending face centroids to find what needs a support rib.
"""
import numpy as np
import trimesh
from pathlib import Path

STL_DIR = Path(__file__).parent / "stl"

for f in sorted(STL_DIR.glob("*.stl")):
    m = trimesh.load(f)
    n = m.face_normals
    areas = m.area_faces
    nz = n[:, 2]
    zmin = m.vertices[:, 2].min()
    on_bed = m.triangles_center[:, 2] < zmin + 0.05   # sits on the build plate -- not an overhang
    # downward-facing faces only; "overhang angle from vertical" = arccos(-nz)
    down = (nz < -1e-6) & (~on_bed)
    theta = np.degrees(np.arccos(np.clip(-nz[down], -1, 1)))
    bad = theta < 45.0
    bad_area = areas[down][bad].sum() if bad.any() else 0.0
    total_down_area = areas[down].sum()
    total_area = areas.sum()
    print(f"{f.stem:22s} total_area={total_area:8.1f}mm^2  "
          f"downward={total_down_area:8.1f}mm^2  "
          f"UNSUPPORTED(<45deg)={bad_area:8.1f}mm^2 "
          f"({100*bad_area/total_area:5.1f}% of part)")
    if bad_area > 50:
        # report worst offending face centroids so we can find them in the model
        idx = np.where(down)[0][bad]
        worst = idx[np.argsort(-areas[idx])[:6]]
        for i in worst:
            c = m.triangles_center[i]
            th = np.degrees(np.arccos(np.clip(-n[i, 2], -1, 1)))
            print(f"      face area={areas[i]:6.1f}mm^2  theta={th:5.1f}deg  "
                  f"centroid=({c[0]:6.1f},{c[1]:6.1f},{c[2]:6.1f})")
