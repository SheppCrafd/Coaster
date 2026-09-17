"""_render_full.py -- every printable STL, rendered from every face + every
corner: 6 axis-aligned faces (front/back/right/left/top/bottom) + 8 octant
corners (a box has 8 corners; true isometric angle elev=+-35.26deg) = 14
views per part. Reuses _render_one.py's depth-sorted, overhang-highlighted
renderer so a single part rendered here looks identical to `_render_one.py
<name>` -- one renderer, not a second copy.

    python hardware/generate.py       # build/refresh the STLs first
    python hardware/_render_full.py               # all parts in hardware/stl/
    python hardware/_render_full.py lidar_mast     # just one part
"""
from __future__ import annotations

import sys
from pathlib import Path

import trimesh

HW = Path(__file__).parent
sys.path.insert(0, str(HW))
from _render_one import render                        # noqa: E402  (SHARED renderer)

STL_DIR = HW / "stl"

# 6 faces, axis-aligned
_FACES = [
    ("front", 0, -90), ("back", 0, 90), ("right", 0, 0), ("left", 0, 180),
    ("top", 90, -90), ("bottom", -90, -90),
]
# 8 corners -- true isometric elevation (arctan(1/sqrt(2)) ~= 35.26deg),
# one per octant: {front,back} x {right,left} x {top,bottom}
_ISO = 35.264
_CORNERS = [
    ("front_right_top", _ISO, -45), ("front_right_bottom", -_ISO, -45),
    ("front_left_top", _ISO, -135), ("front_left_bottom", -_ISO, -135),
    ("back_right_top", _ISO, 45), ("back_right_bottom", -_ISO, 45),
    ("back_left_top", _ISO, 135), ("back_left_bottom", -_ISO, 135),
]
VIEWS = _FACES + _CORNERS   # 14 total


def render_part(name: str) -> int:
    path = STL_DIR / f"{name}.stl"
    if not path.exists():
        print(f"  !! skip {name}: no {path}")
        return 0
    m = trimesh.load(path)
    for label, elev, azim in VIEWS:
        render(m, f"{name} -- {label} (magenta = >45deg overhang)",
              f"{name}_{label}.png", elev, azim)
    return len(VIEWS)


def main() -> None:
    if len(sys.argv) > 1:
        names = sys.argv[1:]
    else:
        names = sorted(p.stem for p in STL_DIR.glob("*.stl"))
    total = 0
    for name in names:
        total += render_part(name)
    print(f"\n{len(names)} part(s) x 14 views -> {total} renders in {HW / '_renders'}")


if __name__ == "__main__":
    main()
