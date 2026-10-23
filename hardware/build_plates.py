"""build_plates.py: lays the printed parts out in batches that each fit on one 250 x 250 mm print plate.

Run it as python hardware/build_plates.py. It reads stl/*.stl (the parts, already turned the way they print),
turns each part about the vertical axis only, slides it flat across the plate, and writes plates/*.stl,
one file per print, and plates/layout.png, a view from above of all four plates.

The four prints:
  1. plate_1_main.stl    body, undertray and driver_tray (the base both modules sit on). The roof does not fit with them.
  2. plate_2_lidar.stl   lidar_base and lidar_lid
  3. plate_3_sonar.stl   us_base, us_gantry, us_rotor, us_head and us_pinion
  4. plate_4_fit_check.stl   three copies of fit_test, and the roof

The parts are never tipped over, so they print the way stl/*.stl was made. The script checks that every part is
inside the plate (with a margin) and that no two parts are closer than the gap. It stops if a check fails.
"""
import math
import sys
from pathlib import Path

import numpy as np
import shapely
import trimesh
from scipy.ndimage import binary_dilation
from scipy.signal import fftconvolve
from shapely import affinity
from shapely.geometry import box
from shapely.prepared import prep

HERE = Path(__file__).resolve().parent
STL = HERE / "stl"
OUT = HERE / "plates"

PLATE = 250.0     # mm, the plate's width and depth
MARGIN = 5.0      # mm kept clear along every edge of the plate
GAP = 5.0         # mm between two parts

PLATES = {
    "plate_1_main": ["body", "undertray", "driver_tray"],
    "plate_2_lidar": ["lidar_base", "lidar_lid"],
    "plate_3_sonar": ["us_base", "us_gantry", "us_rotor", "us_head", "us_pinion"],
    "plate_4_fit_check": ["fit_test", "fit_test", "fit_test", "roof"],
}


def footprint(mesh):
    """The part's outline seen from above: its triangles, flattened onto the plate and joined."""
    tri = mesh.vertices[mesh.faces][:, :, :2]
    ok = np.abs((tri[:, 1, 0] - tri[:, 0, 0]) * (tri[:, 2, 1] - tri[:, 0, 1]) - (tri[:, 1, 1] - tri[:, 0, 1]) * (tri[:, 2, 0] - tri[:, 0, 0])) > 1e-9
    return shapely.union_all(shapely.polygons(tri[ok])).buffer(0.01)


def turned(mesh, deg):
    m = mesh.copy()
    m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(deg), [0, 0, 1]))
    return m


def cells(shape, res=1.0):
    """The part's outline as a grid of 1 mm cells (a cell is full if its centre is inside), grown by one cell."""
    x0, y0, x1, y1 = shape.bounds
    cols, rows = int(math.ceil(x1 - x0)) + 1, int(math.ceil(y1 - y0)) + 1
    xs, ys = np.meshgrid(x0 + np.arange(cols) + 0.5, y0 + np.arange(rows) + 0.5)
    m = shapely.contains_xy(shape, xs, ys)
    return binary_dilation(m, iterations=1), (x0, y0)


def disk(r):
    n = int(math.ceil(r))
    yy, xx = np.mgrid[-n:n + 1, -n:n + 1]
    return xx ** 2 + yy ** 2 <= r * r


def try_order(parts, first_angles, step=10):
    """Put the parts down one at a time, each at the lowest free spot over every turn of 0..180 deg."""
    n = int(PLATE)
    occ = np.zeros((n, n), bool)
    occ[:int(MARGIN), :] = occ[-int(MARGIN):, :] = True
    occ[:, :int(MARGIN)] = occ[:, -int(MARGIN):] = True
    placed = []
    for k, (name, mesh, fp0) in enumerate(parts):
        angles = first_angles if k == 0 else range(0, 360, step)
        best = None
        for deg in angles:
            fp = affinity.rotate(fp0, deg, origin=(0, 0))
            m, (x0, y0) = cells(fp)
            h, w = m.shape
            if h > n or w > n:
                continue
            hit = fftconvolve(occ.astype(float), m[::-1, ::-1].astype(float), mode="valid")
            free = np.argwhere(hit < 0.5)
            if not len(free):
                continue
            score = free[:, 0] + h + 0.001 * (free[:, 1] + w)      # keep the used height low, then the width
            i = int(np.argmin(score))
            if best is None or score[i] < best[0]:
                best = (score[i], deg, free[i][0], free[i][1], m, x0, y0)
        if best is None:
            return None
        _, deg, row, col, m, x0, y0 = best
        shape = affinity.translate(affinity.rotate(fp0, deg, origin=(0, 0)), col - x0, row - y0)
        full = np.zeros((n, n), bool)
        full[row:row + m.shape[0], col:col + m.shape[1]] = m
        occ |= binary_dilation(full, structure=disk(GAP + 1.0))
        mesh2 = turned(mesh, deg)
        mesh2.apply_translation([col - x0, row - y0, 0])
        placed.append((name, mesh2, shape, deg))
    return placed


_fp = {}


def place(items):
    """items: list of (name, mesh). Returns [(name, mesh, shape)] laid out on the plate."""
    inner = box(MARGIN, MARGIN, PLATE - MARGIN, PLATE - MARGIN)
    parts = [(nm, ms, _fp.setdefault(nm, footprint(ms))) for nm, ms in items]
    best = None
    by_area = sorted(range(len(parts)), key=lambda i: -parts[i][2].area)
    orders = [by_area]
    if len(by_area) > 2:
        orders.append(by_area[:-2] + by_area[-1:] + by_area[-2:-1])
    for order in orders:
        seq = [parts[i] for i in order]
        for first in ((0, 90), range(0, 180, 10)):
            got = try_order(seq, first)
            if got:
                used = max(s.bounds[3] for _, _, s, _ in got)
                if best is None or used < best[0]:
                    best = (used, got)
                break
    if best is None:
        return None, inner
    placed = []
    for name, mesh, shape, deg in best[1]:
        print(f"  {name:12s} turned {deg:3d} deg, x {shape.bounds[0]:6.1f}..{shape.bounds[2]:6.1f}, "
              f"y {shape.bounds[1]:6.1f}..{shape.bounds[3]:6.1f}")
        placed.append((name, mesh, shape))
    return placed, inner


def check(placed, inner, label):
    for i, (name, m, shape) in enumerate(placed):
        assert m.is_watertight, f"{label}: {name} is not watertight"
        assert abs(m.bounds[0][2]) < 1e-6, f"{label}: {name} is not on the plate"
        assert inner.buffer(0.05).contains(shape), f"{label}: {name} leaves the plate"
        for name2, _, shape2 in placed[i + 1:]:
            d = shape.distance(shape2)
            assert d >= GAP - 0.05, f"{label}: {name} and {name2} are only {d:.1f} mm apart"


def main():
    OUT.mkdir(exist_ok=True)
    meshes = {p.stem: trimesh.load(p) for p in STL.glob("*.stl")}
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 4, figsize=(20, 5.6))
    for ax, (plate, names) in zip(axes, PLATES.items()):
        print(plate)
        placed, inner = place([(n, meshes[n]) for n in names])
        if placed is None:
            print("  these parts do not fit on one plate")
            ax.set_title(f"{plate}: does not fit", fontsize=9)
            continue
        check(placed, inner, plate)
        merged = trimesh.util.concatenate([m for _, m, _ in placed])
        merged.export(OUT / f"{plate}.stl")
        ax.add_patch(plt.Rectangle((0, 0), PLATE, PLATE, fill=False, lw=1.5))
        for name, _, shape in placed:
            for g in getattr(shape, "geoms", [shape]):
                xs, ys = g.exterior.xy
                ax.fill(xs, ys, alpha=0.55)
            cx, cy = shape.centroid.x, shape.centroid.y
            ax.text(cx, cy, name, ha="center", va="center", fontsize=7)
        used = sum(s.area for _, _, s in placed) / PLATE ** 2
        ax.set_title(f"{plate}  ({used:.0%} of the plate)", fontsize=9)
        ax.set_xlim(-5, PLATE + 5)
        ax.set_ylim(-5, PLATE + 5)
        ax.set_aspect("equal")
    fig.tight_layout()
    fig.savefig(OUT / "layout.png", dpi=110)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
