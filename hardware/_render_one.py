"""_render_one.py -- standalone multi-angle render of ONE STL, for close
inspection of a single part (not the whole assembly). Same depth-sort as
_render_check.py.

    python hardware/_render_one.py lidar_mast
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
import trimesh

HW = Path(__file__).parent
OUT = HW / "_renders"
OUT.mkdir(exist_ok=True)


def render(m, title, out_name, elev, azim):
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection="3d")
    er, ea = np.radians(elev), np.radians(azim)
    cam = np.array([np.cos(er) * np.cos(ea), np.cos(er) * np.sin(ea), np.sin(er)])
    tri = m.vertices[m.faces]
    d = tri.mean(axis=1) @ cam
    order = np.argsort(d)
    tri = tri[order]
    nz = m.face_normals[order, 2]
    zc = tri.mean(axis=1)[:, 2]
    on_bed = zc < m.vertices[:, 2].min() + 0.05
    # magenta = the EXACT _overhang_check.py violation (downward, <45deg from
    # vertical, excluding the bed-contact face); everything else grey/blue
    bad = (nz < -0.7071) & (~on_bed)
    cols = np.where(bad[:, None], np.array([[1.0, 0.0, 0.85, 1.0]]),
            np.where(nz[:, None] > 0.3, np.array([[0.55, 0.7, 0.95, 1.0]]),
                     np.array([[0.8, 0.8, 0.8, 1.0]])))
    pc = Poly3DCollection(tri, facecolor=cols, edgecolor=(0, 0, 0, 0.15), linewidths=0.2)
    ax.add_collection3d(pc)
    pts = m.vertices
    c = pts.mean(axis=0)
    r = (pts.max(axis=0) - pts.min(axis=0)).max() / 2 * 1.1
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
    try:
        ax.set_box_aspect((1, 1, 1))
    except Exception:
        pass
    ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(title)
    fig.tight_layout()
    fig.savefig(OUT / out_name, dpi=140)
    plt.close(fig)
    print(f"wrote {OUT / out_name}")


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "lidar_mast"
    m = trimesh.load(HW / "stl" / f"{name}.stl")
    for label, elev, azim in [("iso", 22, -60), ("below", -70, -60),
                              ("bottom", -89, -90), ("side", 5, 0)]:
        render(m, f"{name} -- {label} (magenta = >45deg overhang)", f"{name}_{label}.png", elev, azim)


if __name__ == "__main__":
    main()
