"""_render_check.py -- matplotlib multi-angle renders of the assembled robot,
straight from assemble.py's build(), so what's checked visually is exactly
what the STLs + params.py actually produce (not a separate hand-drawn model).

    python hardware/generate.py
    python hardware/_render_check.py          # writes hardware/_renders/*.png
"""
from __future__ import annotations

import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np

HW = Path(__file__).parent
sys.path.insert(0, str(HW))
import params as P                                    # noqa: E402
from assemble import build                            # noqa: E402

OUT = HW / "_renders"
OUT.mkdir(exist_ok=True)


def render(parts, title, out_name, elev, azim, xlim=None, ylim=None, zlim=None):
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection="3d")
    # mplot3d sorts whole collections by an approximate depth and gets it
    # wrong often enough to make a render misleading (parts "vanishing"
    # behind things they're actually in front of). Do a real painter's-
    # algorithm sort here: camera direction from elev/azim, per-TRIANGLE
    # depth (not per-part), furthest drawn first.
    er, ea = np.radians(elev), np.radians(azim)
    cam = np.array([np.cos(er) * np.cos(ea), np.cos(er) * np.sin(ea), np.sin(er)])
    all_pts, tris, cols, depths = [], [], [], []
    for m in parts:
        try:
            fc = m.visual.face_colors[:, :3].astype(float) / 255.0
            col = tuple(fc.mean(axis=0)) + (1.0,)
        except Exception:
            col = (0.5, 0.5, 0.6, 1.0)
        tri = m.vertices[m.faces]
        all_pts.append(m.vertices)
        d = tri.mean(axis=1) @ cam                 # per-triangle camera-axis depth
        tris.append(tri); cols.extend([col] * len(tri)); depths.append(d)
    tri = np.concatenate(tris); depth = np.concatenate(depths)
    order = np.argsort(depth)                      # nearest-camera drawn LAST (on top)
    tri, cols = tri[order], [cols[i] for i in order]
    pc = Poly3DCollection(tri, facecolor=cols, edgecolor="none", linewidths=0)
    ax.add_collection3d(pc)
    pts = np.vstack(all_pts)
    if xlim is None:
        c = pts.mean(axis=0)
        r = (pts.max(axis=0) - pts.min(axis=0)).max() / 2 * 1.05
        xlim, ylim, zlim = [(c[i] - r, c[i] + r) for i in range(3)]
    ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_zlim(*zlim)
    try:
        ax.set_box_aspect((1, 1, 1))
    except Exception:
        pass
    ax.set_xlabel("X (fwd, mm)"); ax.set_ylabel("Y (left, mm)"); ax.set_zlabel("Z (up, mm)")
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(title)
    fig.tight_layout()
    fig.savefig(OUT / out_name, dpi=130)
    plt.close(fig)
    print(f"wrote {OUT / out_name}")


def main():
    for cfg in ("lidar", "sonar"):
        parts = build(0.0, cfg)
        for name, elev, azim in [("iso", 22, -60), ("front", 5, -90),
                                  ("side", 5, 0), ("top", 89, -90)]:
            render(parts, f"{cfg} config -- {name}", f"{cfg}_{name}.png", elev, azim)
        # tight crop on just the front sensor mount -- this is the part in
        # question (dovetail, sensor stack alignment)
        fm = P.FRONT_MOUNT_CENTER_X
        render(parts, f"{cfg} config -- sensor mount close-up", f"{cfg}_mount_closeup.png",
               18, -60,
               xlim=(fm - 70, fm + 70), ylim=(-70, 70), zlim=(P.DECK_TOP_Z - 10, P.DECK_TOP_Z + 130))


if __name__ == "__main__":
    main()
