"""dbg_localize.py -- dump the spin point cloud + solver internals for a few poses."""
from __future__ import annotations
import math, sys
from pathlib import Path
import numpy as np

_HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE)); sys.path.insert(0, str(_HERE.parent / "src" / "robot"))
from env import AvoidEnv
from world2d import DT_NOM
from localize import SpinLocalizer, SPIN_SECONDS, SPIN_W_RADPS, _L, _W, _CONES_ROOM

def _wrap(a): return (a + math.pi) % (2*math.pi) - math.pi

sensor = sys.argv[1] if len(sys.argv) > 1 else "lidar"
N = int(sys.argv[2]) if len(sys.argv) > 2 else 8
env = AvoidEnv(sensor="lidar" if sensor == "lidar" else "sonar", pinned=False, course_mode="random")
n_spin = int(round(SPIN_SECONDS / DT_NOM))

for k in range(N):
    env.reset(seed=k)
    w = env.world
    tx, ty, tyaw = w.x, w.y, w.yaw
    loc = SpinLocalizer()
    for _ in range(n_spin):
        w.step(0.0, SPIN_W_RADPS)
        b, r = w.beam_reading()
        loc.feed(b, r, w.oyaw, w.ox, w.oy)
    P = np.column_stack([np.asarray(loc._px), np.asarray(loc._py)]) if loc.n_points else np.zeros((0, 2))
    print(f"\n--- pose {k}: true xy=({tx:.2f},{ty:.2f}) yaw={math.degrees(tyaw):+.1f}deg  "
          f"cloud={loc.n_points} pts  span=({P[:,0].max()-P[:,0].min():.2f},{P[:,1].max()-P[:,1].min():.2f})"
          if loc.n_points else f"\n--- pose {k}: cloud EMPTY")
    if loc.n_points < 40:
        continue
    phi0, wall_inl = loc._orient(P)
    print(f"    orient: phi0={math.degrees(phi0):.1f}deg  wall_inl={wall_inl:.2f}")
    for kk in range(4):
        yaw_h = _wrap(phi0 + kk*math.pi/2)
        c, s = math.cos(-yaw_h), math.sin(-yaw_h)
        xr = c*P[:,0] - s*P[:,1]; yr = s*P[:,0] + c*P[:,1]
        xlo, xhi = np.percentile(xr, [1, 99]); ylo, yhi = np.percentile(yr, [1, 99])
        h = loc._fit_hypothesis(P, yaw_h)
        tag = "REJECT" if h is None else (f"score={h['score']:.2f} nm={h['n_matched']}/{h['n_obs_cones']} "
                                         f"est=({h['x']:.2f},{h['y']:.2f},{math.degrees(h['yaw']):+.1f}) "
                                         f"hErr={math.degrees(abs(_wrap(h['yaw']-tyaw))):.1f}")
        print(f"    yaw_h={math.degrees(yaw_h):+7.1f}  spanR=({xhi-xlo:.2f},{yhi-ylo:.2f})  {tag}")
    out = loc.solve()
    if out:
        ex, ey, eyaw, conf = out
        print(f"    SOLVE -> ({ex:.2f},{ey:.2f},{math.degrees(eyaw):+.1f})  conf={conf:.2f}  "
              f"hErr={math.degrees(abs(_wrap(eyaw-tyaw))):.1f}deg  pErr={math.hypot(ex-tx,ey-ty):.3f}m")
    else:
        print("    SOLVE -> None")
