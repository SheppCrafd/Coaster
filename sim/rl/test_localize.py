"""
test_localize.py  --  GO / NO-GO for the startup-spin geometric localiser.

For N random plop poses (per sensor): reset the env, drive a SPIN_SECONDS
spin-in-place feeding src/robot/localize.SpinLocalizer the raw beam, then
solve() and compare the resolved (x, y, yaw) to the TRUE spawn pose.

Reports, per sensor:
  heading error |wrap(yaw_est - yaw_true)|  -- p50 / p90 / p99, %<5deg, %<10deg
  position error ||xy_est - xy_true||       -- p50 / p90
  resolved rate      (confidence >= CONF_OK)
  confident-WRONG    (confidence >= CONF_OK AND heading err > 25deg)  <- the danger

GREEN (lidar): p90 heading < ~8deg, confident-wrong < ~2%.
Sonar will be worse; the plan's fallback is "feed position + axis, let the
policy resolve the 180 flip" -- so what matters for sonar is p90 pos error and
whether the AXIS (heading mod 180) is right even when the flip isn't.

    python sim/rl/test_localize.py            # 300 poses each sensor
    python sim/rl/test_localize.py 800        # more
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE))
sys.path.insert(0, str(_HERE.parent / "src" / "robot"))

from env import AvoidEnv                                       # noqa: E402
from world2d import DT_NOM                                     # noqa: E402
from localize import SpinLocalizer, SPIN_SECONDS, SPIN_W_RADPS # noqa: E402


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def run_sensor(sensor: str, n: int, seed0: int = 0):
    env = AvoidEnv(sensor="lidar" if sensor == "lidar" else "sonar",
                   pinned=False, course_mode="random", localize_on_reset=False)
    n_spin = int(round(SPIN_SECONDS / DT_NOM))

    head_err, pos_err, confs, axis_err = [], [], [], []
    conf_wrong = 0
    resolved = 0
    none_ct = 0

    for k in range(n):
        env.reset(seed=seed0 + k)
        w = env.world
        tx, ty, tyaw = w.x, w.y, w.yaw
        bh = w.sen.beam_half_deg if sensor == "sonar" else 0.5
        loc = SpinLocalizer(beam_half_deg=bh)
        for _ in range(n_spin):
            w.step(0.0, SPIN_W_RADPS)
            b_deg, r_cm = w.beam_reading()
            loc.feed(b_deg, r_cm, w.oyaw, w.ox, w.oy)
        out = loc.solve()
        if (k + 1) % 20 == 0 and head_err:
            he = np.degrees(head_err)
            print(f"  [{sensor} {k+1}/{n}] running: hErr p50 {np.percentile(he,50):.1f} "
                  f"p90 {np.percentile(he,90):.1f}  resolved {100*resolved/(k+1):.0f}%  "
                  f"conf-wrong {conf_wrong}", flush=True)
        if out is None:
            none_ct += 1
            continue
        ex, ey, eyaw, conf = out
        he = abs(_wrap(eyaw - tyaw))
        ae = min(he, abs(math.pi - he))            # heading error mod 180 (axis only)
        pe = math.hypot(ex - tx, ey - ty)
        head_err.append(he); pos_err.append(pe); confs.append(conf); axis_err.append(ae)
        if conf >= CONF_OK:
            resolved += 1
            if he > math.radians(25.0):
                conf_wrong += 1

    def pct(a, p):
        return float(np.percentile(a, p)) if len(a) else float("nan")

    he_d = np.degrees(head_err) if head_err else np.array([])
    ae_d = np.degrees(axis_err) if axis_err else np.array([])
    print(f"\n=== {sensor.upper()}  (n={n}, spin {SPIN_SECONDS:.1f}s, "
          f"solved {len(head_err)}, None {none_ct}) ===")
    if len(he_d):
        print(f"  heading err deg : p50 {pct(he_d,50):5.1f}  p90 {pct(he_d,90):5.1f}  "
              f"p99 {pct(he_d,99):5.1f}   <5deg {100*np.mean(he_d<5):4.0f}%  "
              f"<10deg {100*np.mean(he_d<10):4.0f}%")
        print(f"  AXIS err deg    : p50 {pct(ae_d,50):5.1f}  p90 {pct(ae_d,90):5.1f}  "
              f"<5deg {100*np.mean(ae_d<5):4.0f}%  <10deg {100*np.mean(ae_d<10):4.0f}%")
        print(f"  position err m  : p50 {pct(pos_err,50):.3f}  p90 {pct(pos_err,90):.3f}  "
              f"max {max(pos_err):.3f}")
        print(f"  confidence      : p10 {pct(confs,10):.2f}  p50 {pct(confs,50):.2f}  "
              f"p90 {pct(confs,90):.2f}")
        print(f"  resolved (conf>={CONF_OK}) : {100*resolved/n:4.0f}%      "
              f"confident-WRONG (>25deg) : {100*conf_wrong/max(resolved,1):4.1f}% of resolved "
              f"({100*conf_wrong/n:.1f}% of all)")
    return he_d, ae_d, np.array(pos_err)


CONF_OK = 0.45

if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 300
    which = sys.argv[2] if len(sys.argv) > 2 else "both"
    if which in ("both", "lidar"):
        run_sensor("lidar", n)
    if which in ("both", "sonar"):
        run_sensor("sonar", n)
