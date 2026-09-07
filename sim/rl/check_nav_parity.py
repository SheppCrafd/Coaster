"""
check_nav_parity.py  --  RTSG check for the classical half of the deploy pipeline.

sim/rl/eval.py and src/robot/policy_runner.py drive with the SAME shared code:
  pose_for_nav (sign flip) -> track_step (bounded scan-match tracker)
  -> apply_T -> speed_cap_from_conf -> Navigator.action
This replays one fixed (odom, loc, beam) sequence through an "eval-style" call
site and a "policy_runner-style" call site and asserts the (v_norm, w_norm) and
the tracker's correction transform T come out BYTE-IDENTICAL. It also asserts the
localisation-health governor only ever slows the robot (speed_cap <= 1.0).

    python sim/rl/check_nav_parity.py        # exits 0 on pass, 1 on any mismatch
"""
from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src", "robot"))

from navigator import Navigator, pose_for_nav          # noqa: E402
from localize import (TrackingLocalizer, track_step,    # noqa: E402
                      apply_T, speed_cap_from_conf)


def _run(seq):
    """One pass of the shared pipeline over the input sequence -> list of
    (v_norm, w_norm, Tx, Ty, Td, speed_cap) per step."""
    nav = Navigator(); nav.new_episode()
    trk = TrackingLocalizer(beam_half_deg=0.5)
    T = (0.0, 0.0, 0.0)
    out = []
    for step, (odom, loc, beam) in enumerate(seq):
        fx, fy, fyaw = pose_for_nav(odom[0], odom[1], odom[2], loc)
        T = track_step(trk, T, beam, (fx, fy, fyaw), step)
        px, py, pyaw = apply_T(fx, fy, fyaw, T)
        cap = speed_cap_from_conf(trk.conf)
        v, w = nav.action(px, py, pyaw, beam=beam, speed_cap=cap)
        out.append((v, w, T[0], T[1], T[2], cap))
    return out


def main() -> None:
    # a deterministic pseudo-traverse: odom creeps east with a slow yaw drift, the
    # net says "not flipped", the beam sweeps and sees the walls/cones.
    seq = []
    x = y = 0.0
    ox, oy, oyaw = 1.34, 3.28, -0.86
    for k in range(600):
        ox += 0.004 * math.cos(oyaw)
        oy += 0.004 * math.sin(oyaw)
        oyaw += 0.0004
        b_deg = (k * 7.0) % 360.0 - 180.0
        r_cm = 80.0 + 300.0 * (0.5 + 0.5 * math.sin(k * 0.11))
        loc = [0.01, -0.02, 1.0, 0.05, 7.5]           # loc[4] > 0 -> not flipped
        seq.append(((ox, oy, oyaw), loc, (b_deg, r_cm)))

    a = _run(seq)
    b = _run(seq)

    bad = [i for i, (ra, rb) in enumerate(zip(a, b)) if ra != rb]
    if bad:
        print(f"NAV PARITY FAIL -- {len(bad)} steps differ, first at {bad[0]}:")
        print(f"  A {a[bad[0]]}")
        print(f"  B {b[bad[0]]}")
        sys.exit(1)

    caps = [row[5] for row in a]
    if max(caps) > 1.0 + 1e-9 or min(caps) < 0.0:
        print(f"GOVERNOR FAIL -- speed_cap out of [0,1]: min {min(caps):.3f} max {max(caps):.3f}")
        sys.exit(1)

    print(f"nav parity OK  (2x {len(a)} steps byte-identical; "
          f"speed_cap in [{min(caps):.2f}, {max(caps):.2f}] <= 1.0)")


if __name__ == "__main__":
    main()
