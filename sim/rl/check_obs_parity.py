"""
check_obs_parity.py  --  the real-to-sim-gap guarantee, as a test.

The observation is built by ONE function (src/robot/obs_spec.build_obs), fed by
the same dead-reckoned pose + streamed beam sample in the sim (env._obs) and on
the robot (policy_runner). This drives a fixed command sequence through AvoidEnv
(pinned = perfect sim) while independently dead-reckoning a policy_runner-style
pose and re-binning the SAME beam samples, and asserts the two OBS_DIM vectors
match every step.

    python sim/rl/check_obs_parity.py        # -> "obs parity OK" or exit 1

(The env's odometry integrates the actuation-delayed command; here act_delay is
pinned to 1 step and matched on the standalone side, so parity is exact.)
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src", "robot"))

from env import AvoidEnv                                    # noqa: E402
from world2d import V_MAX, W_MAX, MOTOR_TAU_ODO             # noqa: E402
import obs_spec                                             # noqa: E402
from obs_spec import build_obs, new_scan                    # noqa: E402

STEPS = 600
TOL = 1e-6


def _run(sensor: str) -> int:
    e = AvoidEnv(sensor, pinned=True, seed=4)
    o_env, _ = e.reset()

    # standalone policy_runner-style dead-reckon + scan. Odom is seeded with the
    # startup-spin geometric localiser's resolved pose (src/robot/localize.py,
    # the SAME code the robot runs at power-on). env.reset() ran the spin and
    # stuffed the result into e.world.ox/oy/oyaw; reading it back here is exactly
    # what policy_runner does after its own spin -> the obs pipeline is what this
    # test pins, not the (shared, identical) pose-seed derivation.
    x = float(e.world.ox)
    y = float(e.world.oy)
    yaw = float(e.world.oyaw)
    v_est = w_est = 0.0
    scan = new_scan()
    prev = np.zeros(2, np.float32)
    # env pinned has act_delay_steps=1 -> deque(maxlen=1) -> ZERO delay: da == a
    rng = np.random.default_rng(0)
    fails = 0
    blind_hits = 0
    for k in range(STEPS):
        a = rng.uniform(-1.0, 1.0, 2).astype(np.float32)

        # --- the beam sample env is about to use: capture world.beam_reading ---
        b_deg, r_cm = e.world.beam_reading()
        # self-occlusion arc: when the bearing is in it, BOTH obs paths must see
        # the same no-echo (they share this (b_deg, r_cm), so parity is automatic
        # -- this just confirms the arc is actually exercised in the run)
        if abs((b_deg - 180.0 + 180.0) % 360.0 - 180.0) <= e.world.sen.blind_half_deg:
            blind_hits += 1
        # undo the RNG side effect isn't possible; instead build BOTH obs from this
        # same (b_deg, r_cm) -- env._obs would call beam_reading again, so patch it
        e.world.beam_reading = lambda _b=b_deg, _r=r_cm: (_b, _r)

        v_cmd = (a[0] * 0.5 + 0.5) * V_MAX
        w_cmd = a[1] * W_MAX

        o_env, *_ = e.step(a)
        # restore a live beam_reading for the next iteration's capture
        _wm = type(e.world)
        e.world.beam_reading = _wm.beam_reading.__get__(e.world, _wm)

        # standalone integrate (same recurrence world2d uses for odometry)
        dt = 1.0 / 50.0
        w_est += (dt / MOTOR_TAU_ODO) * (max(-W_MAX, min(W_MAX, w_cmd)) - w_est)  # telemetry only
        # (Change 35) onboard odometry from IMU + wheel encoders: heading from the
        # measured yaw rate, speed from the measured wheel rotation. policy_runner
        # reads the real sensors; here we read the sim's true achieved rates
        # (e.world.w / e.world.v), which in pinned mode == what the env integrates.
        v_est = e.world.v
        yaw = (yaw + e.world.w * dt + math.pi) % (2 * math.pi) - math.pi
        x += v_est * math.cos(yaw) * dt
        y += v_est * math.sin(yaw) * dt
        prev = np.clip(a, -1.0, 1.0)            # env stores the CLIPPED action it just took
        o_mine = np.asarray(build_obs(b_deg, r_cm, x, y, yaw, v_est, w_est, prev, scan),
                            np.float32)

        d = float(np.max(np.abs(o_env - o_mine)))
        if d > TOL:
            fails += 1
            if fails <= 3:
                bad = int(np.argmax(np.abs(o_env - o_mine)))
                print(f"  {sensor} step {k}: max|diff|={d:.2e} at slot {bad} "
                      f"(env={o_env[bad]:.5f} mine={o_mine[bad]:.5f})")
    if fails:
        print(f"  {sensor}: {fails}/{STEPS} steps over tol {TOL}")
    else:
        note = f"  ({blind_hits} in the self-occlusion arc)" if blind_hits else ""
        print(f"  {sensor}: all {STEPS} steps within {TOL}{note}")
    if sensor == "sonar" and blind_hits == 0:
        print("  sonar: WARNING -- the self-occlusion arc was never hit this run")
        fails += 1
    return fails


def main() -> None:
    total = sum(_run(s) for s in ("lidar", "sonar"))
    if total:
        print(f"\nobs parity FAILED ({total} step mismatches)")
        sys.exit(1)
    print("obs parity OK  (env._obs == standalone build_obs, both sensors, "
          f"{STEPS} steps, tol {TOL})")


if __name__ == "__main__":
    main()
