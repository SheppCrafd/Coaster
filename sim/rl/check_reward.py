"""
check_reward.py  --  self-test for the non-farmable reward + the spawn-band
curriculum (env.py). Repo convention: run it, it asserts, prints OK or exits 1.

    python sim/rl/check_reward.py

Covers:
  * approach shaping (gamma=1 potential form) is ALWAYS kept; it telescopes to
    W_APPROACH*(gd0-gd_T) = net progress toward the goal:
    - closed orbit      -> ~0 (can't be farmed by circling), minus the time cost
    - timeout           -> net progress minus time -> negative for a stall
    - collision / wall   -> net progress - W_COLLIDE - time; bounded and far below
      a real success, so "dive at the goal then crash" is pointless
    - success           -> shaping + W_SUCCESS, dominates every other outcome by ~100
  * W_TIME charged every step; W_INGOAL ratchet pays only for new-max hold steps
    (caps at hold_req*W_INGOAL, no in/out-of-disc farm)
  * the step-1 smooth-term guard (no spurious penalty on the first step)
  * _spawn_band monotonicity in p, exact full-footprint at p >= 1, and that a
    p=0 band actually hugs the goal while a p=1 band covers the whole footprint
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "sim"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src", "robot"))

import env as E                                  # noqa: E402
# (Change 30) the 3 reference-nav dense terms are covered by test_ref_terms; turn
# them OFF for the scripted exact-value assertions in every other test here.
E._REF_TERMS = False
from env import (AvoidEnv, _spawn_band, W_APPROACH, W_SUCCESS, W_COLLIDE,  # noqa: E402
                 W_TIME, W_FAR, FAR_D0, W_IDLE, W_INGOAL, W_ENTER, W_HOLD, BAND0_X,
                 K_FWD, K_SPIN, K_PROX, PROX_D, K_NEAR, NEAR_D)
from world2d import hero_layout, EP_LEN_S        # noqa: E402
from course_generator import CourseGeneratorCfg  # noqa: E402

_B = hero_layout()
_CFG = CourseGeneratorCfg()
WM = _CFG.robot_radius_m + _CFG.robot_clearance_margin_m
L, WD, GX, GY = _B.length_m, _B.width_m, _B.goal_x, _B.goal_y

FAILS: list[str] = []


def check(cond: bool, msg: str) -> None:
    if not cond:
        FAILS.append(msg)
        print("  FAIL:", msg)


def _expected_shape(gd0: float, gd_seq, gamma: float = 1.0) -> float:
    prev, s = gd0, 0.0
    for g in gd_seq:
        s += W_APPROACH * (prev - gamma * g)      # shaping is gamma=1: telescopes to W*(gd0 - gd_T)
        prev = g
    return s


def _far_bleed(gd_seq) -> float:
    """(Change 29) total W_FAR * min(1, gd/FAR_D0) over the episode -- charged every
    step the footprint is NOT in the goal disc. run_scripted forces in_goal=False,
    so it applies to every step of those scripted episodes."""
    return sum(W_FAR * min(1.0, g / FAR_D0) for g in gd_seq)


def run_scripted(sensor: str, gd0: float, gd_seq, terminal: str, moving: bool = True):
    """Zero-action episode with goal_dist / outcome flags scripted. gd_seq[k] is
    the goal_dist seen on step k+1; `terminal` is made true on the LAST step only.
    `moving` sets world.v each step (V_MAX vs 0) so the W_IDLE penalty is
    deterministic. Returns (total_reward, outcome, shape_sum_before_terminal)."""
    from world2d import V_MAX
    e = AvoidEnv(sensor, seed=0, localize_on_reset=False)
    e.reset()
    w = e.world
    e._prev_gd = gd0
    e._shape_sum = 0.0
    n = len(gd_seq)
    st = {"i": 0}
    w.goal_dist = lambda: gd_seq[min(st["i"], n) - 1] if st["i"] else gd0
    w.collided = lambda: terminal == "collision" and st["i"] >= n
    w.out_of_bounds = lambda: terminal == "out_of_bounds" and st["i"] >= n
    w.succeeded = lambda hr: terminal == "cleared" and st["i"] >= n
    w.in_goal = lambda: False                                          # W_HOLD off unless a test wants it
    w.step = lambda vc, wc: setattr(w, "v", V_MAX if moving else 0.0)   # control W_IDLE

    total, outcome, pre = 0.0, None, 0.0
    for k in range(n):
        st["i"] = k + 1
        w.t = EP_LEN_S if (terminal == "timeout" and k == n - 1) else 0.0
        if k == n - 1:
            pre = e._shape_sum
        _o, r, term, trunc, info = e.step(np.zeros(2, np.float32))
        total += r
        outcome = info.get("outcome")
        if term or trunc:
            check(k == n - 1, f"{sensor}/{terminal}: ended early at step {k} ({outcome})")
            break
    return total, outcome, pre


def test_reward(sensor: str) -> None:
    g = AvoidEnv(sensor, seed=0, localize_on_reset=False).gamma

    # (a) clean success -- dominates every other outcome
    seq = [4.0 - 3.85 * i / 120 for i in range(1, 121)]          # 4.0 -> ~0.15
    tot, oc, _ = run_scripted(sensor, 4.0, seq, "cleared")
    exp = _expected_shape(4.0, seq) + W_SUCCESS - len(seq) * W_TIME - _far_bleed(seq)
    check(oc == "cleared", f"{sensor}: success outcome")
    check(abs(tot - exp) < 1e-6, f"{sensor}: success return {tot:.6f} != {exp:.6f}")
    check(tot > 50.0, f"{sensor}: success return should be big, got {tot:.3f}")

    # (b) sprint from far, ram a cone at the goal -> shaping KEPT - W_COLLIDE - time.
    # Positive here (~+10) but far below a success and below timing out there, so
    # there's no incentive to crash; and it can't be repeated/farmed.
    seq = [5.5 - 5.5 * i / 200 for i in range(1, 201)]           # 5.5 -> 0
    tot, oc, _ = run_scripted(sensor, 5.5, seq, "collision")
    exp = _expected_shape(5.5, seq) - W_COLLIDE - len(seq) * W_TIME - _far_bleed(seq)
    check(oc == "collision", f"{sensor}: collision outcome")
    check(abs(tot - exp) < 1e-6, f"{sensor}: collision return {tot:.6f} != {exp:.6f}")
    check(tot < 0.25 * W_SUCCESS, f"{sensor}: crash-at-goal return {tot:.2f} not << a success")

    # (c) drive into the disc then across the wall -> same shape
    tot, oc, _ = run_scripted(sensor, 5.5, seq, "out_of_bounds")
    exp = _expected_shape(5.5, seq) - W_COLLIDE - len(seq) * W_TIME - _far_bleed(seq)
    check(oc == "out_of_bounds", f"{sensor}: oob outcome")
    check(abs(tot - exp) < 1e-6, f"{sensor}: oob return {tot:.6f} != {exp:.6f}")

    # (d) creep to mid then idle to the clock -> KEEPS shaping (net progress) MINUS
    # 30 s of time cost -> net NEGATIVE, so stalling is not free
    seq = [4.0 - 2.0 * min(i, 400) / 400 for i in range(1, 1501)]  # 4 -> 2 then flat
    tot, oc, _ = run_scripted(sensor, 4.0, seq, "timeout")
    exp = _expected_shape(4.0, seq) - len(seq) * W_TIME - _far_bleed(seq)
    check(oc == "timeout", f"{sensor}: timeout outcome")
    check(abs(tot - exp) < 1e-6, f"{sensor}: timeout return {tot:.6f} != {exp:.6f}")
    check(tot < 0.2 * W_SUCCESS, f"{sensor}: timeout return {tot:.3f} must stay << a success")

    # (d2) FREEZE for 30 s (nearly stopped, never in the disc) -> W_IDLE + W_FAR every
    # step -> deeply negative, the WORST outcome. This is the basin every prior run
    # (R21-R24) fell in; Change 29's W_FAR makes it strictly worse than any progress.
    frz = [4.0] * 900
    tot, oc, _ = run_scripted(sensor, 4.0, frz, "timeout", moving=False)
    exp = -900 * (W_TIME + W_IDLE) - _far_bleed(frz)              # shaping 0 (gd constant); idle+time+far every step
    check(oc == "timeout", f"{sensor}: freeze outcome")
    check(abs(tot - exp) < 1e-6, f"{sensor}: freeze return {tot:.4f} != {exp:.4f}")
    check(tot < -15.0, f"{sensor}: freezing must be costly, got {tot:.2f}")
    # (d3) Change 29 guarantee: a full-episode FREEZE far from goal must net WORSE
    # than actually traversing to the goal and clearing (which test (a) measured).
    seq_a = [4.0 - 3.85 * i / 120 for i in range(1, 121)]
    reach = _expected_shape(4.0, seq_a) + W_SUCCESS - len(seq_a) * W_TIME - _far_bleed(seq_a)
    frz_full = [4.0] * E.HARD_STEP_CAP
    frz_tot = -len(frz_full) * (W_TIME + W_IDLE) - _far_bleed(frz_full)
    check(frz_tot < reach - 50.0,
          f"{sensor}: full freeze {frz_tot:.1f} not clearly worse than reach+clear {reach:.1f}")

    # (e) tight orbit for 30 s -> shaping telescopes to ~0, so return ~= -(time cost)
    seq = [3.0 + 1.0 * math.sin(2 * math.pi * i / 150) for i in range(1, 1501)]
    seq[-1] = 3.0 + 1.0 * math.sin(2 * math.pi * 1 / 150)         # close the loop
    tot, oc, _ = run_scripted(sensor, seq[-1], seq, "timeout")
    exp = _expected_shape(seq[-1], seq) - len(seq) * W_TIME - _far_bleed(seq)
    check(abs(tot - exp) < 1e-6, f"{sensor}: orbit return {tot:.6f} != {exp:.6f}")
    # closed loop: shaping telescopes to ~0, so return ~= -(time cost) - (far bleed
    # over the orbit). Both are pure costs -- circling still can't be farmed.
    check(abs(tot - (-len(seq) * W_TIME - _far_bleed(seq))) < 0.5,
          f"{sensor}: orbit {tot:.3f} -- closed loop should net ~ -(time + far bleed)")

    # (f) step-1: shaping - time cost only, no -W_SMOOTH*|a|^2 (no prior command),
    # no W_IDLE (force v so the idle test is deterministic)
    from world2d import V_MAX
    e = AvoidEnv(sensor, seed=1, localize_on_reset=False)
    e.reset()
    e.world.step = lambda vc, wc: setattr(e.world, "v", V_MAX)
    e.world.in_goal = lambda: False
    prev = e._prev_gd
    _o, r, _t, _tr, info = e.step(np.ones(2, np.float32))
    gd1 = info["goal_dist_m"]
    exp = W_APPROACH * (prev - gd1) - W_TIME - W_FAR * min(1.0, gd1 / FAR_D0)
    check(abs(r - exp) < 1e-9,
          f"{sensor}: step-1 reward {r:.9f} != shaping-minus-time-minus-far {exp:.9f} (smooth term leaked)")

    # (g) W_INGOAL ratchet pays only for a NEW max consecutive-hold count (dipping
    # out earns nothing); W_ENTER pays ONCE the first step in the disc.
    e = AvoidEnv(sensor, seed=2, localize_on_reset=False)
    e.reset()
    w = e.world
    e._prev_gd = 1.0
    e._shape_sum = 0.0
    e._hold_max = 0
    e._entered = False
    holds = [1, 2, 3, 2, 1, 0, 4, 5, 5, 5, 3, 6]         # new maxes: 1,2,3,4,5,6 -> 6 units; enters once
    it = iter(holds)
    w.goal_dist = lambda: 1.0                             # constant -> shaping 0 every step
    w.collided = lambda: False
    w.out_of_bounds = lambda: False
    w.succeeded = lambda hr: False
    w.in_goal = lambda: False                             # isolate the W_INGOAL ratchet from W_HOLD
    w.step = lambda v, wc: (setattr(w, "hold_steps", next(it)), setattr(w, "v", 9.0))
    tot = 0.0
    for _ in holds:
        w.t = 0.0
        _o, r, *_ = e.step(np.zeros(2, np.float32))
        tot += r
    # back out time cost AND the Ch29 far bleed (gd constant 1.0, in_goal False); shaping is 0
    bonus = tot + len(holds) * (W_TIME + W_FAR * min(1.0, 1.0 / FAR_D0))
    check(abs(bonus - (6 * W_INGOAL + W_ENTER)) < 1e-6,
          f"{sensor}: in-goal bonus paid {bonus:.4f}, expected {6 * W_INGOAL + W_ENTER} "
          f"(6 new-max hold steps + one W_ENTER)")
    check(e._hold_max == 6, f"{sensor}: _hold_max {e._hold_max} != 6")
    check(e._entered is True, f"{sensor}: _entered not set")


def test_hold(sensor: str) -> None:
    """W_HOLD: while the whole footprint is in the goal disc, r gets
    W_HOLD*(1 - d_centre/goal_r) every step -- dense, bounded, needs the true
    footprint in. 'Plopped in the goal' must be net-positive from step 1."""
    e = AvoidEnv(sensor, seed=3, localize_on_reset=False)
    e.reset()
    w = e.world
    gr = w.goal_r
    e._prev_gd = 0.10
    e._shape_sum = 0.0
    e._hold_max = 0
    e._entered = False
    w.goal_dist = lambda: 0.10                            # centred -> shaping 0, big hold bonus
    w.collided = lambda: False
    w.out_of_bounds = lambda: False
    w.in_goal = lambda: True
    hs = {"i": 0}
    w.step = lambda v, wc: (hs.__setitem__("i", hs["i"] + 1),
                            setattr(w, "hold_steps", hs["i"]), setattr(w, "v", 9.0))
    w.succeeded = lambda hr: w.hold_steps >= hr

    per_step_hold = W_HOLD * (1.0 - min(1.0, 0.10 / gr))
    tot = 0.0
    steps = 0
    for _ in range(200):
        _o, r, term, trunc, info = e.step(np.zeros(2, np.float32))
        tot += r
        steps += 1
        if steps == 1:
            check(r > 0.0, f"{sensor}: spawn-in-goal step-1 reward {r:.4f} must be > 0")
            # step 1: W_INGOAL ratchet (new max hold=1) + W_ENTER (first in-disc)
            #         + W_HOLD centring - W_TIME ; no smooth (prev zeroed), no idle (v=9)
            exp1 = W_INGOAL + W_ENTER + per_step_hold - W_TIME
            check(abs(r - exp1) < 1e-6, f"{sensor}: hold step-1 {r:.6f} != {exp1:.6f}")
        if term or trunc:
            break
    check(info.get("outcome") == "cleared", f"{sensor}: hold -> cleared, got {info.get('outcome')}")
    check(tot > W_SUCCESS, f"{sensor}: hold-to-success total {tot:.2f} should clear W_SUCCESS")
    # bound: the hold bonus alone can't approach a success
    cap = e._hold_req * W_HOLD
    check(cap < 0.1 * W_SUCCESS, f"{sensor}: W_HOLD cap {cap:.2f} not << W_SUCCESS")


def test_spawn_band() -> None:
    ps = [0.0, 0.1, 0.25, 0.5, 0.75, 0.9, 1.0]
    bands = [_spawn_band(p, WM, L, WD, GX, GY) for p in ps]

    x_lo = [b[0] for b in bands]
    x_hi = [b[1] for b in bands]
    y_lo = [b[2] for b in bands]
    y_hi = [b[3] for b in bands]

    check(all(a >= b - 1e-12 for a, b in zip(x_lo, x_lo[1:])), "x_lo not non-increasing in p")
    check(all(a >= b - 1e-12 for a, b in zip(y_lo, y_lo[1:])), "y_lo not non-increasing in p")
    check(all(a <= b + 1e-12 for a, b in zip(y_hi, y_hi[1:])), "y_hi not non-decreasing in p")
    check(all(abs(v - (L - WM)) < 1e-12 for v in x_hi), "x_hi != L-wm for all p")
    check(abs(x_lo[0] - (GX - BAND0_X)) < 1e-12, f"x_lo(0) {x_lo[0]} != goal_x-BAND0_X")
    check(abs(x_lo[-1] - WM) < 1e-12, f"x_lo(1) {x_lo[-1]} != wm exactly")
    check(abs(y_lo[-1] - WM) < 1e-12 and abs(y_hi[-1] - (WD - WM)) < 1e-12,
          f"(y_lo,y_hi)(1) ({y_lo[-1]},{y_hi[-1]}) != (wm, width-wm)")
    xs = [h - lo for lo, h in zip(x_lo, x_hi)]
    ys = [h - lo for lo, h in zip(y_lo, y_hi)]
    check(all(a <= b + 1e-12 for a, b in zip(xs, xs[1:])), "x span not non-decreasing in p")
    check(all(a <= b + 1e-12 for a, b in zip(ys, ys[1:])), "y span not non-decreasing in p")

    # p>=1 is the full footprint, exactly (that is eval / deploy)
    for p in (1.0, 1.5):
        check(_spawn_band(p, WM, L, WD, GX, GY) == (WM, L - WM, WM, WD - WM),
              f"_spawn_band({p}) != full footprint")


def test_spawn_sampled() -> None:
    """empirically: p=0 spawns are strongly goal-biased (a hard seed's retry
    fallback can still widen a few), p=1 covers the whole footprint."""
    import statistics
    stats = {}
    for p in (0.0, 1.0):
        e = AvoidEnv("lidar", seed=0, localize_on_reset=False)
        e.set_curriculum(p)
        xs, ys = [], []
        for _ in range(4000):
            lay = e._hero_sized_layout(e.rng)
            xs.append(lay.spawn_x)
            ys.append(lay.spawn_y)
        stats[p] = (xs, ys)

    x0, y0 = stats[0.0]
    x1, y1 = stats[1.0]
    # p=0: the typical spawn hugs the goal end...
    check(statistics.median(x0) > GX - BAND0_X - 0.15,
          f"p0 median spawn_x {statistics.median(x0):.2f} not in the goal band")
    check(sorted(x0)[len(x0) // 4] > GX - BAND0_X - 0.15,
          f"p0 lower-quartile spawn_x {sorted(x0)[len(x0)//4]:.2f} not in the goal band")
    # ...and is far more goal-biased than p=1
    check(statistics.mean(x0) > statistics.mean(x1) + 1.2,
          f"p0 mean_x {statistics.mean(x0):.2f} not clearly > p1 mean_x {statistics.mean(x1):.2f}")
    check(statistics.pstdev(x0) < statistics.pstdev(x1) - 0.3,
          f"p0 spawn_x spread {statistics.pstdev(x0):.2f} not tighter than p1 {statistics.pstdev(x1):.2f}")
    # p=1: whole footprint
    check(min(x1) < WM + 0.25 and max(x1) > L - WM - 0.25,
          f"p1 spawn_x range [{min(x1):.2f},{max(x1):.2f}] does not span the footprint")
    check(min(y1) < WM + 0.25 and max(y1) > WD - WM - 0.25,
          f"p1 spawn_y range [{min(y1):.2f},{max(y1):.2f}] does not span the footprint")


def test_born_clear() -> None:
    """no spawn is born touching a cone or a wall, at any curriculum."""
    for p in (0.0, 0.5, 1.0):
        for sensor in ("lidar", "sonar"):
            e = AvoidEnv(sensor, seed=7, localize_on_reset=False)
            e.set_curriculum(p)
            for _ in range(400):
                e.reset()
                check(not e.world.collided() and not e.world.out_of_bounds(),
                      f"{sensor} p={p}: born in contact "
                      f"(dc={e.world._min_dc:.3f} at spawn {e.world.x:.2f},{e.world.y:.2f})")
                if FAILS:
                    return


def test_ref_terms(sensor: str) -> None:
    """(Change 30) the 3 reference-nav dense terms, isolated (E._REF_TERMS on):
    K_FWD pays ONLY for speed while heading toward the goal (gate off when
    facing away -> can't be farmed by orbiting); K_SPIN is a pure |w| penalty;
    K_PROX is a pure penalty that fires ONLY within PROX_D of a cone. Each is
    bounded per step."""
    E._REF_TERMS = True
    try:
        from world2d import V_MAX, W_MAX
        e = AvoidEnv(sensor, seed=5, localize_on_reset=False)
        e.reset()
        w = e.world
        for fn in ("collided", "out_of_bounds"):
            setattr(w, fn, lambda *a: False)
        w.succeeded = lambda hr: False
        w.in_goal = lambda: False
        w.goal_dist = lambda: 3.0
        w.min_clearance_m = lambda: 9.0                    # far from any cone
        e._prev_gd = 3.0

        # face the goal, drive: K_FWD pays ~ +K_FWD*(v/V_MAX)*1
        w.goal_x, w.goal_y, w.yaw = w.x + 5.0, w.y, 0.0
        w.step = lambda vc, wc: (setattr(w, "v", V_MAX), setattr(w, "w", 0.0))
        _o, r_face, *_ = e.step(np.zeros(2, np.float32))
        # face AWAY from the goal, same speed: K_FWD gate shuts -> reward strictly lower
        w.goal_x = w.x - 5.0
        _o, r_away, *_ = e.step(np.zeros(2, np.float32))
        check(r_face - r_away > 0.8 * K_FWD,
              f"{sensor}: K_FWD not gated by heading ({r_face:.4f} vs {r_away:.4f})")

        # spin in place: K_SPIN charges ~ K_SPIN
        w.goal_x, w.yaw = w.x - 5.0, 0.0                   # facing away -> no K_FWD
        w.step = lambda vc, wc: (setattr(w, "v", 0.0), setattr(w, "w", W_MAX))
        _o, r_spin, *_ = e.step(np.zeros(2, np.float32))
        w.step = lambda vc, wc: (setattr(w, "v", 0.0), setattr(w, "w", 0.0))
        _o, r_still, *_ = e.step(np.zeros(2, np.float32))
        check(abs((r_still - r_spin) - K_SPIN) < 1e-6,
              f"{sensor}: K_SPIN charge {r_still - r_spin:.5f} != {K_SPIN}")

        # near a cone (mid-course, gd > NEAR_D): K_PROX charges, bounded by K_PROX
        w.min_clearance_m = lambda: PROX_D * 0.5
        _o, r_near, *_ = e.step(np.zeros(2, np.float32))
        w.min_clearance_m = lambda: 9.0
        _o, r_clear, *_ = e.step(np.zeros(2, np.float32))
        dp = r_clear - r_near
        check(0 < dp <= K_PROX + 1e-9 and abs(dp - K_PROX * 0.5) < 1e-6,
              f"{sensor}: K_PROX charge {dp:.5f} != {K_PROX * 0.5}")

        # (Ch32) K_PROX is GATED OFF in the final approach (gd <= NEAR_D).
        # freeze _prev_gd == gd each step so the telescoping shape is 0.
        w.goal_dist = lambda: NEAR_D * 0.5                 # gd = 0.75 < NEAR_D
        w.min_clearance_m = lambda: PROX_D * 0.5           # still cone-close
        e._prev_gd = NEAR_D * 0.5
        _o, r_ring, *_ = e.step(np.zeros(2, np.float32))
        w.min_clearance_m = lambda: 9.0
        e._prev_gd = NEAR_D * 0.5
        _o, r_ring_clear, *_ = e.step(np.zeros(2, np.float32))
        check(abs(r_ring - r_ring_clear) < 1e-9,
              f"{sensor}: K_PROX not gated off at gd<NEAR_D ({r_ring:.5f} vs {r_ring_clear:.5f})")

        # (Ch32) closing pull: not-in-goal & gd < NEAR_D pays K_NEAR*(NEAR_D-gd)/NEAR_D;
        # zero once gd >= NEAR_D. gd=0.75 vs gd=2.25, shape frozen, back out W_FAR diff.
        w.min_clearance_m = lambda: 9.0
        w.goal_dist = lambda: NEAR_D * 0.5
        e._prev_gd = NEAR_D * 0.5
        _o, r_close, *_ = e.step(np.zeros(2, np.float32))
        w.goal_dist = lambda: NEAR_D * 1.5
        e._prev_gd = NEAR_D * 1.5
        _o, r_out, *_ = e.step(np.zeros(2, np.float32))
        far_diff = W_FAR * (min(1.0, NEAR_D * 1.5 / FAR_D0) - min(1.0, NEAR_D * 0.5 / FAR_D0))
        near_pay = (r_close - r_out) - far_diff
        check(abs(near_pay - K_NEAR * 0.5) < 1e-6,
              f"{sensor}: K_NEAR closing pull {near_pay:.5f} != {K_NEAR * 0.5}")
    finally:
        E._REF_TERMS = False


def main() -> None:
    for s in ("lidar", "sonar"):
        test_reward(s)
        test_hold(s)
        test_ref_terms(s)
    test_spawn_band()
    test_spawn_sampled()
    test_born_clear()
    if FAILS:
        print(f"\ncheck_reward: {len(FAILS)} FAILURE(S)")
        sys.exit(1)
    print("check_reward OK  (reward non-farmable, spawn band monotone, p=1 == full footprint, "
          "no born-in-contact)")


if __name__ == "__main__":
    main()
