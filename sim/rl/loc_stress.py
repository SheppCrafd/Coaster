"""
loc_stress.py  --  stress-tests the start-up position finder on its own, and says WHY it fails.

A full evaluation run drives for up to two minutes, so a start-up mistake costs a lot to find,
and the run only reports "timeout". This script runs ONLY the start-up (the same function
sim/rl/eval.py runs: sweep, solve, turn, solve...) on many starts, and checks the answer
against the simulation's true position. Each start is sorted into one of:

    ok               right, and confident: the robot drives off from the right spot
    ok_unsure        right, but below STARTUP_CONF_MIN after every turn (it drove on a guess and was lucky)
    wrong_confident  WRONG but confident: the worst case, the robot drives off from the wrong spot
    wrong_unsure     wrong, and it knew it was unsure, but it ran out of turns
    failed           no answer at all

For every wrong answer it also asks the matcher a direct question: does the TRUE start pose
score higher than the answer it gave?

    search      yes: the truth was the better answer and the search never looked there (a search bug)
    ambiguous   no: from this spot, with these readings, the wrong answer really does match as well
                (the data, or the model of the sensor, cannot tell them apart)

Starts come from two samplers:
    random   the evaluation's own sampler (anywhere legal, any heading)
    edge     legal starts pushed into the hard places: close to a wall (often facing it), in a
             corner, close to a cone, or near the middle of the room (where the half-turn twin is
             almost the same spot)

Run:  python sim/rl/loc_stress.py --sensor both --n 300 --starts both --procs 6
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import math
import multiprocessing as mp
import os
import random
import sys
import time
from pathlib import Path

FIELDS = ["sensor", "starts", "seed", "kind", "x0", "y0", "yaw0_deg", "est_x", "est_y", "conf",
          "err_cm", "yaw_err_deg", "turns", "solves", "solve_s", "outcome", "cause",
          "truth_score", "answer_score"]

_ENV = {}
_REPO = None


def _setup(repo: str) -> None:
    global _REPO
    _REPO = Path(repo).resolve()
    for p in (_REPO / "sim" / "rl", _REPO / "sim", _REPO / "src" / "robot", _REPO):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    import logging
    logging.disable(logging.CRITICAL)


def _edge_env_class():
    from env import AvoidEnv
    from course_generator import CourseGeneratorCfg, validate_layout

    class EdgeEnv(AvoidEnv):
        """The evaluation's environment, with the start moved into a hard place (still legal)."""
        edge_rng = random.Random(0)
        last_kind = ""

        def _hero_sized_layout(self, r):
            lay = super()._hero_sized_layout(r)
            cfg = CourseGeneratorCfg()
            wm = cfg.robot_radius_m + cfg.robot_clearance_margin_m        # 0.20 m, the placement rule
            g = self.edge_rng
            L, W = lay.length_m, lay.width_m
            kind = g.choice(["wall", "wall", "corner", "cone", "middle"])
            for _ in range(400):
                if kind == "wall":
                    side = g.choice(["x0", "x1", "y0", "y1"])
                    d = g.uniform(wm, wm + 0.25)
                    if side == "x0":
                        x, y = d, g.uniform(wm, W - wm)
                    elif side == "x1":
                        x, y = L - d, g.uniform(wm, W - wm)
                    elif side == "y0":
                        x, y = g.uniform(wm, L - wm), d
                    else:
                        x, y = g.uniform(wm, L - wm), W - d
                elif kind == "corner":
                    x = g.choice([g.uniform(wm, wm + 0.4), L - g.uniform(wm, wm + 0.4)])
                    y = g.choice([g.uniform(wm, wm + 0.4), W - g.uniform(wm, wm + 0.4)])
                elif kind == "cone":
                    c = g.choice(lay.cones)
                    d = c.radius + wm + g.uniform(0.0, 0.25)
                    a = g.uniform(-math.pi, math.pi)
                    x, y = c.x + d * math.cos(a), c.y + d * math.sin(a)
                else:
                    a, d = g.uniform(-math.pi, math.pi), g.uniform(0.0, 0.45)
                    x, y = L / 2 + d * math.cos(a), W / 2 + d * math.sin(a)
                if not (wm <= x <= L - wm and wm <= y <= W - wm):
                    continue
                if g.random() < 0.5:                       # face the nearest wall, give or take 30 degrees
                    near = min(((x, math.pi), (L - x, 0.0), (y, -math.pi / 2), (W - y, math.pi / 2)))
                    yaw = near[1] + math.radians(g.uniform(-30.0, 30.0))
                else:
                    yaw = g.uniform(-math.pi, math.pi)
                cand = dataclasses.replace(lay, spawn_x=x, spawn_y=y, spawn_heading_rad=yaw)
                ok, _why = validate_layout(cand, cfg)
                if ok:
                    EdgeEnv.last_kind = kind
                    return cand
            EdgeEnv.last_kind = "fallback"
            return lay
    return EdgeEnv


def _wrapd(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def _oracle(loc, truth0, answer0):
    """Scores the true start pose (searched a little around it, as the solver would refine it)
    and the answer, on the same readings the solver used. Returns (truth_score, answer_score)."""
    import numpy as np
    import localize as L
    n_max = getattr(L, "_MAX_READINGS", 120)
    A = np.asarray(loc._ang, float)
    R = np.asarray(loc._rng, float)
    OX = np.asarray(loc._ox, float)
    OY = np.asarray(loc._oy, float)
    OYAW = np.asarray(loc._oyaw, float) if hasattr(loc, "_oyaw") else None
    if A.shape[0] > n_max:
        sel = np.linspace(0, A.shape[0] - 1, n_max).astype(int)
        A, R, OX, OY = A[sel], R[sel], OX[sel], OY[sel]
        if OYAW is not None:
            OYAW = OYAW[sel]
    Rs = R < L._SHORT_M

    def best_near(p):
        x, y, d = p
        g = np.arange(-0.06, 0.0601, 0.02)
        gd = np.radians(np.arange(-2.0, 2.01, 0.5))
        X, Y, D = (a.ravel() for a in np.meshgrid(x + g, y + g, d + gd, indexing="ij"))
        kw = {} if OYAW is None else {"OYAW": OYAW}
        s, _ = loc._predict(X, Y, D, A, R, Rs, OX, OY, **kw)
        return float(s.max())
    return best_near(truth0), best_near(answer0)


def _one(task):
    sensor, starts, seed, repo = task
    if _REPO is None:
        _setup(repo)
    import eval as E
    import localize as L
    key = (sensor, starts)
    if key not in _ENV:
        if starts == "edge":
            cls = _edge_env_class()
        else:
            from env import AvoidEnv as cls
        _ENV[key] = cls("lidar" if sensor == "lidar" else "sonar", pinned=False,
                        course_mode="random", localize_on_reset=False)
    env = _ENV[key]
    if starts == "edge":
        type(env).edge_rng = random.Random(seed * 7919 + 13)
    env.reset(seed=seed)
    w = env.world
    truth0 = (w.x, w.y, w.yaw)

    state = {"locs": [], "solves": 0, "solve_s": 0.0, "last": None, "turns": 0}
    plain_solve, plain_init = L.SpinLocalizer.solve, L.SpinLocalizer.__init__
    plain_turn = E._turn_in_place

    def solve(self):
        t = time.perf_counter()
        g = plain_solve(self)
        state["solve_s"] += time.perf_counter() - t
        state["solves"] += 1
        if g is not None and type(self) is L.SpinLocalizer:
            state["last"] = g
        return g

    def init(self, *a, **k):
        plain_init(self, *a, **k)
        if type(self) is L.SpinLocalizer:
            state["locs"].append(self)

    def turn(*a, **k):
        state["turns"] += 1
        return plain_turn(*a, **k)
    L.SpinLocalizer.solve, L.SpinLocalizer.__init__, E._turn_in_place = solve, init, turn
    try:
        res = E._resolve_startup_pose(w, E._known_cones_xy(w))
    finally:
        L.SpinLocalizer.solve, L.SpinLocalizer.__init__, E._turn_in_place = plain_solve, plain_init, plain_turn

    row = {"sensor": sensor, "starts": starts, "seed": seed,
           "kind": getattr(type(env), "last_kind", "random") if starts == "edge" else "random",
           "x0": round(truth0[0], 3), "y0": round(truth0[1], 3),
           "yaw0_deg": round(math.degrees(truth0[2]), 1), "turns": state["turns"],
           "solves": state["solves"], "solve_s": round(state["solve_s"], 2),
           "cause": "", "truth_score": "", "answer_score": ""}
    if res is None:
        row.update(est_x="", est_y="", conf="", err_cm="", yaw_err_deg="", outcome="failed")
        return row
    err = math.hypot(res[0] - w.x, res[1] - w.y)
    yerr = _wrapd(math.degrees(res[2] - w.yaw))
    right = err <= 0.20 and abs(yerr) <= 10.0
    sure = res[3] >= L.STARTUP_CONF_MIN
    outcome = ("ok" if sure else "ok_unsure") if right else ("wrong_confident" if sure else "wrong_unsure")
    row.update(est_x=round(res[0], 3), est_y=round(res[1], 3), conf=round(res[3], 3),
               err_cm=round(err * 100, 1), yaw_err_deg=round(yerr, 1), outcome=outcome)
    if not right and state["locs"] and state["last"] is not None:
        ts, as_ = _oracle(state["locs"][-1], truth0, state["last"][:3])
        row.update(truth_score=round(ts, 1), answer_score=round(as_, 1),
                   cause="search" if ts > as_ * 1.01 else "ambiguous")
    return row


def summarize(rows) -> str:
    out = []
    for sensor in sorted({r["sensor"] for r in rows}):
        for starts in sorted({r["starts"] for r in rows}):
            rs = [r for r in rows if r["sensor"] == sensor and r["starts"] == starts]
            if not rs:
                continue
            n = len(rs)
            c = {k: sum(1 for r in rs if r["outcome"] == k)
                 for k in ("ok", "ok_unsure", "wrong_confident", "wrong_unsure", "failed")}
            causes = {k: sum(1 for r in rs if r["cause"] == k) for k in ("search", "ambiguous")}
            t = sorted(float(r["solve_s"]) / max(1, int(r["solves"])) for r in rs)
            wrong_conf = [float(r["conf"]) for r in rs if r["outcome"].startswith("wrong") and r["conf"] != ""]
            right_conf = [float(r["conf"]) for r in rs if r["outcome"].startswith("ok")]
            out.append(f"{sensor:10s} {starts:6s} n={n:4d}  ok {c['ok']}  ok_unsure {c['ok_unsure']}  "
                       f"WRONG_CONFIDENT {c['wrong_confident']}  wrong_unsure {c['wrong_unsure']}  "
                       f"failed {c['failed']}  | causes: search {causes['search']}, ambiguous {causes['ambiguous']}"
                       f"  | solve s median {t[len(t) // 2]:.2f} max {t[-1]:.2f}"
                       f"  | max wrong conf {max(wrong_conf) if wrong_conf else 0:.2f}"
                       f"  min right conf {min(right_conf) if right_conf else 0:.2f}")
    return "\n".join(out)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sensor", choices=["lidar", "ultrasonic", "both"], default="both")
    ap.add_argument("--starts", choices=["random", "edge", "both"], default="both")
    ap.add_argument("--n", type=int, default=200, help="starts per sensor and sampler")
    ap.add_argument("--seed0", type=int, default=20_000)
    ap.add_argument("--procs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument("--repo", default=str(Path(__file__).resolve().parents[2]),
                    help="the checkout whose code is tested (default: this one)")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[2] / "runs" / "loc_stress.csv"))
    a = ap.parse_args()
    sensors = ["lidar", "ultrasonic"] if a.sensor == "both" else [a.sensor]
    samplers = ["random", "edge"] if a.starts == "both" else [a.starts]
    tasks = [(s, st, a.seed0 + i, a.repo) for s in sensors for st in samplers for i in range(a.n)]
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    rows = []
    t0 = time.time()
    with open(a.out, "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=FIELDS)
        wr.writeheader()
        with mp.get_context("spawn").Pool(a.procs, initializer=_setup, initargs=(a.repo,)) as pool:
            for k, row in enumerate(pool.imap_unordered(_one, tasks, chunksize=1), 1):
                rows.append(row)
                wr.writerow(row)
                f.flush()
                if row["outcome"] not in ("ok",):
                    print(f"  {row['sensor']:10s} {row['starts']:6s} seed {row['seed']} {row['kind']:7s} "
                          f"{row['outcome']:15s} err {row['err_cm']} cm conf {row['conf']} "
                          f"turns {row['turns']} cause {row['cause']}", flush=True)
                if k % 50 == 0:
                    print(f"[{k}/{len(tasks)}] {time.time() - t0:.0f} s", flush=True)
    print(summarize(rows))
    print(f"-> {a.out}  ({time.time() - t0:.0f} s)")


if __name__ == "__main__":
    main()
