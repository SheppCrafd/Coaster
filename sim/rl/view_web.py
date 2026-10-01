"""
view_web.py  --  render the classical pipeline's rollouts as a self-contained
web page (the "Range" instrument).

Runs the SAME perception -> localize -> plan pipeline sim/rl/eval.py scores,
for a few episodes, then bakes the per-step trace into sim/rl/viewer.html --
a single file you can open straight off disk (no server) or hand to someone.
Shows, per step: the live wall/cone classification of every beam return
(colored dots, true world frame -- diagnostic only, never fed back into the
algorithm) and perception.ConeMap's current belief (each cone's opacity
ramping with its own detection count -- confidence building visually).

    python sim/rl/view_web.py --sensor lidar                       # 4 hero episodes
    python sim/rl/view_web.py --sensor ultrasonic --episodes 6 --course random --seed 700123

It runs the same pipeline as eval.py.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))

import numpy as np                                          # noqa: E402
from env import AvoidEnv                                    # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src", "robot"))
from navigator import Navigator                              # noqa: E402
from perception import ConeMap, classify_scan                # noqa: E402
from localize import (SpinLocalizer, SPIN_SECONDS,           # noqa: E402
                      TrackingLocalizer, track_step, apply_T, speed_cap_from_conf)
from world2d import DT_NOM, V_MAX, W_MAX, BEAM_MAX_M  # noqa: E402
import footprint  # noqa: E402
import course  # noqa: E402

HERE = Path(__file__).parent
TEMPLATE = HERE / "viewer_template.html"
DEFAULT_OUT = HERE / "viewer.html"

_CLOUD_MERGE_M = 0.05   # dedup grid for the diagnostic true-frame classification cloud


class _Cloud:
    """A per-episode TRUE-world-frame point cloud with a classification label
    and the step it first appeared, for the viewer only -- never read by the
    algorithm. Dedups nearby repeat hits on a small grid so a long episode's
    cloud doesn't explode in size. Stored ONCE per episode (not per frame);
    the viewer filters by step <= current frame to show it building up live."""

    def __init__(self) -> None:
        self._seen: dict[tuple[int, int], str] = {}
        self.points: list[list] = []   # [x, y, label, step]

    def add(self, x: float, y: float, label: str, step: int) -> None:
        key = (round(x / _CLOUD_MERGE_M), round(y / _CLOUD_MERGE_M))
        if key in self._seen:
            return
        self._seen[key] = label
        self.points.append([round(x, 3), round(y, 3), label, step])


def _known_cones_xy(w):
    return [(cn.x, cn.y) for cn in w.layout.cones]


def _plausible_cone(x: float, y: float, known_cones, layout) -> bool:
    """Same sanity check ConeMap.seed() applies before trusting a "cone" call
    (see perception.py) -- close enough to a known cone, or not suspiciously
    close to a wall. Reused here so the diagnostic cloud's color agrees with
    what the pipeline actually believes at that point, instead of showing
    classify_scan's raw (occasionally wrong) call uncorrected."""
    if known_cones and any(math.hypot(kx - x, ky - y) < ConeMap._LOCKED_SNAP_M
                           for kx, ky in known_cones):
        return True
    wall_dist = min(x, layout.length_m - x, y, layout.width_m - y)
    return wall_dist >= ConeMap._WALL_EXCLUDE_M


def _spin_acquire(w, known_cones, spin_seconds=SPIN_SECONDS):
    loc = SpinLocalizer(beam_half_deg=course.match_beam_half_deg(w.sen.kind),
                        known_cones=known_cones)
    o0 = (w.ox, w.oy, w.oyaw)
    n = int(round(spin_seconds / DT_NOM))
    for _ in range(n):
        w.step(0.0, 0.0)
        b_deg, r_cm = w.beam_reading()
        loc.feed(b_deg, r_cm, o0[2], o0[0], o0[1])
    w.ox, w.oy, w.oyaw = o0
    return loc


def _resolve_startup_pose(w, known_cones):
    loc = _spin_acquire(w, known_cones)
    solved = loc.solve()
    if solved is None:
        loc = _spin_acquire(w, known_cones)
        solved = loc.solve()
    return solved


def episode(sensor: str, seed: int, *, course: str = "hero", pinned: bool = False):
    """-> (scene_dict, frames_list, outcome, cleared_bool)."""
    env = AvoidEnv(sensor, pinned=pinned, course_mode=course, localize_on_reset=False)
    env.reset(seed=seed)
    w = env.world

    known_cones = _known_cones_xy(w)
    resolved = _resolve_startup_pose(w, known_cones)
    if resolved is None:
        scene = _scene(w, sensor)
        return scene, [], "localization_failed", []
    x, y, yaw, _conf = resolved
    w.ox, w.oy, w.oyaw = x, y, yaw

    nav = Navigator(sensor)
    nav.new_episode()
    cone_map = ConeMap(bounds=(0.0, w.layout.length_m, 0.0, w.layout.width_m))
    for cn in w.layout.cones:
        cone_map.seed(cn.x, cn.y, cn.radius, known=True)
    cloud = _Cloud()
    class_buf: list[tuple[float, float]] = []   # rolling raw-window for the diagnostic classifier

    tracker = TrackingLocalizer(beam_half_deg=course.match_beam_half_deg(w.sen.kind),
                                known_cones=known_cones)
    T = (0.0, 0.0, 0.0)

    frames = []
    done = False
    step = 0
    while not done:
        b_deg, r_cm = w.beam_reading()
        T = track_step(tracker, T, (b_deg, r_cm), (x, y, yaw), step)
        px, py, pyaw = apply_T(x, y, yaw, T)
        cone_map.feed(b_deg, r_cm, px, py, pyaw)

        # diagnostic classification cloud, TRUE world frame (viewer only).
        # Buffer TRUE-world bearing (raw body bearing + true chassis yaw AT
        # CAPTURE TIME), not raw body bearing -- same fix as perception.ConeMap.feed:
        # a rotating chassis shears a raw-body-bearing window's shape test.
        class_buf.append((math.degrees(w.yaw) + b_deg, r_cm))
        if len(class_buf) > 25:
            class_buf.pop(0)
        if len(class_buf) >= 13:
            _walls, _cones, labels = classify_scan(class_buf)
            label = labels[-1]
            a = math.radians(b_deg)
            r_m = min(r_cm / 100.0, BEAM_MAX_M)
            wx = w.x + r_m * math.cos(w.yaw + a)
            wy = w.y + r_m * math.sin(w.yaw + a)
            if label == "cone" and not _plausible_cone(wx, wy, known_cones, w.layout):
                # classify_scan's shape test occasionally reads a room corner's
                # range discontinuity as convex (cone-shaped) -- ConeMap.seed()
                # already refuses to trust these (see its wall-exclude/
                # locked-snap checks), so the diagnostic cloud shouldn't show
                # a confident wrong color for the same point either. Downgrade
                # to "unknown" rather than claim "wall" -- we don't actually
                # know that, just that "cone" here is implausible.
                label = "unknown"
            if r_cm < BEAM_MAX_M * 100.0 - 0.5:
                cloud.add(wx, wy, label, step)

        cap = speed_cap_from_conf(tracker.conf)
        act = np.asarray(nav.action(px, py, pyaw, cones=cone_map.as_list(),
                                    beam=(b_deg, r_cm), speed_cap=cap), np.float32)

        frames.append({
            "t": round(w.t, 3),
            "x": round(w.x, 3), "y": round(w.y, 3), "yaw": round(w.yaw, 4),
            "px": round(px, 3), "py": round(py, 3), "pyaw": round(pyaw, 4),
            "scan": [round(w.x, 3), round(w.y, 3)],
            "beam_ang": round(math.radians(b_deg) + w.yaw, 4),
            "beam_rng": round(min(r_cm / 100.0, BEAM_MAX_M), 3),
            "beam_valid": r_cm < BEAM_MAX_M * 100.0 - 0.5,
            "cmd_v": round(float(act[0]), 3), "cmd_w": round(float(act[1]), 3),
            "conf": round(float(tracker.conf), 3), "speed_cap": round(float(cap), 3),
            # a snapshot each tick -- cheap (a couple dozen entries) and it's what
            # lets the opacity ramp visibly build up during playback
            "cone_map": [[round(cx, 3), round(cy, 3), round(cr, 3), h, lk]
                        for cx, cy, cr, h, lk in cone_map.as_list_with_hits()],
            "hold": 0,
        })

        _o, _r, term, trunc, info = env.step(act)
        x, y, yaw = w.ox, w.oy, w.oyaw
        frames[-1]["hold"] = w.hold_steps
        frames[-1]["clear_cm"] = round(info["min_clearance_cm"], 1)
        done = term or trunc
        step += 1

    outcome = info.get("outcome", "?")
    scene = _scene(w, sensor, hold_req=nav_hold_req(env))
    return scene, frames, outcome, cloud.points


def nav_hold_req(env):
    from world2d import HOLD_S
    return max(1, round(HOLD_S / DT_NOM))


def _scene(w, sensor: str, hold_req: int = 1):
    L, Wd = w.layout.length_m, w.layout.width_m
    return {
        "bounds": [0.0, L, 0.0, Wd],
        "walls": {"xmin": 0.0, "xmax": 0.0, "ymin": 0.0, "ymax": 0.0},
        "goal": [w.goal_x, w.goal_y, w.goal_r],
        "cones": [[cn.x, cn.y, cn.radius] for cn in w.layout.cones],
        "robot_rects": [list(r) for r in footprint.RECTS],
        "robot_circles": [list(c) for c in footprint.circles(sensor)],
        "max_range_m": w.sen.max_range_m, "beam_max_m": BEAM_MAX_M,
        "dr": {"beam_half_deg": w.sen.beam_half_deg, "ctrl_hz": w.dyn.ctrl_hz},
        "hold_req": hold_req,
    }


def _jsonable(o):
    if isinstance(o, (np.floating,)):
        return round(float(o), 5)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.bool_, bool)):
        return bool(o)
    raise TypeError(f"{type(o).__name__} not serialisable")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sensor", choices=["lidar", "sonar", "ultrasonic"], default="lidar")
    ap.add_argument("--episodes", type=int, default=4)
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--course", choices=["hero", "random", "heldout"], default="hero")
    ap.add_argument("--pinned", action="store_true")
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    args = ap.parse_args()

    if not TEMPLATE.exists():
        sys.exit(f"missing {TEMPLATE}")

    sensor = "sonar" if args.sensor in ("sonar", "ultrasonic") else "lidar"
    base = args.seed if args.seed is not None else (700_000 if args.course == "heldout" else 10_000)

    episodes = []
    tally: dict[str, int] = {}
    for k in range(args.episodes):
        seed = base + k
        sc, frames, outcome, cloud = episode(sensor, seed, course=args.course, pinned=args.pinned)
        tally[outcome] = tally.get(outcome, 0) + 1
        episodes.append({"seed": seed, "outcome": outcome, "scene": sc, "frames": frames, "cloud": cloud})
        print(f"  ep {k+1}: seed {seed}  {outcome:20s}  {len(frames)} frames")

    trace = {
        "meta": {
            "sensor": "ultrasonic" if sensor == "sonar" else "lidar",
            "seed": base, "course": args.course, "pinned": args.pinned,
            "v_max": V_MAX, "w_max": W_MAX, "beam_max_m": BEAM_MAX_M,
            "generated": dt.datetime.now().strftime("%Y-%m-%d %H:%M"),
        },
        "episodes": episodes,
    }

    scene_js = (HERE / "range_scene.js").read_text(encoding="utf-8")
    html = (TEMPLATE.read_text(encoding="utf-8")
            .replace("/*__RANGE_SCENE_JS__*/", scene_js)
            .replace("/*__TRACE__*/", json.dumps(trace, separators=(",", ":"), default=_jsonable)))
    outp = Path(args.out)
    outp.write_text(html, encoding="utf-8")

    summ = "  ".join(f"{v}×{k}" for k, v in sorted(tally.items()))
    kb = outp.stat().st_size / 1024
    print(f"\n{args.episodes} episodes ({summ})  ->  {outp}   [{kb:.0f} KB]")
    print(f"open it:  start {outp}" if os.name == "nt" else f"open it:  open {outp}")


if __name__ == "__main__":
    main()
