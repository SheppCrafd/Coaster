"""
view_web.py  --  turns the robot program's simulated runs into one web page that you can play back
(the "Range" viewer).

It runs the SAME program (see, find the position, plan) that sim/rl/eval.py scores, for a few
runs. Then it saves every step into sim/rl/viewer.html. That is a single file that you can open
straight from disk (no server needed) or send to someone. For each step it shows two things.
One is the live wall-or-cone call for every beam reading (coloured dots, in the true room
frame; for diagnosis only, and never fed back to the program). The other is what
perception.ConeMap currently believes (each cone fades in as its number of detections
grows, so you can watch the confidence build).

    python sim/rl/view_web.py --sensor lidar                       # 4 runs on the standard course
    python sim/rl/view_web.py --sensor ultrasonic --episodes 6 --course random --seed 700123

It runs the same program as eval.py.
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
from perception import ConeMap, FeatureSightings, FittedCourseMap, WorldMap, classify_scan  # noqa: E402
from localize import (TrackingLocalizer, track_step, apply_T,  # noqa: E402
                      speed_cap_from_conf)
from world2d import DT_NOM, V_MAX, W_MAX, BEAM_MAX_M  # noqa: E402
import footprint  # noqa: E402
from course import match_beam_half_deg  # noqa: E402
from eval import _known_cone_radius, _known_cones_xy, _planner_cones, _resolve_startup_pose  # noqa: E402  (the same start-up as eval.py and the robot)

def _positive_int(text: str) -> int:
    n = int(text)
    if n < 1:
        raise argparse.ArgumentTypeError("must be 1 or more")
    return n


HERE = Path(__file__).parent
TEMPLATE = HERE / "viewer_template.html"
DEFAULT_OUT = HERE / "viewer.html"

_CLOUD_MERGE_M = 0.05   # the grid size used to drop repeated points in the diagnostic cloud (true room frame)


class _Cloud:
    """A cloud of points for one run, in the TRUE room frame. Each point has a label
    (wall, cone or unknown) and the step when it first appeared. It is for the viewer only; the
    program never reads it. Nearby repeat points are dropped using a small grid, so a long run's
    cloud does not grow huge. It is stored ONCE per run (not once per frame). The viewer shows
    only the points up to the current frame, so you see the cloud build up as it plays."""

    def __init__(self) -> None:
        self._seen: dict[tuple[int, int], str] = {}
        self.points: list[list] = []   # each item is [x, y, label, step]

    def add(self, x: float, y: float, label: str, step: int) -> None:
        key = (round(x / _CLOUD_MERGE_M), round(y / _CLOUD_MERGE_M))
        if key in self._seen:
            return
        self._seen[key] = label
        self.points.append([round(x, 3), round(y, 3), label, step])


def _plausible_cone(x: float, y: float, known_cones, layout) -> bool:
    """The same sanity check that ConeMap.seed() makes before it trusts a "cone" call
    (see perception.py): the point is close enough to a known cone, or it is not suspiciously
    close to a wall. It is reused here so that the colour in the diagnostic cloud agrees with
    what the program really believes at that point. Otherwise the cloud would show the raw call
    from classify_scan, which is sometimes wrong, with no correction."""
    if known_cones and any(math.hypot(kx - x, ky - y) < ConeMap._LOCKED_SNAP_M
                           for kx, ky in known_cones):
        return True
    wall_dist = min(x, layout.length_m - x, y, layout.width_m - y)
    return wall_dist >= ConeMap._WALL_EXCLUDE_M


def episode(sensor: str, seed: int, *, course: str = "hero", pinned: bool = False):
    """Returns (the scene as a dictionary, the list of frames, the outcome, the cloud points)."""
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
    env.start_clock()

    nav = Navigator(sensor, room_size=(w.layout.length_m, w.layout.width_m),
                    goal_xy=w.layout.goal_xy)
    nav.new_episode()
    cone_map = ConeMap(bounds=(0.0, w.layout.length_m, 0.0, w.layout.width_m))
    for cx, cy, radius in _planner_cones(w):
        cone_map.seed(cx, cy, radius, known=True)
    world_map = WorldMap(sensor, bounds=(0.0, w.layout.length_m, 0.0, w.layout.width_m))
    fitted_map = FittedCourseMap(
        (0.0, w.layout.length_m, 0.0, w.layout.width_m),
        _planner_cones(w),
    )
    sightings = FeatureSightings(sensor, _planner_cones(w),
                                 (0.0, w.layout.length_m, 0.0, w.layout.width_m))
    cloud = _Cloud()
    class_buf: list[tuple[float, float]] = []   # a rolling window of raw readings for the diagnostic classifier

    tracker = TrackingLocalizer(beam_half_deg=match_beam_half_deg(w.sen.kind),
                                known_cones=known_cones, cone_radius=_known_cone_radius(w))
    T = (0.0, 0.0, 0.0)

    frames = []
    done = False
    step = 0
    while not done:
        b_deg, r_cm = w.beam_reading()
        T = track_step(tracker, T, (b_deg, r_cm), (x, y, yaw), step)
        px, py, pyaw = apply_T(x, y, yaw, T)
        cone_map.feed(b_deg, r_cm, px, py, pyaw)
        world_map.feed(b_deg, r_cm, px, py, pyaw)
        fitted_map.fit(world_map.confirmed_points())
        sightings.feed(b_deg, r_cm, px, py, pyaw)

        # The diagnostic cloud of wall and cone calls, in the TRUE room frame (for the viewer only).
        # Store the direction in the TRUE room frame (the raw direction from the robot, plus the true
        # heading AT THE MOMENT OF THE READING), not the raw direction from the robot. This is the same fix as in
        # perception.ConeMap.feed. A turning robot would otherwise bend the shape test for a window of
        # readings stored by raw direction.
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
                # Sometimes the shape test in classify_scan reads the sudden jump in distance at
                # a corner of the room as a bulge (cone-shaped). ConeMap.seed() already refuses to
                # trust these calls (see its checks on distance from the walls and on snapping to
                # known cones), so the diagnostic cloud should not show a confident wrong colour
                # for the same point either. We change it to "unknown" instead of calling it "wall".
                # We do not actually know that it is a wall. We only know that "cone" is not believable here.
                label = "unknown"
            if r_cm < BEAM_MAX_M * 100.0 - 0.5:
                cloud.add(wx, wy, label, step)

        cap = speed_cap_from_conf(tracker.conf)
        seen_cones, seen_walls = sightings.counts()
        act = np.asarray(nav.action(px, py, pyaw,
                                    cones=fitted_map.cones(), walls=fitted_map.walls(),
                                    beam=(b_deg, r_cm), speed_cap=cap,
                                    seen_cones=seen_cones, seen_walls=seen_walls), np.float32)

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
            # a snapshot on every step. It is cheap (a couple of dozen entries), and it is what
            # lets the fade-in be seen building up during playback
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
        "cones": [[float(x), float(y), float(r)] for x, y, r in zip(w._ccx, w._ccy, w._cr)],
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
    ap.add_argument("--episodes", type=_positive_int, default=4)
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
