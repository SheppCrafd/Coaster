"""range_sim.py -- plays simulated runs in the RANGE 3D view, as if the robot were driving.

    .venv-rl/Scripts/python.exe sim/rl/range_sim.py --sensor lidar
    .venv-rl/Scripts/python.exe sim/rl/range_sim.py --sensor ultrasonic --seed 700123

Then open http://localhost:8080/3d. Each run is the SAME program that eval.py scores (view_web.episode),
played back at real speed: the robot model where it THINKS it is, its beams, the cones it has
mapped (rings), and a faint outline where it REALLY is (only the sim knows that).
"""
from __future__ import annotations

import argparse
import math
import multiprocessing as mp
import os
import queue
import random
import sys
import threading
import time
import webbrowser
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))
REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from view_web import episode                                   # noqa: E402
from env import AvoidEnv                                       # noqa: E402
from world2d import V_MAX, W_MAX                               # noqa: E402
from src.robot.range_view import RangeView                     # noqa: E402
from src.robot.sensors import BIG_CM                           # noqa: E402


def _work(sim_name: str, seed: int, course: str, out) -> None:
    """Works out one run in its own process, so a button press can stop it at once."""
    from world2d import World
    seen = []                                   # every reading, including the start-up scans
    plain = World.beam_reading

    def recording(self):
        b, r = plain(self)
        seen.append((self.t, b, r, self.x, self.y, self.yaw))
        return b, r
    World.beam_reading = recording
    from localize import SpinLocalizer
    maps = []                                   # (time, start-up map placed by that solve's best guess)
    plain_solve = SpinLocalizer.solve

    def solving(self):
        guess = plain_solve(self)
        if guess is not None and seen and type(self) is SpinLocalizer:
            maps.append((seen[-1][0], self.room_points(guess[:3])))
        return guess
    SpinLocalizer.solve = solving
    scene, frames, outcome, _cloud = episode(sim_name, seed, course=course)
    t_drive = frames[0]["t"] if frames else float("inf")
    startup = [s for s in seen if s[0] < t_drive - 1e-9]
    out.put(((startup, maps), frames, outcome))


class Job:
    """One run being worked out in its own process. A NEW EVAL click takes the one that is ready."""

    def __init__(self, sensor: str, seed: int, course: str):
        self.sensor, self.seed, self.result = sensor, seed, None
        self.q = mp.Queue()
        sim_name = "sonar" if sensor == "ultrasonic" else "lidar"
        self.proc = mp.Process(target=_work, args=(sim_name, seed, course, self.q), daemon=True)
        self.proc.start()

    def ready(self):
        if self.result is None:
            try:
                self.result = self.q.get_nowait()
            except queue.Empty:
                if not self.proc.is_alive() and self.q.empty():
                    raise RuntimeError("the sim run stopped without an answer")
        return self.result

    def stop(self) -> None:
        if self.proc.is_alive():
            self.proc.terminate()
        self.proc.join(timeout=2.0)


def interrupted(view: RangeView) -> bool:
    """The page pressed a button (another sensor, NEW EVAL or REPLAY)."""
    return view.requested != view.sensor_name or view.command is not None


def play_startup(view: RangeView, startup: list, label: str, speed: float) -> bool:
    """The start-up scans, at real speed, drawn from the robot's true spot (it does not know it yet)."""
    startup, maps = startup
    if not startup:
        return True
    view.status(f"{label} · finding its position")
    t_start, sim_t0 = time.monotonic(), startup[0][0]
    maps = list(maps)
    for t, b, r, x, y, yaw in startup:
        while maps and maps[0][0] <= t:                  # a new solve: the map moves to its new guess
            view.world_map(maps.pop(0)[1])
        if interrupted(view):
            return False
        wait = (t - sim_t0) / speed - (time.monotonic() - t_start)
        if wait > 0:
            time.sleep(wait)
        view.truth(x, y, yaw)
        view.beam(b, r, at=(x, y, yaw))
    return True


def play(view: RangeView, frames: list, label: str, speed: float) -> bool:
    """Plays one run at real speed. Returns False if a button on the page cut it short."""
    view.status(f"{label} · driving")
    t_start, sim_t0 = time.monotonic(), frames[0]["t"] if frames else 0.0
    for f in frames:
        if interrupted(view):
            return False
        wait = (f["t"] - sim_t0) / speed - (time.monotonic() - t_start)
        if wait > 0:
            time.sleep(wait)
        b = math.degrees(f["beam_ang"] - f["yaw"])
        view.pose(f["px"], f["py"], f["pyaw"], f["conf"])
        view.beam((b + 180.0) % 360.0 - 180.0, f["beam_rng"] * 100.0 if f["beam_valid"] else BIG_CM)
        view.truth(f["x"], f["y"], f["yaw"])
        view.drive((f["cmd_v"] * 0.5 + 0.5) * V_MAX, f["cmd_w"] * W_MAX)
        view.cones_seen([(c[0], c[1]) for c in f["cone_map"]])
        if f.get("plan"):
            view.plan(f["plan"])
    return True


def set_up(view: RangeView, sensor: str, seed: int, course: str):
    """Shows the course and the robot at its start spot. Returns the start spot."""
    view.clear()
    sim_name = "sonar" if sensor == "ultrasonic" else "lidar"     # the sim's name for it
    env = AvoidEnv(sim_name, pinned=False, course_mode=course, localize_on_reset=False)
    env.reset(seed=seed)                        # the same course and start spot that episode() will use
    w = env.world
    view.arena((w.layout.length_m, w.layout.width_m), [(c.x, c.y) for c in w.layout.cones],
               w.layout.cones[0].radius if w.layout.cones else 0.0508, (w.goal_x, w.goal_y, w.goal_r))
    view.truth(w.x, w.y, w.yaw)
    return sim_name, (w.x, w.y, w.yaw)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--sensor", choices=["lidar", "ultrasonic"], default="lidar")
    ap.add_argument("--seed", type=int, default=10000, help="the first run's course; NEW EVAL picks a fresh one")
    ap.add_argument("--course", choices=["hero", "random", "heldout", "mini"], default="hero")   # hero: the designated start spot
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed (2 = twice as fast)")
    ap.add_argument("--port", type=int, default=8080)
    args = ap.parse_args()

    view = RangeView(args.sensor)
    view.can_switch = True
    view.status("sim · working out the first run")
    view.serve(args.port)
    threading.Timer(1.0, webbrowser.open, (f"http://localhost:{args.port}/3d",)).start()
    fresh = lambda: random.randrange(100_000, 1_000_000)
    job, spare, last, n = Job(view.sensor_name, args.seed, args.course), None, None, 0
    try:
        while True:
            if view.requested != view.sensor_name:      # LIDAR / ULTRASONIC: start over with that sensor
                view.sensor_name = view.requested
                view.max_range_cm = 1200.0 if view.sensor_name == "lidar" else 400.0
                for j in (job, spare):
                    if j is not None:
                        j.stop()
                job, spare, last = Job(view.sensor_name, fresh(), args.course), None, None
            cmd, view.command = view.command, None
            if cmd == "new":                            # take the run worked out in the background, if ready
                if job is not None and last is None:
                    job.stop()
                job, spare, last = (spare or Job(view.sensor_name, fresh(), args.course)), None, None
            if last is None:                            # show the course and wait for this run's answer
                n += 1
                start = set_up(view, job.sensor, job.seed, args.course)[1]
                label = f"sim {job.sensor} run {n} · seed {job.seed}"
                view.status(f"{label} · working it out")
                while job.ready() is None and not interrupted(view):
                    time.sleep(0.05)
                if job.ready() is None:
                    n -= 1
                    continue
                startup, frames, outcome = job.result
                print(f"{label}: {outcome} ({len(startup)} start-up readings, {len(frames)} steps)")
                last = (job.sensor, job.seed, start, frames, outcome, label, startup)
                spare = Job(view.sensor_name, fresh(), args.course)   # the next one, while this one plays
            elif cmd == "replay" or cmd is None:        # REPLAY: the same run again
                view.clear()
                view.truth(*last[2])
            if not play_startup(view, last[6], last[5], args.speed):
                continue
            if not play(view, last[3], last[5], args.speed):
                continue
            view.status(f"{last[5]} · {last[4].replace('_', ' ')} · new eval or replay")
            while not interrupted(view):
                time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        view.close()


if __name__ == "__main__":
    main()
