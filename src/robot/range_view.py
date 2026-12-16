"""RANGE 3D: a live 3D view of the robot, in a browser, while it runs.

It draws the arena (paper walls, the printed wall corners, the 14 cones, the target), the
robot where it THINKS it is, every recent reading as a beam, remembered sensor dots, and a
translucent fitted-map ghost (wall lines and cone circles) in that believed room frame. Two
programs feed it:

    hardware/smoke-tests/radar.py      the sensor test (the robot stands still)
    python -m src.robot.run_trial ... --view    a real run, while the robot drives

Then open http://<the Pi's address>:8080/3d on a device on the same network. Everything the
page needs is served from the Pi (three.js is in src/robot/range3d/vendor), so it works with no
internet. The page asks for /state about 10 times a second.

Only the standard library is used here, so it runs on the Pi as it is.
"""
from __future__ import annotations

import hmac
import json
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from . import course, sensors

HERE = Path(__file__).resolve().parent
STATIC = HERE / "range3d"
REPO = HERE.parents[1]
STL = REPO / "hardware" / "stl"
BEAM_KEEP_S = {"lidar": 1.0, "ultrasonic": 2.0}   # how long a reading stays on screen (it fades out)
DEMO_ROOM_M = 6.0                 # the demo view's floor grid: 6 x 6 m, the robot in the middle
WALL_H_M = 0.30                   # the paper walls' height (change it to your paper's width)

# Where the sensors sit on the robot (hardware/params.py), in metres from the middle of the driven axle
SPIN_AXIS_X_M = 0.0835
SENSOR_PLANE_M = 0.101
SONAR_ARM_M = 0.0483
ROOF_BOX_M = (-0.0735, 0.024, 0.0478)   # the raised rear roof: x from, x to, half width (hardware/params.py)

FILES = {   # the only paths served, so nothing else on the Pi can be read through this page
    "/3d": (STATIC / "index.html", "text/html; charset=utf-8"),
    "/range3d/robot.glb": (STATIC / "robot.glb", "model/gltf-binary"),
    "/range3d/vendor/three.module.min.js": (STATIC / "vendor/three.module.min.js", "text/javascript"),
    "/range3d/vendor/jsm/loaders/GLTFLoader.js": (STATIC / "vendor/jsm/loaders/GLTFLoader.js", "text/javascript"),
    "/range3d/vendor/jsm/loaders/STLLoader.js": (STATIC / "vendor/jsm/loaders/STLLoader.js", "text/javascript"),
    "/range3d/vendor/jsm/controls/OrbitControls.js": (STATIC / "vendor/jsm/controls/OrbitControls.js", "text/javascript"),
    "/range3d/vendor/jsm/utils/BufferGeometryUtils.js": (STATIC / "vendor/jsm/utils/BufferGeometryUtils.js", "text/javascript"),
    "/range3d/cone.stl": (STL / "cone.stl", "model/stl"),
    "/range3d/wall_corner.stl": (STL / "wall_corner.stl", "model/stl"),
}


class RangeView:
    """Holds what the page shows. Feed it with beam() and pose(); it is safe to call from any thread."""

    def __init__(self, sensor_name: str, max_range_cm: float | None = None, course_spec=None, demo: bool = False):
        self.sensor_name = sensor_name
        self.demo = demo                  # the judges' view (src/robot/demo_view.py): no course, just the robot and what it sees
        self.max_range_cm = max_range_cm or (1200.0 if sensor_name == "lidar" else 400.0)
        self.course_spec = course_spec or course.STANDARD_COURSE
        self._lock = threading.Lock()
        self._beams: deque = deque(maxlen=400)
        self._pose = None
        self._cmd = None
        self._cones_seen = []
        self._map_dots = []
        self._ghost_walls = []
        self._ghost_cones = []
        self._status = "starting"
        self._arena = None                # a different arena (the sim's random courses)
        self._arena_id = 0
        self._truth = None                # the TRUE pose, known only in the sim
        self._server = None
        self.can_switch = False           # the sim lets the page switch sensors; the robot cannot
        self.requested = sensor_name
        self.command = None               # "new" or "replay", from the sim's buttons
        self.drivable = False             # demo_view --drive: the page sends the held W/A/S/D keys
        self.keys = ""                    # the keys held right now, e.g. "wa"
        self.keys_at = 0.0                # when the page last sent them (time.monotonic)
        self.drive_token = ""             # a random secret, in the printed link; /key needs it

    # ---- what the programs call ---- #
    def beam(self, bearing_deg: float, distance_cm: float, at=None) -> None:
        """One reading. `at` is (x, y, yaw) to draw it from; by default, the robot's believed position."""
        with self._lock:
            p = at if at is not None else (self._pose[:3] if self._pose is not None else None)
            self._beams.append((float(bearing_deg), float(distance_cm), time.monotonic(), p))

    def pose(self, x: float, y: float, yaw: float, conf: float | None = None) -> None:
        with self._lock:
            self._pose = (float(x), float(y), float(yaw), None if conf is None else float(conf), time.monotonic())

    def drive(self, v: float, w: float) -> None:
        with self._lock:
            self._cmd = (float(v), float(w))

    def cones_seen(self, cones) -> None:
        """The cones the robot has mapped for itself, as (x, y) pairs."""
        with self._lock:
            self._cones_seen = [(float(c[0]), float(c[1])) for c in cones]

    def world_map(self, dots) -> None:
        """Persistent IMU/odometry-referenced raw range dots, as (x, y, redraw_hits)."""
        with self._lock:
            self._map_dots = [(float(x), float(y), int(h)) for x, y, h in dots]

    def fitted_map(self, walls, cones) -> None:
        """The robot's translucent fitted-map overlay: wall lines and equal-radius cones."""
        with self._lock:
            self._ghost_walls = [tuple(float(v) for v in wall) for wall in walls]
            self._ghost_cones = [tuple(float(v) for v in cone) for cone in cones]

    def plan(self, plan) -> None:
        """The planner's grid, route and carrot (navigator.Navigator.plan_view()), or None."""
        with self._lock:
            self._plan = plan

    def arena(self, room, cones, cone_radius, goal) -> None:
        """Draw a different arena: room (L, W), cones [(x, y)], goal (x, y, r). The sim uses this."""
        with self._lock:
            self._arena = ([float(room[0]), float(room[1])], [[float(c[0]), float(c[1])] for c in cones],
                           float(cone_radius), [float(g) for g in goal])
            self._arena_id += 1

    def truth(self, x: float, y: float, yaw: float) -> None:
        """Where the robot really is (the sim knows this; the real robot never does)."""
        with self._lock:
            self._truth = (float(x), float(y), float(yaw))

    def clear(self) -> None:
        """Forget the readings and positions (a new run, or the other sensor)."""
        with self._lock:
            self._beams.clear()
            self._pose = self._truth = self._cmd = None
            self._cones_seen = []
            self._map_dots = []
            self._ghost_walls = []
            self._ghost_cones = []
            self._plan = None

    def status(self, text: str) -> None:
        with self._lock:
            self._status = str(text)

    # ---- what the page reads ---- #
    def state(self) -> dict:
        now = time.monotonic()
        with self._lock:
            keep = BEAM_KEEP_S.get(self.sensor_name, 2.0)
            beams = [bm for bm in self._beams if now - bm[2] <= keep]
            pose, cmd, seen, dots, ghost_walls, ghost_cones, status = (
                self._pose, self._cmd, list(self._cones_seen), list(self._map_dots),
                list(self._ghost_walls), list(self._ghost_cones), self._status)
            arena, arena_id, truth = self._arena, self._arena_id, self._truth
            plan = getattr(self, "_plan", None)
        out = {
            "sensor": self.sensor_name,
            "max_range_m": self.max_range_cm / 100.0,
            "room": [DEMO_ROOM_M, DEMO_ROOM_M] if self.demo else [self.course_spec.length_m, self.course_spec.width_m],
            "demo": self.demo,
            "drive": self.drivable,
            "wall_h": WALL_H_M,
            "cones": [list(c) for c in self.course_spec.cones_xy],
            "cone_radius": self.course_spec.cone_radius_m,
            "goal": [*self.course_spec.goal_xy, self.course_spec.goal_radius_m],
            "spin_axis_x": SPIN_AXIS_X_M,
            "plane_z": SENSOR_PLANE_M,
            "arm": SONAR_ARM_M if self.sensor_name == "ultrasonic" else 0.0,
            "roof": ROOF_BOX_M,
            "blind_half_deg": sensors.FOV_BLIND_HALF_DEG,       # the shared field of view (both sensors)
            "blind_center_deg": sensors.FOV_BLIND_CENTER_DEG,
            "beams": [[round(b, 1), (round(d / 100.0, 3) if d < sensors.BIG_CM else None), round(now - t, 2)]
                      + ([round(p[0], 3), round(p[1], 3), round(p[2], 4)] if p else [])
                      for b, d, t, p in beams],
            "pose": None,
            "cmd": cmd,
            "cones_seen": seen,
            "map_dots": dots,
            "ghost_map": {"walls": [list(w) for w in ghost_walls],
                          "cones": [list(c) for c in ghost_cones]},
            "status": status,
            "arena_id": arena_id,
            "can_switch": self.can_switch,
            "truth": truth,
            "plan": plan,
        }
        if arena is not None:
            out["room"], out["cones"], out["cone_radius"], out["goal"] = arena
        if pose is not None:
            x, y, yaw, conf, at = pose
            out["pose"] = {"x": x, "y": y, "yaw": yaw, "conf": conf, "age_s": round(now - at, 1)}
        return out

    def respond(self, path: str):
        """(content type, body) for a path this view serves, or None."""
        path, _, query = path.partition("?")
        if path == "/mode" and self.can_switch:
            want = query.removeprefix("sensor=")
            if want in ("lidar", "ultrasonic"):
                self.requested = want
                return "text/plain", b"ok"
            return None
        if path == "/cmd" and self.can_switch:
            want = query.removeprefix("do=")
            if want in ("new", "replay"):
                self.command = want
                return "text/plain", b"ok"
            return None
        if path == "/key" and self.drivable:
            q = dict(part.partition("=")[::2] for part in query.split("&"))
            if not self.drive_token or not hmac.compare_digest(q.get("t", ""), self.drive_token):
                return None                       # only the page opened from the link the Pi printed can drive
            self.keys = "".join(c for c in q.get("k", "") if c in "wasd")
            self.keys_at = time.monotonic()
            return "text/plain", b"ok"
        if path == "/state":
            return "application/json", json.dumps(self.state()).encode()
        if path in FILES:
            f, ctype = FILES[path]
            return ctype, f.read_bytes()
        return None

    # ---- its own server (for a real run; radar.py serves it through its own server) ---- #
    def serve(self, port: int = 8080) -> None:
        view = self

        class H(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path in ("/", ""):
                    self.send_response(302)
                    self.send_header("Location", "/3d")
                    self.end_headers()
                    return
                send(self, view.respond(self.path))

            def log_message(self, *_a):
                pass

        self._server = ThreadingHTTPServer(("0.0.0.0", port), H)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        print(f"RANGE 3D: open http://<this Pi's address>:{port}/3d")

    def close(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()


def send(handler: BaseHTTPRequestHandler, found) -> None:
    if found is None:
        handler.send_error(404)
        return
    ctype, body = found
    handler.send_response(200)
    handler.send_header("Content-Type", ctype)
    handler.send_header("Cache-Control", "max-age=3600" if ctype == "text/javascript" else "no-store")   # the page and model always fresh
    handler.send_header("Content-Length", str(len(body)))
    handler.end_headers()
    handler.wfile.write(body)
