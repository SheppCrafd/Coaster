"""
train_view.py  --  optional live web dashboard for `train.py --view`.

No window, no pygame. Training writes a small JSON snapshot of every env a couple
times a second; a static HTML page (served from a background thread) polls it and
draws a 4x4 grid of mini radar-scopes plus the training curve. Overhead is a
sub-millisecond json.dump every ~0.4 s -- it does not compete with training and
nothing here can block or freeze the training loop.

    python sim/rl/train.py ... --view      ->  opens http://127.0.0.1:<port>/live.html
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
import webbrowser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from world2d import BEAM_MAX_M, ROBOT_HALF_L, ROBOT_HALF_W


def _jsonable(o):
    if isinstance(o, np.floating):
        return round(float(o), 5)
    if isinstance(o, (np.integer, np.bool_)):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError(f"{type(o).__name__} not serialisable")

HERE = Path(__file__).parent
TEMPLATE = HERE / "live_template.html"
WRITE_HZ = 8.0           # snapshot rate. Lower and the 450 deg/s beam jumps ~180 deg
                         #   between frames -> looks like the whole scope spins.
TRAIL_MAX = 48
DISPLAY_ENVS = 12        # how many env thumbnails the dashboard renders (training uses all of them)


class _Server(ThreadingHTTPServer):
    allow_reuse_address = False       # so two --view sessions can't both grab one port
    daemon_threads = True


def _make_handler(get_json, page_name):
    """Serves the session's own HTML off disk and /live.json from memory (no file
    => no Windows rename-vs-reader race)."""
    class H(SimpleHTTPRequestHandler):
        def __init__(self, *a, **k):
            super().__init__(*a, directory=str(HERE), **k)

        def log_message(self, *a, **k):
            pass

        def do_GET(self):
            if self.path.split("?", 1)[0] == "/live.json":
                body = get_json()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            super().do_GET()
    return H


class TrainView:
    """No-op unless enabled. Never raises into the training loop."""

    def __init__(self, enabled: bool, sensor: str, hidden: int):
        self.ok = False
        self.closed = False
        if not enabled:
            return
        self.sensor = "ultrasonic" if sensor in ("sonar", "ultrasonic") else "lidar"
        self.hidden = hidden
        self.sid = f"{self.sensor}-{os.getpid()}"          # unique per training process
        self._page = HERE / f"live-{self.sid}.html"
        self.trails: list[list] = []
        self.beams: list[list] = []
        self._prev_n: list[int] = []          # per-env step counter, to spot a reset
        self._eps: list[int] = []
        self._last_write = 0.0
        self._t0 = time.time()
        self._srv = None
        self._latest = json.dumps({"step": 0, "envs": [], "hidden": hidden, "sid": self.sid,
                                   "sensor": self.sensor, "beam_max": BEAM_MAX_M}).encode()
        try:
            scene_js = (HERE / "range_scene.js").read_text(encoding="utf-8")
            page = TEMPLATE.read_text(encoding="utf-8").replace("/*__RANGE_SCENE_JS__*/", scene_js)
            self._page.write_text(page, encoding="utf-8")
            port = self._serve()
            url = f"http://127.0.0.1:{port}/{self._page.name}"
            print(f"[view] {self.sid} dashboard -> {url}")
            try:
                webbrowser.open_new_tab(url)
            except Exception:
                pass
            self.ok = True
        except Exception as e:                       # pragma: no cover
            print(f"[view] disabled ({e})")

    # -- server ------------------------------------------------------- #
    def _serve(self) -> int:
        handler = _make_handler(lambda: self._latest, self._page.name)
        self._srv = _Server(("127.0.0.1", 0), handler)   # port 0 -> OS picks a guaranteed-free one
        threading.Thread(target=self._srv.serve_forever, daemon=True).start()
        return self._srv.server_address[1]

    def _set_json(self, obj: dict) -> None:
        self._latest = json.dumps(obj, separators=(",", ":"), default=_jsonable).encode()

    # -- called from the PPO rollout loop (every env-step; cheap + throttled) - #
    def tick(self, envs, obs_batch, stats: dict) -> None:
        if not self.ok or self.closed:
            return
        n = len(envs)
        if len(self.trails) != n:
            self.trails = [[] for _ in range(n)]
            self.beams = [[] for _ in range(n)]
            self._prev_n = [-1] * n
            self._eps = [0] * n

        for i, e in enumerate(envs):                 # trail + beam history, fresh every step
            w = e.world
            # detect a reset by the env's step counter going back to ~0 (a freed
            # World's address gets reused, so id(world) was unreliable)
            if e._n <= self._prev_n[i]:
                self.trails[i] = []
                self.beams[i] = []
                self._eps[i] += 1
            self._prev_n[i] = e._n
            o = obs_batch[i]
            b_deg = float(o[0]) * 180.0
            sox, soy = w._scan_origin(b_deg)          # true-frame scan origin THIS step
            self.trails[i].append((round(float(w.x), 4), round(float(w.y), 4)))
            self.beams[i].append((round(float(sox), 4), round(float(soy), 4),
                                  round(float(w.yaw) + math.radians(b_deg), 4),
                                  round(float(o[1]) * BEAM_MAX_M, 3), bool(o[2] > 0.5)))
            del self.trails[i][:-TRAIL_MAX]
            del self.beams[i][:-40]

        now = time.time()
        if now - self._last_write < 1.0 / WRITE_HZ:
            return
        self._last_write = now

        mr = 4.0 if self.sensor == "ultrasonic" else 12.0
        snap = []
        for i, e in enumerate(envs[:DISPLAY_ENVS]):   # dashboard shows a subset; training uses all
            w = e.world
            o = obs_batch[i]
            b_deg = float(o[0]) * 180.0
            sx, sy = w._scan_origin(b_deg)
            b_ang = float(w.yaw) + math.radians(b_deg)
            b_rng = float(o[1]) * BEAM_MAX_M
            b_val = bool(o[2] > 0.5)
            truth = min(float(w._cast_cone(sx, sy, b_deg, w.sen.beam_half_deg)), BEAM_MAX_M)
            # SAME { scene, frame } shape rollout.scene()/step_frame() produce, so
            # range_scene.js draws the live dashboard and the trace player identically
            snap.append({
                "ep": self._eps[i],
                "scene": {
                    "bounds": [0.0, round(float(w.bounds[1]), 4), 0.0, round(float(w.bounds[3]), 4)],
                    "walls": {k: (None if v is None else round(float(v), 4))
                              for k, v in (w.wall_setback or {}).items()},
                    "goal": [round(float(w.goal_x), 4), round(float(w.goal_y), 4), round(float(w.goal_r), 4)],
                    "cones": [[round(float(x), 4), round(float(y), 4), round(float(r), 4)]
                              for x, y, r in zip(w._ccx, w._ccy, w._cr)],
                    "robot_half_l": ROBOT_HALF_L, "robot_half_w": ROBOT_HALF_W,
                    "max_range_m": mr, "beam_max_m": BEAM_MAX_M,
                    "dr": {"beam_half_deg": round(float(w.sen.beam_half_deg), 2)},
                },
                "frame": {
                    "x": round(float(w.x), 4), "y": round(float(w.y), 4), "yaw": round(float(w.yaw), 4),
                    "ox": round(float(w.ox), 4), "oy": round(float(w.oy), 4), "oyaw": round(float(w.oyaw), 4),
                    "scan": [round(float(sx), 4), round(float(sy), 4)],
                    "beam_ang": round(b_ang, 4), "beam_rng": round(b_rng, 3), "beam_valid": b_val,
                    "truth_rng": round(truth, 3),
                    "cloud": [[round(float(px), 3), round(float(py), 3)] for px, py in e._omap_true.points()],
                    "hit": [round(float(sx) + b_rng * math.cos(b_ang), 4),
                            round(float(sy) + b_rng * math.sin(b_ang), 4)],
                    "hold": int(w.hold_steps),
                },
                "beams": list(self.beams[i]),
                "trail": list(self.trails[i]),
                "hold_req": int(e._hold_req),
                "t": round(float(w.t), 1),
            })
        self._set_json({
            "step": int(stats.get("step", 0)),
            "mret": float(stats.get("mret", 0.0)),
            "msuc": float(stats.get("msuc", 0.0)),
            "cur": float(stats.get("cur", 1.0)),
            "lr": float(stats.get("lr", 0.0)),
            "sps": float(stats.get("sps", 0.0)),
            "suc_series": [round(v, 4) for v in (stats.get("suc_hist") or [])],
            "hidden": self.hidden, "sensor": self.sensor, "sid": self.sid,
            "n_envs": len(envs), "beam_max": BEAM_MAX_M, "max_range": mr,
            "rhl": ROBOT_HALF_L, "rhw": ROBOT_HALF_W,
            "elapsed": round(time.time() - self._t0, 1),
            "envs": snap,
        })

    def pump(self) -> None:                          # kept for call-site compat; nothing to do
        return

    def close(self) -> None:
        if self._srv is not None:
            try:
                self._srv.shutdown()
            except Exception:
                pass
        try:
            self._page.unlink(missing_ok=True)
        except Exception:
            pass
        self.closed = True
