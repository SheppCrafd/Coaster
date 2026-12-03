#!/usr/bin/env python3
"""Serve a live, zoomable radar view for either robot distance sensor, plus a map of the
room showing where the robot thinks it is.

The map uses the robot's own position finder (localize.SpinLocalizer, the same one the
robot runs at start-up), fed by the same 50-times-a-second reading stream. So if the map is
right here, start-up position finding works on this sensor. The robot must stand still: the
finder assumes it does not move while it collects a window of readings (about 1.6 s), and
it starts a fresh window after each answer, so if you pick the robot up and put it down
somewhere else, the map catches up within a few seconds."""

from __future__ import annotations

import argparse
import json
import logging
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from robot import course, sensors
from robot.logging_config import add_logging_arguments, configure_logging
from robot.range_view import RangeView, send
from robot.localize import SpinLocalizer, SPIN_SECONDS, STARTUP_CONF_MIN, STARTUP_MAX_WINDOWS

LIDAR_FRESHNESS_S = 0.25
# A point stays on the ultrasonic radar for 1.5 turns of the head, so it is always
# refreshed before it disappears, even when the servo runs a little slow.
SONAR_FRESHNESS_S = 1.5 / sensors.SONAR_SPIN_HZ
STREAM_DT_S = 0.02          # the robot's controller reads the stream 50 times a second; so does this
PI_IPV4_ADDRESS = "10.0.0.177"
LOG = logging.getLogger("robot.radar")


def format_cloud(cloud, now: float, freshness_s: float, no_echo_cm: float, arcs: bool = False):
    points = []
    for angle in range(-180, 180):
        reading = cloud.get(angle)
        valid = (
            reading is not None
            and now - reading[1] < freshness_s
            and reading[0] < no_echo_cm
        )
        points.append({
            "angle": angle,
            "distance": reading[0] if valid else None,
            "valid": valid,
        })
    if arcs:
        # The ultrasonic draws each reflector as an arc of equal distances. Keep only the middle
        # of each arc, which is where the echo really came from (sonar_model.arc_centres), so a
        # wall shows as a straight line of points instead of a curve.
        from robot import sonar_model
        live = [p for p in points if p["valid"]]
        keep = {live[k]["angle"] for k, _b, _d in sonar_model.arc_centres(
            [p["angle"] for p in live], [p["distance"] / 100.0 for p in live])}
        for p in live:
            if p["angle"] not in keep:
                p.update(valid=False, distance=None, arc=True)
    return points


class Radar:
    def __init__(self, sensor_name: str):
        self.sensor_name = sensor_name
        self.max_range_cm = 1200 if sensor_name == "lidar" else 400
        self.freshness_s = (
            LIDAR_FRESHNESS_S if sensor_name == "lidar" else SONAR_FRESHNESS_S
        )
        self.no_echo_cm = sensors.BIG_CM
        self._lock = threading.Lock()
        self._cloud = {}
        self._last_ping_at = None
        self._last_sonar_sample = None
        self._last_sonar_sample_at = None
        self._stopping = threading.Event()
        self._thread = None
        self._loc_thread = None
        self._stream = []                   # (bearing, distance) readings waiting for the position finder
        self._pose = None                   # the last answer, see get_pose()
        self.view = RangeView(sensor_name)  # the 3D view at /3d
        self.view.status("sensor test · standing still")
        self._windows = 0

        if sensor_name == "lidar":
            # The robot's own LiDAR wrapper, so the forward offset is the one in sensors.py
            # (set by calibration), never a second copy here.
            self.sensor = sensors.LidarSensor()
            self.device = self.sensor._dev
        else:
            self.sensor = self.device = sensors.UltrasonicSensor()

    def _read_sonar_sample(self):
        latest_reading = getattr(self.device, "latest_reading", None)
        if latest_reading is not None:
            return latest_reading()

        angle, distance = self.device.read_stream()
        sample = (angle, distance)
        if sample != self._last_sonar_sample:
            self._last_sonar_sample = sample
            self._last_sonar_sample_at = time.monotonic()
        return angle, distance, self._last_sonar_sample_at

    def start(self) -> None:
        self._thread = threading.Thread(target=self._scan_loop, daemon=True)
        self._thread.start()
        self._loc_thread = threading.Thread(target=self._locate_loop, daemon=True)
        self._loc_thread.start()

    def _read_stream(self, last_at: float) -> float:
        """One reading of the robot's 50-times-a-second stream, saved for the position
        finder. Returns the time of this reading."""
        now = time.monotonic()
        dt = min(max(now - last_at, 0.01), 0.05)
        bearing, distance = self.sensor.read_stream(dt)
        with self._lock:
            self._stream.append((bearing, distance))
        view = getattr(self, "view", None)
        if view is not None:
            view.beam(bearing, distance)
        return now

    def _scan_loop(self) -> None:
        last_stream_at = time.monotonic() - 1.0          # take the first reading straight away
        while not self._stopping.is_set():
            try:
                if self.sensor_name == "lidar":
                    # read_stream also reads the serial port, so this keeps the radar fed too
                    last_stream_at = self._read_stream(last_stream_at)
                    self._stopping.wait(max(0.0, last_stream_at + STREAM_DT_S - time.monotonic()))
                else:
                    if time.monotonic() - last_stream_at >= STREAM_DT_S:
                        last_stream_at = self._read_stream(last_stream_at)
                    angle, distance, sampled_at = self._read_sonar_sample()
                    if sampled_at != self._last_ping_at:
                        key = (int(round(angle)) + 180) % 360 - 180
                        with self._lock:
                            self._cloud[key] = (distance, sampled_at)
                        self._last_ping_at = sampled_at
                    self._stopping.wait(0.005)
            except Exception as error:
                LOG.exception("radar sensor error | sensor=%s", self.sensor_name)
                print(f"{self.sensor_name} radar sensor error: {error}")
                self._stopping.wait(0.1)

    def get_data(self):
        now = time.monotonic()
        if self.sensor_name == "lidar":
            cloud = {}
            for angle in range(-180, 180):
                distance = self.device.sample(
                    angle, window=0, max_age_s=self.freshness_s
                )
                if distance < self.no_echo_cm:
                    cloud[angle] = (distance, now)
        else:
            with self._lock:
                cloud = dict(self._cloud)

        return format_cloud(cloud, now, self.freshness_s, self.no_echo_cm,
                            arcs=self.sensor_name == "ultrasonic")

    # -- where the robot thinks it is ---------------------------------------- #
    def new_localizer(self) -> SpinLocalizer:
        return SpinLocalizer(beam_half_deg=course.match_beam_half_deg(self.sensor_name))

    def locate_once(self, loc: SpinLocalizer, readings, best):
        """Adds one window of readings and solves, the same way the robot's start-up does
        (policy_runner._scan_from_here): keep adding windows from this spot until the
        answer is confident or STARTUP_MAX_WINDOWS is reached. Returns (best, finished)."""
        for bearing, distance in readings:
            loc.feed(bearing, distance, 0.0, 0.0, 0.0)
        self._windows += 1
        found = loc.solve()
        if found is not None and (best is None or found[3] > best[3]):
            best = found
        finished = ((best is not None and best[3] >= STARTUP_CONF_MIN)
                    or self._windows >= STARTUP_MAX_WINDOWS)
        if finished:
            with self._lock:
                self._pose = (best, len(readings), self._windows, time.monotonic())
                if best is not None and getattr(self, "view", None) is not None:
                    self.view.pose(*best)
            self._windows = 0
        return best, finished

    def _locate_loop(self) -> None:
        loc, best = self.new_localizer(), None
        with self._lock:
            self._stream.clear()
        while not self._stopping.wait(SPIN_SECONDS):
            with self._lock:
                readings, self._stream = self._stream, []
            try:
                best, finished = self.locate_once(loc, readings, best)
                if finished:
                    loc, best = self.new_localizer(), None
            except Exception as error:
                print(f"position finder error: {error}")
                loc, best, self._windows = self.new_localizer(), None, 0

    def get_pose(self) -> dict:
        """The room, the cones and the robot's last position answer, for the map panel."""
        with self._lock:
            pose = self._pose
        out = {
            "room": [course.COURSE_LEN_X, course.COURSE_WID_Y],
            "cones": [list(c) for c in course.CONES_XY],
            "cone_radius": course.CONE_RADIUS_M,
            "goal": [course.GOAL_XY[0], course.GOAL_XY[1], course.GOAL_RADIUS_M],
            "conf_min": STARTUP_CONF_MIN,
            "pose": None,
        }
        if pose is not None:
            best, n, windows, at = pose
            out["age_s"] = round(time.monotonic() - at, 1)
            out["windows"] = windows
            if best is not None:
                x, y, yaw, conf = best
                out["pose"] = {"x": x, "y": y, "yaw": yaw, "conf": conf}
        return out

    def close(self) -> None:
        self._stopping.set()
        for thread in (self._thread, self._loc_thread):
            if thread is not None:
                thread.join(timeout=1.0)
        self.sensor.close()


HTML = r"""
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__SENSOR_NAME__ Live Radar</title>
<style>
* { box-sizing: border-box; }
body {
    margin: 0;
    background: #101820;
    color: white;
    font-family: Consolas, monospace;
}
header {
    padding: 16px 22px;
    background: #172630;
    display: flex;
    justify-content: space-between;
    align-items: center;
}
h1 { margin: 0; font-size: 23px; }
#status { color: #00ff88; font-size: 14px; }
main {
    display: grid;
    grid-template-columns: minmax(300px, 1fr) 300px;
    gap: 15px;
    padding: 15px;
}
canvas {
    width: 100%;
    max-height: calc(100vh - 100px);
    aspect-ratio: 1;
    background: #101820;
    cursor: grab;
    touch-action: none;
}
canvas.dragging { cursor: grabbing; }
#room {
    aspect-ratio: 6.096 / 3.6576;
    max-height: none;
    cursor: default;
    margin-top: 6px;
}
#pose-text { color: #77909c; font-size: 12px; margin: 10px 0 2px; line-height: 1.6; }
.amber { color: #ffb000; }
.radar-controls {
    display: flex;
    align-items: center;
    gap: 10px;
    margin: 8px 0;
    color: #77909c;
    font-size: 12px;
}
.radar-controls button {
    border: 1px solid #29404b;
    border-radius: 5px;
    padding: 5px 9px;
    background: #172630;
    color: white;
    font-family: inherit;
    cursor: pointer;
}
.panel {
    background: #172630;
    padding: 14px;
    border-radius: 8px;
    min-height: 0;
}
.legend { margin: 12px 0; line-height: 2; }
.green { color: #00ff88; }
.red { color: #ff4444; }
#measurements {
    height: calc(100vh - 220px);
    overflow-y: auto;
    font-size: 12px;
}
.measurement {
    display: flex;
    justify-content: space-between;
    padding: 3px 0;
    border-bottom: 1px solid #253640;
}
@media(max-width: 800px) {
    main { grid-template-columns: 1fr; }
    #measurements { height: 300px; }
}
</style>
</head>
<body>
<header>
    <h1>__SENSOR_NAME__ / LIVE RADAR</h1>
    <div id="status">CONNECTING...</div>
</header>

<main>
    <div>
        <div class="radar-controls">
            <button id="reset-view" type="button">Reset view</button>
            <span id="zoom-label"></span>
            <span>Scroll to zoom · drag to rotate</span>
        </div>
        <canvas id="radar"></canvas>
        <h2>ROOM / WHERE IT THINKS IT IS · <a href="/3d" style="color:inherit">OPEN IN 3D</a></h2>
        <div id="pose-text">Collecting the first window of readings (keep the robot still)...</div>
        <canvas id="room"></canvas>
    </div>

    <section class="panel">
        <h2>MEASUREMENTS</h2>
        <div class="legend">
            <span class="green">● Green: valid return</span><br>
            <span class="red">● Red: no recent return</span>
        </div>
        <div id="count"></div>
        <hr>
        <div id="measurements"></div>
    </section>
</main>

<script>
const canvas = document.getElementById("radar");
const ctx = canvas.getContext("2d");
const MAX_RANGE = __MAX_RANGE__;
const MIN_VIEW_RANGE = Math.max(50, Math.round(MAX_RANGE / 4));
const MAX_VIEW_RANGE = MAX_RANGE * 2;
let viewRange = MAX_RANGE;
let rotationDeg = 0;
let dragging = false;
let dragX = 0;
let latestData = [];

function clamp(value, minimum, maximum) {
    return Math.min(maximum, Math.max(minimum, value));
}

function draw(data) {
    const rect = canvas.getBoundingClientRect();
    const size = Math.min(rect.width, rect.height);
    const dpr = window.devicePixelRatio || 1;

    canvas.width = size * dpr;
    canvas.height = size * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    const c = size / 2;
    const radius = size * 0.43;

    ctx.clearRect(0, 0, size, size);

    const ringStep = viewRange <= 400
        ? 50
        : viewRange <= 800
            ? 100
            : viewRange <= 1600
                ? 200
                : 400;

    for (let cm = ringStep; cm <= viewRange; cm += ringStep) {
        const r = radius * cm / viewRange;
        ctx.beginPath();
        ctx.arc(c, c, r, 0, Math.PI * 2);
        ctx.strokeStyle = "#29404b";
        ctx.lineWidth = 1;
        ctx.stroke();

        if (cm % (ringStep * 2) === 0) {
            ctx.fillStyle = "#77909c";
            ctx.font = "10px Consolas";
            ctx.fillText(cm + " cm", c + 4, c - r - 3);
        }
    }

    const directions = [
        [0, "FRONT"], [90, "LEFT"],
        [180, "BACK"], [-90, "RIGHT"]
    ];

    directions.forEach(([angle, label]) => {
        const a = (angle + rotationDeg) * Math.PI / 180;
        ctx.fillStyle = "white";
        ctx.font = "bold 12px Consolas";
        ctx.textAlign = "center";
        // Angles grow anticlockwise (+90 = the robot's left), seen from above, so the
        // left side is drawn on the left: x uses -sin.
        ctx.fillText(
            label,
            c - Math.sin(a) * (radius + 27),
            c - Math.cos(a) * (radius + 27)
        );
    });

    let valid = 0;

    data.forEach(point => {
        const a = (point.angle + rotationDeg) * Math.PI / 180;
        const distance = point.valid
            ? Math.min(point.distance, viewRange)
            : viewRange;
        const r = distance / viewRange * radius;
        const x = c - Math.sin(a) * r;
        const y = c - Math.cos(a) * r;

        ctx.beginPath();
        ctx.moveTo(c, c);
        ctx.lineTo(x, y);
        ctx.strokeStyle = point.valid ? "#00ff88" : "#ff3333";
        ctx.globalAlpha = point.valid ? 0.9 : 0.38;
        ctx.lineWidth = point.valid ? 1.5 : 0.7;
        ctx.stroke();
        ctx.globalAlpha = 1;

        if (point.valid) {
            valid++;
            ctx.beginPath();
            ctx.arc(x, y, 2, 0, Math.PI * 2);
            ctx.fillStyle = "#00ff88";
            ctx.fill();
        }
    });

    ctx.beginPath();
    ctx.arc(c, c, 5, 0, Math.PI * 2);
    ctx.fillStyle = "white";
    ctx.fill();

    document.getElementById("count").textContent =
        `VALID: ${valid}/360 | MISSING: ${360-valid}/360`;
}

async function update() {
    try {
        const response = await fetch("/data");
        if (!response.ok) {
            throw new Error(`Radar request failed: ${response.status}`);
        }
        const data = await response.json();
        latestData = data;
        draw(data);
        document.getElementById("status").textContent = "LIVE ●";

        const table = document.getElementById("measurements");
        table.innerHTML = data.map(point => `
            <div class="measurement ${point.valid ? 'green' : 'red'}">
                <span>${point.angle}°</span>
                <span>${point.valid ? point.distance.toFixed(1) + ' cm' : '---'}</span>
            </div>
        `).join("");
    } catch (error) {
        document.getElementById("status").textContent = "CONNECTION LOST";
    }
}

// ---- the room map: walls, cones, target circle, and the robot where it thinks it is ----
const room = document.getElementById("room");
const rctx = room.getContext("2d");
let latestPose = null;

function drawRoom() {
    const info = latestPose;
    const rect = room.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    room.width = rect.width * dpr;
    room.height = rect.height * dpr;
    rctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    rctx.clearRect(0, 0, rect.width, rect.height);
    if (!info) {
        return;
    }
    const [L, W] = info.room;
    const pad = 10;
    const s = Math.min((rect.width - 2 * pad) / L, (rect.height - 2 * pad) / W);
    // Room metres -> screen: x along the long side to the right, y up.
    const X = x => pad + x * s;
    const Y = y => pad + (W - y) * s;

    rctx.strokeStyle = "#77909c";
    rctx.lineWidth = 2;
    rctx.strokeRect(X(0), Y(W), L * s, W * s);

    const [gx, gy, gr] = info.goal;
    rctx.beginPath();
    rctx.arc(X(gx), Y(gy), gr * s, 0, Math.PI * 2);
    rctx.strokeStyle = "#29604b";
    rctx.setLineDash([4, 4]);
    rctx.stroke();
    rctx.setLineDash([]);

    info.cones.forEach(([cx, cy]) => {
        rctx.beginPath();
        rctx.arc(X(cx), Y(cy), Math.max(3, info.cone_radius * s), 0, Math.PI * 2);
        rctx.fillStyle = "#ff8c1a";
        rctx.fill();
    });

    const text = document.getElementById("pose-text");
    const p = info.pose;
    if (!p) {
        text.innerHTML = info.age_s === undefined
            ? "Collecting the first window of readings (keep the robot still)..."
            : `<span class="red">Could not work out where it is</span> (too few returns). Next try in a moment.`;
        return;
    }
    const sure = p.conf >= info.conf_min;
    const colour = sure ? "#00ff88" : "#ffb000";

    // What it sees right now, placed in the room from where it thinks it is. If the
    // guess is right, these dots land on the walls and cones.
    rctx.fillStyle = colour;
    rctx.globalAlpha = 0.8;
    latestData.forEach(point => {
        if (!point.valid) {
            return;
        }
        const a = p.yaw + point.angle * Math.PI / 180;
        const d = point.distance / 100;
        rctx.fillRect(X(p.x + d * Math.cos(a)) - 1, Y(p.y + d * Math.sin(a)) - 1, 2.5, 2.5);
    });
    rctx.globalAlpha = 1;

    // The robot: a triangle pointing the way it thinks it faces.
    const size = Math.max(8, 0.16 * s);
    rctx.beginPath();
    [[1, 0], [-0.7, 0.6], [-0.7, -0.6]].forEach(([fx, fy], i) => {
        const wx = p.x + (fx * Math.cos(p.yaw) - fy * Math.sin(p.yaw)) * size / s;
        const wy = p.y + (fx * Math.sin(p.yaw) + fy * Math.cos(p.yaw)) * size / s;
        if (i === 0) rctx.moveTo(X(wx), Y(wy)); else rctx.lineTo(X(wx), Y(wy));
    });
    rctx.closePath();
    rctx.fillStyle = "white";
    rctx.fill();
    rctx.strokeStyle = colour;
    rctx.lineWidth = 2;
    rctx.stroke();

    const heading = ((p.yaw * 180 / Math.PI) + 360) % 360;
    text.innerHTML =
        `x ${p.x.toFixed(2)} m · y ${p.y.toFixed(2)} m · facing ${heading.toFixed(0)}° · ` +
        `confidence <span class="${sure ? 'green' : 'amber'}">${p.conf.toFixed(2)}` +
        `${sure ? '' : ' (unsure)'}</span> · ${info.windows} window(s) · ${info.age_s} s ago`;
}

async function updatePose() {
    try {
        const response = await fetch("/pose");
        if (response.ok) {
            latestPose = await response.json();
        }
    } catch (error) {
        // the radar's status line already reports a lost connection
    }
}

function updateViewLabel() {
    document.getElementById("zoom-label").textContent =
        `Range: ${viewRange} cm`;
}

canvas.addEventListener("wheel", event => {
    event.preventDefault();
    const factor = event.deltaY > 0 ? 1.15 : 1 / 1.15;
    viewRange = clamp(
        Math.round(viewRange * factor), MIN_VIEW_RANGE, MAX_VIEW_RANGE
    );
    updateViewLabel();
    draw(latestData);
}, { passive: false });

canvas.addEventListener("pointerdown", event => {
    if (event.pointerType === "mouse" && event.button !== 0) {
        return;
    }
    dragging = true;
    dragX = event.clientX;
    canvas.classList.add("dragging");
    canvas.setPointerCapture(event.pointerId);
});

canvas.addEventListener("pointermove", event => {
    if (!dragging) {
        return;
    }
    const size = canvas.getBoundingClientRect().width;
    const movement = event.clientX - dragX;
    dragX = event.clientX;
    rotationDeg = (rotationDeg + movement * 360 / size) % 360;
    draw(latestData);
});

function stopDragging(event) {
    dragging = false;
    canvas.classList.remove("dragging");
    if (event && canvas.hasPointerCapture(event.pointerId)) {
        canvas.releasePointerCapture(event.pointerId);
    }
}

canvas.addEventListener("pointerup", stopDragging);
canvas.addEventListener("pointercancel", stopDragging);

document.getElementById("reset-view").addEventListener("click", () => {
    viewRange = MAX_RANGE;
    rotationDeg = 0;
    updateViewLabel();
    draw(latestData);
});

updateViewLabel();
update();
setInterval(update, 100);
updatePose();
setInterval(updatePose, 500);
setInterval(drawRoom, 200);
window.addEventListener("resize", drawRoom);
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        radar = self.server.radar
        if self.path == "/data":
            body = json.dumps(radar.get_data()).encode()
            content_type = "application/json"
        elif self.path == "/pose":
            body = json.dumps(radar.get_pose()).encode()
            content_type = "application/json"
        elif self.path == "/":
            page = HTML.replace("__SENSOR_NAME__", radar.sensor_name.upper())
            page = page.replace("__MAX_RANGE__", str(radar.max_range_cm))
            body = page.encode()
            content_type = "text/html; charset=utf-8"
        else:
            view = getattr(radar, "view", None)
            send(self, view.respond(self.path) if view is not None else None)   # /3d, /state and its files
            return

        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_args):
        pass


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sensor", choices=("lidar", "ultrasonic"))
    add_logging_arguments(parser)
    args = parser.parse_args(argv)
    logger = configure_logging(level=args.log_level, log_file=args.log_file)

    radar = Radar(args.sensor)
    server = None
    try:
        server = ThreadingHTTPServer(("0.0.0.0", 8080), Handler)
        server.radar = radar
        radar.start()
        logger.info("radar started | sensor=%s port=8080", args.sensor)
        print(f"{args.sensor.upper()} RADAR RUNNING ON PORT 8080")
        print(f"Open http://{PI_IPV4_ADDRESS}:8080 in your browser.")
        print("Press Ctrl+C to stop.")
        server.serve_forever()
    except KeyboardInterrupt:
        logger.info("radar stopped by operator | sensor=%s", args.sensor)
        print("\nStopping radar...")
    finally:
        if server is not None:
            server.server_close()
        radar.close()
        logger.info("radar closed | sensor=%s", args.sensor)
        print(f"{args.sensor.upper()} sensor closed.")


if __name__ == "__main__":
    main()
