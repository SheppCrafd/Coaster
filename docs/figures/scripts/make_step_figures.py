"""
make_step_figures.py  --  draws the pictures for docs/one-step-explained.md.

Every picture comes from the robot's REAL code (navigator.py, perception.py, localize.py)
running on one simulated run (sim/rl/world2d.py), not from hand-drawn sketches. Run it again
after changing the code and the pictures update to match.

    .venv-rl\\Scripts\\python.exe docs/figures/scripts/make_step_figures.py
    (optional: --seed N  --sensor lidar|sonar)

Writes PNG files to docs/figures/step/.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                       # noqa: E402
from matplotlib.patches import Circle, Rectangle, Wedge, FancyArrowPatch, FancyBboxPatch  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "sim" / "rl"))
sys.path.insert(0, str(ROOT / "src" / "robot"))

from env import AvoidEnv                               # noqa: E402
import eval as ev                                      # noqa: E402  (sim/rl/eval.py: the same start-up steps as the robot)
import course                                          # noqa: E402
import footprint                                       # noqa: E402
import localize                                        # noqa: E402
import motors                                          # noqa: E402
import navigator                                       # noqa: E402
import perception                                      # noqa: E402
from navigator import Navigator                        # noqa: E402
from perception import ConeMap, classify_scan          # noqa: E402
from localize import (SpinLocalizer, TrackingLocalizer, track_step, apply_T,  # noqa: E402
                      speed_cap_from_conf, SPIN_SECONDS)
from world2d import DT_NOM                             # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "step"

# One colour per idea, used the same way in every picture.
C_WALL = "#4a5568"
C_CONE = "#e07a1f"
C_ROBOT = "#2b6cb0"
C_TRUE = "#2f855a"
C_GUESS = "#c53030"
C_PATH = "#6b46c1"
C_DOT = "#3182ce"
C_GREY = "#a0aec0"


# --------------------------------------------------------------------------- #
def _room(ax, w, cones=True, goal=True, title=None):
    L, W = w.layout.length_m, w.layout.width_m
    ax.add_patch(Rectangle((0, 0), L, W, fill=False, lw=2.5, ec=C_WALL))
    if cones:
        for c in w.layout.cones:
            ax.add_patch(Circle((c.x, c.y), c.radius, fc=C_CONE, ec="none", alpha=0.85))
    if goal:
        ax.add_patch(Circle((w.goal_x, w.goal_y), w.goal_r, fill=False, ls="--", lw=1.5, ec=C_TRUE))
        ax.text(w.goal_x, w.goal_y, "goal", ha="center", va="center", color=C_TRUE, fontsize=9)
    ax.set_xlim(-0.15, L + 0.15)
    ax.set_ylim(-0.15, W + 0.15)
    ax.set_aspect("equal")
    ax.set_xlabel("metres along the room")
    ax.set_ylabel("metres across")
    if title:
        ax.set_title(title, fontsize=11)


def _robot(ax, x, y, yaw, sensor, color=C_ROBOT, label=None, alpha=1.0):
    r = footprint.bounding_radius(sensor)
    ax.add_patch(Circle((x, y), r, fc=color, ec="none", alpha=0.25 * alpha))
    ax.add_patch(FancyArrowPatch((x, y), (x + 0.28 * math.cos(yaw), y + 0.28 * math.sin(yaw)),
                                 arrowstyle="-|>", mutation_scale=14, color=color, lw=2, alpha=alpha))
    if label:
        ax.text(x, y - r - 0.08, label, ha="center", va="top", color=color, fontsize=9)


def _save(fig, name):
    OUT.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(OUT / name, dpi=130)
    plt.close(fig)
    print("  wrote", (OUT / name).relative_to(ROOT))


# --------------------------------------------------------------------------- #
def startup_sweep(env, seed):
    """Reset to `seed`, collect one start-up sweep with the real SpinLocalizer, and return
    (world, localizer). This is eval._spin_acquire, kept here so the readings can be drawn."""
    env.reset(seed=seed)
    w = env.world
    known = ev._known_cones_xy(w)
    loc = SpinLocalizer(beam_half_deg=course.match_beam_half_deg(w.sen.kind), known_cones=known)
    o0 = (w.ox, w.oy, w.oyaw)
    for _ in range(int(round(SPIN_SECONDS / DT_NOM))):
        w.step(0.0, 0.0)
        b_deg, r_cm = w.beam_reading()
        loc.feed(b_deg, r_cm, o0[2], o0[0], o0[1])
    w.ox, w.oy, w.oyaw = o0
    return w, loc


def fig_one_reading(w_l):
    """01: what one reading is, for each sensor."""
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.4))
    for ax, (name, half, note) in zip(axs, (
            ("LiDAR (LD19)", 0.5, "a thin laser line: it measures\nexactly the direction it points"),
            ("Ultrasonic (HC-SR04)", 15.0, "a wide cone of sound: it reports\nthe NEAREST thing anywhere inside it"))):
        ax.set_aspect("equal")
        ax.set_xlim(-0.35, 1.6)
        ax.set_ylim(-0.75, 0.95)
        ax.axis("off")
        _robot(ax, 0, 0, 0, "lidar")
        bearing = 18.0
        ax.add_patch(Wedge((0.08, 0), 1.45, bearing - max(half, 0.6), bearing + max(half, 0.6),
                           fc=C_DOT, alpha=0.18, ec=C_DOT))
        # a cone off to one side, inside the wide beam but not on the thin line
        cx, cy = 0.95, 0.05
        ax.add_patch(Circle((cx, cy), 0.07, fc=C_CONE))
        wx = 1.45 * math.cos(math.radians(bearing))
        if half < 1:
            hit = (wx, 1.45 * math.sin(math.radians(bearing)))
            dist = 1.45
        else:
            hit = (cx - 0.07, cy)
            dist = math.hypot(*hit)
        ax.plot([0.08, hit[0]], [0, hit[1]], color=C_GUESS, lw=2)
        ax.plot(*hit, "o", color=C_GUESS)
        ax.text(hit[0], hit[1] + 0.09, f"{dist * 100:.0f} cm", color=C_GUESS, ha="center")
        ax.text(-0.3, -0.55, f"reading = (direction {bearing:.0f}°, distance {dist * 100:.0f} cm)\n" + note,
                fontsize=9, va="top")
        ax.set_title(name, fontsize=11)
        if half < 1:
            ax.plot([1.45 * math.cos(math.radians(a)) for a in (bearing - 60, bearing + 60)], [0, 0], alpha=0)
            ax.text(wx - 0.05, 0.62, "wall", color=C_WALL)
            ax.plot([wx, wx], [0.2, 0.7], color=C_WALL, lw=4)
    _save(fig, "01_one_reading.png")


def fig_sweep(w_l, loc_l, w_s, loc_s):
    """02: the start-up sweep, as the robot sees it (it does not yet know where it is)."""
    fig, axs = plt.subplots(1, 2, figsize=(11, 5))
    for ax, w, loc, name in ((axs[0], w_l, loc_l, "LiDAR"), (axs[1], w_s, loc_s, "Ultrasonic")):
        a = np.asarray(loc._ang)
        r = np.asarray(loc._rng)
        ax.scatter(r * np.cos(a), r * np.sin(a), s=10, color=C_DOT)
        _robot(ax, 0, 0, 0, w.sen.kind, label="robot (facing →)")
        ax.set_aspect("equal")
        lim = max(4.0, float(np.percentile(r, 95)) + 0.3) if len(r) else 4
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.grid(alpha=0.3)
        ax.set_title(f"{name}: {len(r)} readings in {SPIN_SECONDS} s, drawn as dots\n"
                     "around the robot (\"forward\" is to the right)", fontsize=10)
        ax.set_xlabel("metres in front of the robot")
        ax.set_ylabel("metres to its left")
    _save(fig, "02_startup_sweep.png")


def fig_guesses(w, loc):
    """03: the guessing game. Score of the best heading at every spot in the room."""
    A = np.asarray(loc._ang, float); R = np.asarray(loc._rng, float)
    OX = np.asarray(loc._ox, float); OY = np.asarray(loc._oy, float)
    if A.shape[0] > 120:
        sel = np.linspace(0, A.shape[0] - 1, 120).astype(int)
        A, R, OX, OY = A[sel], R[sel], OX[sel], OY[sel]
    Rshort = R < localize._SHORT_M
    L, W = w.layout.length_m, w.layout.width_m
    gx = np.arange(0.15, L - 0.15 + 1e-6, 0.10)
    gy = np.arange(0.15, W - 0.15 + 1e-6, 0.10)
    gd = np.radians(np.arange(0, 360, 5.0))
    X, Y, D = (m.ravel() for m in np.meshgrid(gx, gy, gd, indexing="ij"))
    sc = np.empty(X.shape[0], np.float32)
    for i in range(0, X.shape[0], 15000):
        sc[i:i + 15000], _ = loc._predict(X[i:i + 15000], Y[i:i + 15000], D[i:i + 15000], A, R, Rshort, OX, OY)
    sc = sc.reshape(len(gx), len(gy), len(gd))
    best = sc.max(axis=2)
    res = loc.solve()

    fig, ax = plt.subplots(figsize=(10, 6))
    im = ax.imshow(best.T, origin="lower", extent=(gx[0] - 0.05, gx[-1] + 0.05, gy[0] - 0.05, gy[-1] + 0.05),
                   cmap="magma", alpha=0.9)
    fig.colorbar(im, ax=ax, shrink=0.75, label="how well the guess matches (higher = better)")
    _room(ax, w, goal=False, title="Every possible spot gets a score. Bright = \"the readings would look like this from here\"")
    _robot(ax, w.x, w.y, w.yaw, w.sen.kind, color="#9ae6b4")
    ax.annotate("where it really is", (w.x, w.y), (w.x - 1.3, w.y - 0.55), color="#9ae6b4", fontsize=9,
                arrowprops=dict(arrowstyle="->", color="#9ae6b4"))
    if res is not None:
        bx, by, byaw, conf = res
        ax.plot(bx, by, "x", color="white", ms=12, mew=3)
        ax.text(bx + 0.12, by + 0.12, f"best guess\n(confidence {conf:.2f})", color="white", fontsize=9)
        tx, ty = L - bx, W - by       # the half-turn twin
        ax.plot(tx, ty, "+", color="cyan", ms=14, mew=2)
        ax.text(tx + 0.12, ty - 0.3, "half-turn twin:\nwalls alone can't\ntell these apart", color="cyan", fontsize=8)
    _save(fig, "03_guess_scores.png")
    return res


def run_and_record(env, seed, sensor):
    """Runs one whole simulated run with the robot's real loop (as in sim/rl/eval.py), records
    every step, and saves a full snapshot of the navigator at one interesting step."""
    env.reset(seed=seed)
    w = env.world
    nav = Navigator(sensor)
    nav.new_episode()
    known = ev._known_cones_xy(w)
    resolved = ev._resolve_startup_pose(w, known)
    if resolved is None:
        sys.exit("start-up position finding failed for this seed; try another --seed")
    x, y, yaw, _c = resolved
    w.ox, w.oy, w.oyaw = x, y, yaw
    env.start_clock()
    cone_map = ConeMap(bounds=(0.0, w.layout.length_m, 0.0, w.layout.width_m))
    for cn in w.layout.cones:
        cone_map.seed(cn.x, cn.y, cn.radius, known=True)
    tracker = TrackingLocalizer(beam_half_deg=course.match_beam_half_deg(sensor), known_cones=known)
    T = (0.0, 0.0, 0.0)

    # A tiny spy on the to-do list inside navigator._astar, so the A* picture can show which
    # squares the real search looked at. It changes nothing about what the search does.
    import heapq as _hq
    popped = []

    class _Spy:
        heappush = staticmethod(_hq.heappush)

        @staticmethod
        def heappop(q):
            item = _hq.heappop(q)
            popped.append(item[1])
            return item

    rec = {"true": [], "odo_raw": [], "fixed": [], "beam": []}
    raw = (x, y, yaw)                                 # odometry with NO correction, for the drift picture
    snap = None
    step = 0
    done = False
    info = {}
    while not done:
        b_deg, r_cm = w.beam_reading()
        T = track_step(tracker, T, (b_deg, r_cm), (x, y, yaw), step)
        px, py, pyaw = apply_T(x, y, yaw, T)
        cone_map.feed(b_deg, r_cm, px, py, pyaw)
        cap = speed_cap_from_conf(tracker.conf)
        take = snap is None and step >= 120 and info.get("min_clearance_cm", 999) < 45
        if take:
            popped.clear()
            navigator.heapq = _Spy
        act = nav.action(px, py, pyaw, cones=cone_map.as_list(), beam=(b_deg, r_cm), speed_cap=cap)
        if take:
            navigator.heapq = _hq
            snap = dict(step=step, pose=(px, py, pyaw), true=(w.x, w.y, w.yaw), beam=(b_deg, r_cm),
                        act=act, cap=cap, conf=tracker.conf, grid=nav._grid, path=list(nav._path),
                        explored=list(popped), clr=list(nav._clr), age=list(nav._age),
                        buf=list(cone_map._buf), origin=cone_map._origin,
                        cones=cone_map.as_list_with_hits())
        prev_t = w.t
        _o, _r, term, trunc, info = env.step(np.asarray(act, np.float32))
        dt = w.t - prev_t
        rec["true"].append((w.x, w.y))
        x, y, yaw = w.ox, w.oy, w.oyaw
        rec["fixed"].append(apply_T(x, y, yaw, T)[:2])
        # the same measured movement, added up with no correction ever applied
        ryaw = raw[2] + (w.oyaw - rec.get("_lastyaw", w.oyaw))
        rec["_lastyaw"] = w.oyaw
        raw = (raw[0] + w.ov * math.cos(ryaw) * dt, raw[1] + w.ov * math.sin(ryaw) * dt, ryaw)
        rec["odo_raw"].append(raw[:2])
        step += 1
        done = term or trunc
    rec["outcome"] = info.get("outcome", "?")
    rec["t"] = info.get("t_s", 0.0)
    return w, snap, rec


def _draw_sorted(ax, w, buf, ox, oy, title):
    """Sort `buf` (room-frame direction in degrees, distance in cm) with the real
    classify_scan and draw the dots, coloured by label, with the fitted shapes."""
    walls, cones, labels = classify_scan(buf)
    _room(ax, w, goal=False, title=title)
    colors = {"wall": C_WALL, "cone": C_CONE, "unknown": C_GREY}
    for (b, r), lab in zip(buf, labels):
        if r >= perception._NO_ECHO_CM:
            continue
        a = math.radians(b)
        ax.plot(ox + r / 100 * math.cos(a), oy + r / 100 * math.sin(a), "o", ms=4.5,
                color=colors[lab], mec="black", mew=0.3)
    for c in cones:
        ax.add_patch(Circle((ox + c.x, oy + c.y), c.radius, fill=False, ec="black", lw=1.5, ls="--"))
    for s in walls:
        ax.plot([ox + s.p1[0], ox + s.p2[0]], [oy + s.p1[1], oy + s.p2[1]], color="black", lw=1.5, ls="--")
    return colors


def fig_walls_cones(w, snap):
    """04: readings sorted into walls and cones by the real classify_scan. Left: the window
    ConeMap really had at this step. Right: the same test on a full 1-degree sweep from the
    same spot, so the line and circle fits are easy to see."""
    fig, axs = plt.subplots(1, 2, figsize=(14, 5.2))
    ox, oy = snap["origin"]
    colors = _draw_sorted(axs[0], w, snap["buf"], ox, oy,
                          f"A. what one window really holds: the last {len(snap['buf'])} readings (0.5 s)")
    _robot(axs[0], *snap["pose"], w.sen.kind)

    tx, ty, tyaw = snap["true"]
    half = 0.0 if w.sen.kind == "lidar" else w.sen.beam_half_deg
    dense = []
    for b in range(-180, 180):
        r_m = w._echo_m(float(b), half, tx, ty, tyaw)
        dense.append((b + math.degrees(tyaw), r_m * 100.0))   # room-frame direction, as ConeMap stores it
    _draw_sorted(axs[1], w, dense, tx, ty, "B. the same test on a full sweep, one reading per degree")
    _robot(axs[1], tx, ty, tyaw, w.sen.kind)
    for lab, col in colors.items():
        axs[1].plot([], [], "o", color=col, label={"wall": "labelled wall (fits a line)",
                                                    "cone": "labelled cone (fits a small circle)",
                                                    "unknown": "not sure: left out"}[lab])
    axs[1].plot([], [], "--", color="black", label="the fitted line / circle")
    axs[1].legend(loc="lower left", fontsize=8, framealpha=0.95)
    _save(fig, "04_walls_and_cones.png")


def fig_grid_and_path(w, snap):
    """05 + 06: the map of blocked squares, then A* on it, then the carrot."""
    g = snap["grid"]
    cell = navigator._CELL
    blocked = np.frombuffer(bytes(g.blocked), np.uint8).reshape(g.ny, g.nx)
    px, py, pyaw = snap["pose"]

    fig, ax = plt.subplots(figsize=(10, 6))
    ax.imshow(blocked, origin="lower", extent=(0, g.nx * cell, 0, g.ny * cell), cmap="Greys", vmin=0, vmax=1.6)
    _room(ax, w, title="The room as 7 cm squares. Grey = blocked (too close to a cone or a wall)")
    _robot(ax, px, py, pyaw, w.sen.kind, label="robot")
    _save(fig, "05_blocked_squares.png")

    fig, ax = plt.subplots(figsize=(10, 6))
    ax.imshow(blocked, origin="lower", extent=(0, g.nx * cell, 0, g.ny * cell), cmap="Greys", vmin=0, vmax=1.6)
    ex = snap["explored"]
    if ex:
        exs = np.array([g.xy(*c) for c in ex])
        sc = ax.scatter(exs[:, 0], exs[:, 1], c=np.arange(len(ex)), cmap="viridis", s=9, marker="s")
        plt.colorbar(sc, ax=ax, shrink=0.75, label="order the search looked at squares (dark = first)")
    path = np.array(snap["path"])
    ax.plot(path[:, 0], path[:, 1], color=C_PATH, lw=3, label="shortest path found")
    _room(ax, w, title=f"A* looked at {len(ex)} of {g.nx * g.ny} squares, leaning toward the goal")
    _robot(ax, px, py, pyaw, w.sen.kind)
    ax.legend(loc="upper left", fontsize=8)
    _save(fig, "06_astar_search.png")

    # the carrot, recomputed exactly as Navigator.action does it
    gx, gy = course.GOAL_XY
    carrot = (gx, gy)
    if math.hypot(gx - px, gy - py) >= navigator._LOOKAHEAD:
        for qx, qy in snap["path"]:
            if math.hypot(qx - px, qy - py) >= navigator._LOOKAHEAD:
                carrot = (qx, qy)
                break
    err = navigator._wrap(math.atan2(carrot[1] - py, carrot[0] - px) - pyaw)
    fig, ax = plt.subplots(figsize=(7, 6))
    ax.imshow(blocked, origin="lower", extent=(0, g.nx * cell, 0, g.ny * cell), cmap="Greys", vmin=0, vmax=1.6)
    _room(ax, w, goal=False)
    ax.plot(path[:, 0], path[:, 1], color=C_PATH, lw=3, label="the path")
    ax.add_patch(Circle((px, py), navigator._LOOKAHEAD, fill=False, ls=":", ec="black"))
    ax.plot(*carrot, "*", color=C_GUESS, ms=18, mec="black")
    ax.annotate("carrot: the first path point\nat least 30 cm away", carrot, (px - 0.9, py + 0.6),
                arrowprops=dict(arrowstyle="->"), fontsize=9,
                bbox=dict(fc="white", ec="none", alpha=0.85))
    ax.plot([px, carrot[0]], [py, carrot[1]], color=C_GUESS, ls="--", lw=2, label="direction to the carrot")
    _robot(ax, px, py, pyaw, w.sen.kind)
    ax.plot([], [], color=C_ROBOT, lw=2, label="direction the robot faces")
    ax.plot([], [], ":", color="black", label="30 cm circle")
    ax.set_xlim(px - 1.0, px + 1.0)
    ax.set_ylim(py - 0.9, py + 0.9)
    ax.legend(loc="lower left", fontsize=8, framealpha=0.95)
    side = "left" if err > 0 else "right"
    ax.set_title(f"Aim at the carrot: it is {abs(math.degrees(err)):.0f}° to the {side}, so turn {side}", fontsize=11)
    _save(fig, "07_carrot.png")
    return err


def fig_reflex(snap):
    """08: the reflex's 36 slices around the robot."""
    clr, age = snap["clr"], snap["age"]
    n = navigator._REACT_BINS
    fig = plt.figure(figsize=(6.4, 6.4))
    ax = fig.add_subplot(projection="polar")
    th = np.array([-math.pi + (i + 0.5) * 2 * math.pi / n for i in range(n)])
    vals = np.array([c if a <= navigator._REACT_AGE else np.nan for c, a in zip(clr, age)])
    shown = np.where(np.isnan(vals), 0, np.minimum(vals, 1.0))
    cols = [C_GREY if np.isnan(v) else (C_GUESS if v < navigator._REACT_STOP_D else
            (C_CONE if v < navigator._REACT_SLOW_D else C_DOT)) for v in vals]
    ax.bar(th, shown, width=2 * math.pi / n * 0.9, color=cols, alpha=0.85)
    for d, lab, ls in ((navigator._REACT_STOP_D, "stop 20 cm", "-"), (navigator._REACT_SLOW_D, "slow 40 cm", "--")):
        t = np.radians(np.linspace(-30, 30, 30))
        ax.plot(t, [d] * len(t), color="black", ls=ls)
        ax.text(0, d + 0.03, lab, fontsize=8, ha="center")
    ax.set_ylim(0, 1.0)
    ax.set_theta_zero_location("N")              # forward is up
    ax.set_rlabel_position(200)
    for col, lab in ((C_DOT, "more than 40 cm: no effect"), (C_CONE, "20-40 cm: slow down / steer away"),
                     (C_GUESS, "under 20 cm: stop and turn")):
        ax.bar([0], [0], color=col, label=lab)
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, -0.16), ncol=3, fontsize=7.5, frameon=False)
    ax.set_title("The reflex's memory. Each bar is the closest thing seen recently in that\n"
                 "10° slice (drawn up to 1 m; empty = nothing fresh). Forward is up, left is left.", fontsize=10)
    _save(fig, "08_reflex.png")


def fig_wheels(snap):
    """09: navigator output -> motor powers, with the same sums as motors.Drive.velocity."""
    v_norm, w_norm = snap["act"]
    v = (v_norm * 0.5 + 0.5) * 0.30            # policy_runner: V_MAX = 0.30
    wr = w_norm * 2.2                          # policy_runner: W_MAX = 2.2
    vn = v / motors.V_REF
    wn = wr * (motors.WHEEL_BASE / 2.0) / motors.V_REF
    left = max(-1.0, min(1.0, (vn - wn) * motors.LEFT_TRIM))
    right = max(-1.0, min(1.0, (vn + wn) * motors.RIGHT_TRIM))
    fig, axs = plt.subplots(1, 3, figsize=(11, 3.8), gridspec_kw=dict(width_ratios=[1, 1, 1.2]))
    axs[0].bar(["forward\n(-1 = stop)", "turn\n(+ = left)"], [v_norm, w_norm], color=[C_DOT, C_PATH])
    axs[0].set_ylim(-1.05, 1.05); axs[0].axhline(0, color="black", lw=0.8)
    axs[0].set_title("A. navigator's answer", fontsize=10)
    axs[1].bar(["speed\nm/s", "turn\nrad/s"], [v, wr], color=[C_DOT, C_PATH])
    axs[1].axhline(0, color="black", lw=0.8)
    axs[1].set_title(f"B. real units\n{v:.2f} m/s, {wr:+.2f} rad/s", fontsize=10)
    axs[2].bar(["left wheel", "right wheel"], [left, right], color=[C_ROBOT, C_ROBOT])
    axs[2].set_ylim(-1.05, 1.05); axs[2].axhline(0, color="black", lw=0.8)
    axs[2].set_title(f"C. motor power (-1 to 1)\nleft {left:+.2f}, right {right:+.2f}", fontsize=10)
    for ax in axs:
        ax.grid(axis="y", alpha=0.3)
    fig.suptitle("From \"go this fast, turn this much\" to a power for each wheel", fontsize=11)
    _save(fig, "09_wheels.png")
    return v, wr, left, right


def fig_drift(w, rec):
    """10: the whole run. Where it really went, what the wheels and gyro alone believed, and
    what the corrected estimate believed."""
    fig, ax = plt.subplots(figsize=(10, 6))
    _room(ax, w, title=f"The whole run ({rec['t']:.0f} s, result: {rec['outcome']})")
    for key, col, lab in (("true", C_TRUE, "where it really went"),
                          ("odo_raw", C_GUESS, "wheels + gyro alone (never corrected)"),
                          ("fixed", C_PATH, "what the robot believed (corrected)")):
        p = np.array(rec[key])
        ax.plot(p[:, 0], p[:, 1], color=col, lw=2, label=lab, ls="--" if key == "odo_raw" else "-")
    ax.legend(loc="upper left", fontsize=8)
    _save(fig, "10_drift.png")


def fig_loop():
    """00: the whole loop as boxes and arrows."""
    steps = [("1. one reading", "direction + distance\nfrom the spinning sensor"),
             ("2. where am I?", "wheels + gyro, nudged\nby matching walls/cones"),
             ("3. cone or wall?", "fit lines and circles\nto recent readings"),
             ("4. blocked squares", "grid of 7 cm squares\naround cones and walls"),
             ("5. shortest path", "A* over the open\nsquares to the goal"),
             ("6. aim at the carrot", "point 30 cm ahead\n→ speed and turn"),
             ("7. reflex check", "too close? slow, stop\nor steer away"),
             ("8. wheel powers", "speed + turn → left\nand right motor power")]
    fig, ax = plt.subplots(figsize=(12, 3.6))
    ax.axis("off")
    ax.set_xlim(0, len(steps) * 1.5)
    ax.set_ylim(0, 3)
    for i, (h, b) in enumerate(steps):
        x0 = i * 1.5 + 0.05
        ax.add_patch(FancyBboxPatch((x0, 0.9), 1.3, 1.6, boxstyle="round,pad=0.03", fc="#ebf4ff", ec=C_ROBOT))
        ax.text(x0 + 0.65, 2.25, h, ha="center", va="center", fontsize=8.5, weight="bold", wrap=True)
        ax.text(x0 + 0.65, 1.5, b, ha="center", va="center", fontsize=7.5)
        if i < len(steps) - 1:
            ax.annotate("", (x0 + 1.47, 1.7), (x0 + 1.32, 1.7), arrowprops=dict(arrowstyle="-|>", color=C_ROBOT))
    xr = (len(steps) - 1) * 1.5 + 0.7          # under the last box
    ax.plot([xr, xr, 0.7], [0.87, 0.45, 0.45], color=C_GREY, lw=1.5)
    ax.annotate("", (0.7, 0.87), (0.7, 0.45), arrowprops=dict(arrowstyle="-|>", color=C_GREY, lw=1.5))
    ax.text(len(steps) * 0.75, 0.2, "…then round again, 50 times a second", ha="center", color="#4a5568", fontsize=9)
    _save(fig, "00_the_loop.png")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=10_000)
    ap.add_argument("--sensor", choices=["lidar", "sonar"], default="lidar")
    args = ap.parse_args()

    env_l = AvoidEnv("lidar", course_mode="random", localize_on_reset=False)
    env_s = AvoidEnv("sonar", course_mode="random", localize_on_reset=False)
    w_l, loc_l = startup_sweep(env_l, args.seed)
    w_s, loc_s = startup_sweep(env_s, args.seed)

    fig_loop()
    fig_one_reading(w_l)
    fig_sweep(w_l, loc_l, w_s, loc_s)
    main_env, main_w, main_loc = (env_l, w_l, loc_l) if args.sensor == "lidar" else (env_s, w_s, loc_s)
    res = fig_guesses(main_w, main_loc)
    w, snap, rec = run_and_record(main_env, args.seed, args.sensor)
    if snap is None:
        sys.exit("this run never came within 45 cm of a cone after step 120; try another --seed")
    fig_walls_cones(w, snap)
    err = fig_grid_and_path(w, snap)
    fig_reflex(snap)
    v, wr, left, right = fig_wheels(snap)
    fig_drift(w, rec)
    tp = snap["true"]; ep = snap["pose"]
    print(f"\nseed {args.seed} sensor {args.sensor}: start guess {res}, true start ({w_l.x if args.sensor=='lidar' else w_s.x:.2f}, ...)")
    print(f"snapshot step {snap['step']}: estimate ({ep[0]:.2f}, {ep[1]:.2f}, {math.degrees(ep[2]):.0f}°), "
          f"true ({tp[0]:.2f}, {tp[1]:.2f}, {math.degrees(tp[2]):.0f}°), conf {snap['conf']:.2f}")
    print(f"  heading error {math.degrees(err):+.1f}°, nav output {snap['act']}, -> v {v:.3f} m/s w {wr:+.3f} rad/s, "
          f"wheels L {left:+.2f} R {right:+.2f}")
    print(f"run: {rec['outcome']} in {rec['t']:.1f} s; A* looked at {len(snap['explored'])} squares")


if __name__ == "__main__":
    main()
