"""
view2d.py  --  watch a trained policy drive the cone course, live, in a window.

Same 2-D world the policy trains on (env.AvoidEnv / world2d), deterministic
actions, rendered as an instrument scope: taped footprint grid, cones as blips
with clearance rings, the range sensor's sweep drawn with phosphor decay, the
robot's motion trail, and a telemetry column.

    python sim/rl/view2d.py                                  # policy_lidar.pt, hero course
    python sim/rl/view2d.py --policy sim/rl/checkpoints/policy_ultrasonic.pt
    python sim/rl/view2d.py --course heldout --follow        # reload the .pt as training rewrites it

keys:  space pause   . next ep   , replay   n random seed   d DR panel
       [ ] speed   p toggle perfect-sim   esc quit

The shareable browser version is  view_web.py.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(__file__))

import numpy as np                                      # noqa: E402
import torch                                            # noqa: E402

import rollout                                          # noqa: E402
from env import AvoidEnv                                 # noqa: E402
from world2d import (V_MAX, W_MAX, BEAM_MAX_M, ROBOT_RADIUS,   # noqa: E402
                     ROBOT_HALF_L, ROBOT_HALF_W)

try:
    import pygame
except ImportError:
    sys.exit("this viewer needs pygame:  pip install pygame")

# ---- instrument palette (matches viewer_template.html) --------------------- #
GROUND = (10, 14, 20)
PANEL_BG = (16, 22, 31)
HAIR = (36, 51, 67)
INK = (201, 213, 225)
INK_DIM = (104, 121, 140)
INK_FAINT = (63, 77, 93)
CONE = (255, 91, 91)
GOAL = (70, 209, 127)
LIDAR = (52, 224, 208)
SONAR = (242, 177, 52)
OUT_COL = {"cleared": (70, 209, 127), "collision": (255, 91, 91),
           "out_of_bounds": (242, 177, 52), "timeout": (107, 124, 143), "?": INK_DIM}
TRAIL_LEN = 260
SWEEP_LEN = 90
DEFAULT_POLICY = os.path.join(os.path.dirname(__file__), "checkpoints", "policy_lidar.pt")


def wrap180(deg: float) -> float:
    return (deg + 540.0) % 360.0 - 180.0


class Rollout:
    """One live episode of the policy, advanced a step at a time."""

    def __init__(self, ac, sensor, seed, course, pinned, curriculum):
        self.ac, self.sensor = ac, sensor
        self.env = AvoidEnv(sensor, pinned=pinned, seed=seed, course_mode=course)
        if curriculum < 1.0:
            self.env.set_curriculum(curriculum)
        self.obs, _ = self.env.reset()
        self.h = ac.initial_state(1)
        self.sc = rollout.scene(self.env)
        self.ret = 0.0
        self.outcome = None
        self.hist: list[tuple[float, float]] = []
        self.sweep: list[tuple] = []
        self.frame = self._frame()
        self._record()

    def _frame(self) -> dict:
        """Frame 0 -- current state, no step taken yet (keys match rollout.step_frame)."""
        w = self.env.world
        o = self.obs
        _bd = float(o[0]) * 180.0
        _so = w._scan_origin(_bd)
        return {"x": w.x, "y": w.y, "yaw": w.yaw, "ox": w.ox, "oy": w.oy, "oyaw": w.oyaw,
                "v": w.v, "w": w.w, "scan": [float(_so[0]), float(_so[1])],
                "cloud": [[float(p[0]), float(p[1])] for p in self.env._cloud],
                "beam_ang": w.yaw + math.radians(_bd),
                "beam_rng": float(o[1]) * BEAM_MAX_M, "beam_valid": bool(o[2] > 0.5),
                "truth_rng": min(float(w._cast_cone(_so[0], _so[1], _bd, w.sen.beam_half_deg)),
                                 BEAM_MAX_M),
                "clear_cm": w.min_clearance_m() * 100.0, "hold": w.hold_steps,
                "t": w.t, "cmd_v": 0.0, "cmd_w": 0.0, "value": 0.0, "reward": 0.0}

    def _record(self) -> None:
        f = self.frame
        self.hist.append((f["x"], f["y"]))
        sc = f.get("scan", (f["x"], f["y"]))
        self.sweep.append((sc[0], sc[1], f["beam_ang"], f["beam_rng"], f["beam_valid"]))
        del self.hist[:-TRAIL_LEN]
        del self.sweep[:-SWEEP_LEN]

    def step(self) -> None:
        if self.outcome:
            return
        self.obs, self.h, fr, self.ret, done, oc = rollout.step_frame(
            self.env, self.ac, self.h, self.obs, self.ret)
        fr["cmd_v"] = (fr["cmd_v"] * 0.5 + 0.5) * V_MAX     # raw action -> m/s for the panel
        fr["cmd_w"] = fr["cmd_w"] * W_MAX
        self.frame = fr
        self._record()
        if done:
            self.outcome = oc or "?"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default=DEFAULT_POLICY)
    ap.add_argument("--course", choices=["hero", "random", "heldout"], default="hero")
    ap.add_argument("--seed", type=int, default=10_000)
    ap.add_argument("--pinned", action="store_true")
    ap.add_argument("--curriculum", type=float, default=1.0)
    ap.add_argument("--follow", action="store_true",
                    help="reload the checkpoint whenever its mtime changes")
    ap.add_argument("--size", type=int, default=1180)
    args = ap.parse_args()

    if not os.path.exists(args.policy):
        sys.exit(f"no checkpoint at {args.policy} -- train one first, or pass --policy")

    pygame.init()
    pygame.display.set_caption("Range · policy rollout")
    W = args.size
    H = int(W * 0.62)
    PANEL = 322
    SW = W - PANEL
    screen = pygame.display.set_mode((W, H))
    ov = pygame.Surface((SW, H), pygame.SRCALPHA)
    mono = pygame.font.SysFont("consolas,dejavusansmono,menlo,monospace", 13)
    mono_s = pygame.font.SysFont("consolas,dejavusansmono,menlo,monospace", 11)
    disp = pygame.font.SysFont("segoeui,helveticaneue,arial,sans-serif", 15, bold=True)
    disp_l = pygame.font.SysFont("segoeui,helveticaneue,arial,sans-serif", 26, bold=True)
    clock = pygame.time.Clock()

    ac, sensor = rollout.load_policy(args.policy)
    accent = SONAR if sensor == "sonar" else LIDAR
    mtime = os.path.getmtime(args.policy)
    seed = args.seed

    _xf_cache: dict = {}

    def xform(sc):
        # bounds + window size fully determine the transform; every hero episode
        # shares the same footprint, so this is really computed once, not per frame.
        # walls stand a setback gap outside the tape -- fit them in too
        w = sc.get("walls") or {}
        gp = lambda k: (w.get(k) or 0.0)
        b = sc["bounds"]
        vb = (b[0] - gp("xmin"), b[1] + gp("xmax"), b[2] - gp("ymin"), b[3] + gp("ymax"))
        key = (SW, H, vb)
        cached = _xf_cache.get(key)
        if cached is not None:
            return cached
        xmin, xmax, ymin, ymax = vb
        pad = 34
        s = min((SW - 2 * pad) / (xmax - xmin), (H - 2 * pad) / (ymax - ymin))
        ox = (SW - s * (xmax - xmin)) / 2
        oy = (H - s * (ymax - ymin)) / 2
        # int coords -- pygame.draw rejects numpy scalars (course_generator uses
        # numpy's rng, so bounds are np.float64), and pixels are ints anyway
        cached = (s, (lambda x: int(ox + (x - xmin) * s)),
                  (lambda y: int(H - (oy + (y - ymin) * s))))
        _xf_cache[key] = cached
        return cached

    def build_bg(sc):
        """static geometry -> one Surface, rebuilt per episode."""
        bg = pygame.Surface((SW, H))
        bg.fill(GROUND)
        s, X, Y = xform(sc)
        xmin, xmax, ymin, ymax = sc["bounds"]
        grid = pygame.Surface((SW, H), pygame.SRCALPHA)
        for gx in np.arange(math.ceil(xmin * 2) / 2, xmax + 1e-6, 0.5):
            pygame.draw.line(grid, (255, 255, 255, 9), (X(gx), Y(ymin)), (X(gx), Y(ymax)))
        for gy in np.arange(math.ceil(ymin * 2) / 2, ymax + 1e-6, 0.5):
            pygame.draw.line(grid, (255, 255, 255, 9), (X(xmin), Y(gy)), (X(xmax), Y(gy)))
        pygame.draw.rect(grid, (255, 255, 255, 34),
                         pygame.Rect(X(xmin), Y(ymax), (xmax - xmin) * s, (ymax - ymin) * s), 1)
        # physical walls a setback gap beyond the tape; a null side is an opening
        wl = sc.get("walls") or {}
        wx0, wx1 = xmin - (wl.get("xmin") or 0.0), xmax + (wl.get("xmax") or 0.0)
        wy0, wy1 = ymin - (wl.get("ymin") or 0.0), ymax + (wl.get("ymax") or 0.0)
        WC = (180, 210, 225, 90)
        if wl.get("xmin") is not None:
            pygame.draw.line(grid, WC, (X(wx0), Y(wy0)), (X(wx0), Y(wy1)), 2)
        if wl.get("xmax") is not None:
            pygame.draw.line(grid, WC, (X(wx1), Y(wy0)), (X(wx1), Y(wy1)), 2)
        if wl.get("ymin") is not None:
            pygame.draw.line(grid, WC, (X(wx0), Y(wy0)), (X(wx1), Y(wy0)), 2)
        if wl.get("ymax") is not None:
            pygame.draw.line(grid, WC, (X(wx0), Y(wy1)), (X(wx1), Y(wy1)), 2)
        for poly in sc["clutter"]:
            pts = [(X(px), Y(py)) for px, py in poly]
            pygame.draw.polygon(grid, (255, 255, 255, 12), pts)
            pygame.draw.polygon(grid, (255, 255, 255, 30), pts, 1)
        for cx, cy, cr in sc["cones"]:
            pygame.draw.circle(grid, (255, 91, 91, 40), (X(cx), Y(cy)), int((cr + ROBOT_RADIUS) * s), 1)
        bg.blit(grid, (0, 0))
        gx0, gy0, gr = sc["goal"]
        pygame.draw.circle(bg, (13, 30, 21), (int(X(gx0)), int(Y(gy0))), int(gr * s))
        for cx, cy, cr in sc["cones"]:
            pygame.draw.circle(bg, CONE, (int(X(cx)), int(Y(cy))), max(3, int(cr * s)))
        return bg

    def fresh(s):
        r = Rollout(ac, sensor, s, args.course, args.pinned, args.curriculum)
        return r, build_bg(r.sc)

    roll, bg = fresh(seed)
    paused = False
    show_dr = True
    speed = 2.0
    acc = 0.0
    end_at = None
    toast = ""
    toast_until = 0.0
    last_follow = 0.0

    running = True
    while running:
        now = time.time()
        for e in pygame.event.get():
            if e.type == pygame.QUIT:
                running = False
            elif e.type == pygame.KEYDOWN:
                if e.key in (pygame.K_ESCAPE, pygame.K_q):
                    running = False
                elif e.key == pygame.K_SPACE:
                    paused = not paused
                elif e.key == pygame.K_PERIOD:
                    seed += 1; roll, bg = fresh(seed); end_at = None
                elif e.key == pygame.K_COMMA:
                    roll, bg = fresh(seed); end_at = None
                elif e.key == pygame.K_n:
                    seed = int(np.random.randint(1, 1_000_000)); roll, bg = fresh(seed); end_at = None
                elif e.key == pygame.K_d:
                    show_dr = not show_dr
                elif e.key == pygame.K_p:
                    args.pinned = not args.pinned; roll, bg = fresh(seed); end_at = None
                    toast, toast_until = f"perfect-sim {'ON' if args.pinned else 'off'}", now + 2
                elif e.key == pygame.K_LEFTBRACKET:
                    speed = max(0.25, speed / 2)
                elif e.key == pygame.K_RIGHTBRACKET:
                    speed = min(16, speed * 2)

        if args.follow and now - last_follow > 1.0:
            last_follow = now
            try:
                mt = os.path.getmtime(args.policy)
                if mt != mtime:
                    ac, sensor = rollout.load_policy(args.policy)
                    accent = SONAR if sensor == "sonar" else LIDAR
                    mtime = mt
                    roll, bg = fresh(seed); end_at = None
                    toast, toast_until = "policy reloaded", now + 2.5
            except (OSError, RuntimeError, EOFError):
                pass

        if not paused and not roll.outcome:
            acc += speed
            while acc >= 1 and not roll.outcome:
                roll.step(); acc -= 1
            if roll.outcome and end_at is None:
                end_at = now
        if end_at and now - end_at > 2.4 and not paused:
            seed += 1; roll, bg = fresh(seed); end_at = None

        # ---------------- render ----------------
        screen.fill(GROUND)
        screen.blit(bg, (0, 0))
        ov.fill((0, 0, 0, 0))
        sc, f = roll.sc, roll.frame
        s, X, Y = xform(sc)
        gx0, gy0, gr = sc["goal"]

        if f["hold"] > 0:
            pygame.draw.circle(ov, (70, 209, 127, 46), (X(gx0), Y(gy0)), int(gr * s))
        pygame.draw.circle(ov, GOAL if f["hold"] > 0 else (70, 209, 127, 110),
                           (X(gx0), Y(gy0)), int(gr * s), 2 if f["hold"] > 0 else 1)

        h = roll.hist
        for i in range(1, len(h)):
            a = int(8 + 46 * i / len(h))
            pygame.draw.line(ov, (201, 213, 225, a), (X(h[i - 1][0]), Y(h[i - 1][1])),
                             (X(h[i][0]), Y(h[i][1])))

        # the policy's rolling obstacle cloud, corrected into the true frame so it
        # sits on the real cones/walls. Cull only points well past the walls (sprawl).
        _wl = sc.get("walls") or {}
        _b = sc["bounds"]
        _xmn = _b[0] - (_wl.get("xmin") or 0.0); _xmx = _b[1] + (_wl.get("xmax") or 0.0)
        _ymn = _b[2] - (_wl.get("ymin") or 0.0); _ymx = _b[3] + (_wl.get("ymax") or 0.0)
        _m = 0.4
        for px, py in f.get("cloud", ()):
            if _xmn - _m < px < _xmx + _m and _ymn - _m < py < _ymx + _m:
                pygame.draw.circle(ov, (*accent, 150), (X(px), Y(py)), 2)

        # sweep: short bright leading beam, fast-fading wedge; no-echo = short stub
        sweep = roll.sweep[-14:]
        nsw = len(sweep)
        half = sc["dr"]["beam_half_deg"]
        for i, (sx, sy, ang, rng, valid) in enumerate(sweep):
            last = i == nsw - 1
            frac = (i + 1) / nsw
            a = 240 if last else int(4 + (110 if valid else 26) * frac ** 4)
            rr = min(rng, min(sc.get("max_range_m", BEAM_MAX_M), 6.0)) if valid else 0.45
            if last and half > 1 and valid:
                wedge = [(X(sx), Y(sy))]
                for k in range(-4, 5):
                    aa = ang + math.radians(half) * k / 4
                    wedge.append((X(sx + rr * math.cos(aa)), Y(sy + rr * math.sin(aa))))
                pygame.draw.polygon(ov, (*accent, 20), wedge)
            pygame.draw.line(ov, (*accent, a), (X(sx), Y(sy)),
                             (X(sx + rr * math.cos(ang)), Y(sy + rr * math.sin(ang))),
                             2 if last else 1)
            if last and valid:
                pygame.draw.circle(ov, accent, (X(sx + rng * math.cos(ang)),
                                                Y(sy + rng * math.sin(ang))), 4)

        so = f.get("scan", (f["x"], f["y"]))
        reach = min(sc.get("max_range_m", BEAM_MAX_M), 6.0)
        pygame.draw.circle(ov, (*accent, 26), (X(so[0]), Y(so[1])), int(reach * s), 1)

        # ground truth along the bearing -- drawn ONLY on a faulty reading (no-echo
        # with something really there, or a big range disagreement)
        _bshown = f["beam_rng"] if f["beam_valid"] else BEAM_MAX_M
        if (f["truth_rng"] < BEAM_MAX_M - 0.05
                and (not f["beam_valid"] or abs(_bshown - f["truth_rng"]) > 0.25)):
            ex = so[0] + f["truth_rng"] * math.cos(f["beam_ang"])
            ey = so[1] + f["truth_rng"] * math.sin(f["beam_ang"])
            pygame.draw.line(ov, (233, 90, 90, 200), (X(so[0]), Y(so[1])), (X(ex), Y(ey)))
            pygame.draw.circle(ov, (233, 90, 90, 220), (X(ex), Y(ey)), 3)

        def _chassis_pts(cx, cy, yaw):
            ca, sa = math.cos(-yaw), math.sin(-yaw)
            hl, hw = ROBOT_HALF_L * s, ROBOT_HALF_W * s
            return [(cx + dx * ca - dy * sa, cy + dx * sa + dy * ca)
                    for dx, dy in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]

        # odometry ghost: where the policy thinks it is (rect)
        rp = ROBOT_RADIUS * s
        if math.hypot(f["x"] - f["ox"], f["y"] - f["oy"]) > 0.04:
            pygame.draw.line(ov, (201, 213, 225, 70), (X(f["x"]), Y(f["y"])),
                             (X(f["ox"]), Y(f["oy"])))
            pygame.draw.polygon(ov, (201, 213, 225, 80),
                                _chassis_pts(X(f["ox"]), Y(f["oy"]), f["oyaw"]), 1)

        screen.blit(ov, (0, 0))

        # robot -- oriented chassis rectangle (TRUE pose); this is the cone-contact footprint
        rc = (int(X(f["x"])), int(Y(f["y"])))
        _cp = _chassis_pts(rc[0], rc[1], f["yaw"])
        pygame.draw.polygon(screen, (11, 15, 22), _cp)
        pygame.draw.polygon(screen, accent, _cp, 2)
        _hl = ROBOT_HALF_L * s
        tip = (rc[0] + math.cos(-f["yaw"]) * _hl * 1.6, rc[1] + math.sin(-f["yaw"]) * _hl * 1.6)
        base = f["yaw"]
        p2 = (rc[0] + math.cos(-base + 2.4) * rp * 0.9, rc[1] + math.sin(-base + 2.4) * rp * 0.9)
        p3 = (rc[0] + math.cos(-base - 2.4) * rp * 0.9, rc[1] + math.sin(-base - 2.4) * rp * 0.9)
        pygame.draw.polygon(screen, accent, [tip, p2, p3])

        if roll.outcome:
            c = OUT_COL[roll.outcome]
            tint = pygame.Surface((SW, H), pygame.SRCALPHA)
            tint.fill((*c, 26))
            screen.blit(tint, (0, 0))
            big = disp_l.render(roll.outcome.replace("_", " ").upper(), True, c)
            screen.blit(big, (SW // 2 - big.get_width() // 2, H // 2 - 18))

        # ---------------- telemetry panel ----------------
        pygame.draw.rect(screen, PANEL_BG, pygame.Rect(SW, 0, PANEL, H))
        pygame.draw.line(screen, HAIR, (SW, 0), (SW, H))
        px = SW + 22
        y = [20]

        def grp(title):
            y[0] += 8
            screen.blit(mono_s.render(title.upper(), True, INK_DIM), (px, y[0]))
            y[0] += 15
            pygame.draw.line(screen, HAIR, (px, y[0]), (SW + PANEL - 22, y[0]))
            y[0] += 8

        def row(k, v, col=INK):
            screen.blit(mono_s.render(k, True, INK_DIM), (px, y[0]))
            t = mono.render(v, True, col)
            screen.blit(t, (SW + PANEL - 22 - t.get_width(), y[0] - 1))
            y[0] += 19

        screen.blit(disp.render("RANGE", True, accent), (px, y[0])); y[0] += 22
        screen.blit(mono_s.render(
            f"{ac.hidden}-UNIT GRU   SEED {seed}", True, INK_FAINT), (px, y[0])); y[0] += 6

        bd = wrap180(math.degrees(f["beam_ang"] - f["yaw"]))
        grp(f"sensor · {'ultrasonic' if sensor == 'sonar' else 'lidar'}")
        row("bearing", f"{bd:+.1f}°")
        row("range", f"{f['beam_rng']:.2f} m" if f["beam_valid"] else "—")
        row("echo", "yes" if f["beam_valid"] else "no",
            accent if f["beam_valid"] else INK_DIM)
        miss = (not f["beam_valid"]) and f["truth_rng"] < BEAM_MAX_M - 0.02
        if miss:
            row("true range", f"{f['truth_rng']:.2f} m  (missed)", CONE)
        grp("command")
        row("v", f"{f['cmd_v']:.2f} m/s")
        row("ω", f"{f['cmd_w']:+.2f} rad/s")
        grp("policy")
        row("value est.", f"{f['value']:+.2f}")
        row("return Σ", f"{roll.ret:+.2f}", accent)
        row("step reward", f"{f['reward']:+.3f}")
        grp("range state")
        row("goal dist", f"{math.hypot(f['x'] - gx0, f['y'] - gy0):.2f} m")
        row("min clearance", f"{f['clear_cm']:.1f} cm", CONE if f["clear_cm"] < 8 else INK)
        row("goal hold", f"{f['hold']} / {sc['hold_req']}")
        row("t", f"{f['t']:.1f} s")
        dpos = math.hypot(f["x"] - f["ox"], f["y"] - f["oy"]) * 100.0
        dyaw = wrap180(math.degrees(f["yaw"] - f["oyaw"]))
        grp("odometry drift")
        row("position", f"{dpos:.1f} cm", CONE if dpos > 40 else INK)
        row("heading", f"{dyaw:+.1f}°", CONE if abs(dyaw) > 25 else INK)
        if show_dr:
            grp("this run's draw")
            for k, v in sc["dr"].items():
                row(k.replace("_", " "), str(v))

        foot = f"{'PAUSED' if paused else 'PLAY'}   {speed:g}×"
        if args.pinned:
            foot += "   PERFECT-SIM"
        if args.follow:
            foot += "   · following .pt"
        screen.blit(mono_s.render(foot, True, INK_DIM), (14, H - 40))
        screen.blit(mono_s.render(
            "space pause   . next   , replay   n seed   d dr   [ ] speed   p perfect   esc quit",
            True, INK_FAINT), (14, H - 22))
        if toast and now < toast_until:
            screen.blit(mono.render(toast, True, accent), (14, H - 62))

        pygame.display.flip()
        clock.tick(60)

    pygame.quit()


if __name__ == "__main__":
    main()
