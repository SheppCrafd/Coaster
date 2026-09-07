"""
view2d.py  --  watch a trained policy drive the cone course, live, in a window.

Same 2-D world the policy trains on (env.AvoidEnv / world2d), deterministic
actions, rendered as a persistence-scope instrument: taped footprint grid, cones
as blips with clearance rings, the range sensor's sweep drawn with phosphor
decay and a leading-edge bloom, the robot's motion trail, the odometry ghost,
and a telemetry rail. Same "RANGE" identity as viewer_template.html / the live
dashboard -- shared tokens, type, and sweep afterglow.

    python sim/rl/view2d.py                                  # policy_lidar.pt, hero course
    python sim/rl/view2d.py --policy sim/rl/checkpoints/policy_ultrasonic.pt
    python sim/rl/view2d.py --course heldout --follow        # reload the .pt as training rewrites it

keys:  space pause   . next ep   , replay   n random seed   d DR panel
       [ ] speed   p toggle perfect-sim   f fit window   esc quit

The shareable browser version is  view_web.py.
"""

from __future__ import annotations

import argparse
import math
import os
import pickle
import sys
import time
import zipfile

sys.path.insert(0, os.path.dirname(__file__))

# keep SDL lean + predictable: no audio device probing (a stalled/absent audio
# driver on Windows can add seconds to init), no joystick subsystem.
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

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

# ---- RANGE instrument palette -- verbatim from viewer_template.html ---------- #
GROUND     = (7, 11, 16)        # --ground  #070b10
PANEL_BG   = (13, 20, 28)       # --panel   #0d141c
PANEL_2    = (19, 32, 41)       # --panel-2 #132029
HAIR       = (28, 43, 51)       # --hair / --grid  #1c2b33
INK        = (143, 163, 173)    # --ink      #8fa3ad
INK_DIM    = (74, 92, 101)      # --ink-dim  #4a5c65
INK_FAINT  = (51, 66, 75)       # --ink-faint #33424b
LIDAR      = (56, 240, 204)     # --lidar    #38f0cc
SONAR      = (255, 182, 72)     # --sonar    #ffb648
CLEARED    = (70, 209, 127)     # --cleared  #46d17f
COLLISION  = (255, 84, 112)     # --collision #ff5470
OOB        = (255, 182, 72)     # --oob      #ffb648
TIMEOUT    = (74, 92, 101)      # --timeout  #4a5c65
OUT_COL = {"cleared": CLEARED, "collision": COLLISION,
           "out_of_bounds": OOB, "timeout": TIMEOUT, "?": INK_DIM}

TRAIL_LEN = 260
SWEEP_LEN = 90
SWEEP_DRAW = 14                 # how many recent sweep samples get drawn (wedge length)
PANEL_W = 328                   # telemetry rail -- matches the HTML grid column
MAX_STEPS_PER_FRAME = 20        # cap catch-up so a high speed can't stall the window

DEFAULT_POLICY = os.path.join(os.path.dirname(__file__), "checkpoints", "policy_lidar.pt")

# torch.load on a checkpoint mid-write can fail many ways; --follow must shrug them all off
_LOAD_ERRORS = (OSError, RuntimeError, EOFError, KeyError, ValueError,
                pickle.UnpicklingError, zipfile.BadZipFile)


def wrap180(deg: float) -> float:
    return (deg + 540.0) % 360.0 - 180.0


# --------------------------------------------------------------------------- #
class TextCache:
    """font.render is not free and the rail re-renders ~30 strings a frame, most
    of them unchanged. Memoise (text, colour) -> Surface; the label strings are
    static and only a couple of values change per frame, so this collapses the
    per-frame render cost to near nothing."""

    __slots__ = ("_f", "_c", "_cap")

    def __init__(self, font: "pygame.font.Font", cap: int = 768):
        self._f = font
        self._c: dict = {}
        self._cap = cap

    def render(self, text: str, colour) -> "pygame.Surface":
        key = (text, colour)
        s = self._c.get(key)
        if s is None:
            if len(self._c) >= self._cap:
                self._c.clear()
            s = self._f.render(text, True, colour).convert_alpha()
            self._c[key] = s
        return s


def _pick_font(names: str, size: int, bold: bool = False) -> "pygame.font.Font":
    """First installed family from a comma list, else pygame's default face."""
    for name in names.split(","):
        path = pygame.font.match_font(name.strip(), bold=bold)
        if path:
            return pygame.font.Font(path, size)
    return pygame.font.SysFont(names, size, bold=bold)


def _tracked(cache: TextCache, text: str, colour, tracking: int) -> "pygame.Surface":
    """Render text with fixed letter-spacing (pygame has none). Used only for the
    RANGE wordmark + group headers, so the extra per-glyph blits are cheap."""
    glyphs = [cache.render(ch, colour) for ch in text]
    w = sum(g.get_width() for g in glyphs) + tracking * max(0, len(glyphs) - 1)
    h = max((g.get_height() for g in glyphs), default=1)
    surf = pygame.Surface((max(1, w), h), pygame.SRCALPHA)
    x = 0
    for g in glyphs:
        surf.blit(g, (x, 0))
        x += g.get_width() + tracking
    return surf


def _scanlines(w: int, h: int) -> "pygame.Surface":
    """The device is a persistence scope: faint 2px horizontal scanlines over the
    tube (matches the HTML's repeating-linear-gradient)."""
    s = pygame.Surface((w, h), pygame.SRCALPHA)
    line = (0, 0, 0, 40)
    for y in range(0, h, 3):
        pygame.draw.line(s, line, (0, y), (w, y))
    return s.convert_alpha()


def _vignette(w: int, h: int) -> "pygame.Surface":
    """Corner/edge darkening -- the only shadow in the instrument, and a diegetic
    one (a CRT tube falls off at the edges)."""
    s = pygame.Surface((w, h), pygame.SRCALPHA)
    cx, cy = w / 2.0, h / 2.0
    maxd = math.hypot(cx, cy)
    step = 4
    for yy in range(0, h, step):
        for xx in range(0, w, step):
            d = math.hypot(xx - cx, yy - cy) / maxd
            if d > 0.62:
                a = int(min(150, (d - 0.62) / 0.38 * 150))
                if a > 0:
                    s.fill((0, 0, 0, a), (xx, yy, step, step))
    pygame.draw.rect(s, (255, 255, 255, 6), s.get_rect(), 1)
    return s.convert_alpha()


def _bloom(colour, r: int = 13) -> "pygame.Surface":
    """A small additive radial for the sweep's leading edge -- blitted with
    BLEND_RGB_ADD so the beam tip blooms like phosphor."""
    s = pygame.Surface((r * 2, r * 2), pygame.SRCALPHA)
    for rr in range(r, 0, -1):
        a = int(90 * (1.0 - rr / r) ** 2)
        pygame.draw.circle(s, (*colour, a), (r, r), rr)
    return s.convert_alpha()


# --------------------------------------------------------------------------- #
class Rollout:
    """One live episode of the policy, advanced a step at a time."""

    def __init__(self, ac, sensor, seed, course, pinned, curriculum, hybrid=True):
        self.ac, self.sensor = ac, sensor
        self.hybrid = hybrid
        self.env = AvoidEnv(sensor, pinned=pinned, seed=seed, course_mode=course)
        if curriculum < 1.0:
            self.env.set_curriculum(curriculum)
        self.obs, _ = self.env.reset()
        self.h = ac.initial_state(1)
        self.driver = rollout.HybridDriver(self.env, sensor) if hybrid else None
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
                "cloud": [[float(p[0]), float(p[1])] for p in self.env._omap_true.points()],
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
        if self.hybrid:
            self.obs, self.h, fr, self.ret, done, oc = rollout.step_frame_hybrid(
                self.env, self.ac, self.h, self.obs, self.ret, self.driver)
        else:
            self.obs, self.h, fr, self.ret, done, oc = rollout.step_frame(
                self.env, self.ac, self.h, self.obs, self.ret)
        fr["cmd_v"] = (fr["cmd_v"] * 0.5 + 0.5) * V_MAX     # raw action -> m/s for the panel
        fr["cmd_w"] = fr["cmd_w"] * W_MAX
        self.frame = fr
        self._record()
        if done:
            self.outcome = oc or "?"


# --------------------------------------------------------------------------- #
def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default=DEFAULT_POLICY)
    ap.add_argument("--course", choices=["hero", "random", "heldout"], default="hero")
    ap.add_argument("--seed", type=int, default=10_000)
    ap.add_argument("--pinned", action="store_true")
    ap.add_argument("--curriculum", type=float, default=1.0)
    ap.add_argument("--follow", action="store_true",
                    help="reload the checkpoint whenever its mtime changes")
    ap.add_argument("--raw", action="store_true",
                    help="drive with the net's raw action head (the IGNORED deploy path, "
                         "~5%%). Default: the real hybrid pipeline (loc + tracker + navigator).")
    ap.add_argument("--size", type=int, default=1180)
    args = ap.parse_args()

    if not os.path.exists(args.policy):
        sys.exit(f"no checkpoint at {args.policy} -- train one first, or pass --policy")

    # crisp on a Windows HiDPI display instead of OS bitmap-scaled
    if sys.platform == "win32":
        try:
            import ctypes
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass

    pygame.display.init()
    pygame.font.init()
    pygame.key.set_repeat(0)
    pygame.display.set_caption("Range · policy rollout")

    try:
        ac, sensor = rollout.load_policy(args.policy)
    except _LOAD_ERRORS as e:
        sys.exit(f"could not load {args.policy}: {e}")
    accent = SONAR if sensor == "sonar" else LIDAR
    try:
        mtime = os.path.getmtime(args.policy)
    except OSError:
        mtime = 0.0
    seed = args.seed

    # ---- layout state (recomputed on resize) ---- #
    W = max(720, args.size)
    H = int(W * 0.62)
    SW = W - PANEL_W
    screen = pygame.display.set_mode((W, H), pygame.RESIZABLE)
    ov = pygame.Surface((SW, H), pygame.SRCALPHA).convert_alpha()
    scan_layer = _scanlines(SW, H)
    vig_layer = _vignette(SW, H)

    mono = _pick_font("jetbrains mono,cascadia mono,consolas,dejavu sans mono,menlo,monospace", 13)
    mono_s = _pick_font("jetbrains mono,cascadia mono,consolas,dejavu sans mono,menlo,monospace", 11)
    disp = _pick_font("saira semi condensed,oswald,bebas neue,segoe ui,arial,sans-serif", 15, bold=True)
    disp_l = _pick_font("saira semi condensed,oswald,bebas neue,segoe ui,arial,sans-serif", 30, bold=True)
    tc = TextCache(mono)
    tc_s = TextCache(mono_s)
    tc_d = TextCache(disp)
    bloom = _bloom(accent)
    clock = pygame.time.Clock()

    _xf_cache: dict = {}
    _bg_cache: dict = {}

    def xform(sc):
        # bounds + window size fully determine the transform; every hero episode
        # shares the same footprint, so this is really computed once, not per frame.
        w = sc.get("walls") or {}
        gp = lambda k: (w.get(k) or 0.0)
        b = sc["bounds"]
        vb = (b[0] - gp("xmin"), b[1] + gp("xmax"), b[2] - gp("ymin"), b[3] + gp("ymax"))
        key = (SW, H, vb)
        cached = _xf_cache.get(key)
        if cached is not None:
            return cached
        xmin, xmax, ymin, ymax = vb
        span_x = max(1e-6, xmax - xmin)
        span_y = max(1e-6, ymax - ymin)
        pad = 34
        s = min((SW - 2 * pad) / span_x, (H - 2 * pad) / span_y)
        ox = (SW - s * span_x) / 2
        oy = (H - s * span_y) / 2
        # int coords -- pygame.draw rejects numpy scalars (course_generator uses
        # numpy's rng, so bounds are np.float64), and pixels are ints anyway
        cached = (s, (lambda x: int(ox + (x - xmin) * s)),
                  (lambda y: int(H - (oy + (y - ymin) * s))))
        _xf_cache[key] = cached
        return cached

    def build_bg(sc):
        """Static geometry -> one Surface. Keyed on the transform, so replay / next
        seed on the same footprint reuse it instead of redrawing every line."""
        s, X, Y = xform(sc)
        key = (SW, H, round(s, 4), X(sc["bounds"][0]), Y(sc["bounds"][2]),
               tuple(tuple(round(v, 4) for v in c) for c in sc["cones"]),
               tuple(round(v, 4) for v in sc["goal"]),
               tuple(sorted((sc.get("walls") or {}).items())))
        cached = _bg_cache.get(key)
        if cached is not None:
            return cached
        bg = pygame.Surface((SW, H))
        bg.fill(GROUND)
        xmin, xmax, ymin, ymax = sc["bounds"]
        grid = pygame.Surface((SW, H), pygame.SRCALPHA)
        for gx in np.arange(math.ceil(xmin * 2) / 2, xmax + 1e-6, 0.5):
            pygame.draw.line(grid, (143, 163, 173, 14), (X(gx), Y(ymin)), (X(gx), Y(ymax)))
        for gy in np.arange(math.ceil(ymin * 2) / 2, ymax + 1e-6, 0.5):
            pygame.draw.line(grid, (143, 163, 173, 14), (X(xmin), Y(gy)), (X(xmax), Y(gy)))
        pygame.draw.rect(grid, (143, 163, 173, 46),
                         pygame.Rect(X(xmin), Y(ymax), (xmax - xmin) * s, (ymax - ymin) * s), 1)
        # physical walls a setback gap beyond the tape; a null side is an opening
        wl = sc.get("walls") or {}
        wx0, wx1 = xmin - (wl.get("xmin") or 0.0), xmax + (wl.get("xmax") or 0.0)
        wy0, wy1 = ymin - (wl.get("ymin") or 0.0), ymax + (wl.get("ymax") or 0.0)
        WC = (143, 163, 173, 96)
        if wl.get("xmin") is not None:
            pygame.draw.line(grid, WC, (X(wx0), Y(wy0)), (X(wx0), Y(wy1)), 2)
        if wl.get("xmax") is not None:
            pygame.draw.line(grid, WC, (X(wx1), Y(wy0)), (X(wx1), Y(wy1)), 2)
        if wl.get("ymin") is not None:
            pygame.draw.line(grid, WC, (X(wx0), Y(wy0)), (X(wx1), Y(wy0)), 2)
        if wl.get("ymax") is not None:
            pygame.draw.line(grid, WC, (X(wx0), Y(wy1)), (X(wx1), Y(wy1)), 2)
        for cx, cy, cr in sc["cones"]:
            pygame.draw.circle(grid, (*COLLISION, 44), (X(cx), Y(cy)),
                               int((cr + ROBOT_RADIUS) * s), 1)
        bg.blit(grid, (0, 0))
        gx0, gy0, gr = sc["goal"]
        pygame.draw.circle(bg, (13, 30, 21), (int(X(gx0)), int(Y(gy0))), int(gr * s))
        for cx, cy, cr in sc["cones"]:
            pygame.draw.circle(bg, COLLISION, (int(X(cx)), int(Y(cy))), max(3, int(cr * s)))
        bg = bg.convert()
        if len(_bg_cache) > 8:
            _bg_cache.clear()
        _bg_cache[key] = bg
        return bg

    def fresh(s):
        r = Rollout(ac, sensor, s, args.course, args.pinned, args.curriculum, hybrid=not args.raw)
        return r, build_bg(r.sc)

    def relayout(nw, nh):
        nonlocal W, H, SW, screen, ov, scan_layer, vig_layer
        W = max(720, nw)
        H = max(440, nh)
        SW = max(320, W - PANEL_W)
        screen = pygame.display.set_mode((W, H), pygame.RESIZABLE)
        ov = pygame.Surface((SW, H), pygame.SRCALPHA).convert_alpha()
        scan_layer = _scanlines(SW, H)
        vig_layer = _vignette(SW, H)
        _xf_cache.clear()
        _bg_cache.clear()

    roll, bg = fresh(seed)
    paused = False
    show_dr = True
    speed = 2.0
    acc = 0.0
    end_at = None
    toast = ""
    toast_until = 0.0
    last_follow = 0.0
    fps = 0.0

    running = True
    try:
        while running:
            now = time.time()
            for e in pygame.event.get():
                if e.type == pygame.QUIT:
                    running = False
                elif e.type == pygame.VIDEORESIZE:
                    relayout(e.w, e.h)
                    bg = build_bg(roll.sc)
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
                        seed = int(np.random.randint(1, 1_000_000))
                        roll, bg = fresh(seed); end_at = None
                    elif e.key == pygame.K_d:
                        show_dr = not show_dr
                    elif e.key == pygame.K_f:
                        relayout(args.size, int(args.size * 0.62))
                        bg = build_bg(roll.sc)
                    elif e.key == pygame.K_p:
                        args.pinned = not args.pinned
                        roll, bg = fresh(seed); end_at = None
                        toast = f"perfect-sim {'ON' if args.pinned else 'off'}"
                        toast_until = now + 2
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
                        bloom = _bloom(accent)
                        mtime = mt
                        roll, bg = fresh(seed); end_at = None
                        toast = "policy reloaded"; toast_until = now + 2.5
                except _LOAD_ERRORS:
                    pass

            if not paused and not roll.outcome:
                acc += speed
                stepped = 0
                while acc >= 1 and not roll.outcome and stepped < MAX_STEPS_PER_FRAME:
                    roll.step(); acc -= 1; stepped += 1
                if acc > MAX_STEPS_PER_FRAME:        # don't let the backlog spiral
                    acc = 0.0
                if roll.outcome and end_at is None:
                    end_at = now
            if end_at and now - end_at > 2.4 and not paused:
                seed += 1; roll, bg = fresh(seed); end_at = None

            try:
                _render(screen, ov, bg, scan_layer, vig_layer, roll, xform, accent,
                        sensor, ac, seed, show_dr, paused, speed, args, tc, tc_s, tc_d,
                        disp, disp_l, bloom, end_at, now, toast, toast_until, fps,
                        SW, H)
            except pygame.error as ex:              # display lost on a lock/unlock -- ride it out
                print(f"[view] render skipped: {ex}", file=sys.stderr)

            pygame.display.flip()
            clock.tick(60)
            fps = clock.get_fps()
    finally:
        pygame.quit()


def _render(screen, ov, bg, scan_layer, vig_layer, roll, xform, accent, sensor, ac,
            seed, show_dr, paused, speed, args, tc, tc_s, tc_d, disp, disp_l, bloom,
            end_at, now, toast, toast_until, fps, SW, H):
    screen.fill(GROUND)
    screen.blit(bg, (0, 0))
    ov.fill((0, 0, 0, 0))
    sc, f = roll.sc, roll.frame
    s, X, Y = xform(sc)
    gx0, gy0, gr = sc["goal"]

    # goal disc
    if f["hold"] > 0:
        pygame.draw.circle(ov, (*CLEARED, 46), (X(gx0), Y(gy0)), int(gr * s))
    pygame.draw.circle(ov, CLEARED if f["hold"] > 0 else (*CLEARED, 110),
                       (X(gx0), Y(gy0)), int(gr * s), 2 if f["hold"] > 0 else 1)

    # motion trail -- fades in toward the robot
    h = roll.hist
    for i in range(1, len(h)):
        a = int(8 + 46 * i / len(h))
        pygame.draw.line(ov, (*INK, a), (X(h[i - 1][0]), Y(h[i - 1][1])),
                         (X(h[i][0]), Y(h[i][1])))

    # the policy's rolling obstacle cloud, corrected into the true frame so it
    # sits on the real cones/walls. Cull only points well past the walls (sprawl).
    _wl = sc.get("walls") or {}
    _b = sc["bounds"]
    _xmn = _b[0] - (_wl.get("xmin") or 0.0); _xmx = _b[1] + (_wl.get("xmax") or 0.0)
    _ymn = _b[2] - (_wl.get("ymin") or 0.0); _ymx = _b[3] + (_wl.get("ymax") or 0.0)
    _m = 0.15
    for px, py in f.get("cloud", ()):
        if _xmn - _m < px < _xmx + _m and _ymn - _m < py < _ymx + _m:
            pygame.draw.circle(ov, (*accent, 150), (X(px), Y(py)), 2)

    # sweep: fast-fading phosphor wedge, bright leading beam, no-echo = short stub
    sweep = roll.sweep[-SWEEP_DRAW:]
    nsw = len(sweep)
    half = sc["dr"]["beam_half_deg"]
    reach_cap = min(sc.get("max_range_m", BEAM_MAX_M), 6.0)
    for i, (sx, sy, ang, rng, valid) in enumerate(sweep):
        last = i == nsw - 1
        frac = (i + 1) / nsw
        a = 240 if last else int(4 + (110 if valid else 26) * frac ** 4)
        rr = min(rng, reach_cap) if valid else 0.45
        if last and half > 1 and valid:      # sonar: cone width = two faint edge rays
            for e2 in (-math.radians(half), math.radians(half)):
                pygame.draw.line(ov, (*accent, 26), (X(sx), Y(sy)),
                                 (X(sx + rr * math.cos(ang + e2)),
                                  Y(sy + rr * math.sin(ang + e2))), 1)
        pygame.draw.line(ov, (*accent, a), (X(sx), Y(sy)),
                         (X(sx + rr * math.cos(ang)), Y(sy + rr * math.sin(ang))),
                         2 if last else 1)
        if last and valid:
            pygame.draw.circle(ov, accent, (X(sx + rng * math.cos(ang)),
                                            Y(sy + rng * math.sin(ang))), 4)

    so = f.get("scan", (f["x"], f["y"]))
    reach = reach_cap
    pygame.draw.circle(ov, (*accent, 26), (X(so[0]), Y(so[1])), int(reach * s), 1)

    # ground truth along the bearing -- only on a faulty reading
    _bshown = f["beam_rng"] if f["beam_valid"] else BEAM_MAX_M
    if (f["truth_rng"] < BEAM_MAX_M - 0.05
            and (not f["beam_valid"] or abs(_bshown - f["truth_rng"]) > 0.25)):
        ex = so[0] + f["truth_rng"] * math.cos(f["beam_ang"])
        ey = so[1] + f["truth_rng"] * math.sin(f["beam_ang"])
        pygame.draw.line(ov, (*COLLISION, 200), (X(so[0]), Y(so[1])), (X(ex), Y(ey)))
        pygame.draw.circle(ov, (*COLLISION, 220), (X(ex), Y(ey)), 3)

    def _chassis_pts(cx, cy, yaw):
        ca, sa = math.cos(-yaw), math.sin(-yaw)
        hl, hw = ROBOT_HALF_L * s, ROBOT_HALF_W * s
        return [(cx + dx * ca - dy * sa, cy + dx * sa + dy * ca)
                for dx, dy in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]

    # odometry ghost: where the policy thinks it is
    rp = ROBOT_RADIUS * s
    if math.hypot(f["x"] - f["ox"], f["y"] - f["oy"]) > 0.04:
        pygame.draw.line(ov, (*INK, 70), (X(f["x"]), Y(f["y"])),
                         (X(f["ox"]), Y(f["oy"])))
        pygame.draw.polygon(ov, (*INK, 80),
                            _chassis_pts(X(f["ox"]), Y(f["oy"]), f["oyaw"]), 1)

    screen.blit(ov, (0, 0))

    # sweep leading-edge bloom (additive) -- the one place the instrument glows
    if sweep:
        sx, sy, ang, rng, valid = sweep[-1]
        if valid:
            bx = X(sx + min(rng, reach_cap) * math.cos(ang))
            by = Y(sy + min(rng, reach_cap) * math.sin(ang))
            screen.blit(bloom, (bx - bloom.get_width() // 2, by - bloom.get_height() // 2),
                        special_flags=pygame.BLEND_RGB_ADD)

    # scope overlays: scanlines then vignette
    screen.blit(scan_layer, (0, 0))
    screen.blit(vig_layer, (0, 0))

    # robot -- oriented chassis rectangle (TRUE pose); this is the contact footprint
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

    # outcome: one CRT pulse (0.85 -> 0 over ~1s), then a steady tint + word
    if roll.outcome:
        c = OUT_COL.get(roll.outcome, INK_DIM)
        held = (now - end_at) if end_at else 0.0
        pulse = max(0.0, 0.85 - held) if held < 1.0 else 0.0
        base_a = 22 + int(60 * pulse)
        tint = pygame.Surface((SW, H), pygame.SRCALPHA)
        tint.fill((*c, base_a))
        screen.blit(tint, (0, 0))
        big = disp_l.render(roll.outcome.replace("_", " ").upper(), True, c)
        big = pygame.transform.rotozoom(big, 0, 1.0)
        screen.blit(big, (SW // 2 - big.get_width() // 2, H // 2 - big.get_height() // 2))

    _panel(screen, roll, sc, f, accent, sensor, ac, seed, show_dr, tc, tc_s, tc_d,
           disp, paused, speed, args, toast, toast_until, now, fps, SW, H)


def _panel(screen, roll, sc, f, accent, sensor, ac, seed, show_dr, tc, tc_s, tc_d,
           disp, paused, speed, args, toast, toast_until, now, fps, SW, H):
    pygame.draw.rect(screen, PANEL_BG, pygame.Rect(SW, 0, SW + PANEL_W, H))
    pygame.draw.line(screen, HAIR, (SW, 0), (SW, H))
    px = SW + 22
    right = SW + PANEL_W - 22
    gx0, gy0, gr = sc["goal"]
    y = [20]

    def grp(title):
        y[0] += 10
        lbl = _tracked(tc_s, title.upper(), INK_DIM, 3)
        screen.blit(lbl, (px, y[0]))
        ly = y[0] + lbl.get_height() // 2
        pygame.draw.line(screen, HAIR, (px + lbl.get_width() + 10, ly), (right, ly))
        y[0] += lbl.get_height() + 10

    def row(k, v, col=INK):
        screen.blit(tc_s.render(k, INK_DIM), (px, y[0] + 1))
        t = tc.render(v, col)
        screen.blit(t, (right - t.get_width(), y[0]))
        y[0] += 19

    # wordmark: ⌖ + RANGE, tracked, with a faint accent glow on the glyph
    mark = tc_d.render("⌖", accent)
    screen.blit(mark, (px, y[0] + 2), special_flags=pygame.BLEND_RGB_ADD)
    screen.blit(mark, (px, y[0] + 2))
    screen.blit(_tracked(tc_d, "RANGE", INK, 5), (px + mark.get_width() + 10, y[0] + 2))
    y[0] += 24
    screen.blit(tc_s.render(f"{ac.hidden}-UNIT GRU · SEED {seed}", INK_FAINT), (px, y[0]))
    y[0] += 8

    bd = wrap180(math.degrees(f["beam_ang"] - f["yaw"]))
    grp(f"sensor · {'ultrasonic' if sensor == 'sonar' else 'lidar'}")
    row("bearing", f"{bd:+.1f}°")
    row("range", f"{f['beam_rng']:.2f} m" if f["beam_valid"] else "—")
    row("echo", "yes" if f["beam_valid"] else "no",
        accent if f["beam_valid"] else INK_DIM)
    if (not f["beam_valid"]) and f["truth_rng"] < BEAM_MAX_M - 0.02:
        row("true range", f"{f['truth_rng']:.2f} m  (missed)", COLLISION)

    grp("command")
    row("v", f"{f['cmd_v']:.2f} m/s")
    row("ω", f"{f['cmd_w']:+.2f} rad/s")

    grp("policy")
    row("value est.", f"{f['value']:+.2f}")
    row("return Σ", f"{roll.ret:+.2f}", accent)
    row("step reward", f"{f['reward']:+.3f}")

    grp("range state")
    row("goal dist", f"{math.hypot(f['x'] - gx0, f['y'] - gy0):.2f} m")
    row("min clearance", f"{f['clear_cm']:.1f} cm", COLLISION if f["clear_cm"] < 8 else INK)
    row("goal hold", f"{f['hold']} / {sc['hold_req']}")
    row("t", f"{f['t']:.1f} s")

    dpos = math.hypot(f["x"] - f["ox"], f["y"] - f["oy"]) * 100.0
    dyaw = wrap180(math.degrees(f["yaw"] - f["oyaw"]))
    grp("odometry drift")
    row("position", f"{dpos:.1f} cm", COLLISION if dpos > 40 else INK)
    row("heading", f"{dyaw:+.1f}°", COLLISION if abs(dyaw) > 25 else INK)

    if show_dr:
        grp("this run's draw")
        for k, v in sc["dr"].items():
            row(k.replace("_", " "), str(v))

    foot = f"{'PAUSED' if paused else 'PLAY'}   {speed:g}×"
    if args.pinned:
        foot += "   PERFECT-SIM"
    if args.follow:
        foot += "   · following .pt"
    screen.blit(tc_s.render(foot, INK_DIM), (14, H - 40))
    screen.blit(tc_s.render(
        "space pause   . next   , replay   n seed   d dr   [ ] speed   p perfect   f fit   esc quit",
        INK_FAINT), (14, H - 22))
    screen.blit(tc_s.render(f"{fps:4.0f} fps", INK_FAINT), (SW - 66, H - 22))
    if toast and now < toast_until:
        screen.blit(tc.render(toast, accent), (14, H - 62))


if __name__ == "__main__":
    main()
