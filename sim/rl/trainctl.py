"""
trainctl.py  --  a small RANGE control panel for a running train.py.

train.py runs headless (no window, no TTY), so this is the keyboard for it. Every
hotkey writes one word into  sim/rl/checkpoints/_ctl_<sensor>.cmd ; the trainer
polls that file every ~128 steps and acts. The panel also tails
_ctl_<sensor>.status so you can watch step / success / curriculum live. Nothing
here touches training speed or the recipe -- it only saves, pauses, spawns
viewers, or stops.

    python sim/rl/trainctl.py                    # both sensors
    python sim/rl/trainctl.py --sensor lidar     # target one

hotkeys (hold Ctrl):
    Ctrl+S  save -> deployable policy + a checkpoint
    Ctrl+P  pause / unpause
    Ctrl+K  checkpoint only (timestamped)
    Ctrl+V  open the HTML trace + a live pygame window
    Ctrl+G  bake viewer.html only (no window)
    Ctrl+E  export ONNX from the current weights
    Ctrl+B  keep a labelled pick (policy_<sensor>_pick_<step>.pt)
    Ctrl+L  force a status line into the training log
    Ctrl+Q  graceful stop: checkpoint, then finish + export
    Ctrl+X  abort: checkpoint, then exit now
    Tab     cycle target: both -> lidar -> ultrasonic
    esc     close this panel  (training keeps running)
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time

os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

try:
    import pygame
except ImportError:
    sys.exit("this panel needs pygame:  pip install pygame")

CKPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "checkpoints")
SENSORS = ("lidar", "ultrasonic")
ENV_NAME = {"lidar": "lidar", "ultrasonic": "sonar"}   # train.py's internal sensor name

# ---- RANGE tokens -- verbatim from viewer_template.html -------------------- #
GROUND    = (7, 11, 16)
PANEL_BG  = (13, 20, 28)
HAIR      = (28, 43, 51)
INK       = (143, 163, 173)
INK_DIM   = (74, 92, 101)
INK_FAINT = (51, 66, 75)
LIDAR     = (56, 240, 204)
SONAR     = (255, 182, 72)
CLEARED   = (70, 209, 127)
COLLISION = (255, 84, 112)

# hotkey -> control word
KEYMAP = {
    pygame.K_s: "save", pygame.K_p: "toggle", pygame.K_k: "checkpoint",
    pygame.K_v: "view", pygame.K_g: "bake", pygame.K_e: "export",
    pygame.K_b: "pick", pygame.K_l: "status", pygame.K_q: "stop",
    pygame.K_x: "abort",
}
LEGEND = [
    ("Ctrl+S", "save + checkpoint"), ("Ctrl+P", "pause / unpause"),
    ("Ctrl+K", "checkpoint only"), ("Ctrl+V", "html + pygame views"),
    ("Ctrl+G", "bake viewer.html"), ("Ctrl+E", "export onnx"),
    ("Ctrl+B", "keep a pick"), ("Ctrl+L", "status to log"),
    ("Ctrl+Q", "graceful stop"), ("Ctrl+X", "abort now"),
]


def _pick_font(names, size, bold=False):
    for name in names.split(","):
        p = pygame.font.match_font(name.strip(), bold=bold)
        if p:
            return pygame.font.Font(p, size)
    return pygame.font.SysFont(names, size, bold=bold)


def _send(word: str, targets) -> None:
    for disp in targets:
        path = os.path.join(CKPT, f"_ctl_{ENV_NAME[disp]}.cmd")
        try:
            with open(path, "a") as fh:
                fh.write(word + "\n")
        except OSError as ex:
            print(f"[trainctl] could not write {path}: {ex}", file=sys.stderr)


def _status(disp: str) -> dict | None:
    path = os.path.join(CKPT, f"_ctl_{ENV_NAME[disp]}.status")
    try:
        with open(path) as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return None


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sensor", choices=SENSORS, default=None,
                    help="target just one sensor (default: both)")
    args = ap.parse_args()

    if sys.platform == "win32":
        try:
            import ctypes
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass

    pygame.display.init()
    pygame.font.init()
    pygame.key.set_repeat(0)
    pygame.display.set_caption("Range · train control")
    W, H = 560, 460
    screen = pygame.display.set_mode((W, H))
    mono = _pick_font("jetbrains mono,cascadia mono,consolas,dejavu sans mono,monospace", 13)
    mono_s = _pick_font("jetbrains mono,cascadia mono,consolas,dejavu sans mono,monospace", 11)
    disp = _pick_font("saira semi condensed,oswald,bebas neue,segoe ui,arial,sans-serif", 17, bold=True)
    clock = pygame.time.Clock()

    order = list(SENSORS)
    tgt_i = order.index(args.sensor) + 1 if args.sensor else 0   # 0 = both
    last_sent = ""
    last_sent_at = 0.0

    def targets():
        return order if tgt_i == 0 else [order[tgt_i - 1]]

    running = True
    try:
        while running:
            now = time.time()
            for e in pygame.event.get():
                if e.type == pygame.QUIT:
                    running = False
                elif e.type == pygame.KEYDOWN:
                    ctrl = e.mod & pygame.KMOD_CTRL
                    if e.key == pygame.K_ESCAPE:
                        running = False
                    elif e.key == pygame.K_TAB:
                        tgt_i = (tgt_i + 1) % (len(order) + 1)
                    elif ctrl and e.key in KEYMAP:
                        word = KEYMAP[e.key]
                        _send(word, targets())
                        last_sent = f"{word}  ->  {'both' if tgt_i == 0 else order[tgt_i - 1]}"
                        last_sent_at = now

            # ---- render ---- #
            screen.fill(GROUND)
            pad = 22
            y = 20

            mark = disp.render("⌖", True, LIDAR)
            screen.blit(mark, (pad, y))
            screen.blit(disp.render("RANGE  ·  TRAIN CONTROL", True, INK),
                        (pad + mark.get_width() + 10, y + 1))
            y += 34
            tline = "target:  " + ("BOTH" if tgt_i == 0 else order[tgt_i - 1].upper()) + "   (Tab)"
            screen.blit(mono_s.render(tline, True, INK_DIM), (pad, y))
            y += 22
            pygame.draw.line(screen, HAIR, (pad, y), (W - pad, y))
            y += 14

            for disp_name in order:
                accent = LIDAR if disp_name == "lidar" else SONAR
                st = _status(disp_name)
                screen.blit(mono.render(disp_name.upper(), True, accent), (pad, y))
                if st is None:
                    screen.blit(mono_s.render("no trainer  (no _ctl status file)", True, INK_FAINT),
                                (pad + 92, y + 2))
                    y += 40
                    continue
                total = max(1, int(st.get("total", 7_500_000)))
                stp = int(st.get("step", 0))
                frac = min(1.0, stp / total)
                paused = bool(st.get("paused"))
                txt = (f"{stp:>10,} / {total:,}   suc {st.get('suc', 0) * 100:4.1f}%   "
                       f"cur {st.get('cur', 0):.2f}")
                screen.blit(mono_s.render(txt, True, INK), (pad + 92, y + 2))
                y += 20
                bar = pygame.Rect(pad, y, W - 2 * pad, 4)
                pygame.draw.rect(screen, HAIR, bar)
                pygame.draw.rect(screen, COLLISION if paused else accent,
                                 pygame.Rect(pad, y, int((W - 2 * pad) * frac), 4))
                if paused:
                    screen.blit(mono_s.render("PAUSED", True, COLLISION), (W - pad - 54, y - 18))
                y += 18

            y += 6
            pygame.draw.line(screen, HAIR, (pad, y), (W - pad, y))
            y += 12
            col = 0
            base_y = y
            for i, (k, desc) in enumerate(LEGEND):
                cx = pad + (0 if i % 2 == 0 else (W - 2 * pad) // 2)
                cy = base_y + (i // 2) * 20
                screen.blit(mono_s.render(k, True, INK), (cx, cy))
                screen.blit(mono_s.render(desc, True, INK_DIM), (cx + 62, cy))
            y = base_y + ((len(LEGEND) + 1) // 2) * 20 + 10

            pygame.draw.line(screen, HAIR, (pad, y), (W - pad, y))
            y += 12
            if last_sent and now - last_sent_at < 3.0:
                screen.blit(mono_s.render(f"sent  {last_sent}", True, CLEARED), (pad, y))
            elif last_sent:
                screen.blit(mono_s.render(f"last  {last_sent}", True, INK_FAINT), (pad, y))
            screen.blit(mono_s.render("esc closes this panel · training keeps running",
                                      True, INK_FAINT), (pad, H - 24))

            pygame.display.flip()
            clock.tick(30)
    finally:
        pygame.quit()


if __name__ == "__main__":
    main()
