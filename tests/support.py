"""Shared set-up for the tests: where to find the code, a quiet fake robot, and a sensor with no noise."""
import contextlib
import io
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
for p in (REPO / "sim" / "rl", REPO / "sim", REPO / "src" / "robot", REPO):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))


def quiet():
    """Stops the fake Drive from printing a line for every command."""
    return contextlib.redirect_stdout(io.StringIO())


def make_world(sensor: str, seed: int = 10003, course: str = "random"):
    """A freshly reset simulated world (and its env) for `sensor`."""
    from env import AvoidEnv
    env = AvoidEnv(sensor, pinned=False, course_mode=course, localize_on_reset=False)
    env.reset(seed=seed)
    return env, env.world


def silence_sensor_noise(w) -> None:
    """Switches off every random effect on a reading, so that a reading depends only on the
    shapes and the timing."""
    s = w.sen
    for name in ("bearing_bias_deg", "bearing_read_err_deg", "jitter_still_deg",
                 "jitter_moving_deg", "range_bias_m", "range_noise_m", "range_quant_m",
                 "dropout", "dark_dropout", "misread_prob", "phantom_prob", "ring_min_cm",
                 "sweep_wobble"):
        setattr(s, name, 0.0)
    s.range_scale = 1.0
