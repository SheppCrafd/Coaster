"""
sonar_model.py  --  how the HC-SR04 really sees a WALL, shared by the simulation and the robot.

A hard flat wall reflects sound like a mirror. The only echo that comes back to the sensor is
from the point where the sound hits the wall square-on (the foot of the perpendicular). The
sensor hears it whenever that point is inside its beam strongly enough, so as the head turns it
reports the SAME distance (the perpendicular one) over a wide range of head angles: a straight
wall shows up as an ARC. Outside that range the sound bounces away and there is no echo.

How wide "strongly enough" is depends on distance: the echo's strength is the transducer's beam
shape, strongest straight ahead and fading with the angle off its axis (a bell curve of width
WALL_BEAM_SIGMA_DEG, there and back), times the mirror's spreading loss 1 / (2 d). The sensor
hears it if that is above HEAR_THRESHOLD. So a near wall is heard far off to the side, and a far
one only nearly head-on.

The two numbers are fitted to the real robot (2026-12-02): a wall 22.7 cm away was still heard
52 degrees off its square-on direction, and the HC-SR04 hears a wall head-on out to about 4 m.
CONES echo from their closest point in exactly the same way (measured 2026-12-02 at a known spot:
a cone 54 cm away was heard from 20 degrees one side to 50 the other, another 43 cm away over 65
degrees), so the same rule covers them: cone_echo below. Whatever is closest and heard wins.
"""
from __future__ import annotations

import math

import numpy as np

WALL_BEAM_SIGMA_DEG = 23.0       # the width of the two-way beam shape (degrees); fitted to a wall
                                 # (52 deg off at 23 cm) and two cones (about 50 deg off at 45-55 cm)
HEAR_THRESHOLD = 0.125           # head-on, a wall is heard out to 1 / (2 * 0.125) = 4 m


def wall_half_angle_deg(d_m):
    """How far off square-on (degrees) a wall d_m away is still heard (NaN: not at all)."""
    d = np.maximum(np.asarray(d_m, dtype=float), 1e-6)
    x = 1.0 / (HEAR_THRESHOLD * 2.0 * d)                     # strength head-on / threshold
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(x >= 1.0, WALL_BEAM_SIGMA_DEG * np.sqrt(2.0 * np.log(np.maximum(x, 1.0))), np.nan)


def wall_echo(px, py, phi, length: float, width: float):
    """The distance the sonar reads off the four walls of the room [0, length] x [0, width] from
    the transducer at (px, py) pointing at phi (radians, room frame), or inf if no wall is heard.
    Works on numpy arrays (all broadcast together) as well as plain numbers."""
    px, py, phi = (np.asarray(v, dtype=float) for v in (px, py, phi))
    best = np.full(np.broadcast(px, py, phi).shape, np.inf)
    for d, normal in ((length - px, 0.0), (py * 0 + width - py, 0.5 * math.pi),
                      (px, math.pi), (py, -0.5 * math.pi)):
        off = np.degrees(np.abs((phi - normal + math.pi) % (2.0 * math.pi) - math.pi))
        heard = (d > 0.0) & (off <= np.nan_to_num(wall_half_angle_deg(d), nan=-1.0))
        best = np.where(heard & (d < best), d, best)
    return best


def wall_echo_one(px: float, py: float, phi: float, length: float, width: float) -> float:
    """wall_echo for one reading, as a plain float (for the simulation's inner loop)."""
    best = math.inf
    for d, normal in ((length - px, 0.0), (width - py, 0.5 * math.pi), (px, math.pi), (py, -0.5 * math.pi)):
        if d <= 0.0:
            continue
        x = 1.0 / (HEAR_THRESHOLD * 2.0 * d)
        if x < 1.0:
            continue
        off = abs((phi - normal + math.pi) % (2.0 * math.pi) - math.pi)
        if math.degrees(off) <= WALL_BEAM_SIGMA_DEG * math.sqrt(2.0 * math.log(x)) and d < best:
            best = d
    return best


ARC_TOL_M = 0.03                 # neighbouring readings this close in distance are one echo's arc
ARC_GAP_DEG = 12.0               # ... as long as their directions are no further apart than this


def arc_centres(bearings_deg, ranges_m, tol_m: float = ARC_TOL_M, gap_deg: float = ARC_GAP_DEG):
    """Where the echoes really came from. The sonar draws one reflector (the square-on point of a
    wall, or the face of a cone) as an ARC: the same distance over many head directions. This
    takes readings in sweep order and merges each run of neighbours (directions within gap_deg,
    distances within tol_m) into ONE reading at the run's middle direction and its shortest
    distance. Returns a list of (index of the middle reading, bearing_deg, range_m)."""
    out, run = [], []

    def close_run():
        if run:
            mid = run[len(run) // 2]
            out.append((mid, bearings_deg[mid], min(ranges_m[k] for k in run)))

    for k in range(len(ranges_m)):
        if run:
            j = run[-1]
            step = abs((bearings_deg[k] - bearings_deg[j] + 180.0) % 360.0 - 180.0)
            if step <= gap_deg and abs(ranges_m[k] - ranges_m[j]) <= tol_m:
                run.append(k)
                continue
            close_run()
        run = [k]
    close_run()
    return out


def cone_echo(px, py, phi, cones, radius: float):
    """The distance the sonar reads off the cones (closest surface point, heard while the cone's
    direction is within the same half-angle as a wall at that distance), or inf if none is heard.
    `cones` is a list of (x, y) centres. Works on numpy arrays like wall_echo."""
    px, py, phi = (np.asarray(v, dtype=float) for v in (px, py, phi))
    best = np.full(np.broadcast(px, py, phi).shape, np.inf)
    for cx, cy in cones:
        dx, dy = cx - px, cy - py
        d = np.hypot(dx, dy) - radius
        off = np.degrees(np.abs((phi - np.arctan2(dy, dx) + math.pi) % (2.0 * math.pi) - math.pi))
        heard = (d > 0.0) & (off <= np.nan_to_num(wall_half_angle_deg(d), nan=-1.0))
        best = np.where(heard & (d < best), d, best)
    return best


def echo(px, py, phi, length: float, width: float, cones, radius: float):
    """Everything in the room: the nearest heard echo of the walls and the cones (inf: none)."""
    return np.minimum(wall_echo(px, py, phi, length, width), cone_echo(px, py, phi, cones, radius))


def cone_echo_one(px: float, py: float, phi: float, cones, radius: float) -> float:
    """cone_echo for one reading, as a plain float (for the simulation's inner loop)."""
    best = math.inf
    for cx, cy in cones:
        dx, dy = cx - px, cy - py
        d = math.hypot(dx, dy) - radius
        if d <= 0.0 or d >= best:
            continue
        x = 1.0 / (HEAR_THRESHOLD * 2.0 * d)
        if x < 1.0:
            continue
        off = abs((phi - math.atan2(dy, dx) + math.pi) % (2.0 * math.pi) - math.pi)
        if math.degrees(off) <= WALL_BEAM_SIGMA_DEG * math.sqrt(2.0 * math.log(x)):
            best = d
    return best
