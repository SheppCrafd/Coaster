"""
localize.py  --  works out where the robot is at the start, by trying many possible
                  positions and keeping the one that best matches the known map.

The robot is put down ANYWHERE in the walled rectangular arena, facing any direction,
and it is NOT told where it is (its own position counter starts at (0, 0, 0)). When it
is switched on, it stands still for about 1.6 s while the sensor head sweeps by itself
(the LD19 at about 450 degrees per second, or the HC-SR04 head at about 1 to 1.6 turns
per second). This file collects those scattered (direction, distance) readings. Then it
tries a very large number of possible positions against the KNOWN room and the KNOWN
14-cone map ("scan matching"). The result is the shift and turn that carry the robot's own
counting frame onto the ROOM frame:

    room_ray_angle_k = odom_beam_angle_k + dyaw
    predicted_range_k(x, y, dyaw) = a ray cast from (x, y) in direction room_ray_angle_k, against the map
    (x*, y*, dyaw*) = the choice that maximises the sum over k of exp(-(predicted_k - measured_k)^2 / 2 sigma^2)

A map of the WALLS ALONE looks exactly the same after a half-turn (180 degrees) about the
room's centre. So no amount of driving and re-scanning can ever settle which end is which.
Any guess and its half-turn twin predict IDENTICAL
distances under any consistent movement of the robot. The reason is that the tie comes from
the symmetry of the whole rectangle together with the robot's own-frame movements, not just
from the still scan. The 14 known cones are NOT laid out symmetrically. So we put them in the
SAME ray-casting map (for each ray, take the closer of "hits a wall" and "hits a cone"), and
that breaks the tie during the match itself. No separate step is needed. Short readings
(likely cones) count for more in the match score, because they carry the information that
settles the tie.

Nothing here is a black box. It is one scan match against numbers that were measured, taped
down, and are identical in the simulation and on the real robot (see course.py).

IN SHORT (two paragraphs)
-------------------------
The robot is put down somewhere in the room with no idea where it is. But it does know the
room exactly: how big the rectangle is and where all 14 cones stand. So it stands still for
1.6 s and collects distance readings in every direction. Then it plays a guessing game. For
each guess of "I am standing here, facing this way", it works out what the sensor SHOULD have
read from there in each direction, by tracing a straight line out to the first wall or cone
it would hit. A guess whose predicted distances match the real readings well scores high.
It checks EVERY guess in the room, 5 cm and 2 degrees apart, using a table of distances worked
out ahead of time and a search that throws away whole regions that cannot win (scan_match.py),
so the best guess is never missed. Then it polishes the best few by exact tracing (to 1 cm and
0.25 degrees). Short readings count 6 times more, because they are usually cones, and the
cones are what tell the two ends of the room apart: the walls alone look the same after a
half-turn.

The confidence it reports has two parts: how many readings agree with the best guess, and
how far ahead that guess is of the best guess somewhere else in the room (or at the same
spot facing another way). A near tie means
"I can't tell which end I'm at", so it reports almost zero rather than a confident wrong
answer, and the robot scans again or turns to look from a new angle. While driving,
TrackingLocalizer keeps playing the same game, but only in a small area (20 cm, 3 degrees)
around where the robot already thinks it is. That small area can correct the slow drift
of the wheel and turn sensors, but it can never jump to the wrong end of the room.

WORDS USED BELOW
  * "odom frame" / "own counting frame": where the robot's wheel and turn sensors THINK it
    is, counted from wherever it was switched on (which it calls (0, 0, facing 0)).
  * "room frame": real positions in the room, measured from its corner.
  * The correction T = (Tx, Ty, Td): the shift and turn that carry the first onto the second.
  * "scan matching": the guessing game described above.
  * "ray casting": tracing a straight line out from a point until it hits a wall or a cone.
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np

try:                           # a plain import (the simulation puts src/robot on its search path)
    from obs_spec import (COURSE_LEN_X, COURSE_WID_Y, CONES_XY, BEAM_MAX_M,
                          LIDAR_FWD_M, SONAR_FWD_M, SONAR_ARM_M)
    import scan_match
    import sonar_model
except ImportError:             # an import as a package, on the robot (src.robot.policy_runner)
    from .obs_spec import (COURSE_LEN_X, COURSE_WID_Y, CONES_XY, BEAM_MAX_M,
                           LIDAR_FWD_M, SONAR_FWD_M, SONAR_ARM_M)
    from . import scan_match
    from . import sonar_model

# --- how the start-up scan is taken (shared by the simulation and the robot) -- #
SPIN_SECONDS = 1.6          # the robot stands STILL; the LD19 makes about 2 turns, so readings come about every 7 degrees
# The start position is not trusted below this confidence. A wrong one (usually flipped by
# 180 degrees) scores about 0.0 to 0.05, and a right one about 0.9 or more. Below this
# value the robot does NOT drive.  Two sweeps at one pose are enough to fill the scan; more
# identical sweeps do not uncover a cone hidden behind a wall or another cone.
STARTUP_CONF_MIN = 0.70
STARTUP_MAX_WINDOWS = 2
# If those two sweeps still leave the pose ambiguous, the robot turns on the spot by
# STARTUP_TURN_DEG (measured by the gyro), settles, and scans again from a fresh view.  The
# rule for where the robot is put down keeps every obstacle outside the circle it sweeps when
# it turns on the spot.
STARTUP_MAX_TURNS = 8
STARTUP_TURN_DEG = 45.0
STARTUP_TURN_RATE = 1.2     # the turn speed it is commanded to use, in radians per second
STARTUP_TURN_MAX_S = 3.0    # give up turning after this long (in case the robot is stuck)
STARTUP_SETTLE_S = 0.4      # stand still for this long after the turn, before the next scan

# --- map ------------------------------------------------------------------- #
_L, _W = COURSE_LEN_X, COURSE_WID_Y
_CONES = np.array(CONES_XY, dtype=float)          # 14 rows of (x, y), in metres, in the room's frame
_CX = _CONES[:, 0].copy()
_CY = _CONES[:, 1].copy()
_CONE_R = 0.0508          # the fixed cone radius for the standard course (course.CONE_RADIUS_M)

# --- settings for the search --------------------------------------------- #
_MIN_RETURNS = 14
_SIGMA_M = 0.16            # how much mismatch the scan match tolerates (metres)
_INLIER_M = 0.22           # if |predicted - measured| is under this, the reading counts as agreeing (for the confidence)
_MAX_READINGS = 120        # the most readings one solve uses (spread evenly over all of them)
_KEEP = 1.18               # a rival more than 18% behind the best is not looked for (the confidence's
                           # penalty stops at 15%, so it could not change it)
_TIE = 1.03                # a rival within 3% of the best is a tie: the confidence is zero
_DISTINCT_M = 0.7          # two guesses are different answers if more than 70 cm apart ...
_DISTINCT_DEG = 30.0       # ... or facing more than 30 degrees apart. (Near the middle of the room the
                           # half-turn twin is almost the same SPOT, facing the other way.)
_CONE_CLEAR_M = 0.12       # the axle is never closer than this to a cone's edge (the placement rule says
                           # 0.20 m), so guesses there are impossible and are not considered
# A 15 cm search edge includes every legal marked start on both fixed courses.  The
# mini-course reference start is 17.8 cm from its upper wall; the old 22 cm edge
# silently excluded it, so the matcher could only return a wrong pose.
_EDGE = 0.15
_SHORT_M = 3.0             # a reading closer than this is treated as a cone or other near feature ...
_N_LOCAL = 5               # the best peaks polished by exact tracing, if within _LOCAL_KEEP of the best in the table ...
_LOCAL_KEEP = 1.05         # ... (the table's 5 cm snapping can be worth a few per cent near a wall) ...
_LOCAL_M = 0.10            # ... and at least 10 cm ...
_LOCAL_DEG = 4.0           # ... or 4 degrees apart
_SHORT_W = 6.0             # ... and counts for more, because it settles which end is which

# --- settings for the tracker that runs while driving (shared by the simulation and the robot; see TrackingLocalizer) -- #
_TRACK_EVERY = 14
_TRACK_WARMUP_STEPS = 80
_TRACK_MAXLEN = 90
_TRACK_SPAN_XY = 0.20
_TRACK_STEP_XY = 0.05
_TRACK_STEP_XY_SONAR = 0.10   # the ultrasonic's coarser steps (see TrackingLocalizer.refine)
_TRACK_SPAN_DEG = 3.0
_TRACK_STEP_DEG = 1.0
_TRACK_GAIN = 0.5
_TRACK_CONF_FLOOR = 0.45
_TRACK_CONF_EMA = 0.35

def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


_SPREAD_BIN_DEG = 3.0


def _spread_by_direction(A, n):
    """Indices of n readings spread evenly over direction: the readings are grouped into
    _SPREAD_BIN_DEG bins of room-frame angle A, and picked one per bin in turn (oldest first in
    each bin), round and round, until n are chosen. Returned in their original order."""
    bins = np.floor(np.mod(A, 2.0 * np.pi) / np.radians(_SPREAD_BIN_DEG)).astype(int)
    groups = {}
    for i, b in enumerate(bins):
        groups.setdefault(int(b), []).append(i)
    queues = [groups[b] for b in sorted(groups)]
    picked, depth = [], 0
    while len(picked) < n:
        took = False
        for q in queues:
            if depth < len(q):
                picked.append(q[depth])
                took = True
                if len(picked) == n:
                    break
        if not took:
            break
        depth += 1
    return np.sort(np.asarray(picked, dtype=int))


class SpinLocalizer:
    """Call feed() with one raw reading per control step while the robot stands still to
    scan. Then call solve() once at the end. It returns (x in metres, y in metres, heading in
    radians, confidence), or None.

    `known_cones` is an optional list of (x, y) cone centres, in the room's frame, to match
    against. Use it when running a course other than the fixed standard layout
    (sim/rl/eval.py --course random or heldout). By default it uses the standard map
    (course.CONES_XY and obs_spec.CONES_XY, which the real robot always uses).
    `cone_radius` is the radius to use for all of those cones (by default, the standard
    cone's measured radius)."""

    def __init__(self, beam_half_deg: float = 0.5, known_cones=None, cone_radius: float = None,
                 room_size=None) -> None:
        self._ang: list[float] = []          # the beam direction in the robot's own counting frame (radians)
        self._rng: list[float] = []          # the distance (metres)
        self._ox: list[float] = []           # the robot's own-frame position at the reading (metres)
        self._oy: list[float] = []
        self._oyaw: list[float] = []         # the robot's own-frame heading at the reading (radians)
        if known_cones is None:
            self._mcx, self._mcy = _CX, _CY
        else:
            arr = np.asarray(known_cones, dtype=float).reshape(-1, 2)
            self._mcx, self._mcy = arr[:, 0].copy(), arr[:, 1].copy()
        self._mcr = _CONE_R if cone_radius is None else float(cone_radius)
        self._length, self._width = room_size or (_L, _W)
        wide = beam_half_deg > 2.0
        if wide:
            self._fan = np.radians(np.linspace(-beam_half_deg, beam_half_deg, 9))
            self._sigma = 0.26
        else:
            self._fan = np.zeros(1)
            self._sigma = _SIGMA_M
        # A range starts at the real sensor, not at the middle of the driven axle.  Both
        # modules share the forward spin axis; the ultrasonic transducer additionally
        # travels around it as the head turns.  These values are shared with the simulator
        # through obs_spec, so a scan has the same origin on the Pi and in evaluation.
        sonar = beam_half_deg > 8.0
        self._sonar = sonar
        self._fwd_m = SONAR_FWD_M if sonar else LIDAR_FWD_M
        self._arm_m = SONAR_ARM_M if sonar else 0.0

    # -------------------------------------------------------------------- #
    def room_points(self, pose) -> list[tuple[float, float, int]]:
        """Every reading so far as a dot in the room, if the counting frame's origin is at `pose`
        (x, y, yaw): the start-up map as the current best guess places it (for RANGE 3D)."""
        x0, y0, yaw0 = pose
        c, s = math.cos(yaw0), math.sin(yaw0)
        out = []
        rows = list(zip(self._ang, self._rng, self._ox, self._oy, self._oyaw))
        if self._arm_m > 0.0:
            # The ultrasonic draws each reflector as an arc; keep only where each echo really came
            # from (the middle of its arc), so walls come out straight (sonar_model.arc_centres).
            keep = sonar_model.arc_centres([math.degrees(a) for a, *_ in rows], [r for _a, r, *_ in rows])
            rows = [(rows[k][0], d, *rows[k][2:]) for k, _b, d in keep]
        for a, r, ox, oy, oyaw in rows:
            reach = r + self._arm_m                          # the ultrasonic transducer rides out on its arm
            px = ox + self._fwd_m * math.cos(oyaw) + reach * math.cos(a)
            py = oy + self._fwd_m * math.sin(oyaw) + reach * math.sin(a)
            out.append((x0 + px * c - py * s, y0 + px * s + py * c, 1))
        return out

    def feed(self, bearing_deg: float, range_cm: float,
             oyaw: float, ox: float = 0.0, oy: float = 0.0) -> None:
        if range_cm >= BEAM_MAX_M * 100.0 - 0.5:
            return                                           # no echo, so skip it
        self._ang.append(oyaw + math.radians(bearing_deg))
        self._rng.append(range_cm / 100.0)
        self._ox.append(ox)
        self._oy.append(oy)
        self._oyaw.append(oyaw)

    @property
    def n_returns(self) -> int:
        return len(self._rng)

    # -------------------------------------------------------------------- #
    def _predict(self, X, Y, D, A, R, Rshort, OX=None, OY=None, OYAW=None):
        """Scores guesses against readings. X, Y and D are lists of P guessed positions and
        headings. A and R are lists of K measured beam directions (in the robot's own frame) and
        distances. Rshort is a list of K true/false values saying which readings to give extra
        weight (the cone-like ones, which settle the tie). OX, OY and OYAW are the robot's
        own-frame position and heading at each reading (OYAW None means it had not turned since
        the frame began). It returns the score of each guess (P values) and the share of
        agreeing readings for each guess (P values)."""
        pred = self._expected(X, Y, D, A, OX, OY, OYAW)
        # Score each guess. For each reading: predicted minus measured. A perfect match adds
        # 1 to the score, a miss of about 16 cm adds about 0.6, and a big miss adds about 0.
        # Short readings (likely cones) add 6 times as much. `inl` is the share of readings
        # within 22 cm, used for the confidence.
        f32 = np.float32
        resid = pred - R[None, :].astype(f32)
        w = np.where(Rshort[None, :], f32(_SHORT_W), f32(1.0))
        score = (w * np.exp(-(resid * resid) / f32(2.0 * self._sigma * self._sigma))).sum(axis=1)
        inl = (np.abs(resid) < _INLIER_M).mean(axis=1)
        return score, inl

    def _expected(self, X, Y, D, A, OX=None, OY=None, OYAW=None):
        """What the sensor should read, for every guess (rows) and every reading (columns): casts
        each reading's beam against the walls and the known cones, from where the sensor was at
        that reading if the guess were right. The arguments are as for _predict."""
        # This works on every guess and every reading at once: each array below is a table
        # with one row per guess and one column per reading.
        f32 = np.float32
        INF = f32(1.0e9)
        # The direction of each reading in the room, if the guess's heading were right.
        base =(A[None, :].astype(f32) + D[:, None].astype(f32))
        if OX is None or (not np.any(OX) and not np.any(OY)):
            xs = X[:, None].astype(f32)
            ys = Y[:, None].astype(f32)
        else:
            # The robot moved a little while collecting readings: shift each reading's start
            # point by how far the robot had moved at that moment (turned by the guess's heading).
            cd = np.cos(D)[:, None].astype(f32)
            sd = np.sin(D)[:, None].astype(f32)
            oxr = OX[None, :].astype(f32) * cd - OY[None, :].astype(f32) * sd
            oyr = OX[None, :].astype(f32) * sd + OY[None, :].astype(f32) * cd
            xs = X[:, None].astype(f32) + oxr
            ys = Y[:, None].astype(f32) + oyr
        # Shift every ray to the actual sensor origin.  The forward offset points where the
        # robot faced AT THAT READING (the guess's heading plus how far it had turned since the
        # frame began); the ultrasonic arm turns with the reported head bearing (`base`).
        # (It used to point along the guess's heading alone. After a half-turn that put the
        # sensor 16.7 cm out, and while driving, where the frame is the room's, it always put the
        # LiDAR 8.35 cm towards +x, whichever way the robot faced.)
        if OYAW is None:
            head = D[:, None].astype(f32)
        else:
            head = D[:, None].astype(f32) + OYAW[None, :].astype(f32)
        xs = xs + f32(self._fwd_m) * np.cos(head) + f32(self._arm_m) * np.cos(base)
        ys = ys + f32(self._fwd_m) * np.sin(head) + f32(self._arm_m) * np.sin(base)
        if self._arm_m > 0.0:
            # The ultrasonic: every wall and cone echoes from its closest point, heard while that
            # point is inside the beam strongly enough (sonar_model.py, shared with the simulation
            # and measured on the real robot). The nearest heard echo is the reading.
            e = sonar_model.echo(xs, ys, base, self._length, self._width,
                                 list(zip(self._mcx, self._mcy)), self._mcr)
            return np.where(np.isfinite(e), e, INF).astype(f32)
        pred = None
        # A wide beam is traced as 9 thin lines across its width, and the
        # nearest hit is kept, just as the real sensor reports the nearest echo in its beam.
        for off in self._fan:
            ang = base + f32(off)
            c = np.cos(ang)
            s = np.sin(ang)
            # How far along the line until it meets each of the four walls. The nearest wall
            # in front (a positive distance) is where the line stops.
            with np.errstate(divide="ignore", invalid="ignore"):
                tx = np.where(c > 1e-6, (self._length - xs) / c,
                              np.where(c < -1e-6, (0.0 - xs) / c, INF))
                ty = np.where(s > 1e-6, (self._width - ys) / s,
                              np.where(s < -1e-6, (0.0 - ys) / s, INF))
            best = np.minimum(np.where(tx > 0, tx, INF), np.where(ty > 0, ty, INF))
            # Then check every cone: does the line hit its circle, and is that closer than the
            # wall? (This is the school formula for where a line crosses a circle; `disc` below
            # zero means it misses.)
            for j in range(self._mcx.shape[0]):
                ocx = xs - f32(self._mcx[j])
                ocy = ys - f32(self._mcy[j])
                b = ocx * c + ocy * s
                cc = (ocx * ocx + ocy * ocy) - f32(self._mcr * self._mcr)
                disc = b * b - cc
                t = -b - np.sqrt(np.where(disc > 0.0, disc, 0.0))
                np.minimum(best, np.where((disc > 0.0) & (t > 0.0), t, INF), out=best)
            pred = best if pred is None else np.minimum(pred, best)
        return pred

    # -------------------------------------------------------------------- #
    def _table(self):
        """The range table for this room and beam (built once, then shared and cached)."""
        return scan_match.table_for(self._length, self._width,
                                    np.stack([self._mcx, self._mcy], axis=1), self._mcr,
                                    np.degrees(self._fan), mirror_walls=self._arm_m > 0.0)

    def _distinct(self, a, b) -> bool:
        """Are guesses a and b (x, y, heading) different answers? Far apart, or facing apart."""
        return (math.hypot(a[0] - b[0], a[1] - b[1]) > _DISTINCT_M
                or abs(_wrap(a[2] - b[2])) > math.radians(_DISTINCT_DEG))

    def _arc_middles(self) -> "SpinLocalizer":
        """The ultrasonic's readings reduced to where its echoes really came from, as a narrow-beam
        localizer. The sonar reports only a distance, so one wall (or cone) shows as an ARC: the
        same distance over every head direction whose beam still holds the wall's square-on point,
        which on the tilted mount is up to about 60 degrees either side (measured 2026-12-06 at the
        start spot). Only the arc's middle is a true direction; matching every reading on the arc
        let the room's mirror image fit almost as well, and the start-up settled in the wrong corner
        every time. Each run of neighbouring readings (same turn, directions within ARC_GAP_DEG,
        distances within ARC_TOL_M, at least two readings) becomes ONE reading at its middle
        direction and shortest distance, from the transducer's place on its arm. Replayed on both
        real start-up recordings of 2026-12-06: 6 of 6 solves found the start spot, in 2-5 s."""
        nb = SpinLocalizer(beam_half_deg=0.5, known_cones=list(zip(self._mcx, self._mcy)),
                           cone_radius=self._mcr, room_size=(self._length, self._width))
        nb._fwd_m = self._fwd_m
        deg = [math.degrees(a) for a in self._ang]
        run: list[int] = []

        def close() -> None:
            if len(run) >= 2:
                i = run[len(run) // 2]
                nb._ang.append(self._ang[i])
                nb._rng.append(min(self._rng[k] for k in run) + self._arm_m)
                nb._ox.append(self._ox[i]); nb._oy.append(self._oy[i]); nb._oyaw.append(self._oyaw[i])

        for k in range(len(self._rng)):
            if run:
                j = run[-1]
                step = abs((deg[k] - deg[j] + 180.0) % 360.0 - 180.0)
                if (step <= sonar_model.ARC_GAP_DEG and abs(self._rng[k] - self._rng[j]) <= sonar_model.ARC_TOL_M
                        and abs(self._oyaw[k] - self._oyaw[j]) < 0.05):
                    run.append(k)
                    continue
                close()
            run = [k]
        close()
        return nb

    def solve(self):
        """Returns (x in metres, y in metres, heading in radians, confidence), or None.

        The ultrasonic solves from the middles of its echo arcs (_arc_middles), as a narrow beam.

        It finds the best guess with a search that cannot miss it (scan_match.search), polishes
        the best few distinct answers by exact tracing, and then reports a confidence that
        combines two things: the share of readings that agree with the best guess, and how far
        that guess beats the best rival answer (somewhere else, or at the same spot facing
        another way). A near tie means the cones did not settle which spot it is from here. In
        that case it reports a low confidence, instead of handing the navigator a confident but
        wrong start position."""
        if self.n_returns < _MIN_RETURNS:
            return None
        if self._sonar:
            return self._arc_middles().solve()
        A = np.asarray(self._ang, dtype=float)
        R = np.asarray(self._rng, dtype=float)
        OX = np.asarray(self._ox, dtype=float)
        OY = np.asarray(self._oy, dtype=float)
        OYAW = np.asarray(self._oyaw, dtype=float)
        # More readings add time but little information, so keep _MAX_READINGS, spread evenly BY
        # DIRECTION: the real ultrasonic head pauses twice per turn (measured 2026-12-03), so evenly
        # in time would give the directions it pauses at several times the weight of the rest.
        if A.shape[0] > _MAX_READINGS:
            sel = (_spread_by_direction(A, _MAX_READINGS) if self._sonar      # the LiDAR: unchanged
                   else np.linspace(0, A.shape[0] - 1, _MAX_READINGS).astype(int))
            A, R, OX, OY, OYAW = A[sel], R[sel], OX[sel], OY[sel], OYAW[sel]
        Rshort = R < _SHORT_M

        # 1. Every guess in the room within _LOCAL_KEEP of the best, found by branch and bound.
        match = scan_match.Matcher(
            self._table(), A, R, np.where(Rshort, _SHORT_W, 1.0),
            OX + self._fwd_m * np.cos(OYAW), OY + self._fwd_m * np.sin(OYAW),
            self._arm_m, self._sigma, (_EDGE, self._length - _EDGE, _EDGE, self._width - _EDGE),
            forbid=[(cx, cy, self._mcr + _CONE_CLEAR_M) for cx, cy in zip(self._mcx, self._mcy)])
        X, Y, D, S = match.within(_LOCAL_KEEP)
        if S.size == 0:
            return None

        # 2. The best few peaks among them, at least 10 cm or 4 degrees apart. The table snaps
        # every sensor position to 5 cm, which matters most next to a wall, where readings are
        # short: there two poses 17 cm apart tied in the table, and only exact tracing showed the
        # true one was clearly better (stress seed 30140, ultrasonic, in a corner). So the close
        # calls are settled by exact tracing.
        picks = []
        for k in range(S.size):
            if len(picks) >= _N_LOCAL:
                break
            g = (float(X[k]), float(Y[k]), float(D[k]))
            if all(math.hypot(g[0] - q[0], g[1] - q[1]) > _LOCAL_M
                   or abs(_wrap(g[2] - q[2])) > math.radians(_LOCAL_DEG) for q in picks):
                picks.append(g)

        def refine(start):
            """Polish one answer by exact tracing, and keep its final score for a fair comparison."""
            bx, by, bd = start
            for span_xy, step_xy, span_d, step_d in ((0.04, 0.02, 2.0, 1.0),
                                                     (0.02, 0.01, 1.0, 0.25)):
                rx = np.clip(np.arange(bx - span_xy, bx + span_xy + 1e-6, step_xy),
                             0.05, self._length - 0.05)
                ry = np.clip(np.arange(by - span_xy, by + span_xy + 1e-6, step_xy),
                             0.05, self._width - 0.05)
                rd = np.arange(bd - math.radians(span_d), bd + math.radians(span_d) + 1e-6,
                               math.radians(step_d))
                RX, RY, RD = np.meshgrid(rx, ry, rd, indexing="ij")
                Xr, Yr, Dr = RX.ravel(), RY.ravel(), RD.ravel()
                score, inl = self._predict(Xr, Yr, Dr, A, R, Rshort, OX, OY, OYAW)
                i = int(np.argmax(score))
                bx, by, bd = Xr[i], Yr[i], Dr[i]
            return float(bx), float(by), float(bd), float(score[i]), float(inl[i])

        # 3. Polish them all; the best is the answer.
        cands = sorted((refine(g) for g in picks), key=lambda c: c[3], reverse=True)
        win = cands[0]
        # 4. Its best rival: the best guess anywhere that is a DIFFERENT answer (scan_match finds it
        # by branch and bound, stopping early at a tie). None within _KEEP means the answer is
        # clearly ahead and there is no penalty.
        found = match.best_other(win[:3], _DISTINCT_M, _DISTINCT_DEG,
                                 floor=S[0] / _KEEP, stop=S[0] / _TIE)
        rivals = [c for c in cands[1:] if self._distinct(c[:3], win[:3])]
        if found is not None:
            rivals.append(refine(found[:3]))
        rivals.sort(key=lambda c: c[3], reverse=True)
        if rivals and rivals[0][3] > win[3]:                   # exact tracing put the rival ahead
            win, rivals[0] = rivals[0], win
        bx, by, bd, s1, best_inl = win
        s2 = rivals[0][3] if rivals else 0.0
        margin = s1 / (s2 + 1e-6)

        # Confidence = share of readings that agree, times a penalty when the winner is not
        # clearly ahead of its rival (winning by 3% or less gives 0; by 15% or more, no penalty).
        conf = best_inl
        conf *= min(1.0, max(0.0, (margin - _TIE) / 0.12))     # a near tie gives a confidence of about 0
        if self.n_returns < 20:
            conf *= 0.7
        conf = float(max(0.0, min(1.0, conf)))
        return float(bx), float(by), float(_wrap(bd)), conf

    @property
    def n_points(self) -> int:
        return len(self._rng)


# ------------------------------------------------------------------------- #
#  Continuous local pose tracker
# ------------------------------------------------------------------------- #
class TrackingLocalizer(SpinLocalizer):
    """Keeps checking the robot's position while it drives, with a search that is limited
    to a small area.

    The start-up SpinLocalizer puts the robot's own position counter to within about
    0.08 m of the truth (for 9 starts in 10, on the standard course). Over the roughly 18 s
    trip, the turn sensor and wheel sensors then drift by about 0.3 m. That is enough for
    the classical navigator to steer into a wall, or to the wrong side of a cone. Starting
    a whole new search in the middle of the room would be disastrous. With only part of a
    sweep, it sometimes picks the WRONG end of the room. This class does the opposite. Every
    `_TRACK_EVERY` steps it makes a SMALL search (+-`_TRACK_SPAN_XY` m and +-`_TRACK_SPAN_DEG`
    degrees) around the CURRENT correction, using a rolling window of about SPIN_SECONDS of
    readings. That small area cannot reach the flipped end of the room. So it can only
    *correct* drift, and can never turn the position the wrong way round."""

    def __init__(self, beam_half_deg: float = 0.5, known_cones=None, cone_radius: float = None,
                 room_size=None) -> None:
        super().__init__(beam_half_deg=beam_half_deg, known_cones=known_cones,
                         cone_radius=cone_radius, room_size=room_size)
        self._ang = deque(maxlen=_TRACK_MAXLEN)
        self._rng = deque(maxlen=_TRACK_MAXLEN)
        self._ox = deque(maxlen=_TRACK_MAXLEN)
        self._oy = deque(maxlen=_TRACK_MAXLEN)
        self._oyaw = deque(maxlen=_TRACK_MAXLEN)
        self.conf = 0.70

    def feed(self, bearing_deg: float, range_cm: float,
             oyaw: float, ox: float = 0.0, oy: float = 0.0) -> None:
        if range_cm >= BEAM_MAX_M * 100.0 - 0.5:
            return
        self._ang.append(oyaw + math.radians(bearing_deg))
        self._rng.append(range_cm / 100.0)
        self._ox.append(ox)
        self._oy.append(oy)
        self._oyaw.append(oyaw)

    def refine(self, Tx: float, Ty: float, Td: float):
        """A small scan match around (Tx, Ty, Td). Returns (Tx', Ty', Td', confidence), or None."""
        if len(self._rng) < _MIN_RETURNS:
            return None
        A = np.fromiter(self._ang, dtype=float)
        R = np.fromiter(self._rng, dtype=float)
        OX = np.fromiter(self._ox, dtype=float)
        OY = np.fromiter(self._oy, dtype=float)
        OYAW = np.fromiter(self._oyaw, dtype=float)
        step_xy = _TRACK_STEP_XY
        if self._sonar:
            # The ultrasonic's echo model is costly: with every reading and 5 cm steps one refine took
            # 536 ms on the Pi 4, and the control loop waits for it, so the first run after the
            # start-up fix (session 23 run 01, 2026-12-06) ran at 12.9 Hz instead of 50 and lost its
            # way. Every third reading and 10 cm steps cut it about ten times. The sim runs this code.
            A, R, OX, OY, OYAW = A[::3], R[::3], OX[::3], OY[::3], OYAW[::3]
            step_xy = _TRACK_STEP_XY_SONAR
        Rshort = R < _SHORT_M

        rx = np.arange(Tx - _TRACK_SPAN_XY, Tx + _TRACK_SPAN_XY + 1e-6, step_xy)
        ry = np.arange(Ty - _TRACK_SPAN_XY, Ty + _TRACK_SPAN_XY + 1e-6, step_xy)
        rd = np.arange(Td - math.radians(_TRACK_SPAN_DEG),
                       Td + math.radians(_TRACK_SPAN_DEG) + 1e-6,
                       math.radians(_TRACK_STEP_DEG))
        RX, RY, RD = np.meshgrid(rx, ry, rd, indexing="ij")
        X, Y, D = RX.ravel(), RY.ravel(), RD.ravel()
        score, inl = self._predict(X, Y, D, A, R, Rshort, OX, OY, OYAW)
        i = int(np.argmax(score))
        # If under 45% of readings agree even with the best nearby guess, do not trust it:
        # make no correction, and let the confidence sink toward 0.30. Otherwise let the
        # confidence move part of the way toward the new value (a running average, so one
        # odd result does not swing it).
        conf = float(inl[i])
        if conf < _TRACK_CONF_FLOOR:
            self.conf += _TRACK_CONF_EMA * (0.30 - self.conf)
            return None
        self.conf += _TRACK_CONF_EMA * (min(1.0, conf / 0.85) - self.conf)
        return float(X[i]), float(Y[i]), float(_wrap(D[i])), conf


def carry_pose(pose, d) -> tuple[float, float, float]:
    """Moves a pose in the room by a movement d = (dx, dy, dyaw) that was measured in the
    robot's own counting frame. That frame started at (0, 0, 0) at that pose."""
    x, y, yaw = pose
    dx, dy, dyaw = d
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + dx * c - dy * s, y + dx * s + dy * c, _wrap(yaw + dyaw))


def apply_T(ox: float, oy: float, oyaw: float, T) -> tuple[float, float, float]:
    """Turns a pose in the robot's own counting frame into a pose in the room, using the
    correction T = (Tx, Ty, Td)."""
    Tx, Ty, Td = T
    c, s = math.cos(Td), math.sin(Td)
    return (Tx + ox * c - oy * s, Ty + ox * s + oy * c, _wrap(oyaw + Td))


def speed_cap_from_conf(conf: float) -> float:
    """Turns how sure we are of the position (0 to 1) into a speed limit for the navigator,
    between 0.85 and 1.0. It is deliberately gentle; see the description of
    navigator.Navigator.action."""
    return 0.85 + 0.15 * max(0.0, min(1.0, (conf - 0.35) / 0.20))


def track_step(tracker: "TrackingLocalizer", T, beam, odom, step: int,
               warmup_steps: int = _TRACK_WARMUP_STEPS, every: int = _TRACK_EVERY,
               gain: float = _TRACK_GAIN):
    """Takes in one beam reading. Every `every` steps (after the warm-up), it runs a small
    local search and blends the result gently into the correction T. It returns the new T.
    There is ONE copy of this code, and sim/rl/eval.py and src/robot/policy_runner.py both
    import it as it is. So the simulation and the robot run exactly the same steps.
    The gap between the simulation and the real robot is ZERO."""
    b_deg, r_cm = beam
    ox, oy, oyaw = odom
    tracker.feed(b_deg, r_cm, oyaw, ox, oy)
    # Wait 80 steps (about 1.6 s) so the window is full, then check every 14 steps. Move the
    # correction only HALF way toward each new answer (gain 0.5), so one noisy check cannot
    # jerk the position estimate.
    if step >= warmup_steps and step % every == 0:
        out = tracker.refine(*T)
        if out is not None:
            nx, ny, nd, _conf = out
            Tx, Ty, Td = T
            T = (Tx + gain * (nx - Tx),
                 Ty + gain * (ny - Ty),
                 _wrap(Td + gain * _wrap(nd - Td)))
    return T
