"""Tests of rules that must always hold for the code the simulation and the robot share, tried on many made-up inputs.
They need the hypothesis package (in requirements-dev.txt) and are skipped without it. HYP_N sets how many examples each test tries."""
import math
import os
import unittest

import support  # noqa: F401  (import paths)

try:
    from hypothesis import HealthCheck, given, settings, strategies as st
except ImportError:                                  # a plain `unittest` run, without the extra test tools
    raise unittest.SkipTest("hypothesis not installed (requirements-dev.txt)")

import course            # noqa: E402
import footprint         # noqa: E402
import localize          # noqa: E402
import navigator         # noqa: E402
import obs_spec          # noqa: E402
import perception        # noqa: E402

N = int(os.environ.get('HYP_N', '100'))
S = settings(max_examples=N, deadline=None, suppress_health_check=list(HealthCheck))

fin = st.floats(-1e3, 1e3, allow_nan=False, allow_infinity=False)
ang = st.floats(-50.0, 50.0, allow_nan=False, allow_infinity=False)
deg = st.floats(-720.0, 720.0, allow_nan=False, allow_infinity=False)
rng_cm = st.floats(0.0, 2000.0, allow_nan=False, allow_infinity=False)
sensor = st.sampled_from(['lidar', 'sonar', 'ultrasonic'])
room_x = st.floats(-0.5, course.COURSE_LEN_X + 0.5, allow_nan=False)
room_y = st.floats(-0.5, course.COURSE_WID_Y + 0.5, allow_nan=False)


@S
@given(ang)
def test_wrap_range(a):
    for w in (localize._wrap(a), navigator._wrap(a), obs_spec._wrap(a)):
        assert -math.pi <= w < math.pi + 1e-12
        assert abs(math.sin(w) - math.sin(a)) < 1e-9 and abs(math.cos(w) - math.cos(a)) < 1e-9


@S
@given(fin, fin, ang, fin, fin, ang)
def test_carry_pose_composes(x, y, yaw, dx, dy, dyaw):
    """carry_pose(p, d) must equal the position in the room of point d, measured in a frame that starts at p.
    That is what apply_T gives with T = p."""
    a = localize.carry_pose((x, y, yaw), (dx, dy, dyaw))
    b = localize.apply_T(dx, dy, dyaw, (x, y, yaw))
    assert all(abs(u - v) < 1e-6 for u, v in zip(a[:2], b[:2]))
    assert abs(math.sin(a[2] - b[2])) < 1e-9


@S
@given(room_x, room_y, ang, sensor)
def test_world_extent_contains_outline(x, y, yaw, sen):
    xmin, xmax, ymin, ymax = footprint.world_extent(x, y, yaw, sen)
    c, s = math.cos(yaw), math.sin(yaw)
    for cx, cy, hx, hy in footprint.RECTS:
        for dx, dy in ((cx + hx, cy + hy), (cx + hx, cy - hy), (cx - hx, cy - hy), (cx - hx, cy + hy)):
            px, py = x + dx * c - dy * s, y + dx * s + dy * c
            assert xmin - 1e-9 <= px <= xmax + 1e-9 and ymin - 1e-9 <= py <= ymax + 1e-9


@S
@given(room_x, room_y, ang, sensor)
def test_sim_and_robot_agree_on_bounds_and_goal(x, y, yaw, sen):
    """The simulation's World.out_of_bounds and in_goal must agree with the robot's course.out_of_bounds and in_goal."""
    w = _world(sen)
    w.x, w.y, w.yaw = x, y, yaw
    assert w.out_of_bounds() == course.out_of_bounds(x, y, yaw, sen)
    assert w.in_goal() == course.in_goal(x, y, yaw, sen)


_W = {}


def _world(sen):
    k = 'sonar' if sen in ('sonar', 'ultrasonic') else 'lidar'
    if k not in _W:
        import eval as ev
        env = ev.AvoidEnv(k, pinned=True, course_mode='hero', localize_on_reset=False)
        env.reset(seed=1)
        _W[k] = env.world
    return _W[k]


@S
@given(st.lists(st.tuples(deg, rng_cm), max_size=80))
def test_classify_scan_never_crashes(samples):
    walls, cones, labels = perception.classify_scan(samples)
    for c in cones:
        assert all(math.isfinite(v) for v in (c.x, c.y, c.radius))
        assert c.radius >= 0


@S
@given(st.lists(st.tuples(deg, rng_cm, fin, fin, ang), max_size=120))
def test_conemap_feed_never_crashes(feeds):
    m = perception.ConeMap(bounds=(0.0, course.COURSE_LEN_X, 0.0, course.COURSE_WID_Y))
    for b, r, px, py, pyaw in feeds:
        m.feed(b, r, px, py, pyaw)
    for x, y, r in m.as_list():
        assert math.isfinite(x) and math.isfinite(y) and math.isfinite(r)


@S
@given(room_x, room_y, ang, st.lists(st.tuples(room_x, room_y, st.floats(0.0, 0.3)), max_size=8),
       st.one_of(st.none(), st.tuples(deg, rng_cm)), st.floats(0.0, 1.0), sensor)
def test_navigator_action_bounded(x, y, yaw, cones, beam, cap, sen):
    nav = navigator.Navigator(sen)
    nav.new_episode()
    v, w = nav.action(x, y, yaw, cones=cones, beam=beam, speed_cap=cap)
    assert -1.0 <= v <= 1.0 and -1.0 <= w <= 1.0


@S
@given(deg, rng_cm, fin, fin, ang, fin, fin)
def test_build_obs_shape(b, r, x, y, yaw, v, w):
    scan = obs_spec.new_scan()
    o = obs_spec.build_obs(b, r, x, y, yaw, v, w, (0.0, 0.0), scan)
    assert len(o) == obs_spec.OBS_DIM
    assert all(math.isfinite(t) for t in o)


@settings(max_examples=max(3, N // 20), deadline=None, suppress_health_check=list(HealthCheck))
@given(st.lists(st.tuples(deg, rng_cm), min_size=0, max_size=200), sensor)
def test_spin_localizer_never_crashes(samples, sen):
    loc = localize.SpinLocalizer(beam_half_deg=course.match_beam_half_deg(sen))
    for b, r in samples:
        loc.feed(b, r, 0.0, 0.0, 0.0)
    s = loc.solve()
    if s is not None:
        x, y, yaw, conf = s
        assert all(math.isfinite(t) for t in s) and 0.0 <= conf <= 1.0 + 1e-9


@S
@given(st.lists(st.tuples(st.floats(-1, 1), st.floats(-1, 1)), min_size=3, max_size=12))
def test_circle_fit_degenerate(pts):
    r = perception._circle_fit(pts)
    if r is not None:
        assert all(math.isfinite(t) for t in r)


class Properties(unittest.TestCase):
    test_wrap_range = staticmethod(test_wrap_range)
    test_carry_pose_composes = staticmethod(test_carry_pose_composes)
    test_world_extent_contains_outline = staticmethod(test_world_extent_contains_outline)
    test_sim_and_robot_agree_on_bounds_and_goal = staticmethod(test_sim_and_robot_agree_on_bounds_and_goal)
    test_classify_scan_never_crashes = staticmethod(test_classify_scan_never_crashes)
    test_conemap_feed_never_crashes = staticmethod(test_conemap_feed_never_crashes)
    test_navigator_action_bounded = staticmethod(test_navigator_action_bounded)
    test_build_obs_shape = staticmethod(test_build_obs_shape)
    test_spin_localizer_never_crashes = staticmethod(test_spin_localizer_never_crashes)
    test_circle_fit_degenerate = staticmethod(test_circle_fit_degenerate)


if __name__ == "__main__":
    unittest.main()
