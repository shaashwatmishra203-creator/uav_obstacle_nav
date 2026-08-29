"""Unit tests for the steering core.

These run without ROS, Gazebo, or PX4 - which is the point: the geometry and
sign conventions are the easiest thing to get wrong and the hardest to debug
from inside a flying simulation.
"""

import math

import numpy as np
import pytest

from uav_obstacle_nav.vfh import (
    VfhParams,
    bearing_to_lidar_angle,
    build_histogram,
    compute_steering,
    lidar_angle_to_bearing,
    proximity_cap,
    repulsion,
    speed_for_clearance,
    wrap_pi,
)

# Matches lidar_2d_v2 in PX4's x500_lidar_2d.
N = 1080
A_MIN = -2.356195
A_MAX = 2.356195
A_STEP = (A_MAX - A_MIN) / (N - 1)


def scan(fill=25.0):
    return np.full(N, fill, dtype=float)


def idx_of(angle):
    return int(round((angle - A_MIN) / A_STEP))


def put_obstacle(ranges, centre, half_width, dist):
    lo, hi = idx_of(centre - half_width), idx_of(centre + half_width)
    ranges[max(0, lo):min(N, hi + 1)] = dist
    return ranges


# ---------------- frame conventions ----------------

def test_wrap_pi_range():
    for a in (-7.0, -math.pi, 0.0, math.pi, 7.0, 100.0):
        assert -math.pi <= float(wrap_pi(a)) < math.pi + 1e-9


def test_bearing_transform_is_self_inverse():
    for heading in (-2.0, 0.0, 0.7, 3.0):
        for bearing in (-3.0, -0.5, 0.0, 1.2, 3.0):
            theta = bearing_to_lidar_angle(bearing, heading)
            back = lidar_angle_to_bearing(theta, heading)
            assert float(wrap_pi(back - bearing)) == pytest.approx(0.0, abs=1e-9)


def test_goal_dead_ahead_is_zero_angle():
    # Facing north, goal to the north => straight ahead.
    assert bearing_to_lidar_angle(0.0, 0.0) == pytest.approx(0.0)


def test_east_goal_while_facing_north_is_on_the_right():
    # Lidar frame is FLU: right is negative. Facing north, east is to the right.
    theta = bearing_to_lidar_angle(math.pi / 2, 0.0)
    assert theta < 0, "east should map to the right (negative) side"
    assert theta == pytest.approx(-math.pi / 2)


# ---------------- histogram ----------------

def test_open_field_blocks_nothing():
    centers, blocked, min_r = build_histogram(scan(), A_MIN, A_STEP, VfhParams())
    assert not blocked.any()
    assert min_r == pytest.approx(25.0)


def test_close_obstacle_blocks_its_bearing():
    p = VfhParams()
    r = put_obstacle(scan(), 0.0, 0.05, 2.0)
    centers, blocked, min_r = build_histogram(r, A_MIN, A_STEP, p)
    assert min_r == pytest.approx(2.0)
    ahead = int(np.argmin(np.abs(centers)))
    assert blocked[ahead], "sector straight ahead should be blocked"
    # ... and the far sides should stay open.
    assert not blocked[0] and not blocked[-1]


def test_obstacle_enlargement_grows_as_range_shrinks():
    p = VfhParams()
    wide = build_histogram(put_obstacle(scan(), 0.0, 0.05, 1.0), A_MIN, A_STEP, p)[1]
    narrow = build_histogram(put_obstacle(scan(), 0.0, 0.05, 6.0), A_MIN, A_STEP, p)[1]
    assert wide.sum() > narrow.sum(), "closer obstacle must block more sectors"


def test_far_obstacles_are_ignored():
    p = VfhParams(max_detect_range=5.0)
    r = put_obstacle(scan(), 0.0, 0.2, 9.0)
    _, blocked, _ = build_histogram(r, A_MIN, A_STEP, p)
    assert not blocked.any()


def test_infinities_are_treated_as_free():
    r = scan()
    r[:] = np.inf
    _, blocked, min_r = build_histogram(r, A_MIN, A_STEP, VfhParams())
    assert not blocked.any()
    assert math.isinf(min_r)


# ---------------- steering ----------------

def test_open_field_steers_at_the_goal():
    res = compute_steering(scan(), A_MIN, A_STEP, goal_angle=0.6)
    assert res.ok
    assert res.steer == pytest.approx(0.6, abs=0.12)
    assert res.speed == pytest.approx(VfhParams().v_max)


def test_steers_around_a_blocking_wall():
    # Obstacle dead ahead, goal dead ahead: must deviate but keep moving.
    r = put_obstacle(scan(), 0.0, 0.35, 2.5)
    res = compute_steering(r, A_MIN, A_STEP, goal_angle=0.0)
    assert res.ok
    assert abs(res.steer) > 0.25, "should not steer straight into the wall"
    assert res.speed > 0.0


def test_fully_enclosed_reports_not_ok():
    r = scan(fill=0.5)  # wall all around, inside our clearance
    res = compute_steering(r, A_MIN, A_STEP, goal_angle=0.0)
    assert not res.ok
    assert res.speed == 0.0


def test_speed_schedule_is_monotonic():
    p = VfhParams()
    assert speed_for_clearance(p.stop_range - 0.1, p) == 0.0
    assert speed_for_clearance(p.slow_range + 5.0, p) == pytest.approx(p.v_max)
    mid = speed_for_clearance((p.stop_range + p.slow_range) / 2, p)
    assert 0.0 < mid < p.v_max
    a = speed_for_clearance(2.0, p)
    b = speed_for_clearance(3.0, p)
    assert b > a


def test_speed_drops_near_a_wall():
    near = compute_steering(put_obstacle(scan(), 0.0, 1.2, 1.5),
                            A_MIN, A_STEP, goal_angle=0.0)
    far = compute_steering(scan(), A_MIN, A_STEP, goal_angle=0.0)
    assert near.speed < far.speed


def test_lateral_obstacle_still_caps_speed():
    """Regression: an obstacle outside the travel cone must still slow us.

    The chosen heading can be perfectly clear while something sits 1.5 m off
    the shoulder. Speed used to stay at v_max in that case.
    """
    p = VfhParams()
    r = put_obstacle(scan(), 1.3, 0.25, 1.5)   # close, off to one side
    res = compute_steering(r, A_MIN, A_STEP, goal_angle=-0.8, params=p)
    assert res.ok
    assert res.min_range == pytest.approx(1.5)
    assert res.speed < p.v_max, "nearby lateral obstacle must cap speed"


def test_proximity_cap_bounds():
    p = VfhParams()
    assert proximity_cap(math.inf, p) == pytest.approx(p.v_max)
    assert proximity_cap(p.slow_range + 1.0, p) == pytest.approx(p.v_max)
    assert proximity_cap(0.1, p) == 0.0, "inside emergency range => stop"
    assert proximity_cap(p.emergency_range + 0.05, p) == pytest.approx(p.v_min)
    assert proximity_cap(2.0, p) < p.v_max


def test_prev_steer_damps_oscillation():
    # With a symmetric obstacle the choice is a coin flip; continuity weight
    # should keep us on the side we were already committed to.
    r = put_obstacle(scan(), 0.0, 0.4, 3.0)
    left = compute_steering(r, A_MIN, A_STEP, 0.0, prev_steer=1.0)
    right = compute_steering(r, A_MIN, A_STEP, 0.0, prev_steer=-1.0)
    assert left.steer > 0 and right.steer < 0


def test_never_steers_into_the_rear_blind_arc():
    p = VfhParams()
    # Goal directly behind: best we can do is turn to the FOV edge.
    res = compute_steering(scan(), A_MIN, A_STEP, goal_angle=math.pi, params=p)
    assert res.ok
    assert A_MIN + p.fov_margin - 1e-6 <= res.steer <= A_MAX - p.fov_margin + 1e-6


# ---------------- repulsion ----------------

def test_no_repulsion_in_open_space():
    angle, strength = repulsion(scan(), A_MIN, A_STEP, VfhParams())
    assert strength == 0.0


def test_repulsion_points_away_from_a_close_obstacle():
    p = VfhParams()
    # Obstacle on the left (positive angle) => flee to the right (negative).
    r = put_obstacle(scan(), 1.0, 0.15, 1.2)
    angle, strength = repulsion(r, A_MIN, A_STEP, p)
    assert strength > 0.0
    assert angle == pytest.approx(1.0 - math.pi, abs=0.3) or angle < 0, \
        "repulsion should point away from the obstacle bearing"
    assert float(wrap_pi(angle - 1.0)) < -1.5, "must be roughly opposite"


def test_midrange_repulsion_stays_weak():
    """Regression: linear falloff caused a limit cycle.

    An obstacle at a comfortable distance must not generate enough strength to
    overpower goal-seeking, or the vehicle oscillates instead of progressing
    (observed in flight: it backtracked past its own start line).
    """
    p = VfhParams()
    _, mid = repulsion(put_obstacle(scan(), 0.9, 0.2, 2.2), A_MIN, A_STEP, p)
    _, close = repulsion(put_obstacle(scan(), 0.9, 0.2, 1.0), A_MIN, A_STEP, p)
    assert mid < 0.30, "mid-range obstacle must not dominate navigation"
    assert close > 0.80, "close obstacle must still have authority"


def test_repulsion_strength_grows_as_obstacle_nears():
    p = VfhParams()
    far = repulsion(put_obstacle(scan(), 0.8, 0.15, 2.2), A_MIN, A_STEP, p)[1]
    near = repulsion(put_obstacle(scan(), 0.8, 0.15, 1.0), A_MIN, A_STEP, p)[1]
    assert near > far


def test_wall_alongside_pushes_the_heading_away():
    """The 0.71 m regression: flying parallel to a wall must not stay glued.

    Wall hard on the left, goal straight ahead. Plain VFH picks straight ahead
    because that heading is clear. With repulsion the choice must lean right.
    """
    p = VfhParams()
    r = scan()
    put_obstacle(r, 1.4, 0.9, 1.0)     # close wall on the left
    res = compute_steering(r, A_MIN, A_STEP, goal_angle=0.0, params=p)
    assert res.ok
    assert res.repel_strength > 0.0
    assert res.steer < -0.05, "should lean away from the wall, not fly parallel"


def test_emergency_range_stops_translation():
    p = VfhParams()
    r = put_obstacle(scan(), 2.0, 0.2, 0.45)   # something almost touching us
    res = compute_steering(r, A_MIN, A_STEP, goal_angle=0.0, params=p)
    assert res.speed == 0.0, "must not translate while this close"


def test_repulsion_does_not_override_goal_in_open_space():
    p = VfhParams()
    r = put_obstacle(scan(), -1.9, 0.1, 3.45)  # barely inside repel_range
    res = compute_steering(r, A_MIN, A_STEP, goal_angle=0.5, params=p)
    assert res.ok
    assert res.steer == pytest.approx(0.5, abs=0.35), \
        "distant obstacle must not drag us far off the goal"


def test_corridor_picks_the_gap():
    # Walls left and right with a genuinely passable gap between them.
    # At 4 m, a +/-0.8 rad opening is ~8 m wide - far more than the 0.75 m
    # clearance the vehicle needs - so the centre must stay available.
    r = scan()
    put_obstacle(r, -1.6, 0.6, 4.0)
    put_obstacle(r, 1.6, 0.6, 4.0)
    res = compute_steering(r, A_MIN, A_STEP, goal_angle=0.0)
    assert res.ok
    assert abs(res.steer) < 0.5, "should thread the middle gap"


def test_gap_narrower_than_the_vehicle_is_refused():
    # Same geometry as above but tightened until the vehicle cannot fit.
    # The obstacle-enlargement step must swallow the opening rather than
    # steering into a gap that is physically too small.
    r = scan()
    put_obstacle(r, -0.9, 0.5, 2.0)
    put_obstacle(r, 0.9, 0.5, 2.0)
    centers, blocked, _ = build_histogram(r, A_MIN, A_STEP, VfhParams())
    centre_idx = int(np.argmin(np.abs(centers)))
    assert blocked[centre_idx], "sub-clearance gap must not be offered"
