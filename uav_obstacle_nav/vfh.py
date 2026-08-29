"""Vector Field Histogram style reactive steering for a planar lidar.

Pure functions only - no ROS, no Gazebo - so the whole thing is unit testable
without starting a simulator.

Angle convention throughout this module is the *lidar* convention: radians from
the vehicle nose, positive counter-clockwise (to the left). Converting to and
from PX4's NED heading is the caller's job; see ``bearing_to_lidar_angle``.
"""

import math
from dataclasses import dataclass

import numpy as np

TWO_PI = 2.0 * math.pi


def wrap_pi(a):
    """Wrap an angle (or array of angles) into [-pi, pi)."""
    return (np.asarray(a) + math.pi) % TWO_PI - math.pi


def bearing_to_lidar_angle(bearing_ned, heading_ned):
    """NED compass bearing -> lidar-frame angle.

    The lidar is FLU (positive = left) while PX4 heading is measured from North
    toward East, so the two run in opposite senses and the transform carries a
    sign flip. Getting this backwards makes the vehicle turn *into* obstacles,
    which is why it lives in one place with a test on it.
    """
    return float(wrap_pi(heading_ned - bearing_ned))


def lidar_angle_to_bearing(theta, heading_ned):
    """Lidar-frame angle -> NED compass bearing. Inverse of the above."""
    return float(wrap_pi(heading_ned - theta))


@dataclass
class VfhParams:
    # --- geometry ---
    robot_radius: float = 0.30      # x500 is ~0.5 m across the props
    safety_margin: float = 0.55     # extra buffer we refuse to fly inside
    max_detect_range: float = 8.0   # ignore obstacles further out than this
    fov_margin: float = 0.20        # rad trimmed off each end of the scan

    # --- histogram ---
    sector_count: int = 72

    # --- speed schedule ---
    v_max: float = 2.0
    v_min: float = 0.35
    slow_range: float = 4.0         # full speed at/above this forward clearance
    stop_range: float = 1.30        # zero speed at/below this
    speed_cone: float = 0.40        # rad, half-angle sampled for speed control

    # --- repulsion ---
    # VFH on its own only vetoes headings that point *at* an obstacle; it will
    # happily skim along a wall, because parallel is a clear heading. These
    # push the choice away from anything close regardless of travel direction.
    # 2.5 m proved too late to reshape the path around a corner that only
    # becomes visible at short range; start pushing earlier and harder.
    repel_range: float = 3.5        # obstacles nearer than this repel
    w_repel: float = 1.1            # with the squared curve this can come down
    emergency_range: float = 0.50   # below this, stop translating entirely

    # --- steering cost weights ---
    w_goal: float = 1.0             # favour the goal direction
    w_prev: float = 0.35            # favour continuity (damps oscillation)
    w_forward: float = 0.15         # mild preference for flying straight

    def clearance(self):
        return self.robot_radius + self.safety_margin


@dataclass
class VfhResult:
    ok: bool                 # False => every candidate direction is blocked
    steer: float             # chosen lidar-frame angle, rad
    speed: float             # commanded forward speed, m/s
    min_range: float         # closest return anywhere in the usable FOV
    forward_range: float     # closest return within speed_cone of `steer`
    blocked_fraction: float  # fraction of sectors rejected (0..1)
    repel_strength: float = 0.0  # 0..1, how hard nearby obstacles are pushing


def _usable_span(angle_min, angle_step, n, params):
    angle_max = angle_min + angle_step * (n - 1)
    return angle_min + params.fov_margin, angle_max - params.fov_margin


def build_histogram(ranges, angle_min, angle_step, params):
    """Return (sector_centers, blocked_mask, min_range).

    A sector is blocked if any return falls within the vehicle's required
    clearance of it. Each obstacle is *enlarged* by the angular half-width the
    vehicle needs to pass it - asin(clearance / range) - which is what turns a
    point return into a no-go wedge.
    """
    r = np.asarray(ranges, dtype=float)
    n = r.size
    angles = angle_min + angle_step * np.arange(n)

    lo, hi = _usable_span(angle_min, angle_step, n, params)
    centers = np.linspace(lo, hi, params.sector_count)

    in_fov = (angles >= lo) & (angles <= hi)
    finite = np.isfinite(r) & (r > 1e-3)
    near = finite & (r < params.max_detect_range)

    min_range = float(np.min(r[finite & in_fov])) if np.any(finite & in_fov) else math.inf

    blocked = np.zeros(params.sector_count, dtype=bool)
    obs = near & in_fov
    if np.any(obs):
        obs_r = r[obs]
        obs_a = angles[obs]
        clr = params.clearance()
        # ratio >= 1 (obstacle closer than our clearance) saturates to a 90 deg
        # half-width, i.e. that whole side is refused.
        ratio = np.clip(clr / np.maximum(obs_r, 1e-3), 0.0, 1.0)
        half = np.arcsin(ratio)
        delta = np.abs(wrap_pi(centers[None, :] - obs_a[:, None]))
        blocked = np.any(delta <= half[:, None], axis=0)

    return centers, blocked, min_range


def _range_in_cone(ranges, angle_min, angle_step, centre, half_angle):
    r = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_step * np.arange(r.size)
    sel = np.abs(wrap_pi(angles - centre)) <= half_angle
    sel &= np.isfinite(r) & (r > 1e-3)
    return float(np.min(r[sel])) if np.any(sel) else math.inf


def speed_for_clearance(fwd_range, params):
    """Linear speed schedule between stop_range and slow_range."""
    if not math.isfinite(fwd_range):
        return params.v_max
    if fwd_range <= params.stop_range:
        return 0.0
    if fwd_range >= params.slow_range:
        return params.v_max
    frac = (fwd_range - params.stop_range) / (params.slow_range - params.stop_range)
    return params.v_min + frac * (params.v_max - params.v_min)


def proximity_cap(min_range, params):
    """Speed ceiling from the nearest obstacle *anywhere* in the FOV.

    Without this, an obstacle just outside the travel cone leaves the speed
    schedule untouched and the vehicle brushes past it at full speed. Lateral
    obstacles are less dangerous than head-on ones, so this floors at v_min
    rather than stopping.
    """
    if not math.isfinite(min_range):
        return params.v_max
    # Genuinely too close to be translating at all - hold and let repulsion
    # (or the stuck-escape) rotate us out.
    if min_range <= params.emergency_range:
        return 0.0
    near = params.clearance() + 0.2
    if min_range <= near:
        return params.v_min
    if min_range >= params.slow_range:
        return params.v_max
    frac = (min_range - near) / (params.slow_range - near)
    return params.v_min + frac * (params.v_max - params.v_min)


def repulsion(ranges, angle_min, angle_step, params):
    """Direction to flee from, and how urgently. Returns (angle, strength).

    Every return closer than ``repel_range`` contributes a vector pointing
    directly away from it, weighted by 1/r - 1/repel_range so influence grows
    sharply as an obstacle gets close and reaches zero exactly at the
    influence boundary (no discontinuity when obstacles enter range).

    ``strength`` is 0..1, driven by the *nearest* obstacle rather than the sum,
    so a single close wall repels as firmly as a cluster of distant ones.
    """
    r = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_step * np.arange(r.size)
    lo, hi = _usable_span(angle_min, angle_step, r.size, params)

    sel = (np.isfinite(r) & (r > 1e-3) & (r < params.repel_range)
           & (angles >= lo) & (angles <= hi))
    if not np.any(sel):
        return 0.0, 0.0

    rr, aa = r[sel], angles[sel]
    w = 1.0 / rr - 1.0 / params.repel_range
    # Away from each obstacle is its bearing + pi.
    vx = float(np.sum(w * -np.cos(aa)))
    vy = float(np.sum(w * -np.sin(aa)))
    if abs(vx) < 1e-9 and abs(vy) < 1e-9:
        return 0.0, 0.0

    angle = math.atan2(vy, vx)
    clr = params.clearance()
    span = max(params.repel_range - clr, 1e-3)
    linear = float(np.clip((params.repel_range - rr.min()) / span, 0.0, 1.0))
    # Squared, not linear. A linear ramp from 3.5 m gives an obstacle at a
    # perfectly comfortable 2.2 m a strength of 0.49, which is enough to fight
    # goal-seeking and set up a limit cycle (observed: the vehicle backtracked
    # past its own start line). Squaring keeps close-range authority almost
    # intact (1.0 m: 0.94 -> 0.89) while cutting mid-range meddling (2.2 m:
    # 0.49 -> 0.24).
    return angle, linear * linear


def compute_steering(ranges, angle_min, angle_step, goal_angle,
                     params=None, prev_steer=0.0):
    """Pick a heading and speed given one lidar scan and a goal direction.

    ``goal_angle`` is in the lidar frame (use ``bearing_to_lidar_angle``).
    Returns a :class:`VfhResult`; ``ok=False`` means no direction is safe and
    the caller should stop and rotate rather than translate.
    """
    params = params or VfhParams()
    centers, blocked, min_range = build_histogram(ranges, angle_min, angle_step, params)

    blocked_fraction = float(np.count_nonzero(blocked)) / max(1, blocked.size)
    free_idx = np.flatnonzero(~blocked)

    if free_idx.size == 0:
        return VfhResult(False, 0.0, 0.0, min_range, min_range, blocked_fraction)

    rep_angle, rep_strength = repulsion(ranges, angle_min, angle_step, params)

    cand = centers[free_idx]
    cost = (params.w_goal * np.abs(wrap_pi(cand - goal_angle))
            + params.w_prev * np.abs(wrap_pi(cand - prev_steer))
            + params.w_forward * np.abs(cand))
    if rep_strength > 0.0:
        # Scaled by strength so this is negligible in open space and dominant
        # when something is close enough to matter.
        cost = cost + (params.w_repel * rep_strength
                       * np.abs(wrap_pi(cand - rep_angle)))
    steer = float(cand[int(np.argmin(cost))])

    fwd = _range_in_cone(ranges, angle_min, angle_step, steer, params.speed_cone)
    speed = min(speed_for_clearance(fwd, params), proximity_cap(min_range, params))

    return VfhResult(True, steer, speed, min_range, fwd, blocked_fraction,
                     rep_strength)
