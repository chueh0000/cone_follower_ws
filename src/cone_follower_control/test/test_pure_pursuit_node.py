import math

from cone_follower_control.pure_pursuit_node import PurePursuitNode


def test_speed_command_never_throttles_when_overspeeding():
    # Reproduce the exact failure from logs: braking slows car rapidly while still > v_limit,
    # and v_limit jumps up at the same tick. Old derivative-on-error fired Thr=0.68!
    throttle, brake, integral, accel = PurePursuitNode.compute_speed_command(
        v_limit=3.0,
        current_vel=3.79,
        prev_vel=4.77,
        filtered_accel=-2.0,
        integral=1.5,
        dt=0.02,
        kp=0.25,
        ki=0.05,
        kd=0.01,
    )
    assert throttle == 0.0
    assert brake > 0.0
    assert integral == 0.0  # stale positive integral cleared immediately


def test_speed_command_coasts_in_deadband_without_chatter():
    throttle, brake, _, _ = PurePursuitNode.compute_speed_command(
        v_limit=3.0,
        current_vel=3.08,
        prev_vel=3.10,
        filtered_accel=-0.5,
        integral=0.5,
        dt=0.02,
        kp=0.25,
        ki=0.05,
        kd=0.01,
        brake_deadband=0.15,
    )
    assert throttle == 0.0
    assert brake == 0.0


def test_speed_command_continuous_throttle_no_jump_and_clamped():
    # Gentle error -> small continuous throttle (no 0.25 step jump)
    t_small, b_small, _, _ = PurePursuitNode.compute_speed_command(
        v_limit=3.0,
        current_vel=2.90,
        prev_vel=2.90,
        filtered_accel=0.0,
        integral=0.0,
        dt=0.02,
        kp=0.25,
        ki=0.05,
        kd=0.01,
        max_throttle=0.5,
    )
    assert 0.0 < t_small < 0.05
    assert b_small == 0.0

    # Launch from rest -> brisk but clamped at max_throttle
    t_launch, b_launch, _, _ = PurePursuitNode.compute_speed_command(
        v_limit=3.0,
        current_vel=0.0,
        prev_vel=0.0,
        filtered_accel=0.0,
        integral=0.0,
        dt=0.02,
        kp=0.25,
        ki=0.05,
        kd=0.01,
        max_throttle=0.5,
    )
    assert math.isclose(t_launch, 0.5)
    assert b_launch == 0.0


def test_compute_curvature_short_blind_hairpin():
    # Circular arc of radius R = 9.0m (kappa = 1/9 = 0.111) with only 6.4m forward horizon
    # (3 forward points at 0, 3.2, 6.4m). Old logic required >= 7.5m and returned 0.0!
    R = 9.0
    angles = [s / R for s in (0.0, 3.2, 6.4)]
    pts = [(R * math.sin(a), R * (1.0 - math.cos(a))) for a in angles]
    kappa, curv_pts = PurePursuitNode.compute_curvature(pts, idx_start=0, closed_loop=False, win_dist=6.0)
    assert kappa is not None
    assert curv_pts is not None
    assert math.isclose(kappa, 1.0 / R, rel_tol=0.08)


def test_compute_curvature_uses_behind_anchor_when_very_short():
    # Only 2 forward points + 1 behind-car anchor on R = 8.0m hairpin
    R = 8.0
    angles = [s / R for s in (-3.0, 0.0, 3.0)]
    pts = [(R * math.sin(a), R * (1.0 - math.cos(a))) for a in angles]
    kappa, curv_pts = PurePursuitNode.compute_curvature(pts, idx_start=1, closed_loop=False, win_dist=6.0)
    assert kappa is not None
    assert curv_pts is not None
    assert math.isclose(kappa, 1.0 / R, rel_tol=0.08)


def test_compute_curvature_full_horizon_and_clamping():
    # Full R = 10m loop
    R = 10.0
    n = 40
    pts = [(R * math.cos(2 * math.pi * i / n), R * math.sin(2 * math.pi * i / n)) for i in range(n)]
    kappa, curv_pts = PurePursuitNode.compute_curvature(pts, idx_start=0, closed_loop=True, win_dist=6.0)
    assert kappa is not None
    assert math.isclose(kappa, 1.0 / R, rel_tol=0.08)

    # Straight line -> ~0.0
    straight = [(float(i * 3.0), 0.0) for i in range(6)]
    k_str, _ = PurePursuitNode.compute_curvature(straight, idx_start=0, closed_loop=False, win_dist=6.0)
    assert k_str is not None
    assert k_str < 1e-6

    # Too few points (<3) -> None (triggers smooth decay instead of snap to 0)
    k_none, pts_none = PurePursuitNode.compute_curvature([(0.0, 0.0), (2.0, 0.0)], 0, False, 6.0)
    assert k_none is None and pts_none is None
