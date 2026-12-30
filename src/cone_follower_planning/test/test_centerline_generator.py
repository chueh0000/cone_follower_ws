import math
import numpy as np

from cone_follower_planning.centerline_generator_node import sort_midpoints_forward


def test_open_local_map_no_backwards_walk():
    # Exact failure case captured from live FSDS closed-loop camera run:
    # dense ~2m midpoints behind the car and ~4m midpoints ahead of the car.
    midpoints = [
        (0.35, 0.75),
        (-1.98, 0.67),
        (-3.63, 0.53),
        (-5.71, -0.28),
        (-7.31, -1.01),
        (-9.02, -2.53),
        (-10.35, -3.73),
        (-11.42, -5.75),
        (-12.25, -7.27),
        (4.44, -0.35),
        (8.41, -0.91),
        (12.31, -0.22),
        (16.10, 1.17),
    ]
    ordered = sort_midpoints_forward(midpoints, vx=0.0, vy=0.0, v_yaw=0.0, max_step_dist=6.5)

    # Should prepend 1 behind anchor (-1.98, 0.67) and walk strictly forward to (16.10, 1.17)
    xs = [float(p[0]) for p in ordered]
    assert xs == sorted(xs), f"Path should progress monotonically forward, got x={xs}"
    assert np.allclose(ordered[0], [-1.98, 0.67])
    assert np.allclose(ordered[1], [0.35, 0.75])
    assert np.allclose(ordered[-1], [16.10, 1.17])
    steps = [float(np.linalg.norm(ordered[i + 1] - ordered[i])) for i in range(len(ordered) - 1)]
    assert max(steps) < 6.5, f"Unexpected jump in centerline: max_step={max(steps)}"


def test_open_local_map_no_jump_back_at_end():
    # Exact second live snapshot: 5 points ahead + 8 points behind
    midpoints = [
        (1.53, -0.14),
        (5.56, -0.41),
        (9.45, 0.62),
        (13.24, 2.34),
        (16.17, 4.80),
        (-2.61, 0.80),
        (-4.94, 0.32),
        (-6.42, -0.07),
        (-8.36, -1.32),
        (-10.04, -2.21),
    ]
    ordered = sort_midpoints_forward(midpoints, vx=0.0, vy=0.0, v_yaw=0.0, max_step_dist=6.5)
    assert len(ordered) == 6  # 1 behind anchor (-2.61) + 5 forward points
    assert np.allclose(ordered[0], [-2.61, 0.80])
    assert np.allclose(ordered[1], [1.53, -0.14])
    assert np.allclose(ordered[-1], [16.17, 4.80])
    steps = [float(np.linalg.norm(ordered[i + 1] - ordered[i])) for i in range(len(ordered) - 1)]
    assert max(steps) < 5.0


def test_closed_loop_visits_all_waypoints():
    # 40-point circular closed loop of radius 25m (step ~3.9m)
    R = 25.0
    n = 40
    midpoints = [(R * math.cos(2 * math.pi * i / n), R * math.sin(2 * math.pi * i / n)) for i in range(n)]
    # Car at (25, 0) heading +Y (yaw = +90 deg)
    ordered = sort_midpoints_forward(midpoints, vx=25.0, vy=0.0, v_yaw=math.pi / 2.0, max_step_dist=6.5)
    assert len(ordered) == n
    steps = [float(np.linalg.norm(ordered[i + 1] - ordered[i])) for i in range(len(ordered) - 1)]
    assert max(steps) < 4.5


def test_mock_curved_track_forward():
    midpoints = [(10.0 * math.sin(i * 0.2), 10.0 * (1.0 - math.cos(i * 0.2))) for i in range(20)]
    ordered = sort_midpoints_forward(midpoints, vx=-1.0, vy=0.0, v_yaw=0.0, max_step_dist=6.5)
    assert len(ordered) == 20
    assert np.allclose(ordered[0], [0.0, 0.0])
    steps = [float(np.linalg.norm(ordered[i + 1] - ordered[i])) for i in range(len(ordered) - 1)]
    assert max(steps) < 2.5
