import math
import numpy as np

from cone_follower_simulation.cone_validation_node import (
    quat_to_rot_matrix,
    lookup_pose_at_stamp,
    transform_cones_veh_to_map,
    filter_gt_in_fov,
    match_cones,
    compute_validation_metrics,
)


def test_lookup_pose_at_stamp_interpolation():
    q0 = (0.0, 0.0, 0.0, 1.0)
    yaw1 = math.pi / 2.0
    q1 = (0.0, 0.0, math.sin(yaw1 / 2.0), math.cos(yaw1 / 2.0))
    buf = [
        (10.0, (0.0, 0.0, 0.0), q0),
        (11.0, (4.0, 2.0, 0.0), q1),
    ]
    pos, R = lookup_pose_at_stamp(buf, 10.5)
    assert np.allclose(pos, (2.0, 1.0, 0.0), atol=1e-6)
    # Halfway yaw = 45 deg
    fwd = R @ np.array([1.0, 0.0, 0.0])
    assert np.allclose(fwd, [math.cos(math.pi / 4.0), math.sin(math.pi / 4.0), 0.0], atol=1e-5)


def test_quat_to_rot_matrix_yaw_90():
    yaw = math.pi / 2.0
    R = quat_to_rot_matrix(0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    # Vehicle forward (+X) should map to map +Y when yaw = +90 deg
    v_map = R @ np.array([5.0, 0.0, 0.0])
    assert np.allclose(v_map, [0.0, 5.0, 0.0], atol=1e-6)


def test_filter_gt_in_fov():
    pos = (0.0, 0.0, 0.0)
    R = np.eye(3)
    gt = [
        {'x': 5.0, 'y': 0.0, 'z': 0.0, 'color': 'blue'},     # in FOV (ahead, 4.1m from cam)
        {'x': 10.0, 'y': 10.0, 'z': 0.0, 'color': 'blue'},   # in FOV (~48 deg < 60 deg, 13.5m)
        {'x': 2.0, 'y': 10.0, 'z': 0.0, 'color': 'blue'},    # outside 120 deg FOV (~84 deg)
        {'x': -5.0, 'y': 0.0, 'z': 0.0, 'color': 'yellow'},  # behind vehicle
        {'x': 25.0, 'y': 0.0, 'z': 0.0, 'color': 'yellow'},  # beyond max_range=20m
    ]
    vis = filter_gt_in_fov(gt, pos, R, fov_deg=120.0, max_range=20.0, cam_offset_x=0.9)
    assert vis == [0, 1]


def test_validation_metrics_bias_precision_recall():
    # Car at (10, 5) facing +Y (yaw = +90 deg)
    pos = (10.0, 5.0, 0.0)
    yaw = math.pi / 2.0
    R = quat_to_rot_matrix(0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))

    # Ground-truth cones in map frame:
    # GT 0: 6m ahead, 2m left  (veh: x=+6, y=+2 -> map: x=10-2=8, y=5+6=11)
    # GT 1: 6m ahead, 2m right (veh: x=+6, y=-2 -> map: x=10+2=12, y=5+6=11)
    # GT 2: 10m ahead, 2m left (veh: x=+10, y=+2 -> map: x=8, y=15) [MISSED -> FN]
    gt = [
        {'x': 8.0, 'y': 11.0, 'z': 0.0, 'color': 'blue'},
        {'x': 12.0, 'y': 11.0, 'z': 0.0, 'color': 'yellow'},
        {'x': 8.0, 'y': 15.0, 'z': 0.0, 'color': 'blue'},
    ]
    vis = filter_gt_in_fov(gt, pos, R, fov_deg=120.0, max_range=20.0, cam_offset_x=0.9)
    assert vis == [0, 1, 2]

    # Perceived cones in vehicle frame:
    # - Det 0: +0.3m longitudinal bias, -0.1m lateral bias, correct color
    # - Det 1: +0.3m longitudinal bias, -0.1m lateral bias, WRONG color ('blue' vs 'yellow')
    # - Det 2: False positive far from any GT cone
    pred_veh = [
        {'x': 6.3, 'y': 1.9, 'z': 0.0, 'color': 'blue'},
        {'x': 6.3, 'y': -2.1, 'z': 0.0, 'color': 'blue'},
        {'x': 14.0, 'y': -6.0, 'z': 0.0, 'color': 'yellow'},
    ]
    pred_map = transform_cones_veh_to_map(pred_veh, pos, R)
    m = compute_validation_metrics(pred_map, gt, pos, R, vis, match_threshold=1.5)

    assert m['tp'] == 2
    assert m['fp'] == 1
    assert m['fn'] == 1
    assert np.isclose(m['precision'], 2.0 / 3.0)
    assert np.isclose(m['recall'], 2.0 / 3.0)
    assert np.isclose(m['color_acc'], 0.5)
    assert np.isclose(m['bias_x'], 0.3, atol=1e-5)
    assert np.isclose(m['bias_y'], -0.1, atol=1e-5)
    expected_dist = math.hypot(0.3, -0.1)
    assert np.isclose(m['mean_err'], expected_dist, atol=1e-5)
    assert np.isclose(m['rmse'], expected_dist, atol=1e-5)
