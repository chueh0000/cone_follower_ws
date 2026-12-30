from collections import deque
import math
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from fs_msgs.msg import Track as FSDSTrack
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from cone_follower_msgs.msg import ConeArray


def quat_to_rot_matrix(qx, qy, qz, qw):
    """Return 3x3 rotation matrix R (map = R @ veh + t) from unit quaternion."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        return np.eye(3)
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),       2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w),       1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w),       2.0 * (y * z + x * w),       1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)


def lookup_pose_at_stamp(odom_buffer, stamp_sec):
    """
    Look up interpolated (pos, rot_v2m) from a time-ordered sequence of
    (t_sec, (x, y, z), (qx, qy, qz, qw)) entries.
    Falls back to the latest pose when stamp_sec <= 0 or at buffer bounds.
    """
    if not odom_buffer:
        return None, None
    if stamp_sec <= 0.0 or len(odom_buffer) == 1:
        _, pos, quat = odom_buffer[-1]
        return pos, quat_to_rot_matrix(*quat)

    if stamp_sec <= odom_buffer[0][0]:
        _, pos, quat = odom_buffer[0]
        return pos, quat_to_rot_matrix(*quat)
    if stamp_sec >= odom_buffer[-1][0]:
        _, pos, quat = odom_buffer[-1]
        return pos, quat_to_rot_matrix(*quat)

    # Walk backwards from most recent (perception lag is typically < 1s)
    for i in range(len(odom_buffer) - 2, -1, -1):
        t0, p0, q0 = odom_buffer[i]
        t1, p1, q1 = odom_buffer[i + 1]
        if t0 <= stamp_sec <= t1:
            dt = t1 - t0
            alpha = ((stamp_sec - t0) / dt) if dt > 1e-9 else 0.0
            pos = (
                p0[0] + alpha * (p1[0] - p0[0]),
                p0[1] + alpha * (p1[1] - p0[1]),
                p0[2] + alpha * (p1[2] - p0[2]),
            )
            # Shortest-arc normalized linear interpolation (nlerp) for closely spaced odom
            dot = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3]
            sign = -1.0 if dot < 0.0 else 1.0
            q = (
                q0[0] + alpha * (sign * q1[0] - q0[0]),
                q0[1] + alpha * (sign * q1[1] - q0[1]),
                q0[2] + alpha * (sign * q1[2] - q0[2]),
                q0[3] + alpha * (sign * q1[3] - q0[3]),
            )
            return pos, quat_to_rot_matrix(*q)

    _, pos, quat = odom_buffer[-1]
    return pos, quat_to_rot_matrix(*quat)


def transform_cones_veh_to_map(cones_veh, pos, rot_v2m):
    """Transform list of cone dicts {'x','y','z','color'} from vehicle frame to map frame."""
    t = np.array(pos, dtype=float)
    out = []
    for c in cones_veh:
        p_map = t + rot_v2m @ np.array([c['x'], c['y'], c['z']], dtype=float)
        out.append({
            'x': float(p_map[0]),
            'y': float(p_map[1]),
            'z': float(p_map[2]),
            'color': c['color'],
            'veh_x': float(c['x']),
            'veh_y': float(c['y']),
        })
    return out


def filter_gt_in_fov(gt_cones, pos, rot_v2m, fov_deg=120.0, max_range=20.0, cam_offset_x=0.9, min_x=0.5):
    """Return indices of GT cones visible inside the camera's horizontal FOV and range."""
    t = np.array(pos, dtype=float)
    rot_m2v = rot_v2m.T
    half_fov = math.radians(fov_deg / 2.0)
    visible_indices = []
    for idx, c in enumerate(gt_cones):
        p_veh = rot_m2v @ (np.array([c['x'], c['y'], c['z']], dtype=float) - t)
        rx = float(p_veh[0]) - cam_offset_x
        ry = float(p_veh[1])
        if rx < min_x:
            continue
        rng = math.hypot(rx, ry)
        if rng > max_range:
            continue
        if abs(math.atan2(ry, rx)) <= half_fov:
            visible_indices.append(idx)
    return visible_indices


def match_cones(pred_cones, gt_cones, match_threshold=1.5):
    """
    Greedy one-to-one nearest-neighbor 2D matching between predicted and GT cones.

    Returns:
        matches: list of dicts {'pred_idx', 'gt_idx', 'dist', 'color_ok'}
        unmatched_pred: list of pred indices (FP)
        matched_gt_set: set of matched GT indices
    """
    pairs = []
    for pi, pc in enumerate(pred_cones):
        for gi, gc in enumerate(gt_cones):
            d = math.hypot(pc['x'] - gc['x'], pc['y'] - gc['y'])
            if d <= match_threshold:
                pairs.append((d, pi, gi))
    pairs.sort(key=lambda item: item[0])

    used_pred = set()
    used_gt = set()
    matches = []
    for d, pi, gi in pairs:
        if pi in used_pred or gi in used_gt:
            continue
        used_pred.add(pi)
        used_gt.add(gi)
        matches.append({
            'pred_idx': pi,
            'gt_idx': gi,
            'dist': d,
            'color_ok': pred_cones[pi]['color'] == gt_cones[gi]['color'],
        })

    unmatched_pred = [i for i in range(len(pred_cones)) if i not in used_pred]
    return matches, unmatched_pred, used_gt


def compute_validation_metrics(pred_cones_map, gt_cones, pos, rot_v2m, visible_gt_indices, match_threshold=1.5):
    """Compute Precision, FOV Recall, Color Accuracy, 2D RMSE, and signed vehicle-frame bias."""
    matches, unmatched_pred, matched_gt_set = match_cones(pred_cones_map, gt_cones, match_threshold)

    tp = len(matches)
    fp = len(unmatched_pred)
    visible_set = set(visible_gt_indices)
    matched_visible = len(visible_set & matched_gt_set)
    fn = len(visible_set) - matched_visible

    precision = (tp / (tp + fp)) if (tp + fp) > 0 else 1.0
    recall = (matched_visible / len(visible_set)) if visible_set else 1.0
    color_acc = (sum(1 for m in matches if m['color_ok']) / tp) if tp > 0 else 1.0

    t = np.array(pos, dtype=float)
    rot_m2v = rot_v2m.T
    dists = [m['dist'] for m in matches]
    dx_veh_list = []
    dy_veh_list = []
    for m in matches:
        pc = pred_cones_map[m['pred_idx']]
        gc = gt_cones[m['gt_idx']]
        p_veh = rot_m2v @ (np.array([pc['x'], pc['y'], pc['z']]) - t)
        g_veh = rot_m2v @ (np.array([gc['x'], gc['y'], gc['z']]) - t)
        dx_veh_list.append(float(p_veh[0] - g_veh[0]))
        dy_veh_list.append(float(p_veh[1] - g_veh[1]))

    mean_err = float(np.mean(dists)) if dists else 0.0
    rmse = float(np.sqrt(np.mean(np.square(dists)))) if dists else 0.0
    max_err = float(np.max(dists)) if dists else 0.0
    bias_x = float(np.mean(dx_veh_list)) if dx_veh_list else 0.0
    bias_y = float(np.mean(dy_veh_list)) if dy_veh_list else 0.0

    return {
        'tp': tp,
        'fp': fp,
        'fn': fn,
        'visible_gt': len(visible_set),
        'precision': precision,
        'recall': recall,
        'color_acc': color_acc,
        'mean_err': mean_err,
        'rmse': rmse,
        'max_err': max_err,
        'bias_x': bias_x,
        'bias_y': bias_y,
        'matches': matches,
        'unmatched_pred': unmatched_pred,
    }


class ConeValidationNode(Node):
    def __init__(self):
        super().__init__('cone_validation_node')

        self.declare_parameter('raw_cones_topic', '/perception/cones')
        self.declare_parameter('map_cones_topic', '/cones')
        self.declare_parameter('gt_track_topic', '/fsds/testing_only/track')
        self.declare_parameter('odom_topic', '/fsds/testing_only/odom')
        self.declare_parameter('camera_fov_deg', 120.0)
        self.declare_parameter('camera_offset_x', 0.9)
        self.declare_parameter('eval_max_range', 20.0)
        self.declare_parameter('match_threshold', 1.5)
        self.declare_parameter('show_map_cones', False)

        raw_topic = self.get_parameter('raw_cones_topic').value
        map_topic = self.get_parameter('map_cones_topic').value
        gt_topic = self.get_parameter('gt_track_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        self.camera_fov_deg = float(self.get_parameter('camera_fov_deg').value)
        self.camera_offset_x = float(self.get_parameter('camera_offset_x').value)
        self.eval_max_range = float(self.get_parameter('eval_max_range').value)
        self.match_threshold = float(self.get_parameter('match_threshold').value)
        self.show_map_cones = bool(self.get_parameter('show_map_cones').value)

        tl_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        # State
        self.gt_cones = []
        self.odom = None
        self.odom_buffer = deque(maxlen=500)  # ~12s history at 40 Hz
        self.raw_cones_veh = []
        self.map_cones_global = []
        self.last_raw_eval = None  # (raw_m, pred_raw_map, vis_gt, latency_ms)

        # Cumulative statistics across frames
        self.cum_tp = 0
        self.cum_fp = 0
        self.cum_fn = 0
        self.cum_color_ok = 0
        self.cum_sq_err = 0.0
        self.cum_frames = 0

        # Subscribers
        self.gt_sub = self.create_subscription(FSDSTrack, gt_topic, self.gt_callback, tl_qos)
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.odom_callback, 50)
        self.raw_sub = self.create_subscription(ConeArray, raw_topic, self.raw_cones_callback, tl_qos)
        self.map_sub = self.create_subscription(ConeArray, map_topic, self.map_cones_callback, tl_qos)

        # Publisher
        self.marker_pub = self.create_publisher(MarkerArray, '/cone_validation_markers', 10)

        # Periodic RViz & summary update (5 Hz)
        self.timer = self.create_timer(0.2, self.evaluate_and_publish)
        self.get_logger().info(
            f'Cone Validation Node started (raw={raw_topic}, map={map_topic}, gt={gt_topic}, '
            f'range<={self.eval_max_range}m, thresh<={self.match_threshold}m)'
        )

    @staticmethod
    def _stamp_to_sec(stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def gt_callback(self, msg: FSDSTrack):
        cones = []
        for c in msg.track:
            if c.color == 0:
                color = 'blue'
            elif c.color == 1:
                color = 'yellow'
            elif c.color in (2, 3):
                color = 'orange'
            else:
                color = 'unknown'
            cones.append({
                'x': float(c.location.x),
                'y': float(c.location.y),
                'z': float(c.location.z),
                'color': color,
            })
        self.gt_cones = cones
        self.get_logger().info(f'VAL: Loaded {len(self.gt_cones)} ground-truth cones.')

    def odom_callback(self, msg: Odometry):
        self.odom = msg
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t_sec = self._stamp_to_sec(msg.header.stamp)
        self.odom_buffer.append((t_sec, (float(p.x), float(p.y), float(p.z)), (float(q.x), float(q.y), float(q.z), float(q.w))))

    def raw_cones_callback(self, msg: ConeArray):
        self.raw_cones_veh = [
            {'x': float(c.x), 'y': float(c.y), 'z': float(c.z), 'color': c.color}
            for c in msg.cones
        ]
        # Evaluate raw cones against exact interpolated odom pose at msg.header.stamp
        if self.gt_cones and self.odom_buffer:
            msg_stamp_sec = self._stamp_to_sec(msg.header.stamp)
            latest_odom_sec = self.odom_buffer[-1][0]
            latency_ms = max(0.0, (latest_odom_sec - msg_stamp_sec) * 1000.0) if msg_stamp_sec > 0.0 else 0.0
            pos, rot_v2m = lookup_pose_at_stamp(self.odom_buffer, msg_stamp_sec)
            pred_map = transform_cones_veh_to_map(self.raw_cones_veh, pos, rot_v2m)
            vis_gt = filter_gt_in_fov(
                self.gt_cones, pos, rot_v2m,
                fov_deg=self.camera_fov_deg,
                max_range=self.eval_max_range,
                cam_offset_x=self.camera_offset_x,
            )
            m = compute_validation_metrics(pred_map, self.gt_cones, pos, rot_v2m, vis_gt, self.match_threshold)
            self.last_raw_eval = (m, pred_map, vis_gt, latency_ms)
            self.cum_tp += m['tp']
            self.cum_fp += m['fp']
            self.cum_fn += m['fn']
            self.cum_color_ok += sum(1 for item in m['matches'] if item['color_ok'])
            self.cum_sq_err += sum(item['dist'] ** 2 for item in m['matches'])
            self.cum_frames += 1

    def map_cones_callback(self, msg: ConeArray):
        self.map_cones_global = [
            {'x': float(c.x), 'y': float(c.y), 'z': float(c.z), 'color': c.color}
            for c in msg.cones
        ]

    def _get_pose_rt(self):
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        return (p.x, p.y, p.z), quat_to_rot_matrix(q.x, q.y, q.z, q.w)

    @staticmethod
    def _color_rgb(color):
        if color == 'blue':
            return (0.15, 0.45, 1.0)
        if color == 'yellow':
            return (1.0, 0.9, 0.0)
        if color == 'orange':
            return (1.0, 0.45, 0.0)
        return (0.85, 0.85, 0.85)

    def evaluate_and_publish(self):
        if not self.gt_cones or self.odom is None:
            return

        curr_pos, curr_rot_v2m = self._get_pose_rt()
        if self.last_raw_eval is not None:
            raw_m, pred_raw_map, vis_gt, latency_ms = self.last_raw_eval
        else:
            pred_raw_map = []
            vis_gt = filter_gt_in_fov(
                self.gt_cones, curr_pos, curr_rot_v2m,
                fov_deg=self.camera_fov_deg,
                max_range=self.eval_max_range,
                cam_offset_x=self.camera_offset_x,
            )
            raw_m = compute_validation_metrics(pred_raw_map, self.gt_cones, curr_pos, curr_rot_v2m, vis_gt, self.match_threshold)
            latency_ms = 0.0
        vis_gt_set = set(vis_gt)

        map_matches, map_fp, _ = match_cones(self.map_cones_global, self.gt_cones, self.match_threshold)
        map_dists = [m['dist'] for m in map_matches]
        map_rmse = float(np.sqrt(np.mean(np.square(map_dists)))) if map_dists else 0.0
        map_mean = float(np.mean(map_dists)) if map_dists else 0.0
        map_color = (sum(1 for m in map_matches if m['color_ok']) / len(map_matches)) if map_matches else 1.0

        cum_p = (self.cum_tp / (self.cum_tp + self.cum_fp)) if (self.cum_tp + self.cum_fp) > 0 else 1.0
        cum_r = (self.cum_tp / (self.cum_tp + self.cum_fn)) if (self.cum_tp + self.cum_fn) > 0 else 1.0
        cum_rmse = math.sqrt(self.cum_sq_err / self.cum_tp) if self.cum_tp > 0 else 0.0
        cum_col = (self.cum_color_ok / self.cum_tp) if self.cum_tp > 0 else 1.0

        self.get_logger().info(
            f"VAL Raw(lag={latency_ms:.0f}ms): TP={raw_m['tp']} FP={raw_m['fp']} FN={raw_m['fn']} "
            f"(P={raw_m['precision']*100:.0f}% R={raw_m['recall']*100:.0f}% Col={raw_m['color_acc']*100:.0f}%) "
            f"Err: RMSE={raw_m['rmse']:.2f}m max={raw_m['max_err']:.2f}m "
            f"bias=(dx:{raw_m['bias_x']:+.2f}m, dy:{raw_m['bias_y']:+.2f}m) | "
            f"Map: {len(map_matches)}/{len(self.map_cones_global)} matched RMSE={map_rmse:.2f}m | "
            f"Cum({self.cum_frames}f): P={cum_p*100:.0f}% R={cum_r*100:.0f}% RMSE={cum_rmse:.2f}m",
            throttle_duration_sec=2.0
        )

        # Build RViz MarkerArray
        now = self.get_clock().now().to_msg()
        lifetime = Duration(seconds=1.0).to_msg()
        ma = MarkerArray()

        def make_marker(ns, mid, mtype, action=Marker.ADD):
            m = Marker()
            m.header.frame_id = 'fsds/map'
            m.header.stamp = now
            m.ns = ns
            m.id = mid
            m.type = mtype
            m.action = action
            m.lifetime = lifetime
            m.pose.orientation.w = 1.0
            return m

        # 1. Ground-Truth Rings (hollow rings on ground so solid perceived cones sit cleanly inside)
        ring_steps = 16
        ring_r = 0.35
        for gi, gc in enumerate(self.gt_cones):
            ring = make_marker('gt_cones', gi, Marker.LINE_STRIP)
            in_fov = gi in vis_gt_set
            ring.scale.x = 0.07 if in_fov else 0.04
            r, g, b = self._color_rgb(gc['color'])
            ring.color.r, ring.color.g, ring.color.b = r, g, b
            ring.color.a = 0.95 if in_fov else 0.30
            for k in range(ring_steps + 1):
                ang = 2.0 * math.pi * k / ring_steps
                ring.points.append(Point(
                    x=gc['x'] + ring_r * math.cos(ang),
                    y=gc['y'] + ring_r * math.sin(ang),
                    z=0.06,
                ))
            ma.markers.append(ring)

        # 2. Raw Single-Frame Perceived Cones (elevated spheres)
        ma.markers.append(make_marker('raw_cones', 0, Marker.SPHERE, Marker.DELETEALL))
        for pi, pc in enumerate(pred_raw_map):
            sp = make_marker('raw_cones', pi + 1, Marker.SPHERE)
            sp.pose.position.x = pc['x']
            sp.pose.position.y = pc['y']
            sp.pose.position.z = 0.55
            sp.scale.x = sp.scale.y = sp.scale.z = 0.28
            r, g, b = self._color_rgb(pc['color'])
            sp.color.r, sp.color.g, sp.color.b, sp.color.a = r, g, b, 0.95
            ma.markers.append(sp)

        # 3. Optional Shadow Local Map Cones (when /cones is GT in shadow validation mode)
        if self.show_map_cones:
            ma.markers.append(make_marker('shadow_map_cones', 0, Marker.CYLINDER, Marker.DELETEALL))
            for mi, mc in enumerate(self.map_cones_global):
                cyl = make_marker('shadow_map_cones', mi + 1, Marker.CYLINDER)
                cyl.pose.position.x = mc['x']
                cyl.pose.position.y = mc['y']
                cyl.pose.position.z = 0.25
                cyl.scale.x = cyl.scale.y = 0.30
                cyl.scale.z = 0.50
                r, g, b = self._color_rgb(mc['color'])
                cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = r, g, b, 0.85
                ma.markers.append(cyl)

        # 4. Error Vectors (color-coded lines from perceived cones to matched GT + red crosses for FP)
        ma.markers.append(make_marker('error_vectors', 0, Marker.LINE_LIST, Marker.DELETEALL))
        err_id = 1
        for m in raw_m['matches']:
            pc = pred_raw_map[m['pred_idx']]
            gc = self.gt_cones[m['gt_idx']]
            line = make_marker('error_vectors', err_id, Marker.LINE_STRIP)
            err_id += 1
            line.scale.x = 0.08
            if not m['color_ok']:
                line.color.r, line.color.g, line.color.b, line.color.a = 0.8, 0.0, 1.0, 1.0  # Purple = color mismatch
            elif m['dist'] < 0.5:
                line.color.r, line.color.g, line.color.b, line.color.a = 0.1, 1.0, 0.2, 0.95  # Green = <0.5m
            elif m['dist'] < 1.0:
                line.color.r, line.color.g, line.color.b, line.color.a = 1.0, 0.65, 0.0, 0.95  # Orange = 0.5-1.0m
            else:
                line.color.r, line.color.g, line.color.b, line.color.a = 1.0, 0.1, 0.1, 1.0  # Red = >1.0m
            line.points.append(Point(x=pc['x'], y=pc['y'], z=0.45))
            line.points.append(Point(x=gc['x'], y=gc['y'], z=0.10))
            ma.markers.append(line)

        for pi in raw_m['unmatched_pred']:
            pc = pred_raw_map[pi]
            fp_x = make_marker('error_vectors', err_id, Marker.LINE_LIST)
            err_id += 1
            fp_x.scale.x = 0.08
            fp_x.color.r, fp_x.color.g, fp_x.color.b, fp_x.color.a = 1.0, 0.1, 0.1, 1.0
            s = 0.35
            fp_x.points = [
                Point(x=pc['x'] - s, y=pc['y'] - s, z=0.55),
                Point(x=pc['x'] + s, y=pc['y'] + s, z=0.55),
                Point(x=pc['x'] - s, y=pc['y'] + s, z=0.55),
                Point(x=pc['x'] + s, y=pc['y'] - s, z=0.55),
            ]
            ma.markers.append(fp_x)

        # 5. Floating Validation HUD above Control HUD
        hud = make_marker('val_hud', 0, Marker.TEXT_VIEW_FACING)
        hud.pose.position.x = float(curr_pos[0])
        hud.pose.position.y = float(curr_pos[1])
        hud.pose.position.z = 4.6
        hud.scale.z = 0.50
        hud.text = (
            f"[PERCEPTION VAL lag:{latency_ms:.0f}ms] Raw TP:{raw_m['tp']} FP:{raw_m['fp']} FN:{raw_m['fn']} "
            f"(P:{raw_m['precision']*100:.0f}% R:{raw_m['recall']*100:.0f}% Col:{raw_m['color_acc']*100:.0f}%)\n"
            f"Raw Err: RMSE={raw_m['rmse']:.2f}m max={raw_m['max_err']:.2f}m "
            f"bias(dx:{raw_m['bias_x']:+.2f}m dy:{raw_m['bias_y']:+.2f}m)\n"
            f"Map: {len(map_matches)}/{len(self.map_cones_global)} matched "
            f"(mean:{map_mean:.2f}m RMSE:{map_rmse:.2f}m Col:{map_color*100:.0f}%) | "
            f"Cum({self.cum_frames}f): RMSE={cum_rmse:.2f}m Col={cum_col*100:.0f}%"
        )
        if raw_m['rmse'] < 0.5 and raw_m['fp'] == 0:
            hud.color.r, hud.color.g, hud.color.b, hud.color.a = 0.2, 1.0, 0.9, 1.0
        elif raw_m['rmse'] < 1.0:
            hud.color.r, hud.color.g, hud.color.b, hud.color.a = 1.0, 0.85, 0.2, 1.0
        else:
            hud.color.r, hud.color.g, hud.color.b, hud.color.a = 1.0, 0.3, 0.3, 1.0
        ma.markers.append(hud)

        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = ConeValidationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
