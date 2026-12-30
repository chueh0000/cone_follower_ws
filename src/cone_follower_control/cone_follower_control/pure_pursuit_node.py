import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
import numpy as np
import math
from nav_msgs.msg import Path, Odometry
from fs_msgs.msg import ControlCommand
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

class PurePursuitNode(Node):
    def __init__(self):
        super().__init__('pure_pursuit_node')
        
        # Parameters
        self.declare_parameter('wheelbase', 2.7)
        self.declare_parameter('rear_axle_offset', 0.70)
        self.declare_parameter('lookahead_k', 1.20)
        self.declare_parameter('lookahead_min', 3.5)
        self.declare_parameter('lookahead_max', 10.0)
        self.declare_parameter('lookahead_curvature_k', 1.5)
        self.declare_parameter('lookahead_error_k', 0.2)
        self.declare_parameter('curvature_window_dist', 6.0)
        self.declare_parameter('target_velocity', 3.0) 
        self.declare_parameter('steering_gain', -1.0)
        self.declare_parameter('kp_v', 0.25)
        self.declare_parameter('ki_v', 0.05)
        self.declare_parameter('kd_v', 0.01)
        self.declare_parameter('max_throttle', 0.5)
        self.declare_parameter('brake_deadband', 0.15)
        
        self.L = self.get_parameter('wheelbase').value
        self.rear_axle_offset = float(self.get_parameter('rear_axle_offset').value)
        self.K = self.get_parameter('lookahead_k').value
        self.Lmax = self.get_parameter('lookahead_max').value
        
        qos_profile = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        
        # State
        self.path = None
        self.current_pose = None
        self.current_vel = 0.0
        self.prev_vel = None
        self.filtered_accel = 0.0
        self.filtered_kappa = 0.0
        self.last_steering = 0.0
        self.speed_error_integral = 0.0
        self.last_time = self.get_clock().now()
        self._debug_tick = 0
        self._last_status = None
        
        # Subscribers
        self.path_sub = self.create_subscription(Path, '/centerline', self.path_callback, qos_profile)
        self.odom_sub = self.create_subscription(Odometry, '/testing_only/odom', self.odom_callback, 10)
        
        # Publishers
        self.control_pub = self.create_publisher(ControlCommand, '/control_command', 10)
        self.marker_pub = self.create_publisher(Marker, '/lookahead_marker', 10)
        self.debug_marker_pub = self.create_publisher(MarkerArray, '/control_debug_markers', 10)
        
        self.timer = self.create_timer(0.02, self.control_loop)
        self.get_logger().info('Pure Pursuit Node has been started.')

    def path_callback(self, msg: Path):
        self.path = msg

    def odom_callback(self, msg: Odometry):
        self.current_pose = msg.pose.pose
        self.current_vel = math.sqrt(msg.twist.twist.linear.x**2 + msg.twist.twist.linear.y**2)

    def get_yaw(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def get_reference_pose(self):
        """Return (rx, ry, v_yaw) shifted rearwards by rear_axle_offset along heading."""
        vx, vy = self.current_pose.position.x, self.current_pose.position.y
        v_yaw = self.get_yaw(self.current_pose.orientation)
        offset = float(self.get_parameter('rear_axle_offset').value)
        rx = vx - offset * math.cos(v_yaw)
        ry = vy - offset * math.sin(v_yaw)
        return rx, ry, v_yaw

    @staticmethod
    def point_to_segment_dist(px, py, ax, ay, bx, by):
        abx, aby = bx - ax, by - ay
        ab_sq = abx * abx + aby * aby
        if ab_sq <= 1e-12:
            return math.hypot(px - ax, py - ay)
        t = max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby) / ab_sq))
        return math.hypot(px - (ax + t * abx), py - (ay + t * aby))

    @staticmethod
    def is_closed_loop(pts):
        n = len(pts)
        if n < 6:
            return False
        steps = [math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(n - 1)]
        median_step = float(np.median(steps)) if steps else 0.0
        if median_step <= 1e-6:
            return False
        wrap_dx = pts[0][0] - pts[-1][0]
        wrap_dy = pts[0][1] - pts[-1][1]
        wrap_dist = math.hypot(wrap_dx, wrap_dy)
        if wrap_dist > max(6.0, 2.5 * median_step):
            return False
        next_dx = pts[1][0] - pts[0][0]
        next_dy = pts[1][1] - pts[0][1]
        return (wrap_dx * next_dx + wrap_dy * next_dy) > 0.0

    @staticmethod
    def compute_curvature(pts, idx_start, closed_loop, win_dist, min_span=4.0, max_kappa=0.35):
        """
        Estimate path curvature kappa (1/m) ahead of idx_start over up to 2 * win_dist.
        Gracefully scales the chord down on shorter open camera horizons (down to min_span)
        so blind hairpins do not drop kappa to 0.0. Returns (kappa, (p1, p2, p3)) or (None, None).
        """
        n = len(pts)
        if n < 3 or win_dist <= 0.1:
            return None, None

        target_span = 2.0 * win_dist
        samples = [(0.0, pts[idx_start])]
        arc_s = 0.0
        curr = idx_start
        max_steps = n if closed_loop else (n - 1 - idx_start)
        for _ in range(max_steps):
            nxt = (curr + 1) % n
            step = math.hypot(pts[nxt][0] - pts[curr][0], pts[nxt][1] - pts[curr][1])
            if step <= 1e-6:
                curr = nxt
                continue
            arc_s += step
            curr = nxt
            samples.append((arc_s, pts[curr]))
            if arc_s >= target_span:
                break

        # On very short open camera horizons, include the immediate behind-car anchor
        # so we can still measure the turn currently passing under the vehicle.
        if (len(samples) < 3 or samples[-1][0] < min_span) and not closed_loop and idx_start > 0:
            prev_pt = pts[idx_start - 1]
            d_back = math.hypot(pts[idx_start][0] - prev_pt[0], pts[idx_start][1] - prev_pt[1])
            if d_back > 1e-6:
                samples = [(0.0, prev_pt)] + [(s + d_back, p) for s, p in samples]

        if len(samples) < 3 or samples[-1][0] < min_span:
            return None, None

        p1 = samples[0][1]
        p3 = samples[-1][1]
        mid_target = 0.5 * samples[-1][0]
        p2 = min(samples[1:-1], key=lambda item: abs(item[0] - mid_target))[1]

        d1 = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        d2 = math.hypot(p3[0] - p2[0], p3[1] - p2[1])
        if d1 < 1.0 or d2 < 1.0:
            return None, None

        t1 = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
        t2 = math.atan2(p3[1] - p2[1], p3[0] - p2[0])
        angle_diff = (t2 - t1 + math.pi) % (2.0 * math.pi) - math.pi
        ds = 0.5 * (d1 + d2)
        kappa = min(max_kappa, abs(angle_diff) / ds)
        return kappa, (p1, p2, p3)

    @staticmethod
    def compute_speed_command(
        v_limit,
        current_vel,
        prev_vel,
        filtered_accel,
        integral,
        dt,
        kp,
        ki,
        kd,
        max_throttle=0.5,
        brake_deadband=0.15,
    ):
        """
        Compute smooth (throttle, brake, new_integral, new_filtered_accel) using
        derivative-on-measurement (immune to v_limit step kicks), continuous throttle
        scaling (no discontinuous step floor), and a hard overspeed invariant
        (throttle is strictly 0.0 whenever current_vel >= v_limit).
        """
        speed_error = v_limit - current_vel

        if prev_vel is not None and dt > 1e-6:
            raw_accel = (current_vel - prev_vel) / dt
            new_accel = 0.2 * raw_accel + 0.8 * filtered_accel
        else:
            new_accel = filtered_accel

        # Clear positive integral immediately when overspeeding so braking responds promptly
        if speed_error < -brake_deadband and integral > 0.0:
            new_integral = 0.0
        else:
            new_integral = max(-1.5, min(3.0, integral + speed_error * dt))

        pid_output = (kp * speed_error) + (ki * new_integral) - (kd * new_accel)

        if speed_error < -brake_deadband:
            throttle = 0.0
            brake = max(0.0, min(1.0, -pid_output))
        elif speed_error <= 0.0:
            # Gentle coasting band [v_limit, v_limit + brake_deadband] avoids brake/throttle chatter
            throttle = 0.0
            brake = 0.0
        else:
            throttle = max(0.0, min(max_throttle, pid_output))
            brake = 0.0

        return float(throttle), float(brake), float(new_integral), float(new_accel)

    def control_loop(self):
        if self.current_pose is None:
            return

        current_time = self.get_clock().now()
        if self.last_time is None:
            self.last_time = current_time
            self.prev_vel = self.current_vel
            return

        dt = (current_time - self.last_time).nanoseconds / 1e9
        dt = 0.02 if dt <= 0.0 else min(dt, 0.2)

        if self.path is None or len(self.path.poses) == 0:
            self.get_logger().warn('No centerline path available.', throttle_duration_sec=2.0)
            self.last_time = current_time
            self.prev_vel = self.current_vel
            self.publish_debug_markers(
                status='NO PATH',
                frame_id='fsds/map',
                pts=[],
                closed_loop=False,
                ld=self.get_parameter('lookahead_min').value,
            )
            return

        frame_id = self.path.header.frame_id or 'fsds/map'
        pts = [(pose.pose.position.x, pose.pose.position.y) for pose in self.path.poses]
        closed_loop = self.is_closed_loop(pts)

        # 1. Find Closest Forward Point, Lateral Error, and Curvature (from rear-axle reference)
        elat, raw_kappa, idx_start, curv_pts = self.calculate_path_metrics(pts, closed_loop)

        # Asymmetric curvature filter: react fast on corner entry, decay smoothly on exit / brief dropouts
        if raw_kappa is None:
            self.filtered_kappa *= 0.96
        elif raw_kappa >= self.filtered_kappa:
            self.filtered_kappa += 0.50 * (raw_kappa - self.filtered_kappa)
        else:
            self.filtered_kappa += 0.08 * (raw_kappa - self.filtered_kappa)
        kappa = self.filtered_kappa

        # 2. Calculate Adaptive Lookahead Distance
        ld_base = self.K * self.current_vel
        k_c = self.get_parameter('lookahead_curvature_k').value
        k_e = self.get_parameter('lookahead_error_k').value
        ld = (ld_base / (1.0 + k_c * kappa)) + min(2.0, k_e * elat)
        ld = max(self.get_parameter('lookahead_min').value, min(self.Lmax, ld))
        
        # 3. Find Target Point with Exact Circle-Segment Intersection
        target_pt = self.find_interpolated_target(pts, ld, idx_start, closed_loop)
        if target_pt is None:
            self.get_logger().warn(
                f'No lookahead target found (idx={idx_start}/{len(pts)}, loop={closed_loop}, ld={ld:.2f}m)',
                throttle_duration_sec=1.0
            )
            # Fail-safe braking: never leave the simulator coasting on stale throttle/steering
            stop_cmd = ControlCommand()
            stop_cmd.header.stamp = current_time.to_msg()
            stop_cmd.steering = float(self.last_steering)
            stop_cmd.throttle = 0.0
            stop_cmd.brake = 0.5
            self.control_pub.publish(stop_cmd)
            self.speed_error_integral = 0.0
            self.prev_vel = self.current_vel
            self.last_time = current_time
            self.publish_debug_markers(
                status='NO TARGET',
                frame_id=frame_id,
                pts=pts,
                closed_loop=closed_loop,
                idx_start=idx_start,
                ld=ld,
                elat=elat,
                kappa=kappa,
                control_msg=stop_cmd,
                curv_pts=curv_pts,
            )
            return

        # 4. Steering Calculation (referenced at rear axle to prevent inside rear-wheel cutting)
        rx, ry, v_yaw = self.get_reference_pose()
        dx, dy = target_pt[0] - rx, target_pt[1] - ry
        
        # Transform to local vehicle frame
        target_x_v = dx * math.cos(v_yaw) + dy * math.sin(v_yaw)
        target_y_v = -dx * math.sin(v_yaw) + dy * math.cos(v_yaw)
        
        # Use actual distance to target for more stable Pure Pursuit
        actual_ld = math.sqrt(target_x_v**2 + target_y_v**2)
        actual_ld = max(0.1, actual_ld) # Prevent div by zero
        
        steering_angle = math.atan2(2.0 * self.L * target_y_v, actual_ld**2)
        clamped_steer_rad = max(-0.52, min(0.52, steering_angle))
        normalized_steering = max(-1.0, min(1.0, (steering_angle / 0.52) * self.get_parameter('steering_gain').value))
        
        # 5. Speed Control (Derivative-on-measurement PID, continuous throttle, hard overspeed cap)
        v_limit = self.get_parameter('target_velocity').value / (1.0 + 5.0 * kappa)
        throttle, brake, self.speed_error_integral, self.filtered_accel = self.compute_speed_command(
            v_limit=v_limit,
            current_vel=self.current_vel,
            prev_vel=self.prev_vel,
            filtered_accel=self.filtered_accel,
            integral=self.speed_error_integral,
            dt=dt,
            kp=float(self.get_parameter('kp_v').value),
            ki=float(self.get_parameter('ki_v').value),
            kd=float(self.get_parameter('kd_v').value),
            max_throttle=float(self.get_parameter('max_throttle').value),
            brake_deadband=float(self.get_parameter('brake_deadband').value),
        )
        
        control_msg = ControlCommand()
        control_msg.header.stamp = current_time.to_msg()
        control_msg.throttle = throttle
        control_msg.brake = brake
        control_msg.steering = float(normalized_steering)
        
        self.last_steering = float(normalized_steering)
        self.prev_vel = self.current_vel
        self.last_time = current_time
        
        self.get_logger().info(
            f"CTRL: Steer: {control_msg.steering:.2f} | Thr: {control_msg.throttle:.2f} | Brk: {control_msg.brake:.2f} | Vel: {self.current_vel:.2f} | Vlim: {v_limit:.2f} | Kap: {kappa:.3f}",
            throttle_duration_sec=0.5
        )
        
        self.control_pub.publish(control_msg)

        # 6. Visualization
        status = 'BRAKING' if control_msg.brake > 0.0 else 'ACTIVE'
        self.publish_markers(target_pt[0], target_pt[1], self.path.poses[idx_start].pose.position, frame_id)
        self.publish_debug_markers(
            status=status,
            frame_id=frame_id,
            pts=pts,
            closed_loop=closed_loop,
            idx_start=idx_start,
            ld=ld,
            actual_ld=actual_ld,
            elat=elat,
            kappa=kappa,
            v_limit=v_limit,
            target_pt=target_pt,
            clamped_steer_rad=clamped_steer_rad,
            control_msg=control_msg,
            curv_pts=curv_pts,
        )

    def calculate_path_metrics(self, pts, closed_loop):
        vx, vy, v_yaw = self.get_reference_pose()
        cos_yaw = math.cos(v_yaw)
        sin_yaw = math.sin(v_yaw)
        n = len(pts)

        # Select closest waypoint strictly ahead of the rear-axle reference to prevent
        # picking the tail index behind the car on closed-loop tracks.
        idx_forward = -1
        min_forward_dist = float('inf')
        idx_any = 0
        min_any_dist = float('inf')

        for i, (px, py) in enumerate(pts):
            dx, dy = px - vx, py - vy
            dist = math.hypot(dx, dy)
            if dist < min_any_dist:
                min_any_dist = dist
                idx_any = i
            lx = dx * cos_yaw + dy * sin_yaw
            if lx > 0.0 and dist < min_forward_dist:
                min_forward_dist = dist
                idx_forward = i

        idx_start = idx_forward if idx_forward != -1 else idx_any

        # Compute true lateral error as minimum distance to any path segment
        elat = min_any_dist
        if n >= 2:
            seg_count = n if closed_loop else n - 1
            best_seg_dist = float('inf')
            for i in range(seg_count):
                ax, ay = pts[i]
                bx, by = pts[(i + 1) % n]
                d = self.point_to_segment_dist(vx, vy, ax, ay, bx, by)
                if d < best_seg_dist:
                    best_seg_dist = d
            elat = best_seg_dist

        # Distance-based curvature estimation with graceful short-horizon fallback
        win_dist = float(self.get_parameter('curvature_window_dist').value)
        raw_kappa, curv_pts = self.compute_curvature(pts, idx_start, closed_loop, win_dist)

        return elat, raw_kappa, idx_start, curv_pts

    def find_interpolated_target(self, pts, ld, idx_start, closed_loop):
        vx, vy, v_yaw = self.get_reference_pose()
        cos_yaw = math.cos(v_yaw)
        sin_yaw = math.sin(v_yaw)
        n = len(pts)

        if n == 0:
            return None
        if n == 1:
            dx, dy = pts[0][0] - vx, pts[0][1] - vy
            return pts[0] if (dx * cos_yaw + dy * sin_yaw) > 0.0 else None

        # Build ordered forward segments, starting with the segment straddling the car
        segments = []
        if closed_loop:
            segments.append(((idx_start - 1) % n, idx_start))
            for k in range(n - 1):
                i1 = (idx_start + k) % n
                i2 = (idx_start + k + 1) % n
                segments.append((i1, i2))
        else:
            if idx_start > 0:
                segments.append((idx_start - 1, idx_start))
            for i in range(idx_start, n - 1):
                segments.append((i, i + 1))

        # Exact circle-segment intersection at radius ld in front of the vehicle
        for i1, i2 in segments:
            p1x, p1y = pts[i1]
            p2x, p2y = pts[i2]
            fx, fy = p1x - vx, p1y - vy
            dx, dy = p2x - p1x, p2y - p1y
            a = dx * dx + dy * dy
            if a <= 1e-12:
                continue
            b = 2.0 * (fx * dx + fy * dy)
            c = fx * fx + fy * fy - ld * ld
            disc = b * b - 4.0 * a * c
            if disc < 0.0:
                continue
            sqrt_disc = math.sqrt(disc)
            # Check forward exit root first, then entry root
            for t in ((-b + sqrt_disc) / (2.0 * a), (-b - sqrt_disc) / (2.0 * a)):
                if 0.0 <= t <= 1.0:
                    tx = p1x + t * dx
                    ty = p1y + t * dy
                    if ((tx - vx) * cos_yaw + (ty - vy) * sin_yaw) > 0.0:
                        return (tx, ty)

        # Fallback: point in front of the vehicle closest to lookahead distance ld
        best_pt = None
        min_diff = float('inf')
        order = [(idx_start + k) % n for k in range(n)] if closed_loop else list(range(idx_start, n))
        for i in order:
            px, py = pts[i]
            dx, dy = px - vx, py - vy
            if (dx * cos_yaw + dy * sin_yaw) > 0.0:
                diff = abs(math.hypot(dx, dy) - ld)
                if diff < min_diff:
                    min_diff = diff
                    best_pt = (px, py)

        return best_pt

    def publish_markers(self, tx, ty, cp, frame_id='fsds/map'):
        now = self.get_clock().now().to_msg()
        lifetime = Duration(seconds=0.5).to_msg()
        
        # Target Point (Green)
        m1 = Marker()
        m1.header.frame_id, m1.header.stamp, m1.ns, m1.id = frame_id, now, 'target', 0
        m1.type, m1.action = Marker.SPHERE, Marker.ADD
        m1.lifetime = lifetime
        m1.pose.position.x, m1.pose.position.y, m1.pose.position.z = tx, ty, 1.0
        m1.scale.x = m1.scale.y = m1.scale.z = 0.6
        m1.color.g, m1.color.a = 1.0, 1.0
        self.marker_pub.publish(m1)
        
        # Closest Point (Yellow)
        m2 = Marker()
        m2.header.frame_id, m2.header.stamp, m2.ns, m2.id = frame_id, now, 'closest', 1
        m2.type, m2.action = Marker.SPHERE, Marker.ADD
        m2.lifetime = lifetime
        m2.pose.position.x, m2.pose.position.y, m2.pose.position.z = cp.x, cp.y, 1.0
        m2.scale.x = m2.scale.y = m2.scale.z = 0.5
        m2.color.r, m2.color.g, m2.color.a = 1.0, 1.0, 1.0
        self.marker_pub.publish(m2)

    def publish_debug_markers(
        self,
        status,
        frame_id,
        pts,
        closed_loop,
        idx_start=0,
        ld=0.0,
        actual_ld=0.0,
        elat=0.0,
        kappa=0.0,
        v_limit=0.0,
        target_pt=None,
        clamped_steer_rad=0.0,
        control_msg=None,
        curv_pts=None,
    ):
        # Publish at ~25 Hz normally, and immediately whenever status transitions
        self._debug_tick += 1
        if status == self._last_status and (self._debug_tick % 2 != 0):
            return
        self._last_status = status

        now = self.get_clock().now().to_msg()
        lifetime = Duration(seconds=0.5).to_msg()
        vx, vy = self.current_pose.position.x, self.current_pose.position.y
        rx, ry, v_yaw = self.get_reference_pose()
        cos_yaw = math.cos(v_yaw)
        sin_yaw = math.sin(v_yaw)

        ma = MarkerArray()

        def make_marker(ns, mid, mtype, action=Marker.ADD):
            m = Marker()
            m.header.frame_id = frame_id
            m.header.stamp = now
            m.ns = ns
            m.id = mid
            m.type = mtype
            m.action = action
            m.lifetime = lifetime
            m.pose.orientation.w = 1.0
            return m

        # 1. Floating 3D Status HUD above the vehicle
        hud = make_marker('hud', 0, Marker.TEXT_VIEW_FACING)
        hud.pose.position.x = vx
        hud.pose.position.y = vy
        hud.pose.position.z = 2.6
        hud.scale.z = 0.55
        mode_tag = 'LOOP' if closed_loop else 'OPEN'
        if control_msg is not None:
            hud.text = (
                f'[{status}] idx:{idx_start}/{len(pts)} ({mode_tag})\n'
                f'v:{self.current_vel:.2f}/{v_limit:.2f} m/s  thr:{control_msg.throttle:.2f} brk:{control_msg.brake:.2f} str:{control_msg.steering:+.2f}\n'
                f'ld:{ld:.1f}m  elat:{elat:.2f}m  kap:{kappa:.3f}'
            )
        else:
            hud.text = (
                f'[{status}] idx:{idx_start}/{len(pts)} ({mode_tag})\n'
                f'v:{self.current_vel:.2f} m/s  ld:{ld:.1f}m  elat:{elat:.2f}m'
            )

        if status == 'ACTIVE':
            hud.color.r, hud.color.g, hud.color.b, hud.color.a = 0.3, 1.0, 0.4, 1.0
        elif status == 'BRAKING':
            hud.color.r, hud.color.g, hud.color.b, hud.color.a = 1.0, 0.7, 0.1, 1.0
        else:
            hud.color.r, hud.color.g, hud.color.b, hud.color.a = 1.0, 0.2, 0.2, 1.0
        ma.markers.append(hud)

        # 2. Adaptive Lookahead Circle around the rear-axle reference point
        circle = make_marker('lookahead_circle', 1, Marker.LINE_STRIP)
        circle.scale.x = 0.08
        circle.color.r, circle.color.g, circle.color.b, circle.color.a = 0.0, 0.85, 1.0, 0.65
        steps = 48
        for i in range(steps + 1):
            ang = 2.0 * math.pi * i / steps
            circle.points.append(Point(x=rx + ld * math.cos(ang), y=ry + ld * math.sin(ang), z=0.15))
        ma.markers.append(circle)

        # 3. Target Ray, Predicted Bicycle Steering Arc, and Target Sphere
        if target_pt is not None:
            ray = make_marker('target_ray', 2, Marker.LINE_STRIP)
            ray.scale.x = 0.08
            ray.color.r, ray.color.g, ray.color.b, ray.color.a = 0.2, 1.0, 0.2, 0.85
            ray.points.append(Point(x=rx, y=ry, z=0.45))
            ray.points.append(Point(x=float(target_pt[0]), y=float(target_pt[1]), z=0.45))
            ma.markers.append(ray)

            arc = make_marker('steering_arc', 3, Marker.LINE_STRIP)
            arc.scale.x = 0.12
            arc.color.r, arc.color.g, arc.color.b, arc.color.a = 1.0, 0.2, 0.9, 0.95
            arc_len = max(1.0, actual_ld)
            arc_samples = 24
            if abs(clamped_steer_rad) < 1e-4:
                for i in range(arc_samples + 1):
                    s = arc_len * i / arc_samples
                    arc.points.append(Point(x=rx + s * cos_yaw, y=ry + s * sin_yaw, z=0.35))
            else:
                R = self.L / math.tan(clamped_steer_rad)
                for i in range(arc_samples + 1):
                    s = arc_len * i / arc_samples
                    theta = s / R
                    xv = R * math.sin(theta)
                    yv = R * (1.0 - math.cos(theta))
                    wx = rx + xv * cos_yaw - yv * sin_yaw
                    wy = ry + xv * sin_yaw + yv * cos_yaw
                    arc.points.append(Point(x=wx, y=wy, z=0.35))
            ma.markers.append(arc)

            target_m = make_marker('target', 9, Marker.SPHERE)
            target_m.pose.position.x = float(target_pt[0])
            target_m.pose.position.y = float(target_pt[1])
            target_m.pose.position.z = 0.6
            target_m.scale.x = target_m.scale.y = target_m.scale.z = 0.6
            target_m.color.g, target_m.color.a = 1.0, 1.0
            ma.markers.append(target_m)
        else:
            ma.markers.append(make_marker('target_ray', 2, Marker.LINE_STRIP, Marker.DELETE))
            ma.markers.append(make_marker('steering_arc', 3, Marker.LINE_STRIP, Marker.DELETE))
            ma.markers.append(make_marker('target', 9, Marker.SPHERE, Marker.DELETE))

        # 4. Path Waypoints, Start/End Endpoints, and Closest Forward Point
        if pts:
            wp = make_marker('waypoints', 4, Marker.SPHERE_LIST)
            wp.scale.x = wp.scale.y = wp.scale.z = 0.22
            wp.color.r, wp.color.g, wp.color.b, wp.color.a = 1.0, 1.0, 1.0, 0.75
            wp.points = [Point(x=float(px), y=float(py), z=0.15) for px, py in pts]
            ma.markers.append(wp)

            start_m = make_marker('path_endpoints', 5, Marker.SPHERE)
            start_m.pose.position.x, start_m.pose.position.y, start_m.pose.position.z = float(pts[0][0]), float(pts[0][1]), 0.35
            start_m.scale.x = start_m.scale.y = start_m.scale.z = 0.45
            start_m.color.r, start_m.color.g, start_m.color.b, start_m.color.a = 0.0, 1.0, 1.0, 0.95
            ma.markers.append(start_m)

            end_m = make_marker('path_endpoints', 6, Marker.SPHERE)
            end_m.pose.position.x, end_m.pose.position.y, end_m.pose.position.z = float(pts[-1][0]), float(pts[-1][1]), 0.35
            end_m.scale.x = end_m.scale.y = end_m.scale.z = 0.45
            end_m.color.r, end_m.color.g, end_m.color.b, end_m.color.a = 1.0, 0.0, 0.6, 0.95
            ma.markers.append(end_m)

            closest_m = make_marker('closest', 10, Marker.SPHERE)
            closest_m.pose.position.x = float(pts[idx_start][0])
            closest_m.pose.position.y = float(pts[idx_start][1])
            closest_m.pose.position.z = 0.6
            closest_m.scale.x = closest_m.scale.y = closest_m.scale.z = 0.5
            closest_m.color.r, closest_m.color.g, closest_m.color.a = 1.0, 1.0, 1.0
            ma.markers.append(closest_m)
        else:
            ma.markers.append(make_marker('waypoints', 4, Marker.SPHERE_LIST, Marker.DELETE))
            ma.markers.append(make_marker('path_endpoints', 5, Marker.SPHERE, Marker.DELETE))
            ma.markers.append(make_marker('path_endpoints', 6, Marker.SPHERE, Marker.DELETE))
            ma.markers.append(make_marker('closest', 10, Marker.SPHERE, Marker.DELETE))

        # 5. Curvature Estimation Sample Points (p1 -> p2 -> p3)
        if curv_pts is not None:
            curv_line = make_marker('curvature_window', 7, Marker.LINE_STRIP)
            curv_line.scale.x = 0.1
            curv_line.color.r, curv_line.color.g, curv_line.color.b, curv_line.color.a = 1.0, 0.55, 0.0, 0.9
            curv_line.points = [Point(x=float(px), y=float(py), z=0.4) for px, py in curv_pts]
            ma.markers.append(curv_line)

            curv_dots = make_marker('curvature_window', 8, Marker.SPHERE_LIST)
            curv_dots.scale.x = curv_dots.scale.y = curv_dots.scale.z = 0.35
            curv_dots.color.r, curv_dots.color.g, curv_dots.color.b, curv_dots.color.a = 1.0, 0.55, 0.0, 1.0
            curv_dots.points = [Point(x=float(px), y=float(py), z=0.4) for px, py in curv_pts]
            ma.markers.append(curv_dots)
        else:
            ma.markers.append(make_marker('curvature_window', 7, Marker.LINE_STRIP, Marker.DELETE))
            ma.markers.append(make_marker('curvature_window', 8, Marker.SPHERE_LIST, Marker.DELETE))

        self.debug_marker_pub.publish(ma)

def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    node.destroy_node()
    rclpy.try_shutdown()

if __name__ == '__main__': main()
