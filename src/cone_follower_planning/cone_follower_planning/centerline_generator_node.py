import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
import numpy as np
from scipy.spatial import Delaunay
from cone_follower_msgs.msg import ConeArray, Cone
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped
import math


def sort_midpoints_forward(midpoints, vx, vy, v_yaw, max_step_dist=6.5):
    """
    Order Delaunay track midpoints starting ahead of the vehicle and walking
    strictly forward within max_step_dist per step.

    Prevents:
      1. Walking backwards behind the car when behind-car midpoints are denser.
      2. Jumping across the map from the far end of an open local map back to
         retained behind-car midpoints.

    On open tracks (when unvisited behind-car midpoints remain), prepends at
    most one immediate behind-car anchor midpoint so Pure Pursuit has a valid
    straddling segment for accurate lateral error estimation.
    """
    if not midpoints:
        return []

    remaining = [np.array(mp, dtype=float) for mp in midpoints]
    veh_pos = np.array([float(vx), float(vy)], dtype=float)
    init_dir = np.array([math.cos(v_yaw), math.sin(v_yaw)], dtype=float)

    # 1. Pick closest midpoint strictly ahead of the vehicle (lx > 0)
    best_start_idx = -1
    min_start_dist = float('inf')
    for i, pt in enumerate(remaining):
        diff = pt - veh_pos
        lx = float(np.dot(diff, init_dir))
        dist = float(np.linalg.norm(diff))
        if lx > 0.0 and dist < min_start_dist:
            min_start_dist = dist
            best_start_idx = i

    if best_start_idx == -1:
        dists = [float(np.linalg.norm(p - veh_pos)) for p in remaining]
        best_start_idx = int(np.argmin(dists))

    start_pt = remaining.pop(best_start_idx)
    sorted_midpoints = [start_pt]

    # 2. Direction-aware, bounded-step greedy walk forward
    current_pt = start_pt
    dir_vec = init_dir.copy()
    while remaining:
        best_idx = -1
        best_dist = max_step_dist
        for i, pt in enumerate(remaining):
            diff = pt - current_pt
            d = float(np.linalg.norm(diff))
            if 1e-6 < d <= best_dist:
                if float(np.dot(diff, dir_vec)) / d > 0.0:
                    best_dist = d
                    best_idx = i
        if best_idx == -1:
            break
        next_pt = remaining.pop(best_idx)
        step_vec = next_pt - current_pt
        step_norm = float(np.linalg.norm(step_vec))
        if step_norm > 1e-6:
            step_unit = step_vec / step_norm
            # Smooth direction update on short jittery steps; direct update on normal steps
            if step_norm < 1.5:
                blended = 0.35 * dir_vec + 0.65 * step_unit
                b_norm = float(np.linalg.norm(blended))
                if b_norm > 1e-6:
                    dir_vec = blended / b_norm
            else:
                dir_vec = step_unit
        sorted_midpoints.append(next_pt)
        current_pt = next_pt

    # 3. On open tracks, prepend a single behind-car anchor immediately behind start_pt
    if remaining:
        anchor_dir = -init_dir
        if len(sorted_midpoints) >= 2:
            fwd = sorted_midpoints[1] - sorted_midpoints[0]
            fnorm = float(np.linalg.norm(fwd))
            if fnorm > 1e-6:
                anchor_dir = -fwd / fnorm
        best_anchor_idx = -1
        best_anchor_dist = max_step_dist
        for i, pt in enumerate(remaining):
            diff = pt - start_pt
            d = float(np.linalg.norm(diff))
            if 1e-6 < d <= best_anchor_dist:
                # Must lie behind start_pt (and not ahead of the car in front of start_pt)
                if float(np.dot(diff, anchor_dir)) / d > 0.25 and float(np.dot(pt - veh_pos, init_dir)) <= 0.0:
                    best_anchor_dist = d
                    best_anchor_idx = i
        if best_anchor_idx != -1:
            sorted_midpoints.insert(0, remaining[best_anchor_idx])

    return sorted_midpoints


class CenterlineGeneratorNode(Node):
    def __init__(self):
        super().__init__('centerline_generator_node')
        self.declare_parameter('max_step_dist', 6.5)
        self.max_step_dist = float(self.get_parameter('max_step_dist').value)
        
        qos_profile = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        
        # State
        self.current_pose = None
        self.last_cones = None
        
        # Subscribers
        self.cone_sub = self.create_subscription(
            ConeArray,
            '/cones',
            self.cone_callback,
            qos_profile
        )
        
        self.odom_sub = self.create_subscription(
            Odometry,
            '/testing_only/odom',
            self.odom_callback,
            10
        )
        
        # Publishers
        self.path_pub = self.create_publisher(
            Path, 
            '/centerline', 
            qos_profile
        )
        
        self.get_logger().info('Centerline Generator Node has been started.')

    def odom_callback(self, msg: Odometry):
        self.current_pose = msg.pose.pose
        # Continuously regenerate path to ensure it always starts at the vehicle
        if self.last_cones is not None:
            self.generate_path()

    def get_yaw(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def cone_callback(self, msg: ConeArray):
        self.last_cones = msg
        if self.current_pose is not None:
            self.generate_path()

    def generate_path(self):
        if self.last_cones is None or self.current_pose is None:
            return

        points = []
        colors = []
        for cone in self.last_cones.cones:
            points.append([cone.x, cone.y])
            colors.append(cone.color)
        
        if len(points) < 3:
            return

        points = np.array(points)
        try:
            tri = Delaunay(points)
        except Exception:
            return

        midpoints = []
        edges = set()
        for simplex in tri.simplices:
            for i in range(3):
                edge = tuple(sorted((simplex[i], simplex[(i+1)%3])))
                edges.add(edge)
        
        for edge in edges:
            p1_idx, p2_idx = edge
            if (colors[p1_idx] == 'blue' and colors[p2_idx] == 'yellow') or \
               (colors[p1_idx] == 'yellow' and colors[p2_idx] == 'blue'):
                p1, p2 = points[p1_idx], points[p2_idx]
                dist = np.linalg.norm(p1 - p2)
                if 1.0 <= dist <= 5.0:
                    midpoints.append((p1 + p2) / 2.0)
        
        if not midpoints:
            return

        vx, vy = self.current_pose.position.x, self.current_pose.position.y
        v_yaw = self.get_yaw(self.current_pose.orientation)
        sorted_midpoints = sort_midpoints_forward(midpoints, vx, vy, v_yaw, max_step_dist=self.max_step_dist)
        
        # Publish
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'fsds/map'
        for mp in sorted_midpoints:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x, pose.pose.position.y = float(mp[0]), float(mp[1])
            path_msg.poses.append(pose)
            
        self.path_pub.publish(path_msg)

def main(args=None):
    rclpy.init(args=args)
    node = CenterlineGeneratorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()

if __name__ == '__main__':
    main()
