import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
import tf2_ros
import tf2_geometry_msgs
from geometry_msgs.msg import PointStamped, TransformStamped
from nav_msgs.msg import Odometry
from cone_follower_msgs.msg import ConeArray, Cone

class LocalMapNode(Node):
    def __init__(self):
        super().__init__('local_map_node')
        
        # Parameters
        self.declare_parameter('vehicle_frame', 'fsds/FSCar')
        self.declare_parameter('global_frame', 'fsds/map')
        self.declare_parameter('merge_distance', 1.5)
        self.declare_parameter('same_cone_radius', 0.6)
        self.declare_parameter('prune_distance_behind', 15.0)
        self.declare_parameter('max_map_range', 35.0)
        self.declare_parameter('output_in_global_frame', True)
        self.declare_parameter('min_observations', 2)
        
        self.vehicle_frame = self.get_parameter('vehicle_frame').value
        self.global_frame = self.get_parameter('global_frame').value
        self.merge_distance = self.get_parameter('merge_distance').value
        self.same_cone_radius = float(self.get_parameter('same_cone_radius').value)
        self.prune_distance_behind = self.get_parameter('prune_distance_behind').value
        self.max_map_range = self.get_parameter('max_map_range').value
        self.output_in_global_frame = self.get_parameter('output_in_global_frame').value
        self.min_observations = self.get_parameter('min_observations').value
        
        # State: Store cones in global_frame. Each entry: {'x', 'y', 'z', 'color', 'color_weights', 'count', 'weight'}
        self.global_cones = []
        
        # TF2 (Private Buffer, NO listener to avoid /tf conflicts)
        self.tf_buffer = tf2_ros.Buffer()
        
        qos_profile = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        
        # Subscribers and Publishers
        self.cone_sub = self.create_subscription(
            ConeArray,
            '/perception/cones',
            self.cone_callback,
            qos_profile
        )
        
        self.cone_pub = self.create_publisher(
            ConeArray,
            '/cones',
            qos_profile
        )
        
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            50
        )
        
        out_frame = self.global_frame if self.output_in_global_frame else self.vehicle_frame
        self.get_logger().info(
            f'Local Map Node initialized. Output frame: {out_frame}, '
            f'merge_dist={self.merge_distance}m, same_cone_radius={self.same_cone_radius}m, '
            f'min_obs={self.min_observations}'
        )

    @staticmethod
    def _colors_compatible(c1: str, c2: str) -> bool:
        return c1 == c2 or c1 == 'unknown' or c2 == 'unknown'

    @staticmethod
    def merge_cone_observation(
        global_cones,
        gx,
        gy,
        gz,
        color,
        obs_range,
        merge_distance,
        same_cone_radius=0.6,
    ):
        """
        Merge a single global-frame observation into global_cones using inverse-range-squared
        weighting (closer readings receive higher weight than distant noisy readings).

        Within same_cone_radius, observations merge regardless of color using weighted color
        voting so brief YOLO color flickers (e.g., an orange gate cone flickering yellow)
        cannot spawn a duplicate wrong-color ghost cone at the same physical location.
        Between same_cone_radius and merge_distance, only color-compatible cones merge.
        """
        obs_weight = 1.0 / (max(float(obs_range), 2.0) ** 2)
        best_any_cone = None
        best_any_dist = same_cone_radius
        best_compat_cone = None
        best_compat_dist = merge_distance

        for mapped_cone in global_cones:
            dist = math.hypot(gx - mapped_cone['x'], gy - mapped_cone['y'])
            if dist < best_any_dist:
                best_any_dist = dist
                best_any_cone = mapped_cone
            if LocalMapNode._colors_compatible(mapped_cone['color'], color) and dist < best_compat_dist:
                best_compat_dist = dist
                best_compat_cone = mapped_cone

        best_cone = best_any_cone if best_any_cone is not None else best_compat_cone

        if best_cone is not None:
            prev_w = best_cone['weight']
            new_w = prev_w + obs_weight
            best_cone['x'] = (best_cone['x'] * prev_w + gx * obs_weight) / new_w
            best_cone['y'] = (best_cone['y'] * prev_w + gy * obs_weight) / new_w
            best_cone['z'] = (best_cone['z'] * prev_w + gz * obs_weight) / new_w
            best_cone['weight'] = min(new_w, 10.0)
            best_cone['count'] += 1

            color_weights = best_cone.setdefault(
                'color_weights',
                {best_cone['color']: prev_w} if best_cone['color'] != 'unknown' else {},
            )
            if color != 'unknown':
                color_weights[color] = min(color_weights.get(color, 0.0) + obs_weight, 10.0)
            if color_weights:
                best_cone['color'] = max(color_weights.items(), key=lambda kv: kv[1])[0]
        else:
            global_cones.append({
                'x': float(gx),
                'y': float(gy),
                'z': float(gz),
                'color': color,
                'color_weights': ({color: obs_weight} if color != 'unknown' else {}),
                'count': 1,
                'weight': obs_weight,
            })

    def odom_callback(self, msg: Odometry):
        # Inject odometry directly into our private TF buffer
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.global_frame
        t.child_frame_id = self.vehicle_frame
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        
        self.tf_buffer.set_transform(t, "odom_topic")

    def cone_callback(self, msg: ConeArray):
        if not msg.cones:
            # Still publish the local map even if nothing is seen currently
            self.publish_local_map(msg.header.stamp)
            return

        has_stamp = (msg.header.stamp.sec != 0 or msg.header.stamp.nanosec != 0)
        query_time = rclpy.time.Time.from_msg(msg.header.stamp) if has_stamp else rclpy.time.Time()
            
        try:
            # Transform from vehicle_frame to global_frame at the exact capture timestamp
            transform_v2g = self.tf_buffer.lookup_transform(
                self.global_frame,
                self.vehicle_frame,
                query_time
            )
        except tf2_ros.TransformException as ex:
            if has_stamp:
                # Fall back to latest available transform if stamp is slightly outside cache bounds
                try:
                    transform_v2g = self.tf_buffer.lookup_transform(
                        self.global_frame,
                        self.vehicle_frame,
                        rclpy.time.Time()
                    )
                    self.get_logger().warn(
                        f'Historical TF lookup failed ({ex}); falling back to latest odom.',
                        throttle_duration_sec=2.0
                    )
                except tf2_ros.TransformException as ex2:
                    self.get_logger().warn(
                        f'Could not transform {self.vehicle_frame} to {self.global_frame}: {ex2}',
                        throttle_duration_sec=2.0
                    )
                    return
            else:
                self.get_logger().warn(
                    f'Could not transform {self.vehicle_frame} to {self.global_frame}: {ex}',
                    throttle_duration_sec=2.0
                )
                return
            
        # 1. Transform incoming cones to global frame and merge with inverse-range weighting
        for incoming_cone in msg.cones:
            pt_veh = PointStamped()
            pt_veh.header.frame_id = self.vehicle_frame
            pt_veh.point.x = incoming_cone.x
            pt_veh.point.y = incoming_cone.y
            pt_veh.point.z = incoming_cone.z
            
            pt_global = tf2_geometry_msgs.do_transform_point(pt_veh, transform_v2g)
            obs_range = math.hypot(incoming_cone.x, incoming_cone.y)
            self.merge_cone_observation(
                self.global_cones,
                pt_global.point.x,
                pt_global.point.y,
                pt_global.point.z,
                incoming_cone.color,
                obs_range,
                self.merge_distance,
                self.same_cone_radius,
            )
                
        # 2. Prune old cones and publish map
        self.publish_local_map(msg.header.stamp)
        
    def publish_local_map(self, stamp=None):
        try:
            # Transform from global_frame back to vehicle_frame for behind-vehicle pruning
            transform_g2v = self.tf_buffer.lookup_transform(
                self.vehicle_frame,
                self.global_frame,
                rclpy.time.Time()
            )
        except tf2_ros.TransformException:
            return
            
        output_msg = ConeArray()
        output_msg.header.frame_id = self.global_frame if self.output_in_global_frame else self.vehicle_frame
        if stamp is not None and (stamp.sec != 0 or stamp.nanosec != 0):
            output_msg.header.stamp = stamp
        else:
            output_msg.header.stamp = self.get_clock().now().to_msg()
        pruned_global_cones = []
        
        for mapped_cone in self.global_cones:
            pt_global = PointStamped()
            pt_global.header.frame_id = self.global_frame
            pt_global.point.x = mapped_cone['x']
            pt_global.point.y = mapped_cone['y']
            pt_global.point.z = mapped_cone['z']
            
            pt_veh = tf2_geometry_msgs.do_transform_point(pt_global, transform_g2v)
            
            # Prune cones too far behind or too far away radially
            if pt_veh.point.x < -self.prune_distance_behind or math.hypot(pt_veh.point.x, pt_veh.point.y) > self.max_map_range:
                continue # Do not keep this cone in memory
                
            pruned_global_cones.append(mapped_cone)
            if mapped_cone['count'] < self.min_observations:
                continue
            
            out_cone = Cone()
            if self.output_in_global_frame:
                out_cone.x = float(mapped_cone['x'])
                out_cone.y = float(mapped_cone['y'])
                out_cone.z = float(mapped_cone['z'])
            else:
                out_cone.x = float(pt_veh.point.x)
                out_cone.y = float(pt_veh.point.y)
                out_cone.z = float(pt_veh.point.z)
            out_cone.color = mapped_cone['color']
            
            output_msg.cones.append(out_cone)
            
        self.global_cones = pruned_global_cones
        self.cone_pub.publish(output_msg)

def main(args=None):
    rclpy.init(args=args)
    node = LocalMapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()

if __name__ == '__main__':
    main()
