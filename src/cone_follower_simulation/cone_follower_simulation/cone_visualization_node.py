import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from cone_follower_msgs.msg import ConeArray
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

class ConeVisualizationNode(Node):
    def __init__(self):
        super().__init__('cone_visualization_node')

        # Optional odom -> TF relay for simulators (e.g., FSDS) that publish vehicle
        # odometry without broadcasting map -> vehicle TF on /tf.
        self.declare_parameter('publish_odom_tf', False)
        self.declare_parameter('odom_topic', '/fsds/testing_only/odom')
        self.declare_parameter('tf_parent_frame', '')
        self.declare_parameter('tf_child_frame', '')

        self.publish_odom_tf = bool(self.get_parameter('publish_odom_tf').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.tf_parent_frame = str(self.get_parameter('tf_parent_frame').value)
        self.tf_child_frame = str(self.get_parameter('tf_child_frame').value)
        
        # QoS Profile: Must match the publisher (Transient Local)
        qos_profile = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        
        # Subscriber
        self.cone_sub = self.create_subscription(
            ConeArray,
            '/cones',
            self.cone_callback,
            qos_profile
        )
        
        # Publisher
        self.marker_pub = self.create_publisher(
            MarkerArray, 
            '/cone_markers', 
            qos_profile
        )

        self.tf_broadcaster = None
        self.odom_sub = None
        if self.publish_odom_tf:
            self.tf_broadcaster = TransformBroadcaster(self)
            self.odom_sub = self.create_subscription(
                Odometry,
                self.odom_topic,
                self.odom_callback,
                10
            )
            self.get_logger().info(
                f'Broadcasting vehicle TF from {self.odom_topic}'
            )
        
        self.get_logger().info('Cone Visualization Node has been started.')

    @staticmethod
    def odom_to_transform(
        msg: Odometry,
        parent_frame_override: str = '',
        child_frame_override: str = '',
        fallback_stamp=None,
    ) -> TransformStamped:
        t = TransformStamped()
        if msg.header.stamp.sec != 0 or msg.header.stamp.nanosec != 0:
            t.header.stamp = msg.header.stamp
        elif fallback_stamp is not None:
            t.header.stamp = fallback_stamp

        parent = parent_frame_override.lstrip('/') if parent_frame_override else msg.header.frame_id.lstrip('/')
        child = child_frame_override.lstrip('/') if child_frame_override else msg.child_frame_id.lstrip('/')
        t.header.frame_id = parent or 'fsds/map'
        t.child_frame_id = child or 'fsds/FSCar'

        t.transform.translation.x = float(msg.pose.pose.position.x)
        t.transform.translation.y = float(msg.pose.pose.position.y)
        t.transform.translation.z = float(msg.pose.pose.position.z)

        q = msg.pose.pose.orientation
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if norm > 1e-6:
            t.transform.rotation.x = float(q.x / norm)
            t.transform.rotation.y = float(q.y / norm)
            t.transform.rotation.z = float(q.z / norm)
            t.transform.rotation.w = float(q.w / norm)
        else:
            t.transform.rotation.w = 1.0
        return t

    def odom_callback(self, msg: Odometry):
        transform = self.odom_to_transform(
            msg,
            parent_frame_override=self.tf_parent_frame,
            child_frame_override=self.tf_child_frame,
            fallback_stamp=self.get_clock().now().to_msg(),
        )
        self.tf_broadcaster.sendTransform(transform)

    def cone_callback(self, msg: ConeArray):
        marker_array = MarkerArray()

        clear_marker = Marker()
        clear_marker.header.frame_id = 'fsds/map'
        clear_marker.header.stamp = self.get_clock().now().to_msg()
        clear_marker.ns = 'cones'
        clear_marker.id = 0
        clear_marker.action = Marker.DELETEALL
        marker_array.markers.append(clear_marker)
        
        for i, cone in enumerate(msg.cones):
            marker = Marker()
            marker.header.frame_id = 'fsds/map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'cones'
            marker.id = i + 1
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            
            # Position
            marker.pose.position.x = cone.x
            marker.pose.position.y = cone.y
            marker.pose.position.z = 0.25 # Center of cylinder height
            
            # Orientation (Identity)
            marker.pose.orientation.x = 0.0
            marker.pose.orientation.y = 0.0
            marker.pose.orientation.z = 0.0
            marker.pose.orientation.w = 1.0
            
            # Scale (standard FS cone is ~0.3m wide, 0.5m high)
            marker.scale.x = 0.3
            marker.scale.y = 0.3
            marker.scale.z = 0.5
            
            # Color
            if cone.color == 'blue':
                marker.color.r = 0.0
                marker.color.g = 0.0
                marker.color.b = 1.0
                marker.color.a = 1.0
            elif cone.color == 'yellow':
                marker.color.r = 1.0
                marker.color.g = 1.0
                marker.color.b = 0.0
                marker.color.a = 1.0
            else: # Unknown color (white)
                marker.color.r = 1.0
                marker.color.g = 1.0
                marker.color.b = 1.0
                marker.color.a = 1.0
                
            marker_array.markers.append(marker)
            
        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = ConeVisualizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
