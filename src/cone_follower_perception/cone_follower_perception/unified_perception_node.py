import math
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
import message_filters
from cv_bridge import CvBridge
import numpy as np
import tf2_ros
import tf2_geometry_msgs
from geometry_msgs.msg import PointStamped

from cone_follower_msgs.msg import ConeArray, Cone
from cone_follower_perception.core_logic import YOLOInferenceWrapper, extract_depth_roi, project_pixel_to_3d

class UnifiedPerceptionNode(Node):
    def __init__(self):
        super().__init__('unified_perception_node')
        
        self.declare_parameter('yolo_model_path', 'yolov8n.pt')
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('depth_is_perspective', False)
        self.declare_parameter('horizontal_fov_deg', 0.0)
        self.declare_parameter('max_range', 30.0)
        self.declare_parameter('sync_slop', 0.1)
        
        model_path = self.get_parameter('yolo_model_path').get_parameter_value().string_value
        self.target_frame = self.get_parameter('target_frame').get_parameter_value().string_value
        self.conf_thresh = self.get_parameter('confidence_threshold').get_parameter_value().double_value
        self.depth_is_perspective = self.get_parameter('depth_is_perspective').get_parameter_value().bool_value
        self.horizontal_fov_deg = self.get_parameter('horizontal_fov_deg').get_parameter_value().double_value
        self.max_range = self.get_parameter('max_range').get_parameter_value().double_value
        sync_slop = self.get_parameter('sync_slop').get_parameter_value().double_value

        self.bridge = CvBridge()
        self.yolo_wrapper = YOLOInferenceWrapper(model_path)
        
        # TF2 Setup
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # Camera info setup
        self.camera_intrinsics = None
        self.info_sub = self.create_subscription(
            CameraInfo,
            '/camera/rgb/camera_info',
            self.camera_info_callback,
            10
        )

        # Message synchronization (RGB and Depth)
        self.rgb_sub = message_filters.Subscriber(self, Image, '/camera/rgb/image_rect_color')
        self.depth_sub = message_filters.Subscriber(self, Image, '/camera/depth/depth_registered')
        
        # Using ApproximateTimeSynchronizer to handle depth lag
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], 
            queue_size=10, 
            slop=sync_slop
        )
        self.ts.registerCallback(self.sync_callback)

        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE
        )
        self.cone_pub = self.create_publisher(ConeArray, '/cones', qos_profile)
        self.debug_img_pub = self.create_publisher(Image, '/perception/debug_image', 10)
        self.get_logger().info(
            f"Unified Perception Node Initialized (target_frame={self.target_frame}, "
            f"perspective_depth={self.depth_is_perspective}, hfov_override={self.horizontal_fov_deg} deg)"
        )

    def camera_info_callback(self, msg):
        # Extract intrinsics (fx, fy, cx, cy) from CameraInfo matrix K, or override focal length
        # from horizontal_fov_deg when simulator CameraInfo ignores configured FOV (e.g., FSDS).
        if self.horizontal_fov_deg > 0.0 and msg.width > 0 and msg.height > 0:
            fx = (float(msg.width) / 2.0) / math.tan(math.radians(self.horizontal_fov_deg) / 2.0)
            fy = fx
            cx = float(msg.width) / 2.0
            cy = float(msg.height) / 2.0
        else:
            fx = msg.k[0]
            fy = msg.k[4]
            cx = msg.k[2]
            cy = msg.k[5]

        self.camera_intrinsics = {
            'fx': fx,
            'fy': fy,
            'cx': cx,
            'cy': cy,
            'frame_id': msg.header.frame_id
        }
        # Unsubscribe after receiving first valid info (assume static intrinsics)
        self.destroy_subscription(self.info_sub)
        self.get_logger().info(
            f"Received camera intrinsics. Frame: {self.camera_intrinsics['frame_id']} | "
            f"fx={fx:.2f}, fy={fy:.2f}, cx={cx:.1f}, cy={cy:.1f}"
        )

    def sync_callback(self, rgb_msg, depth_msg):
        if self.camera_intrinsics is None:
            self.get_logger().warn("Camera intrinsics not yet received, skipping frame.", throttle_duration_sec=2.0)
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
            # Usually depth is 32FC1 or 16UC1
            depth_image = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        except Exception as e:
            self.get_logger().error(f"CV Bridge error: {e}")
            return
            
        # Convert depth to meters if it's in millimeters (16UC1)
        if depth_msg.encoding == '16UC1':
            depth_image = depth_image.astype(np.float32) / 1000.0

        detections = self.yolo_wrapper.detect(cv_image)
        
        cone_array_msg = ConeArray()
        cone_array_msg.header.frame_id = self.target_frame
        t_rgb_ns = rgb_msg.header.stamp.sec * 1_000_000_000 + rgb_msg.header.stamp.nanosec
        t_depth_ns = depth_msg.header.stamp.sec * 1_000_000_000 + depth_msg.header.stamp.nanosec
        if t_rgb_ns > 0 and t_depth_ns > 0:
            t_mid_ns = (t_rgb_ns + t_depth_ns) // 2
            cone_array_msg.header.stamp.sec = int(t_mid_ns // 1_000_000_000)
            cone_array_msg.header.stamp.nanosec = int(t_mid_ns % 1_000_000_000)
        elif t_depth_ns > 0:
            cone_array_msg.header.stamp = depth_msg.header.stamp
        else:
            cone_array_msg.header.stamp = rgb_msg.header.stamp

        try:
            # ROS 2 strictness: frame_ids cannot start with '/'
            source_frame = rgb_msg.header.frame_id.lstrip('/')
            
            # Look up transform from camera frame to target frame
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                rclpy.time.Time() # Get latest available
            )
        except tf2_ros.TransformException as ex:
            self.get_logger().warn(f"Could not transform {rgb_msg.header.frame_id} to {self.target_frame}: {ex}", throttle_duration_sec=2.0)
            return

        publish_debug = self.debug_img_pub.get_subscription_count() > 0
        debug_img = cv_image.copy() if publish_debug else None
        bgr_colors = {
            'blue': (255, 100, 0),
            'yellow': (0, 230, 255),
            'orange': (0, 140, 255),
            'unknown': (200, 200, 200),
        }

        for det in detections:
            if det['confidence'] < self.conf_thresh:
                continue
                
            bbox = det['bbox'] # [x_min, y_min, x_max, y_max]
            class_id = det['class_id']

            # Map YOLO class_id to cone_follower_msgs color
            # Based on FSOCO Kaggle dataset: 0: yellow, 1: blue, 2: orange, 3: large_orange, 4: unknown
            if class_id == 0:
                color = 'yellow'
            elif class_id == 1:
                color = 'blue'
            elif class_id == 2 or class_id == 3:
                color = 'orange'
            else:
                color = 'unknown'
            
            # Robust Depth Extraction
            depth = extract_depth_roi(depth_image, bbox, roi_ratio=0.5)
            
            if np.isnan(depth) or np.isinf(depth) or depth > self.max_range:
                continue
                
            # Use bottom-center of bounding box for ground plane projection
            x_min, y_min, x_max, y_max = bbox
            u_center = x_min + (x_max - x_min) / 2.0
            v_bottom = y_max
            
            # 3D Projection in Camera Frame
            x_cam, y_cam, z_cam = project_pixel_to_3d(
                u_center, v_bottom, depth,
                self.camera_intrinsics['fx'], self.camera_intrinsics['fy'],
                self.camera_intrinsics['cx'], self.camera_intrinsics['cy'],
                is_perspective=self.depth_is_perspective
            )
            
            if np.isnan(x_cam):
                continue
                
            # Transform to Vehicle Frame
            pt_cam = PointStamped()
            pt_cam.header.frame_id = source_frame
            pt_cam.point.x = x_cam
            pt_cam.point.y = y_cam
            pt_cam.point.z = z_cam
            
            pt_base = tf2_geometry_msgs.do_transform_point(pt_cam, transform)
            
            cone = Cone()
            cone.x = float(pt_base.point.x)
            cone.y = float(pt_base.point.y)
            cone.z = float(pt_base.point.z)
            cone.color = color
                
            cone_array_msg.cones.append(cone)

            if debug_img is not None:
                c_bgr = bgr_colors.get(color, (255, 255, 255))
                p1 = (int(x_min), int(y_min))
                p2 = (int(x_max), int(y_max))
                cv2.rectangle(debug_img, p1, p2, c_bgr, 2)
                label = f"{color} {det['confidence']:.2f} ({cone.x:.1f},{cone.y:+.1f}m)"
                cv2.putText(debug_img, label, (p1[0], max(20, p1[1] - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, c_bgr, 2, cv2.LINE_AA)
            
        self.cone_pub.publish(cone_array_msg)

        if debug_img is not None:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_img, encoding="bgr8")
            debug_msg.header = rgb_msg.header
            self.debug_img_pub.publish(debug_msg)

def main(args=None):
    rclpy.init(args=args)
    node = UnifiedPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()

if __name__ == '__main__':
    main()
