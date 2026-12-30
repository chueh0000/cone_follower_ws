import math
from pathlib import Path
import yaml

from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry

from cone_follower_simulation.cone_visualization_node import ConeVisualizationNode


def test_odom_to_transform_standard():
    odom = Odometry()
    odom.header.stamp = Time(sec=123, nanosec=456)
    odom.header.frame_id = '/fsds/map'
    odom.child_frame_id = '/fsds/FSCar'
    odom.pose.pose.position.x = 12.5
    odom.pose.pose.position.y = -3.0
    odom.pose.pose.position.z = 0.2
    yaw = math.pi / 2.0
    odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
    odom.pose.pose.orientation.w = math.cos(yaw / 2.0)

    tf = ConeVisualizationNode.odom_to_transform(odom)
    assert tf.header.stamp.sec == 123
    assert tf.header.stamp.nanosec == 456
    assert tf.header.frame_id == 'fsds/map'
    assert tf.child_frame_id == 'fsds/FSCar'
    assert math.isclose(tf.transform.translation.x, 12.5)
    assert math.isclose(tf.transform.translation.y, -3.0)
    assert math.isclose(tf.transform.translation.z, 0.2)
    assert math.isclose(tf.transform.rotation.z, math.sin(yaw / 2.0), abs_tol=1e-6)
    assert math.isclose(tf.transform.rotation.w, math.cos(yaw / 2.0), abs_tol=1e-6)


def test_odom_to_transform_overrides_and_fallbacks():
    odom = Odometry()
    odom.header.frame_id = ''
    odom.child_frame_id = 'base_link'
    # Zero quaternion and zero stamp should fall back safely
    fallback = Time(sec=99, nanosec=0)

    tf = ConeVisualizationNode.odom_to_transform(
        odom,
        parent_frame_override='',
        child_frame_override='fsds/FSCar',
        fallback_stamp=fallback,
    )
    assert tf.header.stamp.sec == 99
    assert tf.header.frame_id == 'fsds/map'
    assert tf.child_frame_id == 'fsds/FSCar'
    assert tf.transform.rotation.w == 1.0


def test_rviz_configs_follow_car():
    rviz_dir = Path(__file__).resolve().parents[1] / 'rviz'
    for filename in ('cameras.rviz', 'fsds_config.rviz'):
        cfg = yaml.safe_load((rviz_dir / filename).read_text())
        views = cfg['Visualization Manager']['Views']
        current = views['Current']
        assert current['Class'] == 'rviz_default_plugins/ThirdPersonFollower'
        assert current['Target Frame'] == 'fsds/FSCar'
        saved_names = {v['Name'] for v in views['Saved']}
        assert {'Chase Cam (Car)', 'Follow Top-Down (Car)', 'Track Overview'} <= saved_names
