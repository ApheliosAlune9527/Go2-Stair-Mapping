"""Convert FAST-LIVO2 odometry into the Go2 base frame."""

from collections import deque
import math

import numpy as np

from .tf_math import (
    T_AFT_MAPPED_BASE,
    T_MAP_CAMERA_INIT,
    compose_transforms,
    cross_product_matrix,
    make_transform,
    rotation_matrix_to_quaternion,
    transform_twist,
    twist_transform_matrix,
)


def transform_odometry_pose_and_twist(position, orientation_xyzw, linear, angular):
    """Return map position, xyzw orientation and base-frame linear/angular twist."""
    incoming_pose = make_transform(position, orientation_xyzw)
    pose = compose_transforms(T_MAP_CAMERA_INIT, incoming_pose, T_AFT_MAPPED_BASE)
    linear_base, angular_base = transform_twist(linear, angular, T_AFT_MAPPED_BASE)
    return pose[:3, 3], rotation_matrix_to_quaternion(pose[:3, :3]), linear_base, angular_base


def transform_odometry_covariances(orientation_xyzw, pose_covariance, twist_covariance):
    """Propagate fixed-axis pose and child-frame twist covariances."""
    rotation_map_init = T_MAP_CAMERA_INIT[:3, :3]
    rotation_init_aft = make_transform((0.0, 0.0, 0.0), orientation_xyzw)[:3, :3]
    lever_arm_map = rotation_map_init @ rotation_init_aft @ T_AFT_MAPPED_BASE[:3, 3]
    pose_jacobian = np.zeros((6, 6))
    pose_jacobian[:3, :3] = rotation_map_init
    pose_jacobian[3:, 3:] = rotation_map_init
    pose_jacobian[:3, 3:] = -cross_product_matrix(lever_arm_map) @ rotation_map_init
    twist_jacobian = twist_transform_matrix(T_AFT_MAPPED_BASE)

    def propagate(jacobian, covariance):
        covariance = np.asarray(covariance).reshape(6, 6)
        return (jacobian @ covariance @ jacobian.T).ravel().tolist()

    return propagate(pose_jacobian, pose_covariance), propagate(twist_jacobian, twist_covariance)


try:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry, Path
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
except ImportError:
    rclpy = None
    Node = object


class OdomAdapterNode(Node):
    def __init__(self):
        super().__init__("odom_adapter")
        self._path_distance = self.declare_parameter("path_min_distance_m", 0.05).value
        path_max_poses = self.declare_parameter("path_max_poses", 5000).value
        if not math.isfinite(self._path_distance) or self._path_distance <= 0 or path_max_poses <= 0:
            raise ValueError("Path distance and pose limit must be positive")

        self._poses = deque(maxlen=path_max_poses)
        self._last_path_position = None
        self._path_dirty = False
        self._odom_pub = self.create_publisher(Odometry, "/odom", 10)
        path_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._path_pub = self.create_publisher(Path, "/viz/path", path_qos)
        self.create_subscription(Odometry, "/aft_mapped_to_init", self._on_odometry, 10)
        self.create_timer(1.0, self._publish_path)

    def _on_odometry(self, message):
        if (message.header.frame_id, message.child_frame_id) != ("camera_init", "aft_mapped"):
            self.get_logger().warning("Expected camera_init -> aft_mapped odometry", throttle_duration_sec=5.0)
            return
        pose = message.pose.pose
        twist = message.twist.twist
        orientation = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        try:
            p, q, v, w = transform_odometry_pose_and_twist(
                (pose.position.x, pose.position.y, pose.position.z),
                orientation,
                (twist.linear.x, twist.linear.y, twist.linear.z),
                (twist.angular.x, twist.angular.y, twist.angular.z),
            )
        except ValueError as error:
            self.get_logger().warning(f"Discarded invalid odometry ({error})", throttle_duration_sec=5.0)
            return

        mapped = Odometry()
        mapped.header.stamp = message.header.stamp
        mapped.header.frame_id = "map"
        mapped.child_frame_id = "base_link"
        mapped.pose.pose.position.x, mapped.pose.pose.position.y, mapped.pose.pose.position.z = p.tolist()
        mapped.pose.pose.orientation.x, mapped.pose.pose.orientation.y, mapped.pose.pose.orientation.z, mapped.pose.pose.orientation.w = q.tolist()
        mapped.twist.twist.linear.x, mapped.twist.twist.linear.y, mapped.twist.twist.linear.z = v.tolist()
        mapped.twist.twist.angular.x, mapped.twist.twist.angular.y, mapped.twist.twist.angular.z = w.tolist()
        mapped.pose.covariance, mapped.twist.covariance = transform_odometry_covariances(
            orientation, message.pose.covariance, message.twist.covariance
        )
        self._odom_pub.publish(mapped)

        if self._last_path_position is None or np.linalg.norm(p - self._last_path_position) >= self._path_distance:
            self._last_path_position = p
            self._poses.append(PoseStamped(header=mapped.header, pose=mapped.pose.pose))
            self._path_dirty = True

    def _publish_path(self):
        if self._path_dirty:
            self._path_pub.publish(Path(header=self._poses[-1].header, poses=list(self._poses)))
            self._path_dirty = False


def main(args=None):
    if rclpy is None:
        raise RuntimeError("Source ROS 2 Humble before starting the odometry adapter")
    rclpy.init(args=args)
    node = None
    try:
        node = OdomAdapterNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
