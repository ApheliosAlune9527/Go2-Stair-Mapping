"""Downsample registered PointCloud2 data while retaining complete point records."""

import math
import time
from collections.abc import Mapping

import numpy as np

_POINT_FIELD_DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def voxel_downsample_xyzrgb(
    points_bytes, fields, point_step, voxel_size, max_points, *, is_bigendian=False, min_range_m=0.0
):
    """Return packed first-in-voxel records, preserving all fields bit for bit.

    Supply consecutive point records and PointField-like objects or dictionaries.
    XYZ must be finite. RGB/RGBA, intensity and unused bytes are copied verbatim.
    """
    if point_step <= 0 or len(points_bytes) % point_step:
        raise ValueError("Point data must contain complete point records")
    if not math.isfinite(voxel_size) or voxel_size <= 0 or max_points <= 0:
        raise ValueError("Voxel size and point limit must be positive")
    if not math.isfinite(min_range_m) or min_range_m < 0.0:
        raise ValueError("Minimum range must be finite and non-negative")

    offsets = {}
    formats = {}
    byte_order = ">" if is_bigendian else "<"
    for field in fields:
        name = field["name"] if isinstance(field, Mapping) else field.name
        if name in ("x", "y", "z"):
            offset, datatype, count = (
                (field["offset"], field["datatype"], field.get("count", 1))
                if isinstance(field, Mapping) else (field.offset, field.datatype, field.count)
            )
            if count != 1 or datatype not in _POINT_FIELD_DTYPES:
                raise ValueError(f"Unsupported coordinate field {name}")
            formats[name] = byte_order + _POINT_FIELD_DTYPES[datatype]
            offsets[name] = offset
    axes = ("x", "y", "z")
    if any(axis not in offsets for axis in axes):
        raise ValueError("Point cloud must contain x, y and z fields")
    dtype = np.dtype({
        "names": axes,
        "formats": [formats[axis] for axis in axes],
        "offsets": [offsets[axis] for axis in axes],
        "itemsize": point_step,
    })
    points = np.frombuffer(points_bytes, dtype=dtype)
    xyz = np.column_stack([points[axis] for axis in axes]).astype(np.float64, copy=False)
    mask = np.isfinite(xyz).all(axis=1)
    if min_range_m > 0.0:
        mask &= np.einsum("ij,ij->i", xyz, xyz) >= min_range_m * min_range_m
    valid = np.flatnonzero(mask)
    if not valid.size:
        return b""
    voxels = np.floor(xyz[valid] / voxel_size)
    _, first = np.unique(voxels, axis=0, return_index=True)
    selected = valid[np.sort(first)]
    if selected.size > max_points:
        selected = selected[np.arange(max_points) * selected.size // max_points]
    records = np.frombuffer(points_bytes, dtype=f"V{point_step}")
    return records[selected].tobytes()


def packed_cloud_data(data, width, height, point_step, row_step):
    """Remove padding between rows of an organized cloud."""
    packed_row_size = width * point_step
    buffer = memoryview(data)
    if row_step < packed_row_size or buffer.nbytes != height * row_step:
        raise ValueError("Point data does not match the cloud dimensions")
    if row_step == packed_row_size:
        return buffer
    return b"".join(buffer[start:start + packed_row_size] for start in range(0, buffer.nbytes, row_step))


try:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
except ImportError:
    rclpy = None
    Node = object


class VizCloudThrottlerNode(Node):
    def __init__(self):
        super().__init__("viz_cloud_throttler")
        input_topic = str(self.declare_parameter("input_topic", "/cloud_registered").value)
        output_topic = str(self.declare_parameter("output_topic", "/viz/cloud_registered_rgb").value)
        rate = self.declare_parameter("max_rate_hz", 10.0).value
        self._voxel_size = self.declare_parameter("voxel_size", 0.03).value
        self._max_points = self.declare_parameter("max_points", 8000).value
        self._min_range_m = float(self.declare_parameter("min_range_m", 0.0).value)
        if not all(math.isfinite(value) and value > 0 for value in (rate, self._voxel_size, self._max_points)):
            raise ValueError("Rate, voxel size and point limit must be finite and positive")
        if not math.isfinite(self._min_range_m) or self._min_range_m < 0.0:
            raise ValueError("Minimum range must be finite and non-negative")
        self._period = 1.0 / rate
        self._next_publish = 0.0
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self._publisher = self.create_publisher(PointCloud2, output_topic, qos)
        self.create_subscription(PointCloud2, input_topic, self._on_cloud, qos)

    def _on_cloud(self, cloud):
        # FAST-LIVO2 emits empty PointCloud2 frames on LIO-only steps; skip them
        # without consuming the throttle slot or warning.
        if cloud.width == 0 or cloud.height == 0 or cloud.point_step == 0 or not cloud.data:
            return
        now = time.monotonic()
        if now < self._next_publish:
            return
        try:
            packed = packed_cloud_data(cloud.data, cloud.width, cloud.height, cloud.point_step, cloud.row_step)
            points = voxel_downsample_xyzrgb(
                packed, cloud.fields, cloud.point_step, self._voxel_size, self._max_points,
                is_bigendian=cloud.is_bigendian,
                min_range_m=getattr(self, "_min_range_m", 0.0),
            )
        except ValueError as error:
            self.get_logger().warning(f"Discarded malformed point cloud ({error})", throttle_duration_sec=5.0)
            return
        if not points:
            return
        self._next_publish = now + self._period
        self._publisher.publish(PointCloud2(
            header=cloud.header,
            height=1,
            width=len(points) // cloud.point_step,
            fields=cloud.fields,
            is_bigendian=cloud.is_bigendian,
            point_step=cloud.point_step,
            row_step=len(points),
            is_dense=cloud.is_dense,
            data=points,
        ))


def main(args=None):
    if rclpy is None:
        raise RuntimeError("Source ROS 2 Humble before starting the cloud throttler")
    rclpy.init(args=args)
    node = None
    try:
        node = VizCloudThrottlerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
