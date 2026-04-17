#!/usr/bin/env python3

from __future__ import annotations

import math
from typing import Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener


def derive_camera_info_topic(image_topic: str) -> str:
    if image_topic.endswith('/image'):
        return image_topic.rsplit('/', 1)[0] + '/camera_info'
    return image_topic + '/camera_info'


def quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    return np.array(
        [
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        ],
        dtype=np.float64,
    )


def rotation_matrix_from_quaternion(x: float, y: float, z: float, w: float) -> np.ndarray:
    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z

    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float64,
    )


def transform_to_matrix(transform: TransformStamped) -> np.ndarray:
    rotation = rotation_matrix_from_quaternion(
        transform.transform.rotation.x,
        transform.transform.rotation.y,
        transform.transform.rotation.z,
        transform.transform.rotation.w,
    )
    translation = np.array(
        [
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z,
        ],
        dtype=np.float64,
    )

    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    return matrix


def stamp_to_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def pointcloud2_to_xyz_array(msg: PointCloud2) -> np.ndarray:
    if msg.width == 0 or msg.height == 0:
        return np.empty((0, 3), dtype=np.float64)

    fields = {field.name: field for field in msg.fields}
    if 'x' not in fields or 'y' not in fields or 'z' not in fields:
        return np.empty((0, 3), dtype=np.float64)

    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype(
        {
            'names': ['x', 'y', 'z'],
            'formats': [endian + 'f4', endian + 'f4', endian + 'f4'],
            'offsets': [fields['x'].offset, fields['y'].offset, fields['z'].offset],
            'itemsize': msg.point_step,
        }
    )

    raw = np.frombuffer(msg.data, dtype=dtype, count=msg.width * msg.height)
    points = np.empty((raw.shape[0], 3), dtype=np.float64)
    points[:, 0] = raw['x']
    points[:, 1] = raw['y']
    points[:, 2] = raw['z']

    finite_mask = np.isfinite(points).all(axis=1)
    return points[finite_mask]


class FusionOverlayNode(Node):
    def __init__(self) -> None:
        super().__init__('vlp16zed2ifusion')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('zed_root_frame', 'zed_camera_link')
        self.declare_parameter('zed_center_frame', 'zed_camera_center')
        self.declare_parameter('lidar_frame', 'velodyne')
        self.declare_parameter('image_topic', '/zed/zed_node/rgb/color/rect/image')

        image_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        self.declare_parameter('camera_info_topic', derive_camera_info_topic(image_topic))
        self.declare_parameter('lidar_topic', '/velodyne_points')
        self.declare_parameter('projected_image_topic', '/vlp16zed2ifusion/projected_image')
        self.declare_parameter('map_to_zed_root_xyz_m', [0.0, 0.0, -0.015])
        self.declare_parameter('map_to_zed_root_rpy_deg', [0.0, 0.0, 0.0])
        self.declare_parameter('zed_center_to_lidar_xyz_m', [-0.045, 0.0, 0.078])
        self.declare_parameter('zed_center_to_lidar_rpy_deg', [0.0, 0.0, 0.0])
        self.declare_parameter('dot_radius_px', 2)
        self.declare_parameter('min_range_m', 0.0)
        self.declare_parameter('max_range_m', 120.0)
        self.declare_parameter('max_cloud_age_sec', 0.20)

        self.map_frame = self.get_parameter('map_frame').value
        self.zed_root_frame = self.get_parameter('zed_root_frame').value
        self.zed_center_frame = self.get_parameter('zed_center_frame').value
        self.lidar_frame = self.get_parameter('lidar_frame').value
        self.image_topic = image_topic
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.lidar_topic = self.get_parameter('lidar_topic').value
        self.projected_image_topic = self.get_parameter('projected_image_topic').value
        self.map_to_zed_root_xyz_m = np.asarray(self.get_parameter('map_to_zed_root_xyz_m').value, dtype=np.float64)
        self.map_to_zed_root_rpy_deg = np.asarray(self.get_parameter('map_to_zed_root_rpy_deg').value, dtype=np.float64)
        self.zed_center_to_lidar_xyz_m = np.asarray(
            self.get_parameter('zed_center_to_lidar_xyz_m').value, dtype=np.float64
        )
        self.zed_center_to_lidar_rpy_deg = np.asarray(
            self.get_parameter('zed_center_to_lidar_rpy_deg').value, dtype=np.float64
        )
        self.dot_radius_px = int(self.get_parameter('dot_radius_px').value)
        self.min_range_m = float(self.get_parameter('min_range_m').value)
        self.max_range_m = float(self.get_parameter('max_range_m').value)
        self.max_cloud_age_sec = float(self.get_parameter('max_cloud_age_sec').value)

        self.bridge = CvBridge()
        self.latest_cloud: Optional[PointCloud2] = None
        self.camera_matrix: Optional[np.ndarray] = None
        self.camera_info_frame_id = ''
        self.warned_about_cloud = False
        self.warned_about_camera_info = False
        self.warned_about_tf = False
        self.logged_camera_info_ready = False
        self.logged_projection_ready = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        self.publish_static_transforms()

        publisher_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.image_pub = self.create_publisher(Image, self.projected_image_topic, publisher_qos)
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            qos_profile_sensor_data,
        )
        self.lidar_sub = self.create_subscription(
            PointCloud2,
            self.lidar_topic,
            self.lidar_callback,
            qos_profile_sensor_data,
        )
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            'Publishing static TFs: '
            f'{self.map_frame} -> {self.zed_root_frame}, '
            f'{self.zed_center_frame} -> {self.lidar_frame}'
        )
        self.get_logger().info(
            'Overlay topics: '
            f'image={self.image_topic}, camera_info={self.camera_info_topic}, '
            f'lidar={self.lidar_topic}, output={self.projected_image_topic}'
        )

    def publish_static_transforms(self) -> None:
        transforms = [
            self.build_transform(
                parent=self.map_frame,
                child=self.zed_root_frame,
                xyz=self.map_to_zed_root_xyz_m,
                rpy_deg=self.map_to_zed_root_rpy_deg,
            ),
            self.build_transform(
                parent=self.zed_center_frame,
                child=self.lidar_frame,
                xyz=self.zed_center_to_lidar_xyz_m,
                rpy_deg=self.zed_center_to_lidar_rpy_deg,
            ),
        ]
        self.tf_broadcaster.sendTransform(transforms)

    def build_transform(
        self,
        parent: str,
        child: str,
        xyz: np.ndarray,
        rpy_deg: np.ndarray,
    ) -> TransformStamped:
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x = float(xyz[0])
        transform.transform.translation.y = float(xyz[1])
        transform.transform.translation.z = float(xyz[2])

        roll, pitch, yaw = np.deg2rad(rpy_deg.astype(np.float64))
        quat = quaternion_from_rpy(roll, pitch, yaw)
        transform.transform.rotation.x = float(quat[0])
        transform.transform.rotation.y = float(quat[1])
        transform.transform.rotation.z = float(quat[2])
        transform.transform.rotation.w = float(quat[3])
        return transform

    def camera_info_callback(self, msg: CameraInfo) -> None:
        camera_matrix = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        if camera_matrix[0, 0] <= 0.0 or camera_matrix[1, 1] <= 0.0:
            return

        self.camera_matrix = camera_matrix
        self.camera_info_frame_id = msg.header.frame_id

        if not self.logged_camera_info_ready:
            self.logged_camera_info_ready = True
            self.get_logger().info(f'Camera intrinsics ready from {self.camera_info_topic}')

    def lidar_callback(self, msg: PointCloud2) -> None:
        self.latest_cloud = msg

    def image_callback(self, msg: Image) -> None:
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        output_image = cv_image.copy()

        if self.camera_matrix is None:
            if not self.warned_about_camera_info:
                self.get_logger().warn(f'Waiting for CameraInfo on {self.camera_info_topic}')
                self.warned_about_camera_info = True
            self.publish_image(output_image, msg)
            return

        if self.latest_cloud is None:
            if not self.warned_about_cloud:
                self.get_logger().warn(f'Waiting for PointCloud2 on {self.lidar_topic}')
                self.warned_about_cloud = True
            self.publish_image(output_image, msg)
            return

        cloud = self.latest_cloud
        image_time = stamp_to_seconds(msg.header.stamp)
        cloud_time = stamp_to_seconds(cloud.header.stamp)
        if image_time > 0.0 and cloud_time > 0.0 and abs(image_time - cloud_time) > self.max_cloud_age_sec:
            self.publish_image(output_image, msg)
            return

        source_frame = cloud.header.frame_id or self.lidar_frame
        target_frame = msg.header.frame_id or self.camera_info_frame_id

        if not target_frame:
            self.publish_image(output_image, msg)
            return

        try:
            lidar_to_image = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                Time(),
                timeout=Duration(seconds=0.1),
            )
        except Exception as exc:
            if not self.warned_about_tf:
                self.warned_about_tf = True
                self.get_logger().warn(f'Cannot look up TF {target_frame} <- {source_frame}: {exc}')
            self.publish_image(output_image, msg)
            return
        self.warned_about_tf = False

        points_lidar = pointcloud2_to_xyz_array(cloud)
        if points_lidar.size == 0:
            self.publish_image(output_image, msg)
            return

        ranges = np.linalg.norm(points_lidar, axis=1)
        range_mask = ranges >= self.min_range_m
        if self.max_range_m > 0.0:
            range_mask &= ranges <= self.max_range_m
        points_lidar = points_lidar[range_mask]
        if points_lidar.size == 0:
            self.publish_image(output_image, msg)
            return

        points_image = self.transform_points(points_lidar, transform_to_matrix(lidar_to_image))
        output_image = self.draw_projected_points(output_image, points_image)

        if not self.logged_projection_ready:
            self.logged_projection_ready = True
            self.get_logger().info('Projection overlay is live.')

        self.publish_image(output_image, msg)

    def transform_points(self, points: np.ndarray, transform_matrix: np.ndarray) -> np.ndarray:
        homogeneous = np.ones((points.shape[0], 4), dtype=np.float64)
        homogeneous[:, :3] = points
        transformed = homogeneous @ transform_matrix.T
        return transformed[:, :3]

    def draw_projected_points(self, image: np.ndarray, points_image: np.ndarray) -> np.ndarray:
        if points_image.size == 0:
            return image

        mask = points_image[:, 2] > 1e-6
        points_image = points_image[mask]
        if points_image.size == 0:
            return image

        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]

        u = fx * (points_image[:, 0] / points_image[:, 2]) + cx
        v = fy * (points_image[:, 1] / points_image[:, 2]) + cy

        height, width = image.shape[:2]
        mask = (u >= 0.0) & (u < width) & (v >= 0.0) & (v < height)
        if not np.any(mask):
            return image

        u = np.rint(u[mask]).astype(np.int32)
        v = np.rint(v[mask]).astype(np.int32)
        depth = points_image[mask, 2]
        colors = self.colors_from_depth(depth)

        for pixel_x, pixel_y, color in zip(u, v, colors):
            cv2.circle(
                image,
                (int(pixel_x), int(pixel_y)),
                self.dot_radius_px,
                tuple(int(channel) for channel in color.tolist()),
                -1,
            )

        return image

    def colors_from_depth(self, depth: np.ndarray) -> np.ndarray:
        if depth.size == 0:
            return np.empty((0, 3), dtype=np.uint8)

        min_depth = float(np.min(depth))
        max_depth = float(np.max(depth))
        if math.isclose(min_depth, max_depth):
            max_depth = min_depth + 1.0

        normalized = (depth - min_depth) / (max_depth - min_depth)
        return cv2.applyColorMap(
            (255.0 * (1.0 - normalized)).astype(np.uint8).reshape(-1, 1),
            cv2.COLORMAP_TURBO,
        )[:, 0, :]

    def publish_image(self, image: np.ndarray, source_msg: Image) -> None:
        msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        msg.header = source_msg.header
        self.image_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FusionOverlayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
