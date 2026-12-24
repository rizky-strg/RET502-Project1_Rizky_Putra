#!/usr/bin/env python3
"""Overhead-camera localization and mapping for the digital-twin arena.

The node rectifies the field image, detects:
- two AprilTag markers at opposite arena corners (ID 1 top-left, ID 2 bottom-right),
- one AprilTag marker mounted on top of the real robot (ID 3),
- a yellow flat cylindrical target,
- up to five red 31 x 5 cm rectangular blocks as dynamic obstacles.

It publishes the actual robot pose, odometry, TF, target pose, occupancy grid,
visualization markers, and an annotated debug image.

OpenCV stores AprilTag dictionaries and detection APIs under ``cv2.aruco``;
this node uses the ``DICT_APRILTAG_36h11`` family, not an ArUco marker family.
"""

import faulthandler
import math
import time
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


faulthandler.enable()


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    half = yaw * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


class OverheadTracker(Node):
    def __init__(self) -> None:
        super().__init__('overhead_tracker')
        self.tf_broadcaster = TransformBroadcaster(self)

        self.declare_parameter('image_topic', '/overhead_camera/image_raw')
        self.declare_parameter('field_width_m', 1.8)
        self.declare_parameter('field_height_m', 1.3)
        self.declare_parameter('rectified_width_px', 540)
        self.declare_parameter('rectified_height_px', 390)
        self.declare_parameter('grid_resolution_m', 0.01)
        self.declare_parameter('robot_radius_m', 0.09)
        self.declare_parameter('safety_margin_m', 0.04)
        self.declare_parameter('robot_marker_id', 3)
        self.declare_parameter('diagonal_marker_ids', [1, 2])
        self.declare_parameter('rectangle_mirror', False)
        self.declare_parameter('apriltag_dictionary', 'DICT_APRILTAG_36h11')
        self.declare_parameter('robot_front_edge', 0)
        self.declare_parameter('use_corner_markers', True)
        self.declare_parameter('lock_homography', True)
        self.declare_parameter('field_tag_detection_scale', 2.0)
        self.declare_parameter(
            'fixed_corners_px',
            [0.0, 0.0, 899.0, 0.0, 899.0, 899.0, 0.0, 899.0],
        )
        self.declare_parameter('target_hsv_low', [18, 80, 80])
        self.declare_parameter('target_hsv_high', [40, 255, 255])
        self.declare_parameter('target_min_area_px', 1200.0)
        self.declare_parameter('target_max_area_px', 4500.0)
        self.declare_parameter('target_min_circularity', 0.60)
        self.declare_parameter('target_min_radius_px', 18.0)
        self.declare_parameter('target_max_radius_px', 38.0)
        self.declare_parameter('obstacle_hsv_low_1', [0, 100, 35])
        self.declare_parameter('obstacle_hsv_high_1', [12, 255, 255])
        self.declare_parameter('obstacle_hsv_low_2', [168, 100, 35])
        self.declare_parameter('obstacle_hsv_high_2', [180, 255, 255])
        self.declare_parameter('obstacle_nominal_length_m', 0.31)
        self.declare_parameter('obstacle_nominal_width_m', 0.05)
        self.declare_parameter('obstacle_min_length_m', 0.22)
        self.declare_parameter('obstacle_max_length_m', 0.40)
        self.declare_parameter('obstacle_min_width_m', 0.025)
        self.declare_parameter('obstacle_max_width_m', 0.10)
        self.declare_parameter('obstacle_min_fill_ratio', 0.45)
        self.declare_parameter('obstacle_min_area_px', 350.0)
        self.declare_parameter('obstacle_max_area_px', 3000.0)
        self.declare_parameter('max_obstacles', 5)
        self.declare_parameter('obstacle_cell_ratio', 0.20)
        self.declare_parameter('marker_clearance_m', 0.02)

        # Strict region-of-interest derived from AprilTag IDs 1 and 2. Pixels
        # outside the calibrated 1.8 x 1.3 m rectangle are never considered as
        # target or obstacle candidates. A small inward margin also rejects
        # objects that sit across the physical field border.
        self.declare_parameter('strict_field_roi', True)
        self.declare_parameter('field_detection_margin_m', 0.025)

        # The red parts on the robot are masked with a larger radius than the
        # navigation footprint. The white target keeps a smaller exclusion so
        # it can still be detected when the robot reaches the goal.
        self.declare_parameter('target_robot_exclusion_radius_m', 0.10)
        self.declare_parameter('obstacle_robot_exclusion_radius_m', 0.04)

        self.declare_parameter('display_debug_window', False)
        self.declare_parameter('rectified_marker_fallback', False)
        self.declare_parameter('debug_publish_every_n_frames', 4)
        self.declare_parameter('robot_pose_filter_alpha', 0.65)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('actual_base_frame', 'actual_base_link')
        self.declare_parameter('publish_robot_tf', True)
        self.declare_parameter('publish_robot_marker', True)
        self.declare_parameter('require_robot_for_status', True)

        self.image_topic = str(self.get_parameter('image_topic').value)
        self.field_width = float(self.get_parameter('field_width_m').value)
        self.field_height = float(self.get_parameter('field_height_m').value)
        self.rect_w = int(self.get_parameter('rectified_width_px').value)
        self.rect_h = int(self.get_parameter('rectified_height_px').value)
        self.resolution = float(self.get_parameter('grid_resolution_m').value)
        self.robot_radius = float(self.get_parameter('robot_radius_m').value)
        self.safety_margin = float(self.get_parameter('safety_margin_m').value)
        self.robot_marker_id = int(self.get_parameter('robot_marker_id').value)
        self.diagonal_marker_ids = [int(v) for v in self.get_parameter('diagonal_marker_ids').value]
        self.rectangle_mirror = bool(self.get_parameter('rectangle_mirror').value)
        self.front_edge = int(self.get_parameter('robot_front_edge').value) % 4
        self.use_corner_markers = bool(self.get_parameter('use_corner_markers').value)
        self.lock_homography = bool(self.get_parameter('lock_homography').value)
        self.field_tag_detection_scale = max(1.0, float(self.get_parameter('field_tag_detection_scale').value))
        self.strict_field_roi = bool(self.get_parameter('strict_field_roi').value)
        self.field_detection_margin_m = max(0.0, float(self.get_parameter('field_detection_margin_m').value))
        self.target_robot_exclusion_radius_m = max(0.0, float(self.get_parameter('target_robot_exclusion_radius_m').value))
        self.obstacle_robot_exclusion_radius_m = max(0.0, float(self.get_parameter('obstacle_robot_exclusion_radius_m').value))
        self.display_debug = bool(self.get_parameter('display_debug_window').value)
        self.rectified_marker_fallback = bool(
            self.get_parameter('rectified_marker_fallback').value
        )
        self.debug_publish_every_n_frames = max(
            1, int(self.get_parameter('debug_publish_every_n_frames').value)
        )
        self.robot_pose_filter_alpha = clamp(
            float(self.get_parameter('robot_pose_filter_alpha').value), 0.0, 1.0
        )
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('actual_base_frame').value)

        dictionary_name = str(self.get_parameter('apriltag_dictionary').value)
        if not hasattr(cv2.aruco, dictionary_name):
            raise ValueError(f'Unknown AprilTag dictionary/family: {dictionary_name}')
        dictionary_id = getattr(cv2.aruco, dictionary_name)

        # OpenCV 4.6 Linux builds are known to segfault with the newer Python
        # constructors DetectorParameters() / getPredefinedDictionary() in some
        # environments. Prefer the legacy factory API whenever it exists.
        if hasattr(cv2.aruco, 'Dictionary_get'):
            self.tag_dictionary = cv2.aruco.Dictionary_get(dictionary_id)
            dictionary_api = 'Dictionary_get'
        else:
            self.tag_dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
            dictionary_api = 'getPredefinedDictionary'

        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            self.tag_parameters = cv2.aruco.DetectorParameters_create()
            parameters_api = 'DetectorParameters_create'
        else:
            self.tag_parameters = cv2.aruco.DetectorParameters()
            parameters_api = 'DetectorParameters'

        # More permissive settings for small overhead tags in Gazebo / USB camera frames.
        if hasattr(self.tag_parameters, 'cornerRefinementMethod'):
            self.tag_parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        if hasattr(self.tag_parameters, 'adaptiveThreshWinSizeMin'):
            self.tag_parameters.adaptiveThreshWinSizeMin = 3
        if hasattr(self.tag_parameters, 'adaptiveThreshWinSizeMax'):
            self.tag_parameters.adaptiveThreshWinSizeMax = 83
        if hasattr(self.tag_parameters, 'adaptiveThreshWinSizeStep'):
            self.tag_parameters.adaptiveThreshWinSizeStep = 4
        if hasattr(self.tag_parameters, 'minMarkerPerimeterRate'):
            self.tag_parameters.minMarkerPerimeterRate = 0.005
        if hasattr(self.tag_parameters, 'aprilTagQuadDecimate'):
            self.tag_parameters.aprilTagQuadDecimate = 1.0

        self.tag_detector = None
        if not hasattr(cv2.aruco, 'detectMarkers') and hasattr(cv2.aruco, 'ArucoDetector'):
            self.tag_detector = cv2.aruco.ArucoDetector(
                self.tag_dictionary, self.tag_parameters
            )
            detector_api = 'ArucoDetector'
        else:
            detector_api = 'detectMarkers'

        self.get_logger().info(
            f'OpenCV {cv2.__version__} | AprilTag API: '
            f'{dictionary_api} + {parameters_api} + {detector_api}'
        )

        self.homography: Optional[np.ndarray] = None
        self.raw_field_polygon: Optional[np.ndarray] = None
        self.field_roi_mask: Optional[np.ndarray] = None
        self.last_pose: Optional[Tuple[float, float, float, float]] = None
        self.last_homography_log = 0.0
        self.last_ids_log = 0.0
        self.frame_counter = 0
        self.filtered_robot_pose: Optional[Tuple[float, float, float]] = None

        self.pose_pub = self.create_publisher(PoseStamped, '/vision/robot_pose', 10)
        self.odom_pub = self.create_publisher(Odometry, '/actual_odom', 10)
        self.target_pub = self.create_publisher(PoseStamped, '/vision/target_pose', 10)
        self.obstacle_pose_pub = self.create_publisher(PoseArray, '/vision/obstacle_poses', 10)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/vision/occupancy_grid', 10)
        self.debug_pub = self.create_publisher(Image, '/vision/debug_image', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(Bool, '/vision/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/vision/markers', 10)

        image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.subscription = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            image_qos,
        )

        self.get_logger().info(
            f'Overhead tracker aktif | image={self.image_topic} | '
            f'field={self.field_width:.3f} x {self.field_height:.3f} m | '
            f'grid={self.resolution:.3f} m'
        )

    def detect_markers(self, gray: np.ndarray) -> Tuple[List[np.ndarray], Optional[np.ndarray]]:
        gray = np.ascontiguousarray(gray, dtype=np.uint8)
        if hasattr(cv2.aruco, 'detectMarkers'):
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray,
                self.tag_dictionary,
                parameters=self.tag_parameters,
            )
        elif self.tag_detector is not None:
            corners, ids, _ = self.tag_detector.detectMarkers(gray)
        else:
            raise RuntimeError('OpenCV AprilTag detector API is unavailable')
        return corners, ids

    def detect_markers_upscaled(
        self, gray: np.ndarray, scale: float
    ) -> Tuple[List[np.ndarray], Optional[np.ndarray]]:
        """Detect small tags on an enlarged image and return corners in original pixels."""
        if scale <= 1.0:
            return self.detect_markers(gray)
        enlarged = cv2.resize(
            gray,
            None,
            fx=scale,
            fy=scale,
            interpolation=cv2.INTER_CUBIC,
        )
        enlarged = np.ascontiguousarray(enlarged, dtype=np.uint8)
        corners, ids = self.detect_markers(enlarged)
        corrected: List[np.ndarray] = []
        for polygon in corners:
            corrected.append(np.asarray(polygon, dtype=np.float32) / scale)
        return corrected, ids

    @staticmethod
    def ros_image_to_bgr(msg: Image) -> np.ndarray:
        """Convert sensor_msgs/Image without cv_bridge.

        Keeping cv_bridge and a pip-installed OpenCV in one Python process can
        load two incompatible OpenCV ABIs and cause a native segmentation fault.
        The overhead camera uses 8-bit images, so a direct NumPy conversion is
        sufficient and safer here.
        """
        encoding = str(msg.encoding).lower()
        channels_by_encoding = {
            'bgr8': 3,
            'rgb8': 3,
            'bgra8': 4,
            'rgba8': 4,
            'mono8': 1,
            '8uc1': 1,
            '8uc3': 3,
            '8uc4': 4,
        }
        if encoding not in channels_by_encoding:
            raise ValueError(f'Unsupported camera encoding: {msg.encoding}')

        height = int(msg.height)
        width = int(msg.width)
        channels = channels_by_encoding[encoding]
        row_bytes = int(msg.step) if int(msg.step) > 0 else width * channels
        required = height * row_bytes
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        if raw.size < required:
            raise ValueError(
                f'Image data too short: got {raw.size}, expected at least {required}'
            )

        rows = raw[:required].reshape(height, row_bytes)
        pixels = rows[:, : width * channels].reshape(height, width, channels)

        if encoding in ('bgr8', '8uc3'):
            frame = pixels
        elif encoding == 'rgb8':
            frame = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
        elif encoding == 'bgra8':
            frame = cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR)
        elif encoding in ('rgba8', '8uc4'):
            frame = cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGR)
        else:
            mono = pixels.reshape(height, width)
            frame = cv2.cvtColor(mono, cv2.COLOR_GRAY2BGR)

        return np.ascontiguousarray(frame.copy(), dtype=np.uint8)

    def bgr_to_ros_image(self, image: np.ndarray) -> Image:
        image = np.ascontiguousarray(image, dtype=np.uint8)
        if image.ndim != 3 or image.shape[2] != 3:
            raise ValueError('Debug image must be an HxWx3 BGR array')
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.height = int(image.shape[0])
        msg.width = int(image.shape[1])
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = int(image.shape[1] * 3)
        msg.data = image.tobytes()
        return msg

    @staticmethod
    def marker_map(corners: Sequence[np.ndarray], ids: Optional[np.ndarray]) -> Dict[int, np.ndarray]:
        output: Dict[int, np.ndarray] = {}
        if ids is None:
            return output
        for marker_corners, marker_id in zip(corners, ids.flatten()):
            output[int(marker_id)] = marker_corners.reshape(4, 2).astype(np.float32)
        return output

    @staticmethod
    def transform_marker_map(
        markers: Dict[int, np.ndarray], homography: np.ndarray
    ) -> Dict[int, np.ndarray]:
        """Transform marker corners from the raw camera image into the rectified field.

        Detecting the robot tag before warpPerspective is more reliable because the
        perspective warp can blur a small AprilTag enough for OpenCV 4.6 to miss it.
        """
        transformed: Dict[int, np.ndarray] = {}
        for marker_id, polygon in markers.items():
            points = np.asarray(polygon, dtype=np.float32).reshape(1, 4, 2)
            transformed[marker_id] = cv2.perspectiveTransform(
                points, homography
            ).reshape(4, 2)
        return transformed

    @staticmethod
    def draw_marker_map(image: np.ndarray, markers: Dict[int, np.ndarray]) -> None:
        if not markers:
            return
        ordered = sorted(markers.items())
        corners = [poly.reshape(1, 4, 2).astype(np.float32) for _, poly in ordered]
        ids = np.asarray([[marker_id] for marker_id, _ in ordered], dtype=np.int32)
        cv2.aruco.drawDetectedMarkers(image, corners, ids)

    def construct_ratio_rectangle(
        self,
        top_left: np.ndarray,
        bottom_right: np.ndarray,
    ) -> np.ndarray:
        """Build TL, TR, BR, BL from two diagonal marker centres.

        The diagonal can rotate and change length, but the rectangle always
        keeps the physical field ratio ``field_width : field_height``. There
        are two mirror solutions; ``rectangle_mirror`` selects the alternate.
        """
        top_left = np.asarray(top_left, dtype=np.float32)
        bottom_right = np.asarray(bottom_right, dtype=np.float32)
        diagonal = bottom_right - top_left
        diagonal_length = float(np.linalg.norm(diagonal))
        if diagonal_length < 10.0:
            raise ValueError('Diagonal AprilTag centres are too close')

        physical_diagonal = math.hypot(self.field_width, self.field_height)
        width_length = diagonal_length * self.field_width / physical_diagonal
        diagonal_angle = math.atan2(float(diagonal[1]), float(diagonal[0]))
        alpha = math.atan2(self.field_height, self.field_width)
        side = 1.0 if self.rectangle_mirror else -1.0
        width_angle = diagonal_angle + side * alpha

        width_vector = np.asarray(
            [math.cos(width_angle), math.sin(width_angle)], dtype=np.float32
        ) * width_length
        height_vector = diagonal - width_vector

        top_right = top_left + width_vector
        bottom_left = top_left + height_vector
        return np.asarray(
            [top_left, top_right, bottom_right, bottom_left], dtype=np.float32
        )

    def fixed_homography(self, frame_shape: Tuple[int, ...]) -> np.ndarray:
        values = [float(v) for v in self.get_parameter('fixed_corners_px').value]
        if len(values) != 8:
            raise ValueError('fixed_corners_px must contain 8 values: TL,TR,BR,BL')
        src = np.asarray(values, dtype=np.float32).reshape(4, 2)
        image_h, image_w = frame_shape[:2]
        # A convenient full-frame fallback when the configured corners are from another resolution.
        if np.max(src[:, 0]) >= image_w * 1.5 or np.max(src[:, 1]) >= image_h * 1.5:
            src = np.asarray(
                [[0, 0], [image_w - 1, 0], [image_w - 1, image_h - 1], [0, image_h - 1]],
                dtype=np.float32,
            )
        dst = np.asarray(
            [[0, 0], [self.rect_w - 1, 0], [self.rect_w - 1, self.rect_h - 1], [0, self.rect_h - 1]],
            dtype=np.float32,
        )
        return cv2.getPerspectiveTransform(src, dst)

    def update_homography(
        self,
        frame: np.ndarray,
        raw_markers: Optional[Dict[int, np.ndarray]] = None,
    ) -> None:
        if self.homography is not None and self.lock_homography:
            return

        computed: Optional[np.ndarray] = None
        if self.use_corner_markers and len(self.diagonal_marker_ids) == 2:
            markers = raw_markers
            if markers is None:
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                corners, ids = self.detect_markers(gray)
                markers = self.marker_map(corners, ids)

            top_left_id, bottom_right_id = self.diagonal_marker_ids
            if top_left_id in markers and bottom_right_id in markers:
                top_left = np.mean(markers[top_left_id], axis=0)
                bottom_right = np.mean(markers[bottom_right_id], axis=0)
                src = self.construct_ratio_rectangle(top_left, bottom_right)
                dst = np.asarray(
                    [
                        [0, 0],
                        [self.rect_w - 1, 0],
                        [self.rect_w - 1, self.rect_h - 1],
                        [0, self.rect_h - 1],
                    ],
                    dtype=np.float32,
                )
                computed = cv2.getPerspectiveTransform(src, dst)
                self.raw_field_polygon = src.copy()

        # When two-tag calibration is enabled, wait for both tags instead of
        # locking a wrong full-frame fallback on the first camera frame.
        if computed is None and self.homography is None and not self.use_corner_markers:
            computed = self.fixed_homography(frame.shape)

        if computed is not None:
            self.homography = computed

            # Build a strict calibrated field mask from the same AprilTag
            # rectangle used for homography. This is intentionally kept even
            # after homography is locked, so colours outside the 1.8 x 1.3 m
            # field can never enter the target/obstacle segmentation.
            if self.raw_field_polygon is not None:
                raw_mask = np.zeros(frame.shape[:2], dtype=np.uint8)
                cv2.fillConvexPoly(
                    raw_mask,
                    np.round(self.raw_field_polygon).astype(np.int32),
                    255,
                )
                roi = cv2.warpPerspective(
                    raw_mask,
                    self.homography,
                    (self.rect_w, self.rect_h),
                    flags=cv2.INTER_NEAREST,
                    borderMode=cv2.BORDER_CONSTANT,
                    borderValue=0,
                )
                roi = np.where(roi >= 128, 255, 0).astype(np.uint8)

                margin_px_x = int(round(
                    self.field_detection_margin_m / self.field_width * self.rect_w
                ))
                margin_px_y = int(round(
                    self.field_detection_margin_m / self.field_height * self.rect_h
                ))
                if margin_px_x > 0 or margin_px_y > 0:
                    kernel = cv2.getStructuringElement(
                        cv2.MORPH_RECT,
                        (2 * max(1, margin_px_x) + 1, 2 * max(1, margin_px_y) + 1),
                    )
                    roi = cv2.erode(roi, kernel, iterations=1)
                self.field_roi_mask = roi

            now = time.monotonic()
            if now - self.last_homography_log > 2.0:
                source = (
                    'two diagonal AprilTags with fixed field ratio'
                    if self.use_corner_markers
                    else 'fixed pixels'
                )
                self.get_logger().info(
                    f'Homography field siap ({source}); IDs={self.diagonal_marker_ids}, '
                    f'mirror={self.rectangle_mirror}'
                )
                self.last_homography_log = now

    def pixel_to_map(self, pixel: Sequence[float]) -> Tuple[float, float]:
        px, py = float(pixel[0]), float(pixel[1])
        x = clamp(px / max(1.0, self.rect_w - 1) * self.field_width, 0.0, self.field_width)
        y = clamp(
            self.field_height - py / max(1.0, self.rect_h - 1) * self.field_height,
            0.0,
            self.field_height,
        )
        return x, y

    def filter_robot_pose(self, x: float, y: float, yaw: float) -> Tuple[float, float, float]:
        """Low-pass AprilTag jitter without averaging angles across the ±pi boundary."""
        alpha = self.robot_pose_filter_alpha
        if self.filtered_robot_pose is None or alpha >= 1.0:
            self.filtered_robot_pose = (x, y, yaw)
            return x, y, yaw

        last_x, last_y, last_yaw = self.filtered_robot_pose
        filtered_x = alpha * x + (1.0 - alpha) * last_x
        filtered_y = alpha * y + (1.0 - alpha) * last_y
        filtered_yaw = wrap_angle(last_yaw + alpha * wrap_angle(yaw - last_yaw))
        self.filtered_robot_pose = (filtered_x, filtered_y, filtered_yaw)
        return filtered_x, filtered_y, filtered_yaw

    def publish_robot_pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        now = self.get_clock().now()
        stamp = now.to_msg()
        qx, qy, qz, qw = yaw_to_quaternion(yaw)

        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self.map_frame
        pose_msg.pose.position.x = x
        pose_msg.pose.position.y = y
        pose_msg.pose.position.z = 0.0
        pose_msg.pose.orientation.x = qx
        pose_msg.pose.orientation.y = qy
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw
        self.pose_pub.publish(pose_msg)

        vx = vy = wz = 0.0
        current_time = now.nanoseconds * 1e-9
        if self.last_pose is not None:
            last_x, last_y, last_yaw, last_time = self.last_pose
            dt = current_time - last_time
            if 0.01 < dt < 1.0:
                vx = (x - last_x) / dt
                vy = (y - last_y) / dt
                wz = wrap_angle(yaw - last_yaw) / dt
        self.last_pose = (x, y, yaw, current_time)

        odom = Odometry()
        odom.header = pose_msg.header
        odom.child_frame_id = self.base_frame
        odom.pose.pose = pose_msg.pose
        odom.twist.twist.linear.x = vx * math.cos(yaw) + vy * math.sin(yaw)
        odom.twist.twist.linear.y = -vx * math.sin(yaw) + vy * math.cos(yaw)
        odom.twist.twist.angular.z = wz
        odom.pose.covariance[0] = 0.0004
        odom.pose.covariance[7] = 0.0004
        odom.pose.covariance[35] = math.radians(2.0) ** 2
        self.odom_pub.publish(odom)

        transform = TransformStamped()
        transform.header = pose_msg.header
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = 0.04
        transform.transform.rotation = pose_msg.pose.orientation
        if bool(self.get_parameter('publish_robot_tf').value):
            self.tf_broadcaster.sendTransform(transform)
        return pose_msg

    @staticmethod
    def contour_circularity(contour: np.ndarray) -> float:
        area = float(cv2.contourArea(contour))
        perimeter = float(cv2.arcLength(contour, True))
        if area <= 0.0 or perimeter <= 0.0:
            return 0.0
        return 4.0 * math.pi * area / (perimeter * perimeter)

    def apply_field_roi(self, mask: np.ndarray) -> np.ndarray:
        """Keep only pixels inside the AprilTag-calibrated field rectangle."""
        if not self.strict_field_roi or self.field_roi_mask is None:
            return mask
        if self.field_roi_mask.shape != mask.shape:
            roi = cv2.resize(
                self.field_roi_mask,
                (mask.shape[1], mask.shape[0]),
                interpolation=cv2.INTER_NEAREST,
            )
        else:
            roi = self.field_roi_mask
        return cv2.bitwise_and(mask, roi)

    def clear_localization_regions(
        self,
        mask: np.ndarray,
        markers: Dict[int, np.ndarray],
        robot_polygon: Optional[np.ndarray],
        robot_exclusion_radius_m: Optional[float] = None,
    ) -> np.ndarray:
        """Remove AprilTags and a configurable robot exclusion zone."""
        cleaned = self.apply_field_roi(mask.copy())
        clear_mask = np.zeros_like(cleaned)

        for polygon in markers.values():
            cv2.fillConvexPoly(clear_mask, np.round(polygon).astype(np.int32), 255)

        marker_clearance_m = float(self.get_parameter('marker_clearance_m').value)
        marker_pad_x = max(2, int(marker_clearance_m / self.field_width * self.rect_w))
        marker_pad_y = max(2, int(marker_clearance_m / self.field_height * self.rect_h))
        if np.any(clear_mask):
            clear_mask = cv2.dilate(
                clear_mask,
                cv2.getStructuringElement(
                    cv2.MORPH_ELLIPSE,
                    (2 * marker_pad_x + 1, 2 * marker_pad_y + 1),
                ),
            )

        if robot_polygon is not None:
            robot_mask = np.zeros_like(cleaned)
            cv2.fillConvexPoly(robot_mask, np.round(robot_polygon).astype(np.int32), 255)
            radius_m = (
                self.robot_radius
                if robot_exclusion_radius_m is None
                else max(0.0, float(robot_exclusion_radius_m))
            )
            robot_clear_px_x = max(8, int(radius_m / self.field_width * self.rect_w))
            robot_clear_px_y = max(8, int(radius_m / self.field_height * self.rect_h))
            robot_mask = cv2.dilate(
                robot_mask,
                cv2.getStructuringElement(
                    cv2.MORPH_ELLIPSE,
                    (2 * robot_clear_px_x + 1, 2 * robot_clear_px_y + 1),
                ),
            )
            clear_mask = cv2.bitwise_or(clear_mask, robot_mask)

        cleaned[clear_mask > 0] = 0
        return self.apply_field_roi(cleaned)

    def obstacle_rect_geometry(
        self, contour: np.ndarray
    ) -> Optional[Tuple[np.ndarray, Tuple[int, int], Tuple[float, float], float, float, float, float]]:
        """Return box, pixel centre, map centre, yaw, length, width, and fill ratio.

        The rectified image is metric-scaled on both axes. Image +Y points down,
        therefore the vertical component is negated when converted to map yaw.
        """
        rect = cv2.minAreaRect(contour)
        box = cv2.boxPoints(rect).astype(np.float32)
        center = np.mean(box, axis=0)

        px_per_m_x = max(1.0, (self.rect_w - 1) / self.field_width)
        px_per_m_y = max(1.0, (self.rect_h - 1) / self.field_height)
        edge_vectors = [box[(i + 1) % 4] - box[i] for i in range(4)]
        edge_lengths_m = [
            math.hypot(float(v[0]) / px_per_m_x, float(v[1]) / px_per_m_y)
            for v in edge_vectors
        ]
        long_index = int(np.argmax(edge_lengths_m))
        length_m = float(edge_lengths_m[long_index])
        width_m = float(min(edge_lengths_m))
        long_vector = edge_vectors[long_index]
        yaw = math.atan2(
            -float(long_vector[1]) / px_per_m_y,
            float(long_vector[0]) / px_per_m_x,
        )
        # A rectangular block is symmetric under 180 degree rotation.
        while yaw >= math.pi / 2.0:
            yaw -= math.pi
        while yaw < -math.pi / 2.0:
            yaw += math.pi

        rect_area_px = max(1.0, float(rect[1][0]) * float(rect[1][1]))
        fill_ratio = float(cv2.contourArea(contour)) / rect_area_px
        center_px = (int(round(float(center[0]))), int(round(float(center[1]))))
        map_point = self.pixel_to_map(center)
        return box, center_px, map_point, yaw, length_m, width_m, fill_ratio

    def publish_target_pose(self, x: float, y: float) -> PoseStamped:
        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = self.map_frame
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.position.z = 0.02
        target.pose.orientation.w = 1.0
        self.target_pub.publish(target)
        return target

    def publish_obstacle_poses(
        self, obstacles: Sequence[Tuple[float, float, float]]
    ) -> None:
        poses = PoseArray()
        poses.header.stamp = self.get_clock().now().to_msg()
        poses.header.frame_id = self.map_frame
        for x, y, yaw in obstacles:
            pose = Pose()
            pose.position.x = float(x)
            pose.position.y = float(y)
            pose.position.z = 0.025
            qx, qy, qz, qw = yaw_to_quaternion(float(yaw))
            pose.orientation.x = qx
            pose.orientation.y = qy
            pose.orientation.z = qz
            pose.orientation.w = qw
            poses.poses.append(pose)
        self.obstacle_pose_pub.publish(poses)

    def publish_grid(self, obstacle_mask: np.ndarray) -> None:
        grid_w = max(1, int(math.ceil(self.field_width / self.resolution)))
        grid_h = max(1, int(math.ceil(self.field_height / self.resolution)))

        resized = cv2.resize(obstacle_mask, (grid_w, grid_h), interpolation=cv2.INTER_AREA)
        threshold = float(self.get_parameter('obstacle_cell_ratio').value) * 255.0
        occupied_image = resized >= threshold
        occupied = np.flipud(occupied_image)
        occupied[0, :] = True
        occupied[-1, :] = True
        occupied[:, 0] = True
        occupied[:, -1] = True

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.info.resolution = self.resolution
        msg.info.width = grid_w
        msg.info.height = grid_h
        msg.info.origin.orientation.w = 1.0
        msg.data = np.where(occupied, 100, 0).astype(np.int8).flatten().tolist()
        self.grid_pub.publish(msg)

    def publish_markers(
        self,
        robot_pose: Optional[PoseStamped],
        target_pose: Optional[PoseStamped],
        obstacles: Sequence[Tuple[float, float, float]],
    ) -> None:
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        if robot_pose is not None and bool(self.get_parameter('publish_robot_marker').value):
            body = Marker()
            body.header.frame_id = self.map_frame
            body.header.stamp = stamp
            body.ns = 'actual_robot'
            body.id = 0
            body.type = Marker.CUBE
            body.action = Marker.ADD
            body.pose = robot_pose.pose
            body.pose.position.z = 0.04
            body.scale.x = 0.20
            body.scale.y = 0.20
            body.scale.z = 0.08
            body.color.r = 0.15
            body.color.g = 0.65
            body.color.b = 1.0
            body.color.a = 0.75
            markers.markers.append(body)

            arrow = Marker()
            arrow.header = body.header
            arrow.ns = 'actual_robot'
            arrow.id = 1
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose = robot_pose.pose
            arrow.pose.position.z = 0.10
            arrow.scale.x = 0.18
            arrow.scale.y = 0.035
            arrow.scale.z = 0.035
            arrow.color.r = 1.0
            arrow.color.g = 0.3
            arrow.color.b = 0.1
            arrow.color.a = 1.0
            markers.markers.append(arrow)

        if target_pose is not None:
            target = Marker()
            target.header.frame_id = self.map_frame
            target.header.stamp = stamp
            target.ns = 'target'
            target.id = 0
            target.type = Marker.CYLINDER
            target.action = Marker.ADD
            target.pose = target_pose.pose
            target.pose.position.z = 0.018
            target.scale.x = 0.19
            target.scale.y = 0.19
            target.scale.z = 0.02
            target.color.r = 1.0
            target.color.g = 0.90
            target.color.b = 0.10
            target.color.a = 1.0
            markers.markers.append(target)

        obstacle_length = float(self.get_parameter('obstacle_nominal_length_m').value)
        obstacle_width = float(self.get_parameter('obstacle_nominal_width_m').value)
        for index, (x, y, yaw) in enumerate(obstacles):
            obstacle = Marker()
            obstacle.header.frame_id = self.map_frame
            obstacle.header.stamp = stamp
            obstacle.ns = 'dynamic_red_obstacles'
            obstacle.id = index
            obstacle.type = Marker.CUBE
            obstacle.action = Marker.ADD
            obstacle.pose.position.x = float(x)
            obstacle.pose.position.y = float(y)
            obstacle.pose.position.z = 0.025
            qx, qy, qz, qw = yaw_to_quaternion(float(yaw))
            obstacle.pose.orientation.x = qx
            obstacle.pose.orientation.y = qy
            obstacle.pose.orientation.z = qz
            obstacle.pose.orientation.w = qw
            obstacle.scale.x = obstacle_length
            obstacle.scale.y = obstacle_width
            obstacle.scale.z = 0.05
            obstacle.color.r = 0.95
            obstacle.color.g = 0.03
            obstacle.color.b = 0.03
            obstacle.color.a = 0.95
            markers.markers.append(obstacle)

        self.marker_pub.publish(markers)

    def image_callback(self, msg: Image) -> None:
        try:
            self.frame_counter += 1
            debug_needed = (
                self.display_debug
                or self.debug_pub.get_subscription_count() > 0
            ) and (
                self.frame_counter % self.debug_publish_every_n_frames == 0
            )
            frame = self.ros_image_to_bgr(msg)

            # Detect AprilTags on the original camera frame first. The raw frame has
            # more pixels than the rectified image and avoids interpolation blur.
            raw_gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            raw_corners, raw_ids = self.detect_markers(raw_gray)
            raw_markers = self.marker_map(raw_corners, raw_ids)

            # Field tags sit farther from the overhead camera than the robot tag and
            # can be only ~30-40 pixels wide. Until homography is locked, perform a
            # temporary enlarged pass and merge IDs missed at native resolution.
            if self.homography is None and any(
                marker_id not in raw_markers for marker_id in self.diagonal_marker_ids
            ):
                scaled_corners, scaled_ids = self.detect_markers_upscaled(
                    raw_gray, self.field_tag_detection_scale
                )
                scaled_markers = self.marker_map(scaled_corners, scaled_ids)
                for marker_id, polygon in scaled_markers.items():
                    raw_markers.setdefault(marker_id, polygon)

            self.update_homography(frame, raw_markers)
            if self.homography is None:
                self.draw_marker_map(frame, raw_markers)
                missing = [
                    marker_id for marker_id in self.diagonal_marker_ids
                    if marker_id not in raw_markers
                ]
                cv2.putText(
                    frame,
                    f'WAITING FIELD TAGS: {missing}  DETECTED: {sorted(raw_markers.keys())}',
                    (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.70,
                    (0, 0, 255),
                    2,
                )
                self.status_pub.publish(Bool(data=False))
                if debug_needed:
                    self.debug_pub.publish(self.bgr_to_ros_image(frame))
                return

            warp_source = frame
            if self.strict_field_roi and self.raw_field_polygon is not None:
                raw_roi = np.zeros(frame.shape[:2], dtype=np.uint8)
                cv2.fillConvexPoly(
                    raw_roi,
                    np.round(self.raw_field_polygon).astype(np.int32),
                    255,
                )
                warp_source = cv2.bitwise_and(frame, frame, mask=raw_roi)

            top = cv2.warpPerspective(
                warp_source,
                self.homography,
                (self.rect_w, self.rect_h),
                borderMode=cv2.BORDER_CONSTANT,
                borderValue=(0, 0, 0),
            )

            # Primary marker positions come from raw-frame detections transformed
            # into map pixels. Also run a rectified-frame detector as a fallback and
            # merge any IDs that were missed in the raw frame.
            markers = self.transform_marker_map(raw_markers, self.homography)
            if self.rectified_marker_fallback:
                gray = cv2.cvtColor(top, cv2.COLOR_BGR2GRAY)
                top_corners, top_ids = self.detect_markers(gray)
                top_markers = self.marker_map(top_corners, top_ids)
                for marker_id, polygon in top_markers.items():
                    markers.setdefault(marker_id, polygon)

            # Colour segmentation must use a clean image. Debug arrows and labels
            # contain red/white pixels and would otherwise be detected as objects.
            analysis_top = top.copy()
            self.draw_marker_map(top, markers)

            now_monotonic = time.monotonic()
            if now_monotonic - self.last_ids_log > 1.0:
                self.get_logger().info(
                    f'AprilTag terdeteksi: {sorted(markers.keys())}; '
                    f'robot_id={self.robot_marker_id}'
                )
                self.last_ids_log = now_monotonic

            robot_pose: Optional[PoseStamped] = None
            robot_polygon: Optional[np.ndarray] = None
            if self.robot_marker_id in markers:
                robot_polygon = markers[self.robot_marker_id]
                center_px = np.mean(robot_polygon, axis=0)
                edge_a = robot_polygon[self.front_edge]
                edge_b = robot_polygon[(self.front_edge + 1) % 4]
                front_px = (edge_a + edge_b) * 0.5
                center_map = self.pixel_to_map(center_px)
                front_map = self.pixel_to_map(front_px)
                yaw = math.atan2(front_map[1] - center_map[1], front_map[0] - center_map[0])
                filtered_x, filtered_y, filtered_yaw = self.filter_robot_pose(
                    center_map[0], center_map[1], yaw
                )
                robot_pose = self.publish_robot_pose(
                    filtered_x, filtered_y, filtered_yaw
                )
                cv2.arrowedLine(
                    top,
                    tuple(np.round(center_px).astype(int)),
                    tuple(np.round(front_px).astype(int)),
                    (0, 0, 255),
                    3,
                    tipLength=0.35,
                )

            hsv = cv2.cvtColor(analysis_top, cv2.COLOR_BGR2HSV)

            # ---------- WHITE TARGET ----------
            target_low = np.asarray(self.get_parameter('target_hsv_low').value, dtype=np.uint8)
            target_high = np.asarray(self.get_parameter('target_hsv_high').value, dtype=np.uint8)
            target_mask = cv2.inRange(hsv, target_low, target_high)
            target_mask = cv2.morphologyEx(target_mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            target_mask = cv2.morphologyEx(target_mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
            target_mask = self.clear_localization_regions(
                target_mask,
                markers,
                robot_polygon,
                self.target_robot_exclusion_radius_m,
            )

            target_pose: Optional[PoseStamped] = None
            target_center_px: Optional[Tuple[int, int]] = None
            target_contour: Optional[np.ndarray] = None
            target_candidates: List[Tuple[float, np.ndarray, Tuple[float, float], float]] = []
            contours, _ = cv2.findContours(target_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                area = float(cv2.contourArea(contour))
                circularity = self.contour_circularity(contour)
                center, radius = cv2.minEnclosingCircle(contour)
                if not (
                    float(self.get_parameter('target_min_area_px').value)
                    <= area
                    <= float(self.get_parameter('target_max_area_px').value)
                ):
                    continue
                if circularity < float(self.get_parameter('target_min_circularity').value):
                    continue
                if not (
                    float(self.get_parameter('target_min_radius_px').value)
                    <= radius
                    <= float(self.get_parameter('target_max_radius_px').value)
                ):
                    continue
                target_candidates.append((area, contour, center, radius))

            if target_candidates:
                _, target_contour, center, radius = max(target_candidates, key=lambda item: item[0])
                moments = cv2.moments(target_contour)
                if moments['m00'] > 0.0:
                    cx = int(moments['m10'] / moments['m00'])
                    cy = int(moments['m01'] / moments['m00'])
                    target_center_px = (cx, cy)
                    target_x, target_y = self.pixel_to_map(target_center_px)
                    target_pose = self.publish_target_pose(target_x, target_y)
                    cv2.circle(top, (int(center[0]), int(center[1])), int(radius), (255, 255, 0), 3)
                    cv2.putText(
                        top,
                        'TARGET WHITE',
                        (cx + 8, cy - 8),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.45,
                        (255, 255, 255),
                        2,
                    )

            # ---------- MULTIPLE RED OBSTACLES ----------
            red_low_1 = np.asarray(self.get_parameter('obstacle_hsv_low_1').value, dtype=np.uint8)
            red_high_1 = np.asarray(self.get_parameter('obstacle_hsv_high_1').value, dtype=np.uint8)
            red_low_2 = np.asarray(self.get_parameter('obstacle_hsv_low_2').value, dtype=np.uint8)
            red_high_2 = np.asarray(self.get_parameter('obstacle_hsv_high_2').value, dtype=np.uint8)
            obstacle_mask = cv2.bitwise_or(
                cv2.inRange(hsv, red_low_1, red_high_1),
                cv2.inRange(hsv, red_low_2, red_high_2),
            )
            obstacle_mask = cv2.morphologyEx(obstacle_mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
            obstacle_mask = cv2.morphologyEx(obstacle_mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            obstacle_mask = self.clear_localization_regions(
                obstacle_mask,
                markers,
                robot_polygon,
                self.obstacle_robot_exclusion_radius_m,
            )

            if target_contour is not None:
                target_clear = np.zeros_like(obstacle_mask)
                cv2.drawContours(target_clear, [target_contour], -1, 255, -1)
                target_clear = cv2.dilate(
                    target_clear,
                    cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15)),
                )
                obstacle_mask[target_clear > 0] = 0

            filtered_obstacle_mask = np.zeros_like(obstacle_mask)
            obstacle_candidates = []
            contours, _ = cv2.findContours(
                obstacle_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            for contour in contours:
                area = float(cv2.contourArea(contour))
                if not (
                    float(self.get_parameter('obstacle_min_area_px').value)
                    <= area
                    <= float(self.get_parameter('obstacle_max_area_px').value)
                ):
                    continue

                geometry = self.obstacle_rect_geometry(contour)
                if geometry is None:
                    continue
                box, center_px, map_point, yaw, length_m, width_m, fill_ratio = geometry
                if not (
                    float(self.get_parameter('obstacle_min_length_m').value)
                    <= length_m
                    <= float(self.get_parameter('obstacle_max_length_m').value)
                ):
                    continue
                if not (
                    float(self.get_parameter('obstacle_min_width_m').value)
                    <= width_m
                    <= float(self.get_parameter('obstacle_max_width_m').value)
                ):
                    continue
                if fill_ratio < float(self.get_parameter('obstacle_min_fill_ratio').value):
                    continue

                obstacle_candidates.append(
                    (area, contour, box, center_px, map_point, yaw, length_m, width_m)
                )

            max_obstacles = max(1, int(self.get_parameter('max_obstacles').value))
            obstacle_candidates = sorted(
                obstacle_candidates, key=lambda item: item[0], reverse=True
            )[:max_obstacles]
            # Posisi berurutan membuat pasangan model Gazebo lebih stabil.
            obstacle_candidates.sort(key=lambda item: (item[4][0], item[4][1]))

            obstacle_poses: List[Tuple[float, float, float]] = []
            for index, (_, contour, box, center_px, map_point, yaw, length_m, width_m) in enumerate(obstacle_candidates):
                cv2.drawContours(filtered_obstacle_mask, [contour], -1, 255, -1)
                obstacle_poses.append((map_point[0], map_point[1], yaw))
                cv2.polylines(
                    top, [np.round(box).astype(np.int32)], True, (0, 0, 255), 3
                )
                cv2.circle(top, center_px, 4, (0, 255, 255), -1)
                cv2.putText(
                    top,
                    f'B{index + 1} {length_m:.2f}x{width_m:.2f}m',
                    (center_px[0] + 6, center_px[1] - 6),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.42,
                    (0, 0, 255),
                    2,
                )

            self.publish_obstacle_poses(obstacle_poses)

            inflation_m = self.robot_radius + self.safety_margin
            inflation_px_x = max(1, int(inflation_m / self.field_width * self.rect_w))
            inflation_px_y = max(1, int(inflation_m / self.field_height * self.rect_h))
            inflated = cv2.dilate(
                filtered_obstacle_mask,
                cv2.getStructuringElement(
                    cv2.MORPH_ELLIPSE,
                    (2 * inflation_px_x + 1, 2 * inflation_px_y + 1),
                ),
            )
            self.publish_grid(inflated)

            overlay = top.copy()
            overlay[inflated > 0] = (0, 0, 180)
            top = cv2.addWeighted(top, 0.72, overlay, 0.28, 0.0)

            # The cyan outline shows the exact valid detection ROI. Anything
            # beyond it is ignored even when its HSV colour matches red/white.
            if self.strict_field_roi and self.field_roi_mask is not None:
                roi_contours, _ = cv2.findContours(
                    self.field_roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
                )
                if roi_contours:
                    cv2.drawContours(top, roi_contours, -1, (255, 255, 0), 2)

            cv2.putText(
                top,
                f'ROBOT: {"OK" if robot_pose else "NOT FOUND"}  '
                f'TARGET YELLOW: {"OK" if target_pose else "NOT FOUND"}  '
                f'RED BLOCKS: {len(obstacle_poses)}/5',
                (12, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (255, 255, 255),
                2,
            )

            cv2.putText(
                top,
                f'FIELD ROI: APRILTAG {self.diagonal_marker_ids} ONLY | '
                f'ROBOT RED MASK: {self.obstacle_robot_exclusion_radius_m:.2f} m',
                (12, 48),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 0),
                2,
            )

            require_robot = bool(self.get_parameter('require_robot_for_status').value)
            valid = target_pose is not None and (robot_pose is not None or not require_robot)
            self.status_pub.publish(Bool(data=valid))
            self.publish_markers(robot_pose, target_pose, obstacle_poses)

            if debug_needed:
                self.debug_pub.publish(self.bgr_to_ros_image(top))

            if self.display_debug and debug_needed:
                cv2.imshow('Digital Twin - Overhead Tracking', top)
                cv2.waitKey(1)

        except Exception as exc:  # keep the robot stopped when vision fails
            self.status_pub.publish(Bool(data=False))
            self.get_logger().error(f'Vision error: {exc}')

    def destroy_node(self) -> bool:
        if self.display_debug:
            cv2.destroyAllWindows()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OverheadTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
