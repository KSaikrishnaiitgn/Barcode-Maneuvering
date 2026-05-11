#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

import cv2
import numpy as np

from sensor_msgs.msg import Image as ROSImage, CameraInfo
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge

from scipy.spatial.transform import Rotation as R


# ══════════════════════════════════════════════════════════════════════════════
#  TRANSFORM CHAIN
#  T_base_object = T_BASE_LINK @ T_LINK_OPTICAL @ T_optical_object
#
#  T_BASE_LINK    — calibrated camera-to-robot-base transform
#  T_LINK_OPTICAL — corrects axis mismatch between camera link and optical frame
# ══════════════════════════════════════════════════════════════════════════════

T_BASE_LINK = np.array([
    [ 0.0378, -0.9950, -0.0927, -0.4213],
    [-0.1580, -0.0976,  0.9826,  0.4308],
    [-0.9867, -0.0225, -0.1609,  1.2300],
    [ 0.0000,  0.0000,  0.0000,  1.0000],
], dtype=np.float64)

T_LINK_OPTICAL = np.array([
    [ 0,  0,  1,  0],
    [-1,  0,  0,  0],
    [ 0, -1,  0,  0],
    [ 0,  0,  0,  1],
], dtype=np.float64)

# Combined: camera optical frame → robot base frame
T_CAM_TO_ROBOT = T_BASE_LINK @ T_LINK_OPTICAL


def to_robot_frame(pos_cam, quat_cam):
    """
    Transforms position and orientation from camera optical frame
    to robot base frame using:
        T_base_object = T_BASE_LINK @ T_LINK_OPTICAL @ T_optical_object

    pos_cam  : [x, y, z]     in camera optical frame
    quat_cam : [x, y, z, w]  in camera optical frame
    Returns    pos_robot [x, y, z], quat_robot [x, y, z, w]
    """
    # Position
    p_cam        = np.array([*pos_cam, 1.0])
    p_robot      = (T_CAM_TO_ROBOT @ p_cam)[:3]

    # Orientation
    R_cam        = R.from_quat(quat_cam).as_matrix()
    R_robot      = T_CAM_TO_ROBOT[:3, :3] @ R_cam
    quat_robot   = R.from_matrix(R_robot).as_quat()   # [x, y, z, w]

    return p_robot.tolist(), quat_robot.tolist()


class ArucoDetector(Node):

    def __init__(self):
        super().__init__('aruco_detector')

        self._bridge = CvBridge()

        # ArUco setup
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = cv2.aruco.DetectorParameters()

        # Camera intrinsics — filled from /camera_info topic
        self.camera_matrix = None
        self.dist_coeffs   = None

        # Marker physical size in metres
        self.marker_size = 0.045

        # Publisher dict — named _pub_dict to avoid clash with rclpy internals
        self._pub_dict = {}

        # Subscribers
        self.create_subscription(
            ROSImage,
            '/camera/camera/color/image_raw',
            self._image_callback,
            10
        )
        self.create_subscription(
            CameraInfo,
            '/camera/camera/color/camera_info',
            self._camera_info_callback,
            10
        )

        self.get_logger().info("ArUco detector started — publishing in ROBOT BASE frame")

    # ------------------------------------------------------------------
    def _camera_info_callback(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs   = np.array(msg.d)
            self.get_logger().info("Camera intrinsics received.")

    # ------------------------------------------------------------------
    def _image_callback(self, msg: ROSImage):
        if self.camera_matrix is None:
            return

        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        corners, ids, _ = cv2.aruco.detectMarkers(
            frame, self.aruco_dict, parameters=self.parameters
        )

        if ids is None:
            cv2.imshow("ArUco Detection", frame)
            cv2.waitKey(1)
            return

        cv2.aruco.drawDetectedMarkers(frame, corners, ids)

        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
            corners, self.marker_size, self.camera_matrix, self.dist_coeffs
        )

        for i, marker_id in enumerate(ids.flatten()):

            # Auto-create publisher for new IDs
            if marker_id not in self._pub_dict:
                self._pub_dict[marker_id] = self.create_publisher(
                    PoseStamped, f'/aruco/id{marker_id}/pose', 10
                )
                self.get_logger().info(
                    f"New marker seen — created publisher for ID {marker_id}"
                )

            # Draw axis
            cv2.drawFrameAxes(
                frame, self.camera_matrix, self.dist_coeffs,
                rvecs[i], tvecs[i], 0.03
            )

            # ── Position and orientation in camera optical frame ──────
            pos_cam  = [float(tvecs[i][0][0]),
                        float(tvecs[i][0][1]),
                        float(tvecs[i][0][2])]

            rot_mat, _ = cv2.Rodrigues(rvecs[i])
            quat_cam   = R.from_matrix(rot_mat).as_quat()   # [x, y, z, w]

            # ── Transform to robot base frame ─────────────────────────
            pos_robot, quat_robot = to_robot_frame(pos_cam, quat_cam.tolist())

            # ── Publish in robot base frame ───────────────────────────
            pose_msg = PoseStamped()
            pose_msg.header.stamp    = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = "base_link"   # robot base frame

            pose_msg.pose.position.x    = pos_robot[0]
            pose_msg.pose.position.y    = pos_robot[1]
            pose_msg.pose.position.z    = pos_robot[2]
            pose_msg.pose.orientation.x = quat_robot[0]
            pose_msg.pose.orientation.y = quat_robot[1]
            pose_msg.pose.orientation.z = quat_robot[2]
            pose_msg.pose.orientation.w = quat_robot[3]

            self._pub_dict[marker_id].publish(pose_msg)

            # ── Log both frames for debugging ─────────────────────────
            self.get_logger().info(
                f"ID {marker_id} | "
                f"cam:   x={pos_cam[0]:.3f}  y={pos_cam[1]:.3f}  z={pos_cam[2]:.3f} | "
                f"robot: x={pos_robot[0]:.3f}  y={pos_robot[1]:.3f}  z={pos_robot[2]:.3f}"
            )

            # ── Overlay on frame — show robot frame values ────────────
            cv2.putText(
                frame,
                f"ID{marker_id} [robot]: x={pos_robot[0]:.2f} "
                f"y={pos_robot[1]:.2f} z={pos_robot[2]:.2f}",
                (10, 30 + i * 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2
            )

        cv2.imshow("ArUco Detection", frame)
        cv2.waitKey(1)


# ------------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()