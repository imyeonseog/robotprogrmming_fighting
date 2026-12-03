"""Visual servoing controller node for the 2-DOF twolink robot."""
#!/usr/bin/env python3

from collections import deque
import math
import time
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Point, Pose, PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from twolink_msgs.msg import CMD, XYpos
from visualization_msgs.msg import Marker, MarkerArray


def clamp(value: float, low: float, high: float) -> float:
    """Clamp a scalar value to [low, high]."""
    return max(low, min(high, value))


def wrap_angle(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def nearest_angle(target: float, reference: float) -> float:
    """Return the angle equivalent to target closest to reference (avoids 360-deg jumps)."""
    return reference + wrap_angle(target - reference)


def forward_kinematics(
    q1: float, q2: float, l1: float, l2: float
) -> Tuple[float, float, float]:
    """Compute 2-link planar forward kinematics (x, y, theta)."""
    theta = q1 + q2
    x = l1 * math.cos(q1) + l2 * math.cos(theta)
    y = l1 * math.sin(q1) + l2 * math.sin(theta)
    return x, y, theta


def inverse_kinematics(
    x: float,
    y: float,
    l1: float,
    l2: float,
    elbow_sign: float = 1.0,
) -> Tuple[float, float]:
    """
    Compute 2-link planar analytical inverse kinematics with workspace clamping.

    Keeps the target inside the reachable annulus [|L1 - L2|, L1 + L2] with a
    5% safety margin so acos never hits singular boundaries.
    """
    r = math.hypot(x, y)
    r_min = abs(l1 - l2) + 0.015
    r_max = (l1 + l2) * 0.96

    if r < 1e-6:
        x, y, r = r_min, 0.0, r_min
    elif r < r_min:
        scale = r_min / r
        x, y, r = x * scale, y * scale, r_min
    elif r > r_max:
        scale = r_max / r
        x, y, r = x * scale, y * scale, r_max

    cos_q2 = clamp((r * r - l1 * l1 - l2 * l2) / (2.0 * l1 * l2), -1.0, 1.0)
    sign = 1.0 if elbow_sign >= 0.0 else -1.0
    sin_q2 = sign * math.sqrt(max(0.0, 1.0 - cos_q2 * cos_q2))
    q2 = math.atan2(sin_q2, cos_q2)

    k1 = l1 + l2 * cos_q2
    k2 = l2 * sin_q2
    q1 = math.atan2(y, x) - math.atan2(k2, k1)
    return wrap_angle(q1), wrap_angle(q2)


def marker_yaw_error(qx: float, qy: float, qz: float, qw: float) -> float:
    """
    Compute horizontal yaw misalignment between marker normal and camera optical axis.

    In solvePnP camera optical frame (+Z forward, +X right, +Y down), the marker
    +Z axis points out of the marker face. When marker faces the camera head-on,
    marker +Z points along -Z_cam (towards the camera).
    """
    # Rotation matrix column 2 (marker Z-axis in camera frame)
    zx = 2.0 * (qx * qz + qw * qy)
    zz = 1.0 - 2.0 * (qx * qx + qy * qy)
    # Ideal facing direction has zx = 0, zz = -1
    return math.atan2(zx, -zz)


class VisualServoingNode(Node):
    """PBVS + 2-link analytical IK controller for ArUco marker tracking."""

    def __init__(self) -> None:
        super().__init__('visual_servoing_node')

        # Robot kinematic parameters (meters / radians)
        self.l1 = float(self.declare_parameter('l1', 0.143).value)
        self.l2 = float(self.declare_parameter('l2', 0.120).value)
        self.camera_yaw_offset = float(
            self.declare_parameter('camera_yaw_offset', 0.0).value
        )
        self.q1_sign = float(self.declare_parameter('q1_sign', 1.0).value)
        self.q2_sign = float(self.declare_parameter('q2_sign', 1.0).value)

        # Visual servoing control parameters (fast response + calm near target)
        self.target_distance = float(
            self.declare_parameter('target_distance', 0.20).value
        )
        self.kp_dist = float(self.declare_parameter('kp_dist', 1.35).value)
        self.kp_lat = float(self.declare_parameter('kp_lat', 1.45).value)
        self.kp_yaw = float(self.declare_parameter('kp_yaw', 0.0).value)
        self.deadzone_dist = float(
            self.declare_parameter('deadzone_dist', 0.015).value
        )
        self.deadzone_lat = float(
            self.declare_parameter('deadzone_lat', 0.012).value
        )
        self.max_joint_step = float(
            self.declare_parameter('max_joint_step', 0.10).value
        )
        self.max_lead = float(self.declare_parameter('max_lead', 0.24).value)
        self.lpf_alpha = float(self.declare_parameter('lpf_alpha', 0.72).value)
        self.marker_timeout = float(
            self.declare_parameter('marker_timeout', 0.5).value
        )

        # Joint limits: unlocked (-1000 ~ +1000 rad) for continuous unrestricted rotation
        self.q1_min = float(self.declare_parameter('q1_min', -1000.0).value)
        self.q1_max = float(self.declare_parameter('q1_max', 1000.0).value)
        self.q2_min = float(self.declare_parameter('q2_min', -1000.0).value)
        self.q2_max = float(self.declare_parameter('q2_max', 1000.0).value)
        self.max_q1_offset = float(self.declare_parameter('max_q1_offset', 1000.0).value)
        self.max_q2_offset = float(self.declare_parameter('max_q2_offset', 1000.0).value)

        # State variables
        self.q1_init: Optional[float] = None
        self.q2_init: Optional[float] = None
        self.q1_curr: Optional[float] = None
        self.q2_curr: Optional[float] = None
        self.qvel1_curr: float = 0.0
        self.qvel2_curr: float = 0.0
        self.q1_des: Optional[float] = None
        self.q2_des: Optional[float] = None

        self.filtered_x_cam: Optional[float] = None
        self.filtered_z_cam: Optional[float] = None
        self.filtered_yaw_err: float = 0.0
        self.marker_vx: float = 0.0
        self.marker_vz: float = 0.0
        self.prev_raw_x: Optional[float] = None
        self.prev_raw_z: Optional[float] = None
        self.prev_marker_time: Optional[float] = None
        self.last_marker_time: Optional[float] = None
        self.last_elbow_sign: Optional[float] = None
        self.ee_history: deque = deque(maxlen=150)
        self.marker_history: deque = deque(maxlen=150)

        # ROS 2 interfaces
        self.cmd_pub = self.create_publisher(CMD, 'des_value', 10)
        self.viz_pub = self.create_publisher(Marker, 'visual_servoing/marker_viz', 10)
        self.viz_array_pub = self.create_publisher(
            MarkerArray, 'visual_servoing/viz_array', 10
        )
        self.ee_path_pub = self.create_publisher(Path, 'visual_servoing/ee_path', 10)
        self.marker_path_pub = self.create_publisher(
            Path, 'visual_servoing/marker_path', 10
        )
        self.state_sub = self.create_subscription(
            XYpos, 'robot_state', self.robot_state_callback, 10
        )
        self.pose_sub = self.create_subscription(
            Pose, '/aruco/pose', self.aruco_pose_callback, 10
        )

        # 20 Hz control loop
        self.control_timer = self.create_timer(0.05, self.control_step)
        self.get_logger().info(
            f'VisualServoingNode started (L1={self.l1:.3f}m, L2={self.l2:.3f}m, '
            f'd_des={self.target_distance:.3f}m)'
        )

    def robot_state_callback(self, msg: XYpos) -> None:
        """Update current joint feedback and initialize desired angles once."""
        q1 = float(msg.qpos1)
        q2 = float(msg.qpos2)
        if not (math.isfinite(q1) and math.isfinite(q2)):
            return
        if abs(q1) > 20.0 or abs(q2) > 20.0:
            self.get_logger().warning(
                f'Ignoring corrupted robot_state: q1={q1}, q2={q2}',
                throttle_duration_sec=2.0,
            )
            return

        if self.q1_curr is not None:
            if abs(q1 - self.q1_curr) > 3.0:
                self.get_logger().info(
                    f'Unwrapping q1 across +-180 deg boundary: '
                    f'{self.q1_curr:+.3f} -> {nearest_angle(q1, self.q1_curr):+.3f} rad'
                )
            q1 = nearest_angle(q1, self.q1_curr)
        if self.q2_curr is not None:
            q2 = nearest_angle(q2, self.q2_curr)

        self.q1_curr = q1
        self.q2_curr = q2
        self.qvel1_curr = float(msg.qvel1)
        self.qvel2_curr = float(msg.qvel2)
        self.get_logger().info(
            f'Link1(q1): {q1:+.3f} rad ({math.degrees(q1):+.1f} deg, vel={self.qvel1_curr:+.2f}) | '
            f'Link2(q2): {q2:+.3f} rad ({math.degrees(q2):+.1f} deg, vel={self.qvel2_curr:+.2f})',
            throttle_duration_sec=0.5,
        )
        if self.q1_des is None or self.q2_des is None:
            self.q1_init = self.q1_curr
            self.q2_init = self.q2_curr
            self.q1_des = self.q1_curr
            self.q2_des = self.q2_curr
            # Dynamically bound safe range around initial home pose
            self.q1_min = max(self.q1_min, self.q1_init - self.max_q1_offset)
            self.q1_max = min(self.q1_max, self.q1_init + self.max_q1_offset)
            if self.q2_init < 0.0:
                # If robot starts with negative elbow angle, keep symmetric negative bounds
                self.q2_min = max(-2.55, self.q2_init - self.max_q2_offset)
                self.q2_max = min(-0.20, self.q2_init + self.max_q2_offset)
            else:
                self.q2_min = max(self.q2_min, self.q2_init - self.max_q2_offset)
                self.q2_max = min(self.q2_max, self.q2_init + self.max_q2_offset)
            self.get_logger().info(
                f'Initialized from robot_state: q1={self.q1_curr:.3f} '
                f'[{self.q1_min:.2f}, {self.q1_max:.2f}], '
                f'q2={self.q2_curr:.3f} [{self.q2_min:.2f}, {self.q2_max:.2f}]'
            )

    def aruco_pose_callback(self, msg: Pose) -> None:
        """Filter incoming ArUco marker pose in camera optical frame."""
        x_cam = float(msg.position.x)
        z_cam = float(msg.position.z)
        if not (math.isfinite(x_cam) and math.isfinite(z_cam)) or z_cam <= 0.02:
            return

        yaw_err = marker_yaw_error(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )

        now_t = time.monotonic()
        if (
            self.prev_raw_x is not None
            and self.prev_raw_z is not None
            and self.prev_marker_time is not None
        ):
            dt = now_t - self.prev_marker_time
            if dt > 0.005:
                self.marker_vx = (x_cam - self.prev_raw_x) / dt
                self.marker_vz = (z_cam - self.prev_raw_z) / dt
        self.prev_raw_x = x_cam
        self.prev_raw_z = z_cam
        self.prev_marker_time = now_t

        alpha = self.lpf_alpha
        if self.filtered_x_cam is None or self.filtered_z_cam is None:
            self.filtered_x_cam = x_cam
            self.filtered_z_cam = z_cam
            self.filtered_yaw_err = yaw_err
        else:
            self.filtered_x_cam = alpha * x_cam + (1.0 - alpha) * self.filtered_x_cam
            self.filtered_z_cam = alpha * z_cam + (1.0 - alpha) * self.filtered_z_cam
            self.filtered_yaw_err = (
                alpha * yaw_err + (1.0 - alpha) * self.filtered_yaw_err
            )

        self.last_marker_time = now_t

    def compute_target_joints(self) -> Optional[Tuple[float, float]]:
        """
        Compute bounded desired joint angles (q1_ik, q2_ik) via 2-link planar IK.

        Both joint1 and joint2 rotate around vertical +Z axes (planar SCARA arm).
        """
        if (
            self.q1_curr is None
            or self.q2_curr is None
            or self.filtered_x_cam is None
            or self.filtered_z_cam is None
            or self.last_marker_time is None
        ):
            return None

        if time.monotonic() - self.last_marker_time > self.marker_timeout:
            return None

        err_dist = self.filtered_z_cam - self.target_distance
        err_lat = self.filtered_x_cam

        if abs(err_dist) < self.deadzone_dist:
            err_dist = 0.0
        else:
            err_dist -= math.copysign(self.deadzone_dist, err_dist)

        if abs(err_lat) < self.deadzone_lat:
            err_lat = 0.0
        else:
            err_lat -= math.copysign(self.deadzone_lat, err_lat)

        # Adaptive damping near target (0.55x when error < 5cm, 1.0x for larger motion)
        err_mag = math.hypot(err_dist, err_lat)
        gain_scale = clamp(0.55 + 0.45 * (err_mag / 0.05), 0.55, 1.0)

        # End-effector frame displacement (+X forward along camera axis, +Y left)
        dx_ee = gain_scale * self.kp_dist * err_dist
        dy_ee = -gain_scale * self.kp_lat * err_lat

        x_ee, y_ee, theta_ee = forward_kinematics(
            self.q1_curr, self.q2_curr, self.l1, self.l2
        )
        theta_cam = theta_ee + self.camera_yaw_offset

        dx_base = math.cos(theta_cam) * dx_ee - math.sin(theta_cam) * dy_ee
        dy_base = math.sin(theta_cam) * dx_ee + math.cos(theta_cam) * dy_ee

        x_target = x_ee + dx_base
        y_target = y_ee + dy_base

        # Evaluate both elbow configurations; prefer current side unless q1 hits limit
        pref_sign = 1.0 if self.q2_curr >= 0.0 else -1.0
        candidates = []
        for sign in (pref_sign, -pref_sign):
            q1_c, q2_c = inverse_kinematics(
                x_target, y_target, self.l1, self.l2, elbow_sign=sign
            )
            q1_c = nearest_angle(q1_c, self.q1_curr)
            q2_c = nearest_angle(q2_c, self.q2_curr)
            in_bounds = (
                self.q1_min <= q1_c <= self.q1_max
                and self.q2_min <= q2_c <= self.q2_max
            )
            candidates.append((in_bounds, q1_c, q2_c))

        if candidates[0][0] or not candidates[1][0]:
            _, q1_ik, q2_ik = candidates[0]
            chosen_sign = pref_sign
        else:
            _, q1_ik, q2_ik = candidates[1]
            chosen_sign = -pref_sign

        if self.last_elbow_sign is not None and chosen_sign != self.last_elbow_sign:
            self.get_logger().warning(
                f'ELBOW SWITCHED: {self.last_elbow_sign:+.0f} -> {chosen_sign:+.0f}'
            )
        self.last_elbow_sign = chosen_sign

        q1_ik = clamp(q1_ik, self.q1_min, self.q1_max)
        q2_ik = clamp(q2_ik, self.q2_min, self.q2_max)
        return q1_ik, q2_ik

    def publish_marker_viz(self, x_des: float, y_des: float) -> None:
        """Publish rich 3D visual servoing telemetry (markers, laser, paths) for RViz."""
        now = self.get_clock().now().to_msg()
        arr = MarkerArray()

        # 0. Desired end-effector sphere
        ee_sphere = Marker()
        ee_sphere.header.frame_id = 'base_link'
        ee_sphere.header.stamp = now
        ee_sphere.ns = 'visual_servoing'
        ee_sphere.id = 0
        ee_sphere.type = Marker.SPHERE
        ee_sphere.action = Marker.ADD
        ee_sphere.pose.position.x = x_des
        ee_sphere.pose.position.y = y_des
        ee_sphere.pose.position.z = 0.18
        ee_sphere.pose.orientation.w = 1.0
        ee_sphere.scale.x = 0.025
        ee_sphere.scale.y = 0.025
        ee_sphere.scale.z = 0.025
        ee_sphere.color.a = 0.9
        ee_sphere.color.r = 0.2
        ee_sphere.color.g = 0.6
        ee_sphere.color.b = 1.0
        arr.markers.append(ee_sphere)
        self.viz_pub.publish(ee_sphere)

        if (
            self.q1_curr is not None
            and self.q2_curr is not None
            and self.filtered_x_cam is not None
            and self.filtered_z_cam is not None
        ):
            x_ee, y_ee, theta_ee = forward_kinematics(
                self.q1_curr, self.q2_curr, self.l1, self.l2
            )
            theta_cam = theta_ee + self.camera_yaw_offset
            # Marker position in base_link frame (+Z_cam forward, -X_cam left)
            xm = x_ee + math.cos(theta_cam) * self.filtered_z_cam + math.sin(
                theta_cam
            ) * self.filtered_x_cam
            ym = y_ee + math.sin(theta_cam) * self.filtered_z_cam - math.cos(
                theta_cam
            ) * self.filtered_x_cam

            locked = (
                abs(self.filtered_z_cam - self.target_distance) < 0.02
                and abs(self.filtered_x_cam) < 0.015
            )

            # 1. Observed ArUco marker 3D box (6cm x 6cm)
            aruco_box = Marker()
            aruco_box.header.frame_id = 'base_link'
            aruco_box.header.stamp = now
            aruco_box.ns = 'visual_servoing'
            aruco_box.id = 1
            aruco_box.type = Marker.CUBE
            aruco_box.action = Marker.ADD
            aruco_box.pose.position.x = xm
            aruco_box.pose.position.y = ym
            aruco_box.pose.position.z = 0.18
            aruco_box.pose.orientation.z = math.sin(theta_cam * 0.5)
            aruco_box.pose.orientation.w = math.cos(theta_cam * 0.5)
            aruco_box.scale.x = 0.006
            aruco_box.scale.y = 0.06
            aruco_box.scale.z = 0.06
            aruco_box.color.a = 0.95
            aruco_box.color.r = 0.1 if locked else 1.0
            aruco_box.color.g = 0.95 if locked else 0.6
            aruco_box.color.b = 0.3 if locked else 0.1
            arr.markers.append(aruco_box)

            # 2. Sight laser line from camera tip to ArUco marker
            ray = Marker()
            ray.header.frame_id = 'base_link'
            ray.header.stamp = now
            ray.ns = 'visual_servoing'
            ray.id = 2
            ray.type = Marker.LINE_LIST
            ray.action = Marker.ADD
            ray.scale.x = 0.005
            ray.color.a = 0.9
            ray.color.r = 0.1 if locked else 1.0
            ray.color.g = 0.95 if locked else 0.4
            ray.color.b = 0.3 if locked else 0.1
            ray.points = [
                Point(x=x_ee, y=y_ee, z=0.18),
                Point(x=xm, y=ym, z=0.18),
            ]
            arr.markers.append(ray)

            # 3. 3D floating telemetry text above robot
            txt = Marker()
            txt.header.frame_id = 'base_link'
            txt.header.stamp = now
            txt.ns = 'visual_servoing'
            txt.id = 3
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = x_ee
            txt.pose.position.y = y_ee
            txt.pose.position.z = 0.28
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.03
            txt.color.a = 1.0
            txt.color.r = 0.2 if locked else 1.0
            txt.color.g = 1.0 if locked else 0.85
            txt.color.b = 0.4 if locked else 0.2
            state_lbl = 'LOCKED' if locked else 'TRACKING'
            txt.text = (
                f'{state_lbl} | Z:{self.filtered_z_cam:.2f}m '
                f'| X:{self.filtered_x_cam:+.2f}m'
            )
            arr.markers.append(txt)

            # Update & publish EE and Marker Path trajectories
            self._append_and_publish_path(
                self.ee_history, self.ee_path_pub, x_ee, y_ee, now
            )
            self._append_and_publish_path(
                self.marker_history, self.marker_path_pub, xm, ym, now
            )

        self.viz_array_pub.publish(arr)

    def _append_and_publish_path(
        self, history: deque, publisher, x: float, y: float, stamp
    ) -> None:
        """Append 2D point to trajectory deque and publish nav_msgs/Path."""
        ps = PoseStamped()
        ps.header.frame_id = 'base_link'
        ps.header.stamp = stamp
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.position.z = 0.18
        ps.pose.orientation.w = 1.0
        history.append(ps)

        path = Path()
        path.header.frame_id = 'base_link'
        path.header.stamp = stamp
        path.poses = list(history)
        publisher.publish(path)

    def control_step(self) -> None:
        """Periodic control loop publishing smoothed joint targets."""
        if self.q1_des is None or self.q2_des is None:
            return

        target = self.compute_target_joints()
        if target is None:
            return

        q1_ik, q2_ik = target
        dq1 = clamp(q1_ik - self.q1_des, -self.max_joint_step, self.max_joint_step)
        dq2 = clamp(q2_ik - self.q2_des, -self.max_joint_step, self.max_joint_step)

        q1_next = self.q1_des + dq1
        q2_next = self.q2_des + dq2

        # Prevent desired target from running too far ahead of actual robot feedback
        if self.q1_curr is not None and self.q2_curr is not None:
            q1_next = clamp(
                q1_next, self.q1_curr - self.max_lead, self.q1_curr + self.max_lead
            )
            q2_next = clamp(
                q2_next, self.q2_curr - self.max_lead, self.q2_curr + self.max_lead
            )

        self.q1_des = clamp(q1_next, self.q1_min, self.q1_max)
        self.q2_des = clamp(q2_next, self.q2_min, self.q2_max)

        x_des, y_des, _ = forward_kinematics(
            self.q1_des, self.q2_des, self.l1, self.l2
        )

        cmd_msg = CMD()
        cmd_msg.xdes = x_des
        cmd_msg.ydes = y_des
        cmd_msg.q1des = self.q1_des
        cmd_msg.q2des = self.q2_des
        self.cmd_pub.publish(cmd_msg)

        self.get_logger().info(
            f'MARKER(x={self.filtered_x_cam:+.3f}, z={self.filtered_z_cam:.3f}, '
            f'vx={self.marker_vx:+.2f}, vz={self.marker_vz:+.2f}) | '
            f'IK({q1_ik:+.2f},{q2_ik:+.2f}) -> DES({self.q1_des:+.2f},{self.q2_des:+.2f})',
            throttle_duration_sec=0.3,
        )

        self.publish_marker_viz(x_des, y_des)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisualServoingNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
