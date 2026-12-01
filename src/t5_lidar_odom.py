"""Go1 T5 translation from reference scans, using IMU yaw from the T4 node."""

from collections import deque
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import rclpy
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from odom_node import OdomNode, R2, make_scan, wrap


REFERENCE_AGE = 0.31  # seconds
REFERENCE_TIMEOUT = 0.43  # seconds
VELOCITY_WINDOW = 0.20  # seconds


def point_line_translation(curr, prev_pts, prev_normals, yaw_delta,
                           iterations=6, max_pair_dist=0.35,
                           residual_floor=0.025, max_sensor_step=0.10):
    """
    With yaw delta fixed from IMU, estimate translation t such that
    prev ~= R(yaw_delta) curr + t, using robust point-to-line residuals.
    """
    if len(curr) < 60 or len(prev_pts) < 60:
        return None
    valid_norm = np.isfinite(prev_normals[:, 0])
    target_pts = prev_pts[valid_norm]
    target_normals = prev_normals[valid_norm]
    if len(target_pts) < 50:
        return None
    tree = cKDTree(target_pts)
    rotated = curr @ R2(yaw_delta).T
    t = np.zeros(2, dtype=np.float64)
    for _ in range(iterations):
        moved = rotated + t
        d, ix = tree.query(moved, k=1)
        keep = (d < max_pair_dist)
        if keep.sum() < 50:
            return None
        A = moved[keep]
        B = target_pts[ix[keep]]
        N = target_normals[ix[keep]]
        # Point-to-line residual: n dot (A + dt - B) = 0.
        residual = np.sum(N * (B - A), axis=1)
        # Reject residual outliers robustly.
        med = np.median(residual)
        mad = np.median(np.abs(residual - med)) + 1e-6
        robust = np.abs(residual - med) < max(residual_floor, 2.5 * 1.4826 * mad)
        A_mat = N[robust]
        b_vec = residual[robust]
        if len(b_vec) < 40:
            return None
        # Weighted least squares; downweight residuals beyond Huber threshold.
        weights = np.ones_like(b_vec)
        huber = 0.04
        large = np.abs(b_vec) > huber
        weights[large] = huber / np.abs(b_vec[large])
        Aw = A_mat * weights[:, None]
        H = A_mat.T @ Aw
        g = A_mat.T @ (weights * b_vec)
        if np.linalg.cond(H) > 1e4:
            return None  # geometry doesn't constrain both translation axes
        dt = np.linalg.solve(H, g)
        t += dt
        if np.linalg.norm(dt) < 0.0015:
            break
    # Validate on final nearest-neighbour pairs and physical plausibility.
    moved = rotated + t
    d, ix = tree.query(moved, k=1)
    inliers = d < 0.22
    if inliers.sum() < 50:
        return None
    median_dist = float(np.median(d[inliers]))
    # A Go1 commanded at 0.2 m/s and scan period ~0.067 s should move
    # ~1.3 cm between scans; permit larger motion for dynamics but reject jumps.
    if median_dist > 0.10 or np.linalg.norm(t) > max_sensor_step:
        return None
    # Check translation solution observability: both directions must be constrained.
    eig = np.linalg.eigvalsh(H)
    if eig[0] <= 1e-8 or eig[1] / eig[0] > 1e4:
        return None
    return t, median_dist, int(inliers.sum())


def mask_body(scan, lidar_offset_x):
    ranges = np.asarray(scan.ranges, dtype=np.float64)
    angles = scan.angle_min + scan.angle_increment * np.arange(ranges.size)
    finite_ranges = np.where(np.isfinite(ranges), ranges, 0.0)
    body_x = lidar_offset_x + finite_ranges * np.cos(angles)
    body_y = finite_ranges * np.sin(angles)
    # Short returns within the Go1 envelope move with the robot instead of the scene.
    body = (body_x >= -0.43) & (body_x <= 0.38) & (np.abs(body_y) <= 0.22)
    return SimpleNamespace(
        ranges=np.where(body, np.inf, ranges), angle_min=scan.angle_min,
        angle_increment=scan.angle_increment, range_min=scan.range_min,
        range_max=scan.range_max,
    )


class T5LidarOdometry(OdomNode):
    def __init__(self):
        super().__init__()
        self.reference = None
        self.last_scan_stamp = None
        self.pose_samples = deque()
        self.get_logger().info('T5 LiDAR odometry with reference scans and body-return mask')

    def scan_cb(self, scan):
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if self.imu_yaw0 is None or (self.last_scan_stamp is not None and stamp <= self.last_scan_stamp):
            return
        self.last_scan_stamp = stamp
        points, normals = make_scan(mask_body(scan, self.lidar_lever[0]))
        if len(points) < 60:
            return

        def set_reference():
            self.reference = (stamp, self.yaw, points, normals, np.array([self.x, self.y]))

        if self.reference is None or stamp - self.reference[0] > REFERENCE_TIMEOUT:
            set_reference()
            self.pose_samples.clear()
            self.vx = self.vy = 0.0
            return

        ref_stamp, ref_yaw, ref_points, ref_normals, ref_position = self.reference
        dyaw = wrap(self.yaw - ref_yaw)
        result = point_line_translation(points, ref_points, ref_normals, dyaw,
                                        residual_floor=0.06, max_sensor_step=0.18)
        if result is None:
            self.get_logger().warn('T5 scan match rejected; holding translation', throttle_duration_sec=1.0)
            return

        sensor_translation, error, inliers = result
        body_translation = sensor_translation - (R2(dyaw) @ self.lidar_lever - self.lidar_lever)
        if np.linalg.norm(body_translation) > self.max_step:
            return
        position = ref_position + R2(ref_yaw) @ body_translation
        self.x, self.y = map(float, position)
        self.pose_samples.append((stamp, position))
        while len(self.pose_samples) > 1 and stamp - self.pose_samples[1][0] >= VELOCITY_WINDOW:
            self.pose_samples.popleft()
        first_stamp, first_position = self.pose_samples[0]
        if stamp - first_stamp >= VELOCITY_WINDOW:
            speed = R2(-self.yaw) @ ((position - first_position) / (stamp - first_stamp))
            self.vx, self.vy = map(float, speed)
        if stamp - ref_stamp >= REFERENCE_AGE:
            set_reference()
        self.get_logger().info(f'T5 pose x={self.x:.3f} y={self.y:.3f} '
                               f'pt-line err={error:.3f} inliers={inliers}',
                               throttle_duration_sec=1.0)

    def publish_timer(self):
        now = self.get_clock().now()
        if (not self.pose_samples or
                now.nanoseconds * 1e-9 - self.pose_samples[-1][0] > REFERENCE_TIMEOUT):
            self.vx = self.vy = 0.0
        self.publish(now.to_msg())


def main():
    rclpy.init()
    node = T5LidarOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
