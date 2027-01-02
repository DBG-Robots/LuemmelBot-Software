#!/usr/bin/env python3
"""Wall-only, tilt-compensated 2D scan from the 3D LiDAR cloud, for scan-matching odometry in the lanes.

Only the lowest, near-horizontal rings of the Mid-360S ever hit anything in a lane, and most of what they hit is
floor. Floor gives ICP no in-plane constraint, so it can't say how far the robot moved. This keeps the points in a
height band around the sensor plane (the lane walls) and bins them by azimuth into a LaserScan, nearest return wins.
  - The cloud is first turned into the axes of the chassis (`mount`, the LiDAR's pose in base_link), because the LiDAR is
    tilted or upside down. The band follows the chassis, so it stays right on the 15 deg lane.
  - Course only: with lateral_gate > 0 only points within that distance of the robot's axis are kept, and returns beyond
    max_range are dropped, so scenery outside the lane (seen over the 20 cm walls) cannot pull the scan matcher.
  - Tilt compensation: the IMU orientation is compared with its own slow average (tilt_tau). The deviation, which is the
    robot rocking or tipping, is rotated out of the points, so a tip does not turn the lane walls into a yaw shift.
    A steady slope is the baseline and is left alone: the lane is chassis-aligned, and levelling it would turn the
    rising ramp floor into a phantom wall.
  - Guard: past tilt_guard_deg of deviation the scan is withheld, because it no longer describes the lane.
/lidar/points (PointCloud2) + /imu  ->  /wall_scan (LaserScan in base_link), /bahn_cloud (the cloud for the map)

The cloud for the map is cut to what can belong to a course: nothing above the walls (ceiling, people filming from above) and
nothing far away. With a course area (`area` in course coordinates, `start` where the robot set off, both from the course
file) everything outside that rectangle is dropped from the scan and the cloud, such as spectators next to the course.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener


def roll_pitch(q):
    """Roll and pitch (rad) of the body, yaw removed. Pitch is positive nose down, as in ROS."""
    x, y, z, w = q.x, q.y, q.z, q.w
    r20 = 2 * (x * z - w * y)
    r21 = 2 * (y * z + w * x)
    r22 = 1 - 2 * (x * x + y * y)
    return math.atan2(r21, r22), -math.asin(max(-1.0, min(1.0, r20)))


def rotation(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class WallScan(Node):
    def __init__(self):
        super().__init__('wall_scan')
        mount = self.declare_parameter('mount', [0.0] * 6).value        # x y z roll pitch yaw of the LiDAR in base_link
        self.offset, self.turn = np.array(mount[:3]), rotation(*mount[3:])
        self.z_min = self.declare_parameter('z_min', -0.12).value      # m from the LiDAR, upwards: above the floor returns
        self.z_max = self.declare_parameter('z_max', 0.05).value       # m
        self.range_min = self.declare_parameter('range_min', 0.2).value
        self.range_max = self.declare_parameter('range_max', 12.0).value
        self.lateral_gate = self.declare_parameter('lateral_gate', 0.0).value   # m, 0 = off
        self.bins = int(self.declare_parameter('bins', 720).value)
        self.tilt_compensation = self.declare_parameter('tilt_compensation', True).value
        self.tilt_tau = self.declare_parameter('tilt_tau', 3.0).value           # s, the slow baseline
        self.tilt_guard = math.radians(self.declare_parameter('tilt_guard_deg', 10.0).value)
        self.add_on_set_parameters_callback(self.on_parameters)   # every parameter can be changed while running
        self.rp = None            # latest roll, pitch
        self.base = None          # their slow average
        self.t_imu = None
        self.top = self.declare_parameter('map_z_max', 0.55).value     # m above base_link, the walls end at 0.6 above the floor
        self.far = self.declare_parameter('map_range', 4.0).value
        self.area = self.declare_parameter('area', [0.0] * 4).value             # x0 y0 x1 y1, all 0 = off
        self.start = self.declare_parameter('start', [0.0] * 3).value           # x y yaw of the robot when SLAM started
        if any(self.area):
            self.tf = Buffer()
            TransformListener(self.tf, self)
        self.pub = self.create_publisher(LaserScan, 'wall_scan', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, 'bahn_cloud', qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, 'lidar/points', self.on_cloud, qos_profile_sensor_data)

    def on_parameters(self, params):
        for p in params:
            if p.name == 'tilt_guard_deg':
                self.tilt_guard = math.radians(p.value)
            elif p.name in ('z_min', 'z_max', 'range_min', 'range_max', 'lateral_gate', 'tilt_compensation', 'tilt_tau'):
                setattr(self, p.name, p.value)
        return SetParametersResult(successful=True)

    def on_imu(self, msg):
        rp = np.array(roll_pitch(msg.orientation))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.base is None:
            self.base = rp.copy()
        else:
            a = 1.0 - math.exp(-max(t - self.t_imu, 0.0) / max(self.tilt_tau, 1e-3))
            self.base += a * (rp - self.base)
        self.rp, self.t_imu = rp, t

    def inside(self, pts):
        """Which points (axes of base_link, from the LiDAR) lie inside the course area."""
        if not any(self.area):
            return np.ones(len(pts), bool)
        try:
            m = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
            x, y, q = m.translation.x, m.translation.y, m.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        except TransformException:      # SLAM not up yet, the robot still stands at the start
            x, y, yaw = 0.0, 0.0, 0.0
        sx, sy, syaw = self.start
        c, s = math.cos(syaw), math.sin(syaw)
        xy = (pts[:, :2] + self.offset[:2]) @ rotation(0, 0, yaw + syaw)[:2, :2].T + [sx + c * x - s * y, sy + s * x + c * y]
        return ((xy >= self.area[:2]) & (xy <= self.area[2:])).all(axis=1)

    def on_cloud(self, msg):
        raw = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        raw = raw[np.isfinite(raw).all(axis=1)]
        pts = raw.astype(np.float64) @ self.turn.T
        # für die Karte ganz waagrecht gedreht: SLAM rechnet in der Ebene und kennt die Neigung nicht, ohne das wäre auf
        # einer K-Rail oder Rampe der ferne Boden ein paar Zentimeter zu hoch und damit ein Hindernis
        level = rotation(*self.rp, 0.0) if self.rp is not None else np.eye(3)
        flat = (pts + self.offset) @ level.T - self.offset
        near = np.hypot(flat[:, 0] + self.offset[0], flat[:, 1] + self.offset[1]) <= self.far
        keep = (flat[:, 2] + self.offset[2] <= self.top) & near & self.inside(flat)
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(msg.header, flat[keep] @ self.turn))
        if self.tilt_compensation and self.rp is not None:
            droll, dpitch = self.rp - self.base
            if max(abs(droll), abs(dpitch)) > self.tilt_guard:
                self.get_logger().warn(f'tipped {math.degrees(droll):.1f}/{math.degrees(dpitch):.1f} deg off its '
                                       f'slope: scan withheld', throttle_duration_sec=2.0)
                return
            pts = pts @ rotation(droll, dpitch, 0.0).T
        pts = pts[(pts[:, 2] >= self.z_min) & (pts[:, 2] <= self.z_max)]
        pts = pts[self.inside(pts)] + self.offset * [1, 1, 0]
        r = np.hypot(pts[:, 0], pts[:, 1])
        keep = (r >= self.range_min) & (r <= self.range_max)
        if self.lateral_gate > 0.0:
            keep &= np.abs(pts[:, 1]) <= self.lateral_gate
        pts, r = pts[keep], r[keep]
        inc = 2.0 * np.pi / self.bins
        idx = np.minimum(((np.arctan2(pts[:, 1], pts[:, 0]) + np.pi) / inc).astype(int), self.bins - 1)
        ranges = np.full(self.bins, np.inf)
        np.minimum.at(ranges, idx, r)
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = msg.header.stamp, 'base_link'
        scan.angle_min, scan.angle_max, scan.angle_increment = -np.pi, np.pi - inc, inc
        scan.range_min, scan.range_max = float(self.range_min), float(self.range_max)
        scan.scan_time, scan.time_increment = 0.1, 0.0
        scan.ranges = ranges.astype(np.float32).tolist()
        self.pub.publish(scan)


def main():
    rclpy.init()
    try:
        rclpy.spin(WallScan())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
