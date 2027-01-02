#!/usr/bin/env python3
"""Höhenkarte aus dem LiDAR: je 2-cm-Zelle der Mittelwert aller Treffer, damit sich das Rauschen herausmittelt und
K-Rails, Rampen und Boden sich unterscheiden.

/bahn_cloud + /imu + TF map -> base_link  ->  /hoehenkarte (PointCloud2, z = Höhe über dem Boden am Start)
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from wall_scan import rotation, roll_pitch

CELL, SIZE = .02, 1024          # 20 m, Start in der Mitte
MIN_HITS = 5


class HeightMap(Node):
    def __init__(self):
        super().__init__('hoehenkarte')
        mount = self.declare_parameter('mount', [0.0] * 6).value
        self.offset, self.turn = np.array(mount[:3]), rotation(*mount[3:])
        self.sum, self.hits = np.zeros(SIZE * SIZE), np.zeros(SIZE * SIZE)
        self.floor = None           # Boden in Achsen von base_link beim Start
        self.level = np.eye(3)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pub = self.create_publisher(PointCloud2, 'hoehenkarte', 1)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, 'bahn_cloud', self.on_cloud, qos_profile_sensor_data)
        self.create_timer(1.0, self.publish)

    def on_imu(self, msg):
        self.level = rotation(*roll_pitch(msg.orientation), 0.0)

    def on_cloud(self, msg):
        try:
            m = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
        except TransformException:
            return
        raw = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True).astype(np.float64)
        raw = raw[np.isfinite(raw).all(axis=1)]
        pts = (raw @ self.turn.T + self.offset) @ self.level.T
        r = np.hypot(pts[:, 0], pts[:, 1])
        pts = pts[(r > .3) & (r < 2.0)]      # näher sieht er sich selbst, weiter weg wird die Höhe ungenau
        if len(pts) < 100:
            return
        if self.floor is None:
            low = pts[pts[:, 2] < 0.0, 2]
            if len(low) < 100:
                return
            self.floor = np.median(low)
        q = m.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        pts = pts @ rotation(0.0, 0.0, yaw).T + [m.translation.x, m.translation.y, -self.floor]
        i = np.floor(pts[:, :2] / CELL).astype(int) + SIZE // 2
        keep = ((i >= 0) & (i < SIZE)).all(axis=1)
        cell, z = i[keep, 0] * SIZE + i[keep, 1], pts[keep, 2]
        # wie hoch der Roboter gerade steht, sagt ihm die Lage nicht: an schon bekannten Zellen ablesen
        known = self.hits[cell] >= MIN_HITS
        if known.sum() > 200:
            z = z - np.median(z[known] - self.sum[cell[known]] / self.hits[cell[known]])
        np.add.at(self.sum, cell, z)
        np.add.at(self.hits, cell, 1)

    def publish(self):
        cell = np.flatnonzero(self.hits >= MIN_HITS)
        xy = (np.stack([cell // SIZE, cell % SIZE], axis=1) - SIZE // 2 + .5) * CELL
        points = np.column_stack([xy, self.sum[cell] / self.hits[cell]]).astype(np.float32)
        header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        self.pub.publish(point_cloud2.create_cloud_xyz32(header, points))


def main():
    rclpy.init()
    try:
        rclpy.spin(HeightMap())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
