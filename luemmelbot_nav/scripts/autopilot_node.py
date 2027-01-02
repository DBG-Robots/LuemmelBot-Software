#!/usr/bin/env python3
"""Fährt die gewählte Bahn von einem Ende zum anderen.

Die Lage kommt aus der SLAM-Karte (TF map -> base_link). Wie beim echten Lauf ist nur bekannt, wo der Roboter
hingestellt wurde: die erste SLAM-Lage wird auf die Startlage der Bahn gelegt.
    ros2 service call /autopilot/start std_srvs/srv/Trigger
    ros2 service call /autopilot/stop std_srvs/srv/Trigger
"""
import json, math, threading

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

import planer


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Autopilot(Node):
    def __init__(self):
        super().__init__('autopilot')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.course, self.lane = planer.build(p('course', 'k_rails'), p('setting', ''), p('seed', 1))
        planer.V, planer.W = p('v', .18), p('w', .9)
        spawn = self.course.spawn
        self.start_pose = p('start_x', spawn['x']), p('start_y', spawn['y']), p('start_yaw', spawn['yaw'])
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.offset, self.pose, self.driver, self.planning, self.state = None, None, None, False, 'wartet auf SLAM'
        self.policies = {}
        self.cmd = self.create_publisher(Twist, p('cmd_topic', '/cmd_vel'), 5)
        self.pose_pub = self.create_publisher(PoseStamped, '~/pose', 5)
        self.path_pub = self.create_publisher(Path, '~/path', 2)
        self.status_pub = self.create_publisher(String, '~/status', 5)
        self.create_service(Trigger, '~/start', self.on_start)
        self.create_service(Trigger, '~/stop', self.on_stop)
        self.create_timer(.02, self.step)
        self.create_timer(.2, self.report)

    def locate(self):
        try:
            m = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
        except TransformException:
            return None
        x, y, yaw = m.translation.x, m.translation.y, yaw_of(m.rotation)
        if self.offset is None:
            turn = self.start_pose[2] - yaw
            c, s = math.cos(turn), math.sin(turn)
            self.offset = self.start_pose[0] - c * x + s * y, self.start_pose[1] - s * x - c * y, turn
            self.state = 'bereit'
        ox, oy, turn = self.offset
        c, s = math.cos(turn), math.sin(turn)
        return ox + c * x - s * y, oy + s * x + c * y, 0.0, planer.norm(yaw + turn)

    def on_start(self, request, response):
        if not self.pose or self.planning:
            response.success, response.message = False, self.state
            return response
        ends = planer.ends(self.course, self.lane)
        goal = max((0, 1), key=lambda i: math.dist(ends[i][:2], self.pose[:2]))

        def run():
            if goal not in self.policies:
                self.state = 'Weg wird berechnet'
                self.policies[goal] = planer.plan(self.course, self.lane, goal)
            self.driver, self.state, self.planning = planer.Driver(self.policies[goal], False), 'fährt', False

        self.planning = True
        threading.Thread(target=run, daemon=True).start()
        response.success, response.message = True, 'Start'
        return response

    def on_stop(self, request, response):
        if self.driver:
            self.driver, self.state = None, 'angehalten'
            self.cmd.publish(Twist())
        response.success = True
        return response

    def step(self):
        self.pose = self.locate() or self.pose
        if not self.driver or not self.pose:
            return
        msg = Twist()
        v, w = self.driver.step(self.get_clock().now().nanoseconds * 1e-9, self.pose)
        msg.linear.x, msg.angular.z = float(v), float(w)
        if self.driver.rest < .02:
            self.driver, self.state, msg = None, 'am Ziel', Twist()
        elif self.driver.failed:
            self.driver, self.state, msg = None, 'hängt fest, angehalten', Twist()
        self.cmd.publish(msg)

    def report(self):
        driver = self.driver
        self.status_pub.publish(String(data=json.dumps(dict(
            state=self.state, rest=round(driver.rest, 2) if driver else 0, retries=driver.retries if driver else 0))))
        if not self.pose:
            return
        pose = PoseStamped()
        pose.header.frame_id, pose.header.stamp = 'bahn', self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = self.pose[0], self.pose[1]
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(self.pose[3] / 2), math.cos(self.pose[3] / 2)
        self.pose_pub.publish(pose)
        if driver:
            path = Path(header=pose.header)
            for x, y in driver.path((self.pose[0], self.pose[1], self.pose[3]))[::3]:
                point = PoseStamped()
                point.pose.position.x, point.pose.position.y = float(x), float(y)
                path.poses.append(point)
            self.path_pub.publish(path)


def main():
    rclpy.init()
    node = Autopilot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    if rclpy.ok():
        node.cmd.publish(Twist())
        rclpy.shutdown()


if __name__ == '__main__':
    main()
