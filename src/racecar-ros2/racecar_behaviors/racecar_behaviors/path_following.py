#!/usr/bin/env python

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path
from tf2_ros import Buffer, TransformListener
from racecar_behaviors.behavior_utils import angle_normalise, limiter, position_robot, espace_devant_derriere


class PathFollowing(Node):
    def __init__(self):
        super().__init__('path_following')
        self.max_speed = 1.0
        self.max_steering = 0.52
        self.L = 0.325
        self.distance_visee = 0.8
        self.chemin = []
        self.recule = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)
        self.create_subscription(Path, 'plan', self.plan_callback, 1)

    def plan_callback(self, msg):
        self.chemin = []
        for pose in msg.poses:
            self.chemin.append((pose.pose.position.x, pose.pose.position.y))

    def point_vise(self, x, y):
        plus_proche = 0
        distance_min = math.inf
        for k in range(len(self.chemin)):
            d = math.hypot(self.chemin[k][0] - x, self.chemin[k][1] - y)
            if d < distance_min:
                distance_min = d
                plus_proche = k

        k = plus_proche
        while k < len(self.chemin) - 1:
            d = math.hypot(self.chemin[k][0] - x, self.chemin[k][1] - y)
            if d >= self.distance_visee:
                break
            k = k + 1
        return self.chemin[k]

    def espace_vers(self, msg, direction):
        devant = 99.0
        for k in range(len(msg.ranges)):
            d = msg.ranges[k]
            if math.isinf(d) or math.isnan(d) or d < msg.range_min:
                continue
            angle = msg.angle_min + k * msg.angle_increment + math.pi - direction
            x = d * math.cos(angle)
            y = d * math.sin(angle)
            if x > 0 and abs(y) < 0.2 and x < devant:
                devant = x
        return devant

    def scan_callback(self, msg):
        twist = Twist()
        robot = position_robot(self.tf_buffer)
        if robot is None or len(self.chemin) < 2:
            self.cmd_vel_pub.publish(twist)
            return
        x, y, cap = robot

        px, py = self.point_vise(x, y)
        angle = angle_normalise(math.atan2(py - y, px - x) - cap)
        d = math.hypot(px - x, py - y)
        if d < 0.3:
            d = 0.3
        braquage = math.atan(2 * self.L * math.sin(angle) / d)
        braquage = limiter(braquage, -self.max_steering, self.max_steering)

        devant = self.espace_vers(msg, angle)
        derriere = espace_devant_derriere(msg)[1]
        vitesse = self.max_speed * limiter((devant - 0.8) / 1.2, 0.0, 1.0)
        if vitesse < 0.25:
            vitesse = 0.25

        if abs(angle) > math.radians(100):
            self.recule = True
        if abs(angle) < math.radians(70):
            self.recule = False
        if self.recule and derriere > 0.85:
            vitesse = -0.3
            if angle > 0:
                braquage = -self.max_steering
            else:
                braquage = self.max_steering

        twist.linear.x = float(vitesse)
        twist.angular.z = float(braquage)
        self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = PathFollowing()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
