#!/usr/bin/env python

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path
from tf2_ros import Buffer, TransformListener
from racecar_behaviors.behavior_utils import angle_normalise, position_robot, espace_devant_derriere


class PathFollowing(Node):
    def __init__(self):
        super().__init__('path_following')
        self.max_speed = self.declare_parameter('max_speed', 1).value
        self.max_steering = self.declare_parameter('max_steering', 0.52).value
        self.L = 0.325
        self.distance_visee = 1.2
        self.chemin = []
        self.recule = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)
        self.create_subscription(Path, 'plan', self.plan_callback, 1)

    def plan_callback(self, msg):
        self.chemin = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def point_vise(self, x, y):
        distances = [math.hypot(px - x, py - y) for px, py in self.chemin]
        k = distances.index(min(distances))
        while k + 1 < len(self.chemin) and math.hypot(self.chemin[k][0] - x, self.chemin[k][1] - y) < self.distance_visee:
            k += 1
        return self.chemin[k]

    def espace_vers(self, msg, direction):
        devant = 99.0
        for k, d in enumerate(msg.ranges):
            if math.isinf(d) or math.isnan(d) or d < msg.range_min:
                continue
            a = msg.angle_min + k * msg.angle_increment + math.pi - direction
            x = d * math.cos(a)
            y = d * math.sin(a)
            if x > 0 and abs(y) < 0.3 and x < devant:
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
        d = max(math.hypot(px - x, py - y), 0.3)
        braquage = math.atan(2 * self.L * math.sin(angle) / d)
        braquage = max(-self.max_steering, min(self.max_steering, braquage))

        devant = self.espace_vers(msg, angle)
        derriere = espace_devant_derriere(msg)[1]
        vitesse = self.max_speed * min(1.0, max(0.0, (devant - 0.8) / 1.2))
        vitesse = max(0.25, vitesse)

        if abs(angle) > math.radians(100):
            self.recule = True
        if abs(angle) < math.radians(70):
            self.recule = False
        if self.recule and derriere > 0.85:
            vitesse = -0.3
            braquage = -math.copysign(self.max_steering, angle)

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
