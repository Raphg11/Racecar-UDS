#!/usr/bin/env python

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from racecar_behaviors.behavior_utils import position_robot


class FinalStop(Node):
    def __init__(self):
        super().__init__('final_stop')
        self.distance_eloigne = 5.0
        self.rayon_arrivee = 1.5
        self.rayon_precis = 0.25
        self.distance_min = None

        self.depart_x = None
        self.depart_y = None
        self.est_parti = False
        self.arrive = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.fin_pub = self.create_publisher(Bool, 'fin_mission', 1)
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)

    def scan_callback(self, msg):
        if self.arrive:
            self.cmd_vel_pub.publish(Twist())
            self.fin_pub.publish(Bool(data=True))
            return

        robot = position_robot(self.tf_buffer)
        if robot is None:
            return
        x, y, cap = robot

        if self.depart_x is None:
            self.depart_x = x
            self.depart_y = y
            self.get_logger().info('Depart a (%.2f, %.2f)' % (x, y))
            return

        distance_depart = math.hypot(x - self.depart_x, y - self.depart_y)

        if distance_depart > self.distance_eloigne:
            self.est_parti = True

        if self.est_parti and distance_depart < self.rayon_arrivee:
            # On s'arrete pile au depart, ou des qu'on commence a s'en eloigner (point le plus proche depasse)
            if self.distance_min is None or distance_depart < self.distance_min:
                self.distance_min = distance_depart
            if distance_depart < self.rayon_precis or distance_depart > self.distance_min + 0.05:
                self.arrive = True
                self.get_logger().info('Arrive au depart (%.2f m) : arret' % distance_depart)
                self.cmd_vel_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    final_stop = FinalStop()
    rclpy.spin(final_stop)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
