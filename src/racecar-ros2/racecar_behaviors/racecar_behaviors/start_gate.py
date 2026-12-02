#!/usr/bin/env python

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class StartGate(Node):
    def __init__(self):
        super().__init__('start_gate')
        self.demarre = False
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.start_sub = self.create_subscription(Bool, 'start', self.start_callback, 1)
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.get_logger().info('En attente du depart : ros2 topic pub --once /racecar/start std_msgs/msg/Bool "{data: true}"')

    def start_callback(self, msg):
        if msg.data != self.demarre:
            self.demarre = msg.data
            self.get_logger().info('DEPART' if self.demarre else 'ARRET')

    def timer_callback(self):
        if self.demarre:
            return
        arret = Twist()
        arret.linear.z = -1.0
        self.cmd_vel_pub.publish(arret)


def main(args=None):
    rclpy.init(args=args)
    node = StartGate()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
