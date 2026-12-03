#!/usr/bin/env python

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        self.front_stop_dist = 0.75
        self.rear_stop_dist = 0.75
        self.half_width = 0.25
        self.lidar_to_rear = 0.25
        self.side_width = 0.22
        self.request_timeout = 0.5

        self.odom_speed = 0.0
        self.requests = {}

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 1)
        self.sub_2 = self.create_subscription(Twist, 'cmd_vel_abtr_2', self.request_2, 1)
        self.sub_3 = self.create_subscription(Twist, 'cmd_vel_abtr_3', self.request_3, 1)
        self.sub_4 = self.create_subscription(Twist, 'cmd_vel_abtr_4', self.request_4, 1)
        self.sub_5 = self.create_subscription(Twist, 'cmd_vel_abtr_5', self.request_5, 1)
        self.sub_6 = self.create_subscription(Twist, 'cmd_vel_abtr_6', self.request_6, 1)
        self.sub_7 = self.create_subscription(Twist, 'cmd_vel_abtr_7', self.request_7, 1)

    def odom_callback(self, msg):
        self.odom_speed = msg.twist.twist.linear.x

    def now(self):
        return self.get_clock().now().nanoseconds / 1000000000.0

    def request_2(self, msg):
        self.requests[2] = (self.now(), msg.linear.x)

    def request_3(self, msg):
        self.requests[3] = (self.now(), msg.linear.x)

    def request_4(self, msg):
        self.requests[4] = (self.now(), msg.linear.x)

    def request_5(self, msg):
        self.requests[5] = (self.now(), msg.linear.x)

    def request_6(self, msg):
        self.requests[6] = (self.now(), msg.linear.x)

    def request_7(self, msg):
        self.requests[7] = (self.now(), msg.linear.x)

    def requested_speed(self):
        for priority in range(2, 8):
            if priority in self.requests:
                time_received, speed = self.requests[priority]
                if self.now() - time_received < self.request_timeout:
                    return speed
        return 0.0

    def scan_callback(self, msg):
        front_blocked = False
        rear_blocked = False
        side_blocked = False

        for i in range(len(msg.ranges)):
            distance = msg.ranges[i]

            if math.isinf(distance) or math.isnan(distance):
                continue
            if distance < msg.range_min:
                continue

            angle = msg.angle_min + i * msg.angle_increment + math.pi
            angle = math.atan2(math.sin(angle), math.cos(angle))

            x = distance * math.cos(angle)
            y = distance * math.sin(angle)

            if x < 0.0 and -x < self.lidar_to_rear and abs(y) < self.side_width:
                side_blocked = True

            if abs(y) > self.half_width:
                continue

            if x > 0.0 and x < self.front_stop_dist:
                front_blocked = True

            if x < 0.0:
                distance_behind_car = -x - self.lidar_to_rear
                if distance_behind_car < self.rear_stop_dist:
                    rear_blocked = True

        speed = self.requested_speed()
        moving_forward = speed > 0.01 or self.odom_speed > 0.05
        moving_backward = speed < -0.01 or self.odom_speed < -0.05

        if (moving_forward and (front_blocked or side_blocked)) or (moving_backward and rear_blocked):
            twist = Twist()
            self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    obstacle_detector = ObstacleDetector()
    rclpy.spin(obstacle_detector)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
