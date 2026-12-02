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
        self.front_stop_dist = float(self.declare_parameter('front_stop_dist', 0.75).value)
        self.rear_stop_dist = float(self.declare_parameter('rear_stop_dist', 0.75).value)
        self.half_width = float(self.declare_parameter('half_width', 0.25).value)
        self.lidar_to_rear = float(self.declare_parameter('lidar_to_rear', 0.25).value)
        self.side_width = float(self.declare_parameter('side_width', 0.22).value)
        self.request_timeout = float(self.declare_parameter('request_timeout', 0.5).value)

        self.odom_speed = 0.0
        self.requests = {}

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 1)

        self.request_subs = []
        for priority in range(2, 8):
            sub = self.create_subscription(
                Twist,
                'cmd_vel_abtr_%d' % priority,
                lambda msg, p=priority: self.request_callback(msg, p),
                1)
            self.request_subs.append(sub)

    def odom_callback(self, msg):
        self.odom_speed = msg.twist.twist.linear.x

    def request_callback(self, msg, priority):
        now = self.get_clock().now().nanoseconds / 1e9
        self.requests[priority] = (now, msg.linear.x)

    def requested_speed(self):
        now = self.get_clock().now().nanoseconds / 1e9
        for priority in sorted(self.requests.keys()):
            time_received, speed = self.requests[priority]
            if now - time_received < self.request_timeout:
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
            self.get_logger().info('Obstacle detected! Stop!', throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    obstacle_detector = ObstacleDetector()
    rclpy.spin(obstacle_detector)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
