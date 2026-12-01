#!/usr/bin/env python

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from racecar_behaviors.behavior_utils import angle_normalise, position_robot, espace_devant_derriere, manoeuvre


class UTurn(Node):
    def __init__(self):
        super().__init__('u_turn')
        self.point_x = float(self.declare_parameter('uturn_x', 13.5).value)
        self.point_y = float(self.declare_parameter('uturn_y', 2.1).value)
        self.rayon = 1.5
        self.tolerance_cap = math.radians(25)

        self.actif = False
        self.termine = False
        self.cap_vise = 0.0
        self.marche_avant = True

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)

    def scan_callback(self, msg):
        if self.termine:
            return

        robot = position_robot(self.tf_buffer)
        if robot is None:
            return
        x, y, cap = robot

        if not self.actif:
            if math.hypot(x - self.point_x, y - self.point_y) < self.rayon:
                self.actif = True
                self.cap_vise = angle_normalise(cap + math.pi)
                self.marche_avant = True
                self.nb_manoeuvres = 1
                self.get_logger().info('Demi-tour')
            else:
                return

        erreur = angle_normalise(self.cap_vise - cap)
        if abs(erreur) < self.tolerance_cap:
            self.actif = False
            self.termine = True
            self.get_logger().info('Demi-tour termine en %d manoeuvres' % self.nb_manoeuvres)
            return

        devant, derriere = espace_devant_derriere(msg)
        avant = self.marche_avant
        self.marche_avant, vitesse, braquage = manoeuvre(self.marche_avant, 1.0, devant, derriere)
        if self.marche_avant != avant:
            self.nb_manoeuvres = self.nb_manoeuvres + 1

        twist = Twist()
        twist.linear.x = vitesse
        twist.angular.z = braquage
        self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    u_turn = UTurn()
    rclpy.spin(u_turn)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
