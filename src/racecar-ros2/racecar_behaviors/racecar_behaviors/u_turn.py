#!/usr/bin/env python

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PointStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener
from racecar_behaviors.behavior_utils import temps_du_scan, angle_normalise, position_robot, espace_devant_derriere, manoeuvre, UTURN_X, UTURN_Y


class UTurn(Node):
    def __init__(self):
        super().__init__('u_turn')
        self.point_x = UTURN_X
        self.point_y = UTURN_Y
        self.rayon = 0.5
        self.rayon_bloque = 2.5
        self.duree_sans_progres = 15.0
        self.meilleure_distance = None
        self.temps_progres = None
        self.depart = None
        self.tolerance_cap = math.radians(25)

        self.actif = False
        self.termine = False
        self.cap_vise = 0.0
        self.marche_avant = True

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.demi_tour_pub = self.create_publisher(Bool, 'demi_tour', 1)
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)
        self.point_sub = self.create_subscription(PointStamped, 'clicked_point', self.point_callback, 1)

    def point_callback(self, msg):
        if msg.header.frame_id == 'racecar/map':
            self.point_x = msg.point.x
            self.point_y = msg.point.y

    def scan_callback(self, msg):
        if self.termine:
            self.demi_tour_pub.publish(Bool(data=True))
            return

        robot = position_robot(self.tf_buffer)
        if robot is None:
            return
        x, y, cap = robot
        if self.depart is None:
            self.depart = (x, y)
        est_parti = math.hypot(x - self.depart[0], y - self.depart[1]) > 1.0

        if not self.actif:
            distance = math.hypot(x - self.point_x, y - self.point_y)
            temps = temps_du_scan(msg)
            bloque = False
            if est_parti and distance < self.rayon_bloque:
                if self.meilleure_distance is None or distance < self.meilleure_distance - 0.3:
                    self.meilleure_distance = distance
                    self.temps_progres = temps
                elif temps - self.temps_progres > self.duree_sans_progres:
                    bloque = True
            if distance < self.rayon or bloque:
                self.actif = True
                self.cap_vise = angle_normalise(cap + math.pi)
                self.marche_avant = True
            else:
                self.demi_tour_pub.publish(Bool(data=False))
                return

        self.demi_tour_pub.publish(Bool(data=True))
        erreur = angle_normalise(self.cap_vise - cap)
        if abs(erreur) < self.tolerance_cap:
            self.actif = False
            self.termine = True
            return

        devant, derriere = espace_devant_derriere(msg)
        self.marche_avant, vitesse, braquage = manoeuvre(self.marche_avant, 1.0, devant, derriere)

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
