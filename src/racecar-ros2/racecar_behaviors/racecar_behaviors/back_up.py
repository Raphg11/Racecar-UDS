#!/usr/bin/env python

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from racecar_behaviors.behavior_utils import temps_du_scan, angle_normalise, espace_devant_derriere


class BackUp(Node):
    def __init__(self):
        super().__init__('back_up')
        self.duree_bloque = 0.5
        self.duree_recul = 2.0
        self.duree_avance = 1.5
        self.duree_rebloque = 10.0
        self.vitesse = 0.3
        self.max_steering = 0.52

        self.debut_bloque = None
        self.debut_recul = None
        self.debut_avance = None
        self.fin_manoeuvre = None
        self.sens = 1.0
        self.braquage_voulu = 0.0

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)
        self.suivi_sub = self.create_subscription(Twist, 'cmd_vel_suivi', self.suivi_callback, 1)
        self.urgence_sub = self.create_subscription(Twist, 'cmd_vel_urgence', self.urgence_callback, 1)
        self.temps = None
        self.temps_urgence = None

    def urgence_callback(self, msg):
        self.temps_urgence = self.temps

    def suivi_callback(self, msg):
        self.braquage_voulu = msg.angular.z

    def cote_le_plus_libre(self, msg):
        gauche = 0.0
        droite = 0.0
        for i in range(len(msg.ranges)):
            distance = msg.ranges[i]
            if math.isnan(distance) or distance < msg.range_min:
                continue
            distance = min(distance, 3.0)
            angle = angle_normalise(msg.angle_min + i * msg.angle_increment + math.pi)
            if math.radians(15) < angle <= math.radians(90):
                gauche = gauche + distance
            if math.radians(-90) <= angle < math.radians(-15):
                droite = droite + distance
        if gauche >= droite:
            return 1.0
        return -1.0

    def scan_callback(self, msg):
        temps = temps_du_scan(msg)
        self.temps = temps
        devant, derriere = espace_devant_derriere(msg)

        if self.debut_recul is not None:
            if temps - self.debut_recul > self.duree_recul or derriere < 0.75:
                self.debut_recul = None
                self.debut_avance = temps
                return
            twist = Twist()
            twist.linear.x = -self.vitesse
            twist.angular.z = -self.sens * self.max_steering
            self.cmd_vel_pub.publish(twist)
            return

        if self.debut_avance is not None:
            if temps - self.debut_avance > self.duree_avance or devant < 0.85:
                self.debut_avance = None
                self.debut_bloque = None
                self.fin_manoeuvre = temps
                return
            twist = Twist()
            twist.linear.x = self.vitesse
            twist.angular.z = self.sens * self.max_steering
            self.cmd_vel_pub.publish(twist)
            return

        bloque = self.temps_urgence is not None and temps - self.temps_urgence < 0.3
        if not bloque:
            self.debut_bloque = None
            return

        if self.debut_bloque is None:
            self.debut_bloque = temps
            return

        if temps - self.debut_bloque > self.duree_bloque:
            if self.fin_manoeuvre is not None and temps - self.fin_manoeuvre < self.duree_rebloque:
                self.sens = -self.sens
            elif self.braquage_voulu > 0.05:
                self.sens = 1.0
            elif self.braquage_voulu < -0.05:
                self.sens = -1.0
            else:
                self.sens = self.cote_le_plus_libre(msg)
            self.debut_recul = temps


def main(args=None):
    rclpy.init(args=args)
    back_up = BackUp()
    rclpy.spin(back_up)
    rclpy.shutdown()


if __name__ == '__main__':
    main()