#!/usr/bin/env python

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from racecar_behaviors.behavior_utils import temps_du_scan, espace_devant_derriere


class BackUp(Node):
    def __init__(self):
        super().__init__('back_up')
        self.espace_bloque = 0.9
        self.duree_bloque = 1.0
        self.duree_recul = 1.5
        self.vitesse = 0.3
        self.max_steering = 0.37

        self.vitesse_mesuree = 0.0
        self.debut_bloque = None
        self.debut_recul = None
        self.braquage = 0.0
        self.braquage_voulu = 0.0

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 1)
        self.suivi_sub = self.create_subscription(Twist, 'cmd_vel_suivi', self.suivi_callback, 1)
        self.urgence_sub = self.create_subscription(Twist, 'cmd_vel_urgence', self.urgence_callback, 1)
        self.temps = None
        self.temps_urgence = None

    def urgence_callback(self, msg):
        self.temps_urgence = self.temps

    def suivi_callback(self, msg):
        self.braquage_voulu = msg.angular.z

    def odom_callback(self, msg):
        self.vitesse_mesuree = msg.twist.twist.linear.x

    def cote_le_plus_libre(self, msg):
        gauche = 0.0
        droite = 0.0
        for i in range(len(msg.ranges)):
            distance = msg.ranges[i]
            if math.isnan(distance) or distance < msg.range_min:
                continue
            distance = min(distance, 3.0)
            angle = math.atan2(math.sin(msg.angle_min + i * msg.angle_increment + math.pi),
                               math.cos(msg.angle_min + i * msg.angle_increment + math.pi))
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
            if temps - self.debut_recul > self.duree_recul or derriere < 0.4:
                self.debut_recul = None
                self.debut_bloque = None
                return
            twist = Twist()
            twist.linear.x = -self.vitesse
            twist.angular.z = self.braquage
            self.cmd_vel_pub.publish(twist)
            return

        arret_urgence = self.temps_urgence is not None and temps - self.temps_urgence < 0.3
        bloque = arret_urgence or (devant < self.espace_bloque and abs(self.vitesse_mesuree) < 0.05)
        if not bloque:
            self.debut_bloque = None
            return

        if self.debut_bloque is None:
            self.debut_bloque = temps
            return

        if temps - self.debut_bloque > self.duree_bloque:
            if abs(self.braquage_voulu) > 0.05:
                sens = math.copysign(1.0, self.braquage_voulu)
            else:
                sens = self.cote_le_plus_libre(msg)
            self.braquage = -sens * self.max_steering
            self.debut_recul = temps
            self.get_logger().info('Bloque devant un obstacle : recul')


def main(args=None):
    rclpy.init(args=args)
    back_up = BackUp()
    rclpy.spin(back_up)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
