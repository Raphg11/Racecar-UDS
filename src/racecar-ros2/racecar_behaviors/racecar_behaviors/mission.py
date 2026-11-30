#!/usr/bin/env python

import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class Mission(Node):
    def __init__(self):
        super().__init__('mission')
        self.point_demi_tour_x = float(self.declare_parameter('uturn_x', 13.5).value)
        self.point_demi_tour_y = float(self.declare_parameter('uturn_y', 2.1).value)

        self.max_steering = 0.37
        self.vitesse_lente = 0.3
        self.distance_detection = 3.0
        self.distance_photo = 1.8
        self.distance_trop_proche = 1.0
        self.tolerance_centrage = math.radians(5)
        self.duree_photo = 5.5
        self.meme_debris = 1.0
        self.rayon_demi_tour = 1.2
        self.espace_manoeuvre = 0.9
        self.rayon_arrivee = 1.5

        self.etat = 'ALLER'
        self.etat_avant_debris = 'ALLER'
        self.depart_x = None
        self.depart_y = None
        self.debris_vus = []
        self.temps = None
        self.temps_detection = None
        self.debut_photo = None
        self.cap_vise = 0.0
        self.cap_avant_debris = 0.0
        self.sens = 1.0
        self.etat_apres_manoeuvre = 'RETOUR'
        self.marche_avant = True
        self.devant = 99.0
        self.derriere = 99.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)
        self.objet_sub = self.create_subscription(String, 'object_detected', self.objet_callback, 10)
        self.timer = self.create_timer(0.05, self.boucle)

    def scan_callback(self, msg):
        self.temps = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        self.devant = 99.0
        self.derriere = 99.0
        for i in range(len(msg.ranges)):
            distance = msg.ranges[i]
            if math.isinf(distance) or math.isnan(distance) or distance < msg.range_min:
                continue
            angle = msg.angle_min + i * msg.angle_increment + math.pi
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)
            if abs(y) < 0.3:
                if x > 0.0 and x < self.devant:
                    self.devant = x
                if x < 0.0 and -x - 0.4 < self.derriere:
                    self.derriere = -x - 0.4

    def objet_callback(self, msg):
        self.temps_detection = self.temps

    def commander(self, vitesse, braquage):
        braquage = max(-self.max_steering, min(self.max_steering, braquage))
        twist = Twist()
        twist.linear.x = float(vitesse)
        twist.angular.z = float(braquage)
        self.cmd_vel_pub.publish(twist)

    def position_robot(self):
        try:
            t = self.tf_buffer.lookup_transform('racecar/map', 'racecar/base_footprint', Time())
        except Exception:
            return None
        q = t.transform.rotation
        cap = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, cap

    def position_debris(self):
        if self.temps_detection is None or self.temps - self.temps_detection > 0.5:
            return None
        try:
            t = self.tf_buffer.lookup_transform('racecar/base_footprint', 'racecar/object', Time())
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y

    def debris_dans_carte(self, robot, debris):
        x, y, cap = robot
        dx, dy = debris
        return x + math.cos(cap) * dx - math.sin(cap) * dy, y + math.sin(cap) * dx + math.cos(cap) * dy

    def deja_vu(self, position):
        for vu in self.debris_vus:
            if math.hypot(position[0] - vu[0], position[1] - vu[1]) < self.meme_debris:
                return True
        return False

    def boucle(self):
        if self.temps is None:
            return
        robot = self.position_robot()
        if robot is None:
            return
        x, y, cap = robot

        if self.depart_x is None:
            self.depart_x = x
            self.depart_y = y
            self.get_logger().info('Depart a (%.2f, %.2f)' % (x, y))

        if self.etat == 'ALLER' or self.etat == 'RETOUR':
            self.rouler(robot)
        elif self.etat == 'APPROCHE':
            self.approcher(robot)
        elif self.etat == 'PHOTO':
            self.photo(cap)
        elif self.etat == 'MANOEUVRE':
            self.manoeuvre(cap)
        elif self.etat == 'FIN':
            self.commander(0.0, 0.0)

    def rouler(self, robot):
        x, y, cap = robot

        if self.etat == 'ALLER':
            if math.hypot(x - self.point_demi_tour_x, y - self.point_demi_tour_y) < self.rayon_demi_tour:
                self.commencer_manoeuvre(cap + math.pi, 1.0, 'RETOUR')
                self.get_logger().info('Demi-tour')
                return

        if self.etat == 'RETOUR':
            if math.hypot(x - self.depart_x, y - self.depart_y) < self.rayon_arrivee:
                self.etat = 'FIN'
                self.get_logger().info('Arrive au depart')
                return

        debris = self.position_debris()
        if debris is None:
            return
        if math.hypot(debris[0], debris[1]) > self.distance_detection:
            return
        if self.deja_vu(self.debris_dans_carte(robot, debris)):
            return

        self.etat_avant_debris = self.etat
        self.cap_avant_debris = cap
        self.etat = 'APPROCHE'
        self.get_logger().info('Debris detecte')

    def approcher(self, robot):
        debris = self.position_debris()
        if debris is None:
            self.etat = self.etat_avant_debris
            return

        distance = math.hypot(debris[0], debris[1])
        angle = math.atan2(debris[1], debris[0])

        if distance < self.distance_photo and abs(angle) < self.tolerance_centrage:
            self.debris_vus.append(self.debris_dans_carte(robot, debris))
            self.debut_photo = self.temps
            self.etat = 'PHOTO'
            self.get_logger().info('Photo du debris %d' % len(self.debris_vus))
            return

        if distance < self.distance_trop_proche:
            self.commander(-self.vitesse_lente, -angle)
        else:
            self.commander(self.vitesse_lente, angle)

    def photo(self, cap):
        self.commander(0.0, 0.0)
        if self.temps - self.debut_photo >= self.duree_photo:
            ecart = math.atan2(math.sin(self.cap_avant_debris - cap), math.cos(self.cap_avant_debris - cap))
            if ecart > 0.0:
                sens = 1.0
            else:
                sens = -1.0
            self.commencer_manoeuvre(self.cap_avant_debris, sens, self.etat_avant_debris)

    def commencer_manoeuvre(self, cap_vise, sens, etat_apres):
        self.cap_vise = math.atan2(math.sin(cap_vise), math.cos(cap_vise))
        self.sens = sens
        self.etat_apres_manoeuvre = etat_apres
        self.marche_avant = True
        self.etat = 'MANOEUVRE'

    def manoeuvre(self, cap):
        erreur = math.atan2(math.sin(self.cap_vise - cap), math.cos(self.cap_vise - cap))
        if abs(erreur) < math.radians(25):
            self.etat = self.etat_apres_manoeuvre
            self.get_logger().info('Manoeuvre terminee : %s' % self.etat)
            return

        if self.marche_avant and self.devant < self.espace_manoeuvre:
            self.marche_avant = False
        elif not self.marche_avant and self.derriere < self.espace_manoeuvre:
            self.marche_avant = True

        if self.marche_avant:
            self.commander(self.vitesse_lente, self.sens * self.max_steering)
        else:
            self.commander(-self.vitesse_lente, -self.sens * self.max_steering)


def main(args=None):
    rclpy.init(args=args)
    mission = Mission()
    rclpy.spin(mission)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
