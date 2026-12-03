#!/usr/bin/env python

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PointStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from racecar_behaviors.behavior_utils import angle_normalise, limiter, temps_du_scan, position_robot
from racecar_behaviors.behavior_utils import position_debris, espace_devant_derriere, manoeuvre


class BlobApproach(Node):
    def __init__(self):
        super().__init__('blob_approach')
        self.distance_detection = 3.0
        self.distance_photo = 1.8
        self.distance_trop_proche = 1.0
        self.tolerance_centrage = math.radians(8)
        self.duree_photo = 5.5
        self.meme_debris = 1.0
        self.vitesse = 0.5
        self.max_steering = 0.52
        self.tolerance_cap = math.radians(25)
        self.fraicheur_detection = 1.5
        self.tolerance_perte = 1.5
        self.distance_recul_fin = 1.6
        self.duree_max_approche = 25.0
        self.duree_max_realignement = 12.0

        self.phase = 'INACTIF'
        self.debris_vus = []
        self.temps_detection = None
        self.debut_photo = None
        self.cap_avant_debris = 0.0
        self.sens = 1.0
        self.marche_avant = True
        self.recule = False
        self.debut_phase = None
        self.derniere_vitesse = 0.0
        self.dernier_braquage = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.photo_pub = self.create_publisher(PointStamped, 'photo_debris', 10)
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)
        self.objet_sub = self.create_subscription(String, 'object_detected', self.objet_callback, 10)
        self.temps = None

    def objet_callback(self, msg):
        self.temps_detection = self.temps

    def commander(self, vitesse, braquage):
        braquage = limiter(braquage, -self.max_steering, self.max_steering)
        self.derniere_vitesse = vitesse
        self.dernier_braquage = braquage
        twist = Twist()
        twist.linear.x = float(vitesse)
        twist.angular.z = float(braquage)
        self.cmd_vel_pub.publish(twist)

    def debris_visible(self):
        if self.temps_detection is None or self.temps - self.temps_detection > self.fraicheur_detection:
            return None
        return position_debris(self.tf_buffer)

    def debris_dans_carte(self, robot, debris):
        x, y, cap = robot
        dx, dy = debris
        debris_x = x + math.cos(cap) * dx - math.sin(cap) * dy
        debris_y = y + math.sin(cap) * dx + math.cos(cap) * dy
        return debris_x, debris_y

    def deja_vu(self, position):
        for vu in self.debris_vus:
            if math.hypot(position[0] - vu[0], position[1] - vu[1]) < self.meme_debris:
                return True
        return False

    def scan_callback(self, msg):
        self.temps = temps_du_scan(msg)
        robot = position_robot(self.tf_buffer)
        if robot is None:
            return
        cap = robot[2]
        debris = self.debris_visible()

        if self.phase == 'INACTIF':
            if debris is None:
                return
            if math.hypot(debris[0], debris[1]) > self.distance_detection:
                return
            if self.deja_vu(self.debris_dans_carte(robot, debris)):
                return
            self.phase = 'APPROCHE'
            self.cap_avant_debris = cap
            self.recule = False
            self.debut_phase = self.temps

        if self.phase == 'APPROCHE':
            if debris is None:
                if self.temps_detection is None or self.temps - self.temps_detection > self.tolerance_perte:
                    self.phase = 'INACTIF'
                    return
                self.commander(self.derniere_vitesse, self.dernier_braquage)
                return

            distance = math.hypot(debris[0], debris[1])
            angle = math.atan2(debris[1], debris[0])

            if self.temps - self.debut_phase > self.duree_max_approche:
                self.debris_vus.append(self.debris_dans_carte(robot, debris))
                self.phase = 'INACTIF'
                return

            devant, derriere = espace_devant_derriere(msg)
            if distance < self.distance_trop_proche:
                self.recule = True
            if self.recule and (distance > self.distance_recul_fin or derriere < 0.85):
                self.recule = False

            if distance < self.distance_photo and abs(angle) < self.tolerance_centrage:
                position = self.debris_dans_carte(robot, debris)
                if self.deja_vu(position):
                    self.phase = 'INACTIF'
                    return
                self.debris_vus.append(position)
                photo = PointStamped()
                photo.header.frame_id = 'racecar/map'
                photo.point.x, photo.point.y = self.debris_vus[-1]
                self.photo_pub.publish(photo)
                self.debut_photo = self.temps
                self.phase = 'PHOTO'
            elif self.recule:
                self.commander(-self.vitesse, -2 * angle)
                return
            else:
                self.commander(self.vitesse, 2 * angle)
                return

        if self.phase == 'PHOTO':
            self.commander(0.0, 0.0)
            if self.temps - self.debut_photo >= self.duree_photo:
                ecart = angle_normalise(self.cap_avant_debris - cap)
                if ecart > 0.0:
                    self.sens = 1.0
                else:
                    self.sens = -1.0
                self.marche_avant = True
                self.debut_phase = self.temps
                self.phase = 'REALIGNEMENT'
            return

        if self.phase == 'REALIGNEMENT':
            if abs(angle_normalise(self.cap_avant_debris - cap)) < self.tolerance_cap:
                self.phase = 'INACTIF'
                return
            if self.temps - self.debut_phase > self.duree_max_realignement:
                self.phase = 'INACTIF'
                return
            devant, derriere = espace_devant_derriere(msg)
            self.marche_avant, vitesse, braquage = manoeuvre(self.marche_avant, self.sens, devant, derriere)
            self.commander(vitesse, braquage)


def main(args=None):
    rclpy.init(args=args)
    blob_approach = BlobApproach()
    rclpy.spin(blob_approach)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
