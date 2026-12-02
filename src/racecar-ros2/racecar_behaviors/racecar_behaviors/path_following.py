#!/usr/bin/env python

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import numpy as np
import math
from nav_msgs.msg import Odometry, Path
from tf2_ros import Buffer, TransformListener
from std_msgs.msg import Bool
from racecar_behaviors.behavior_utils import angle_normalise, position_robot, espace_devant_derriere


class PathFollowing(Node):
    def __init__(self):
        super().__init__('path_following')
        self.angle_div = self.declare_parameter('angle_div', 8).value
        self.distance = self.declare_parameter('distance', 0.7).value
        self.distance_short = self.declare_parameter('distance_short', 0.45).value
        self.max_speed = self.declare_parameter('max_speed', 1).value
        self.max_steering = self.declare_parameter('max_steering', 0.52).value

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 1)

        # paramètres ajoutés pour le comportement de suivi de chemin
        self.min_speed = 0.25
        self.k_att = 1.0
        self.k_rep = 0.15
        self.d_influence = 1.5
        self.fov = math.radians(120)
        self.angle_devant = math.radians(15)
        self.slow_dist = 2.0
        self.stop_dist = 0.8

        self.but_demi_tour_x = float(self.declare_parameter('uturn_x', 13.5).value)
        self.but_demi_tour_y = float(self.declare_parameter('uturn_y', 2.1).value)
        self.rayon_but = 1.5
        self.depart_x = None
        self.depart_y = None
        self.aller = True
        self.meilleure_distance = None
        self.temps_progres = None
        self.fin_evasion = None
        self.duree_sans_progres = 20.0
        self.duree_evasion = 6.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.chemin = []
        self.distance_visee = 1.2
        self.k_att_chemin = 2.5
        self.marche_arriere = False
        self.plan_sub = self.create_subscription(Path, 'plan', self.plan_callback, 1)
        self.demi_tour_sub = self.create_subscription(Bool, 'demi_tour', self.demi_tour_callback, 1)

    def demi_tour_callback(self, msg):
        if msg.data and self.aller:
            self.aller = False
            self.meilleure_distance = None

    def plan_callback(self, msg):
        self.chemin = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def point_vise(self, x, y):
        if len(self.chemin) < 2:
            return None
        proche = 0
        distance_min = math.inf
        for k in range(len(self.chemin)):
            d = math.hypot(self.chemin[k][0] - x, self.chemin[k][1] - y)
            if d < distance_min:
                distance_min = d
                proche = k
        if distance_min > 2.0:
            return None
        parcouru = 0.0
        k = proche
        while k + 1 < len(self.chemin) and parcouru < self.distance_visee:
            parcouru = parcouru + math.hypot(self.chemin[k + 1][0] - self.chemin[k][0],
                                             self.chemin[k + 1][1] - self.chemin[k][1])
            k = k + 1
        return self.chemin[k]

    def scan_callback(self, msg):
        
        # Because the lidar is oriented backward on the racecar, 
        # if we want the middle value of the ranges to be forward:
        #l2 = len(msg.ranges)/2;
        #ranges = msg.ranges[l2:len(msg.ranges)] + msg.ranges[0:l2]

        force_x = self.k_att
        force_y = 0.0
        cote_du_but = 0.0
        suit_chemin = False
        angle_point = 0.0
        repulsion_x = 0.0
        repulsion_y = 0.0

        robot = position_robot(self.tf_buffer)
        if robot is not None:
            x, y, cap = robot
            if self.depart_x is None:
                self.depart_x = x
                self.depart_y = y
            if self.aller and math.hypot(x - self.but_demi_tour_x, y - self.but_demi_tour_y) < self.rayon_but:
                self.aller = False
                self.meilleure_distance = None
            if self.aller:
                but_x, but_y = self.but_demi_tour_x, self.but_demi_tour_y
            else:
                but_x, but_y = self.depart_x, self.depart_y

            temps = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            distance_but = math.hypot(but_x - x, but_y - y)
            if self.meilleure_distance is None or distance_but < self.meilleure_distance - 0.3:
                self.meilleure_distance = distance_but
                self.temps_progres = temps
            if temps - self.temps_progres > self.duree_sans_progres:
                self.fin_evasion = temps + self.duree_evasion
                self.meilleure_distance = None
                self.get_logger().info('Pas de progres vers le but : evasion')
            en_evasion = self.fin_evasion is not None and temps < self.fin_evasion

            point = self.point_vise(x, y)
            if point is not None:
                suit_chemin = True
                angle_point = angle_normalise(math.atan2(point[1] - y, point[0] - x) - cap)
                force_x = self.k_att_chemin * math.cos(angle_point)
                force_y = self.k_att_chemin * math.sin(angle_point)
                if abs(angle_point) > math.radians(20):
                    cote_du_but = math.copysign(1.0, angle_point)
            else:
                angle_but = angle_normalise(math.atan2(but_y - y, but_x - x) - cap)
                if en_evasion:
                    angle_but = 0.0
                if abs(angle_but) > math.radians(20):
                    cote_du_but = math.copysign(1.0, angle_but)
                if abs(angle_but) > math.radians(45):
                    force_x = self.k_att * math.cos(angle_but)
                    force_y = self.k_att * math.sin(angle_but)
        distance_devant = msg.range_max
        espace_avant_gauche = 0.0
        espace_avant_droite = 0.0

        for i in range(len(msg.ranges)):
            distance = msg.ranges[i]

            if math.isinf(distance) or math.isnan(distance):
                continue
            if distance < msg.range_min:
                continue

            angle = msg.angle_min + i * msg.angle_increment + math.pi
            angle = math.atan2(math.sin(angle), math.cos(angle))

            if abs(angle) <= self.angle_devant:
                if distance < distance_devant:
                    distance_devant = distance

            distance_limitee = min(distance, self.slow_dist)
            if math.radians(15) < angle <= math.radians(60):
                espace_avant_gauche = espace_avant_gauche + distance_limitee
            if math.radians(-60) <= angle < math.radians(-15):
                espace_avant_droite = espace_avant_droite + distance_limitee

            if distance < self.d_influence and abs(angle) <= self.fov:
                force = self.k_rep * (1.0 / distance - 1.0 / self.d_influence) / (distance * distance)
                force = force * msg.angle_increment
                repulsion_x = repulsion_x - force * math.cos(angle)
                repulsion_y = repulsion_y - force * math.sin(angle)

        if suit_chemin:
            norme = math.hypot(repulsion_x, repulsion_y)
            limite = 0.6 * self.k_att_chemin
            if norme > limite:
                repulsion_x = repulsion_x * limite / norme
                repulsion_y = repulsion_y * limite / norme
        attraction_x = force_x
        attraction_y = force_y
        force_x = force_x + repulsion_x
        force_y = force_y + repulsion_y

        if force_x > 0.0:
            braquage = math.atan2(force_y, force_x)
        else:
            if force_y > 0.0:
                braquage = self.max_steering
            else:
                braquage = -self.max_steering

        if distance_devant < self.slow_dist and abs(braquage) < self.max_steering / 2:
            if cote_du_but != 0.0:
                braquage = cote_du_but * self.max_steering
            elif espace_avant_gauche >= espace_avant_droite:
                braquage = self.max_steering
            else:
                braquage = -self.max_steering

        if braquage > self.max_steering:
            braquage = self.max_steering
        if braquage < -self.max_steering:
            braquage = -self.max_steering

        if distance_devant <= self.stop_dist:
            facteur_devant = 0.0
        elif distance_devant >= self.slow_dist:
            facteur_devant = 1.0
        else:
            facteur_devant = (distance_devant - self.stop_dist) / (self.slow_dist - self.stop_dist)

        facteur_braquage = 1.0 - 0.5 * abs(braquage) / self.max_steering

        vitesse = self.max_speed * facteur_devant * facteur_braquage

        if vitesse < self.min_speed:
            vitesse = self.min_speed
        if vitesse > self.max_speed:
            vitesse = self.max_speed

        if not suit_chemin or abs(angle_point) < math.radians(70):
            self.marche_arriere = False
        elif abs(angle_point) > math.radians(100):
            self.marche_arriere = True
        if self.marche_arriere:
            devant, derriere = espace_devant_derriere(msg)
            if derriere > 0.85:
                vitesse = -0.3
                braquage = -math.copysign(self.max_steering, angle_point)

        self.get_logger().info(
            'DEBUG chemin=%s point=%+.0fdeg attraction=(%+.2f,%+.2f) repulsion=(%+.2f,%+.2f) devant=%.2f braquage=%+.2f (%s)'
            % (suit_chemin, math.degrees(angle_point), attraction_x, attraction_y, repulsion_x, repulsion_y,
               distance_devant, braquage, ('ARRIERE ' if vitesse < 0 else '') + ('GAUCHE' if braquage > 0 else 'DROITE')),
            throttle_duration_sec=0.5)

        twist = Twist()
        twist.linear.x = vitesse
        twist.angular.z = braquage
        self.cmd_vel_pub.publish(twist)
        


    def odom_callback(self, msg):
        self.get_logger().info('Current speed: %f' % msg.twist.twist.linear.x)

def main(args=None):
    rclpy.init(args=args)
    path_following = PathFollowing()
    rclpy.spin(path_following)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
