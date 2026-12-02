#!/usr/bin/env python

import heapq
import math
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from nav_msgs.srv import GetMap
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener
from racecar_behaviors.behavior_utils import position_robot

VOISINS = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
           (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]


def brushfire(libre):
    distance = np.zeros(libre.shape)
    front = ~libre
    n = 1
    while True:
        voisin = np.zeros(libre.shape, dtype=bool)
        voisin[1:, :] |= front[:-1, :]
        voisin[:-1, :] |= front[1:, :]
        voisin[:, 1:] |= front[:, :-1]
        voisin[:, :-1] |= front[:, 1:]
        nouveau = voisin & libre & (distance == 0)
        if not nouveau.any():
            return distance
        distance[nouveau] = n
        front = nouveau
        n += 1


def path_transform(cout, but):
    pt = np.full(cout.shape, math.inf)
    pt[but] = 0.0
    liste = [(0.0, but)]
    while liste:
        valeur, (i, j) = heapq.heappop(liste)
        if valeur > pt[i, j]:
            continue
        for di, dj, pas in VOISINS:
            ni, nj = i + di, j + dj
            if 0 <= ni < cout.shape[0] and 0 <= nj < cout.shape[1]:
                nouvelle = valeur + pas * cout[ni, nj]
                if nouvelle < pt[ni, nj]:
                    pt[ni, nj] = nouvelle
                    heapq.heappush(liste, (nouvelle, (ni, nj)))
    return pt


def descendre(pt, depart):
    chemin = [depart]
    i, j = depart
    while pt[i, j] > 0:
        meilleur = (i, j)
        for di, dj, pas in VOISINS:
            ni, nj = i + di, j + dj
            if 0 <= ni < pt.shape[0] and 0 <= nj < pt.shape[1] and pt[ni, nj] < pt[meilleur]:
                meilleur = (ni, nj)
        if meilleur == (i, j):
            break
        i, j = meilleur
        chemin.append(meilleur)
    return chemin


class GoalPlanner(Node):
    def __init__(self):
        super().__init__('goal_planner')
        self.uturn_x = float(self.declare_parameter('uturn_x', 13.5).value)
        self.uturn_y = float(self.declare_parameter('uturn_y', 2.1).value)
        self.alpha = float(self.declare_parameter('alpha', 15.0).value)
        self.d_influence = float(self.declare_parameter('d_influence', 1.5).value)
        self.resolution = 0.2
        self.marge = 0.35

        self.libre = None
        self.obstacle = None
        self.origine_x = 0.0
        self.origine_y = 0.0
        self.depart = None
        self.aller = True
        self.scan = None
        self.attente_carte = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.plan_pub = self.create_publisher(Path, 'plan', 1)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, 1)
        self.create_subscription(Bool, 'demi_tour', self.demi_tour_callback, 1)
        self.client_carte = self.create_client(GetMap, 'rtabmap/get_map')
        self.create_timer(1.0, self.boucle)

    def scan_callback(self, msg):
        self.scan = msg

    def demi_tour_callback(self, msg):
        if msg.data:
            self.aller = False

    def demander_carte(self):
        if self.attente_carte or not self.client_carte.service_is_ready():
            return
        self.attente_carte = True
        self.client_carte.call_async(GetMap.Request()).add_done_callback(self.carte_callback)

    def carte_callback(self, future):
        self.attente_carte = False
        carte = future.result().map
        h, w = carte.info.height, carte.info.width
        if h == 0 or w == 0:
            return
        grille = np.array(carte.data).reshape(h, w)

        f = max(1, round(self.resolution / carte.info.resolution))
        self.resolution = carte.info.resolution * f
        blocs = grille[:h // f * f, :w // f * f].reshape(h // f, f, w // f, f)
        occupe = np.any(blocs >= 50, axis=(1, 3))
        inconnu = np.all(blocs < 0, axis=(1, 3))
        self.libre = ~occupe & ~inconnu

        distance = brushfire(self.libre) * self.resolution
        self.obstacle = np.clip((self.d_influence - distance) / self.d_influence, 0, 1)
        self.origine_x = carte.info.origin.position.x
        self.origine_y = carte.info.origin.position.y
        self.get_logger().info('Carte recue')

    def case(self, x, y):
        i = int((y - self.origine_y) / self.resolution)
        j = int((x - self.origine_x) / self.resolution)
        return min(max(i, 0), self.libre.shape[0] - 1), min(max(j, 0), self.libre.shape[1] - 1)

    def position(self, case):
        i, j = case
        return self.origine_x + (j + 0.5) * self.resolution, self.origine_y + (i + 0.5) * self.resolution

    def case_libre(self, cout, case):
        if cout[case] < math.inf:
            return case
        libres = np.argwhere(cout < math.inf)
        k = np.argmin(np.hypot(libres[:, 0] - case[0], libres[:, 1] - case[1]))
        return tuple(libres[k])

    def ajouter_lidar(self, libre, x, y, cap):
        if self.scan is None:
            return
        lx = x + 0.139 * math.cos(cap)
        ly = y + 0.139 * math.sin(cap)
        for k, d in enumerate(self.scan.ranges):
            if math.isinf(d) or math.isnan(d) or d < self.scan.range_min or d > 3.0:
                continue
            angle = cap + self.scan.angle_min + k * self.scan.angle_increment + math.pi
            libre[self.case(lx + d * math.cos(angle), ly + d * math.sin(angle))] = False

    def boucle(self):
        if self.libre is None:
            self.demander_carte()
            return
        robot = position_robot(self.tf_buffer)
        if robot is None:
            return
        x, y, cap = robot

        if self.depart is None:
            self.depart = (x, y)
        if math.hypot(x - self.uturn_x, y - self.uturn_y) < 1.5:
            self.aller = False
        if self.aller:
            but = (self.uturn_x, self.uturn_y)
        else:
            but = self.depart

        cout = self.resolution * (1 + self.alpha * self.obstacle)
        libre = self.libre.copy()
        self.ajouter_lidar(libre, x, y, cap)
        cout[brushfire(libre) * self.resolution < self.marge] = math.inf

        pt = path_transform(cout, self.case_libre(cout, self.case(*but)))
        depart = self.case_libre(cout, self.case(x, y))
        if pt[depart] == math.inf:
            self.get_logger().info('Aucun chemin', throttle_duration_sec=5.0)
            return

        plan = Path()
        plan.header.frame_id = 'racecar/map'
        plan.header.stamp = self.get_clock().now().to_msg()
        for c in descendre(pt, depart):
            pose = PoseStamped()
            pose.header.frame_id = 'racecar/map'
            pose.pose.position.x, pose.pose.position.y = self.position(c)
            pose.pose.orientation.w = 1.0
            plan.poses.append(pose)
        self.plan_pub.publish(plan)


def main(args=None):
    rclpy.init(args=args)
    node = GoalPlanner()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
