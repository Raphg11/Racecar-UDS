#!/usr/bin/env python

import heapq
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from nav_msgs.srv import GetMap
from geometry_msgs.msg import PoseStamped, PointStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener
from racecar_behaviors.behavior_utils import position_robot, UTURN_X, UTURN_Y

VOISINS = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]


def creer_grille(hauteur, largeur, valeur):
    grille = []
    for i in range(hauteur):
        ligne = []
        for j in range(largeur):
            ligne.append(valeur)
        grille.append(ligne)
    return grille


def dans_la_grille(grille, i, j):
    return i >= 0 and i < len(grille) and j >= 0 and j < len(grille[0])


def longueur_pas(di, dj):
    if di != 0 and dj != 0:
        return 1.414
    return 1.0


def lire_carte(carte, resolution_voulue):
    h = carte.info.height
    w = carte.info.width
    f = round(resolution_voulue / carte.info.resolution)
    if f < 1:
        f = 1

    libre = []
    for bi in range(h // f):
        ligne = []
        for bj in range(w // f):
            occupe = False
            inconnu = True
            for i in range(bi * f, bi * f + f):
                for j in range(bj * f, bj * f + f):
                    valeur = carte.data[i * w + j]
                    if valeur >= 50:
                        occupe = True
                    if valeur >= 0:
                        inconnu = False
            ligne.append(not occupe and not inconnu)
        libre.append(ligne)
    return libre, carte.info.resolution * f


def brushfire(libre):
    distance = creer_grille(len(libre), len(libre[0]), 0)
    a_visiter = []
    for i in range(len(libre)):
        for j in range(len(libre[0])):
            if not libre[i][j]:
                a_visiter.append((i, j))

    k = 0
    while k < len(a_visiter):
        i, j = a_visiter[k]
        k = k + 1
        for di, dj in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            ni = i + di
            nj = j + dj
            if not dans_la_grille(libre, ni, nj):
                continue
            if libre[ni][nj] and distance[ni][nj] == 0:
                distance[ni][nj] = distance[i][j] + 1
                a_visiter.append((ni, nj))
    return distance


def path_transform(cout, but):
    pt = creer_grille(len(cout), len(cout[0]), math.inf)
    fini = creer_grille(len(cout), len(cout[0]), False)
    pt[but[0]][but[1]] = 0.0
    a_visiter = [(0.0, but[0], but[1])]

    while len(a_visiter) > 0:
        valeur, i, j = heapq.heappop(a_visiter)
        if fini[i][j]:
            continue
        fini[i][j] = True

        for di, dj in VOISINS:
            ni = i + di
            nj = j + dj
            if not dans_la_grille(cout, ni, nj):
                continue
            nouvelle = valeur + longueur_pas(di, dj) * cout[ni][nj]
            if nouvelle < pt[ni][nj]:
                pt[ni][nj] = nouvelle
                heapq.heappush(a_visiter, (nouvelle, ni, nj))
    return pt


def descendre(pt, depart):
    chemin = [depart]
    i = depart[0]
    j = depart[1]
    while pt[i][j] > 0:
        meilleur_i = i
        meilleur_j = j
        for di, dj in VOISINS:
            ni = i + di
            nj = j + dj
            if dans_la_grille(pt, ni, nj) and pt[ni][nj] < pt[meilleur_i][meilleur_j]:
                meilleur_i = ni
                meilleur_j = nj
        if meilleur_i == i and meilleur_j == j:
            break
        i = meilleur_i
        j = meilleur_j
        chemin.append((i, j))
    return chemin


class GoalPlanner(Node):
    def __init__(self):
        super().__init__('goal_planner')
        self.uturn_x = UTURN_X
        self.uturn_y = UTURN_Y
        self.alpha = 15.0
        self.d_influence = 1.5
        self.resolution = 0.1
        self.marge = 0.45

        self.libre = None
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
        self.create_subscription(PointStamped, 'clicked_point', self.point_callback, 1)
        self.client_carte = self.create_client(GetMap, 'rtabmap/get_map')
        self.create_timer(1.0, self.boucle)

    def scan_callback(self, msg):
        self.scan = msg

    def point_callback(self, msg):
        if msg.header.frame_id == 'racecar/map':
            self.uturn_x = msg.point.x
            self.uturn_y = msg.point.y

    def demi_tour_callback(self, msg):
        if msg.data:
            self.aller = False

    def demander_carte(self):
        if self.attente_carte:
            return
        if not self.client_carte.service_is_ready():
            return
        self.attente_carte = True
        demande = self.client_carte.call_async(GetMap.Request())
        demande.add_done_callback(self.carte_callback)

    def carte_callback(self, future):
        self.attente_carte = False
        carte = future.result().map
        if carte.info.height == 0 or carte.info.width == 0:
            return

        libre, self.resolution = lire_carte(carte, self.resolution)
        self.origine_x = carte.info.origin.position.x
        self.origine_y = carte.info.origin.position.y
        self.libre = libre

    def case(self, x, y):
        i = int((y - self.origine_y) / self.resolution)
        j = int((x - self.origine_x) / self.resolution)
        if i < 0:
            i = 0
        if i > len(self.libre) - 1:
            i = len(self.libre) - 1
        if j < 0:
            j = 0
        if j > len(self.libre[0]) - 1:
            j = len(self.libre[0]) - 1
        return i, j

    def position(self, case):
        x = self.origine_x + (case[1] + 0.5) * self.resolution
        y = self.origine_y + (case[0] + 0.5) * self.resolution
        return x, y

    def case_libre(self, cout, case):
        if cout[case[0]][case[1]] < math.inf:
            return case
        meilleure = case
        meilleure_distance = math.inf
        for i in range(len(cout)):
            for j in range(len(cout[0])):
                if cout[i][j] < math.inf:
                    d = math.hypot(i - case[0], j - case[1])
                    if d < meilleure_distance:
                        meilleure_distance = d
                        meilleure = (i, j)
        return meilleure

    def ajouter_lidar(self, libre, x, y, cap):
        if self.scan is None:
            return
        lidar_x = x + 0.139 * math.cos(cap)
        lidar_y = y + 0.139 * math.sin(cap)
        for k in range(len(self.scan.ranges)):
            d = self.scan.ranges[k]
            if math.isinf(d) or math.isnan(d) or d < self.scan.range_min or d > 3.0:
                continue
            angle = cap + self.scan.angle_min + k * self.scan.angle_increment + math.pi
            obstacle_x = lidar_x + d * math.cos(angle)
            obstacle_y = lidar_y + d * math.sin(angle)
            i, j = self.case(obstacle_x, obstacle_y)
            libre[i][j] = False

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
        if math.hypot(x - self.uturn_x, y - self.uturn_y) < 0.5:
            self.aller = False
        if self.aller:
            but_x = self.uturn_x
            but_y = self.uturn_y
        else:
            but_x = self.depart[0]
            but_y = self.depart[1]

        libre = []
        for ligne in self.libre:
            libre.append(list(ligne))
        self.ajouter_lidar(libre, x, y, cap)
        distance = brushfire(libre)

        cout = creer_grille(len(libre), len(libre[0]), 0.0)
        for i in range(len(libre)):
            for j in range(len(libre[0])):
                d = distance[i][j] * self.resolution
                if d < self.marge:
                    cout[i][j] = math.inf
                else:
                    inconfort = (self.d_influence - d) / self.d_influence
                    if inconfort < 0.0:
                        inconfort = 0.0
                    cout[i][j] = self.resolution * (1 + self.alpha * inconfort)

        but = self.case_libre(cout, self.case(but_x, but_y))
        depart = self.case_libre(cout, self.case(x, y))
        pt = path_transform(cout, but)
        if pt[depart[0]][depart[1]] == math.inf:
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
