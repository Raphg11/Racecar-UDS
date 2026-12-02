#!/usr/bin/env python

import heapq
import math
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from nav_msgs.srv import GetMap
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener
from racecar_behaviors.behavior_utils import position_robot


def carte_des_distances(libre):
    distances = np.zeros(libre.shape, dtype=int)
    front = ~libre
    valeur = 1
    while True:
        voisin = np.zeros(libre.shape, dtype=bool)
        voisin[1:, :] |= front[:-1, :]
        voisin[:-1, :] |= front[1:, :]
        voisin[:, 1:] |= front[:, :-1]
        voisin[:, :-1] |= front[:, 1:]
        nouveau = voisin & libre & (distances == 0)
        if not nouveau.any():
            break
        distances[nouveau] = valeur
        front = nouveau
        valeur = valeur + 1
    return distances


def a_etoile(cout, depart, arrivee):
    hauteur, largeur = cout.shape
    voisins = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
               (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    a_visiter = [(0.0, depart)]
    meilleur_cout = {depart: 0.0}
    parent = {}
    while a_visiter:
        _, cellule = heapq.heappop(a_visiter)
        if cellule == arrivee:
            chemin = [cellule]
            while cellule in parent:
                cellule = parent[cellule]
                chemin.append(cellule)
            chemin.reverse()
            return chemin
        i, j = cellule
        for di, dj, pas in voisins:
            ni, nj = i + di, j + dj
            if ni < 0 or nj < 0 or ni >= hauteur or nj >= largeur:
                continue
            if math.isinf(cout[ni, nj]):
                continue
            nouveau_cout = meilleur_cout[cellule] + pas * cout[ni, nj]
            if nouveau_cout < meilleur_cout.get((ni, nj), math.inf):
                meilleur_cout[(ni, nj)] = nouveau_cout
                parent[(ni, nj)] = cellule
                estimation = math.hypot(arrivee[0] - ni, arrivee[1] - nj)
                heapq.heappush(a_visiter, (nouveau_cout + estimation, (ni, nj)))
    return None


class GoalPlanner(Node):
    def __init__(self):
        super().__init__('goal_planner')
        self.point_demi_tour_x = float(self.declare_parameter('uturn_x', 13.5).value)
        self.point_demi_tour_y = float(self.declare_parameter('uturn_y', 2.1).value)
        self.resolution = 0.2
        self.marge_robot = 0.35
        self.cout_proche_mur = 3.0
        self.rayon_but = 1.5
        self.ecart_max = 0.6
        self.periode_replanif = 5.0

        self.cout = None
        self.origine_x = 0.0
        self.origine_y = 0.0
        self.depart_x = None
        self.depart_y = None
        self.aller = True
        self.chemin = []
        self.temps_plan = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.plan_pub = self.create_publisher(Path, 'plan', 1)
        self.demi_tour_sub = self.create_subscription(Bool, 'demi_tour', self.demi_tour_callback, 1)
        self.client_carte = self.create_client(GetMap, 'rtabmap/get_map')
        self.demande_en_cours = False
        self.timer = self.create_timer(1.0, self.boucle)

    def demi_tour_callback(self, msg):
        if msg.data and self.aller:
            self.aller = False
            self.chemin = []

    def demander_carte(self):
        if self.demande_en_cours or not self.client_carte.service_is_ready():
            return
        self.demande_en_cours = True
        future = self.client_carte.call_async(GetMap.Request())
        future.add_done_callback(self.carte_recue)

    def carte_recue(self, future):
        self.demande_en_cours = False
        carte = future.result().map
        hauteur = carte.info.height
        largeur = carte.info.width
        if hauteur == 0 or largeur == 0:
            return
        grille = np.reshape(np.array(carte.data), [hauteur, largeur])

        facteur = max(1, int(round(self.resolution / carte.info.resolution)))
        self.resolution = carte.info.resolution * facteur
        hauteur_r = hauteur // facteur
        largeur_r = largeur // facteur
        blocs = grille[:hauteur_r * facteur, :largeur_r * facteur]
        blocs = blocs.reshape(hauteur_r, facteur, largeur_r, facteur)
        occupe = np.any(blocs >= 50, axis=(1, 3))
        inconnu = np.all(blocs < 0, axis=(1, 3))
        libre = ~occupe & ~inconnu

        distances = carte_des_distances(libre) * self.resolution
        cout = np.full(libre.shape, math.inf)
        cout[libre] = 1.0 + self.cout_proche_mur / np.maximum(distances[libre], self.resolution)
        trop_proche = libre & (distances < self.marge_robot)
        cout[trop_proche] = cout[trop_proche] + 50.0

        self.cout = cout
        self.origine_x = carte.info.origin.position.x
        self.origine_y = carte.info.origin.position.y
        self.get_logger().info('Carte recue : %dx%d cellules de %.2f m' % (largeur_r, hauteur_r, self.resolution))

    def vers_cellule(self, x, y):
        j = int((x - self.origine_x) / self.resolution)
        i = int((y - self.origine_y) / self.resolution)
        hauteur, largeur = self.cout.shape
        return min(max(i, 0), hauteur - 1), min(max(j, 0), largeur - 1)

    def vers_metres(self, cellule):
        i, j = cellule
        return self.origine_x + (j + 0.5) * self.resolution, self.origine_y + (i + 0.5) * self.resolution

    def cellule_libre_proche(self, cellule):
        if not math.isinf(self.cout[cellule]):
            return cellule
        libres = np.argwhere(~np.isinf(self.cout))
        if len(libres) == 0:
            return cellule
        ecarts = np.hypot(libres[:, 0] - cellule[0], libres[:, 1] - cellule[1])
        plus_proche = libres[np.argmin(ecarts)]
        return int(plus_proche[0]), int(plus_proche[1])

    def ecart_au_chemin(self, x, y):
        if not self.chemin:
            return math.inf
        return min(math.hypot(px - x, py - y) for px, py in self.chemin)

    def boucle(self):
        if self.cout is None:
            self.demander_carte()
            return

        robot = position_robot(self.tf_buffer)
        if robot is None:
            return
        x, y, cap = robot
        maintenant = self.get_clock().now().nanoseconds / 1e9

        if self.depart_x is None:
            self.depart_x = x
            self.depart_y = y

        doit_planifier = False
        if self.aller and math.hypot(x - self.point_demi_tour_x, y - self.point_demi_tour_y) < self.rayon_but:
            self.aller = False
            doit_planifier = True
        if not self.chemin or self.ecart_au_chemin(x, y) > self.ecart_max:
            doit_planifier = True
        if self.temps_plan is None or maintenant - self.temps_plan > self.periode_replanif:
            doit_planifier = True
        if not doit_planifier:
            return

        if self.aller:
            but_x, but_y = self.point_demi_tour_x, self.point_demi_tour_y
        else:
            but_x, but_y = self.depart_x, self.depart_y

        depart = self.cellule_libre_proche(self.vers_cellule(x, y))
        arrivee = self.cellule_libre_proche(self.vers_cellule(but_x, but_y))
        cellules = a_etoile(self.cout, depart, arrivee)
        if cellules is None:
            self.get_logger().info('Aucun chemin trouve', throttle_duration_sec=5.0)
            return

        self.chemin = [self.vers_metres(c) for c in cellules]
        self.temps_plan = maintenant
        self.publier_chemin()

    def publier_chemin(self):
        message = Path()
        message.header.frame_id = 'racecar/map'
        message.header.stamp = self.get_clock().now().to_msg()
        for px, py in self.chemin:
            pose = PoseStamped()
            pose.header.frame_id = 'racecar/map'
            pose.pose.position.x = float(px)
            pose.pose.position.y = float(py)
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self.plan_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    goal_planner = GoalPlanner()
    rclpy.spin(goal_planner)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
