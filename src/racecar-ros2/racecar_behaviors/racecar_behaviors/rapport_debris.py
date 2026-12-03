#!/usr/bin/env python

import math
import os
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from nav_msgs.srv import GetMap
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener
from racecar_behaviors.behavior_utils import position_robot
from racecar_behaviors.goal_planner import creer_grille, lire_carte, brushfire, path_transform, descendre


class RapportDebris(Node):
    def __init__(self):
        super().__init__('rapport_debris')
        self.dossier = os.path.expanduser('~/rapport_debris')
        os.makedirs(self.dossier, exist_ok=True)
        self.alpha = 15.0
        self.d_influence = 1.5
        self.resolution = 0.2
        self.marge = 0.35

        self.bridge = CvBridge()
        self.image = None
        self.debris = []
        self.depart = None
        self.carte = None
        self.attente_carte = False
        self.fini = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Image, 'raspicam_node/image', self.image_callback, 1)
        self.create_subscription(PointStamped, 'photo_debris', self.photo_callback, 10)
        self.create_subscription(Bool, 'fin_mission', self.fin_callback, 1)
        self.client_carte = self.create_client(GetMap, 'rtabmap/get_map')
        self.create_timer(1.0, self.boucle)

    def boucle(self):
        if self.depart is None:
            robot = position_robot(self.tf_buffer)
            if robot is not None:
                self.depart = (robot[0], robot[1])

        if self.carte is None and not self.attente_carte and self.client_carte.service_is_ready():
            self.attente_carte = True
            demande = self.client_carte.call_async(GetMap.Request())
            demande.add_done_callback(self.carte_callback)

    def carte_callback(self, future):
        self.attente_carte = False
        carte = future.result().map
        if carte.info.width > 0:
            self.carte = carte

    def image_callback(self, msg):
        self.image = msg

    def photo_callback(self, msg):
        numero = len(self.debris) + 1
        photo = 'debris_' + str(numero) + '.png'
        if self.image is not None:
            image = self.bridge.imgmsg_to_cv2(self.image, 'bgr8')
            cv2.imwrite(os.path.join(self.dossier, photo), image)
        self.debris.append((msg.point.x, msg.point.y, photo))

    def case(self, x, y):
        i = int((y - self.origine_y) / self.resolution)
        j = int((x - self.origine_x) / self.resolution)
        if i < 0:
            i = 0
        if i > len(self.cout) - 1:
            i = len(self.cout) - 1
        if j < 0:
            j = 0
        if j > len(self.cout[0]) - 1:
            j = len(self.cout[0]) - 1

        if self.cout[i][j] < math.inf:
            return i, j
        meilleure = (i, j)
        meilleure_distance = math.inf
        for a in range(len(self.cout)):
            for b in range(len(self.cout[0])):
                if self.cout[a][b] < math.inf:
                    d = math.hypot(a - i, b - j)
                    if d < meilleure_distance:
                        meilleure_distance = d
                        meilleure = (a, b)
        return meilleure

    def pixel(self, x, y):
        colonne = int((x - self.origine_x) / self.carte.info.resolution)
        ligne = int((y - self.origine_y) / self.carte.info.resolution)
        return colonne, ligne

    def dessiner(self, image, chemin, debris_x, debris_y):
        points = []
        for x, y in chemin:
            points.append(self.pixel(x, y))
        points = np.array(points, dtype=np.int32)
        cv2.polylines(image, [points], False, (0, 0, 255), 2)
        cv2.circle(image, self.pixel(self.depart[0], self.depart[1]), 6, (0, 200, 0), -1)
        cv2.circle(image, self.pixel(debris_x, debris_y), 6, (255, 0, 0), -1)

    def fin_callback(self, msg):
        if not msg.data or self.fini or self.carte is None or self.depart is None:
            return
        self.fini = True

        self.origine_x = self.carte.info.origin.position.x
        self.origine_y = self.carte.info.origin.position.y
        libre, self.resolution = lire_carte(self.carte, self.resolution)
        distance = brushfire(libre)

        self.cout = creer_grille(len(libre), len(libre[0]), 0.0)
        for i in range(len(libre)):
            for j in range(len(libre[0])):
                d = distance[i][j] * self.resolution
                if d < self.marge:
                    self.cout[i][j] = math.inf
                else:
                    inconfort = (self.d_influence - d) / self.d_influence
                    if inconfort < 0.0:
                        inconfort = 0.0
                    self.cout[i][j] = self.resolution * (1 + self.alpha * inconfort)

        grille = np.reshape(self.carte.data, [self.carte.info.height, self.carte.info.width])
        fond = np.full((self.carte.info.height, self.carte.info.width, 3), 128, dtype=np.uint8)
        fond[grille == 0] = (255, 255, 255)
        fond[grille >= 50] = (0, 0, 0)
        toute_la_carte = fond.copy()

        texte = 'debris x y photo trajet longueur_m\n'
        numero = 0
        for debris_x, debris_y, photo in self.debris:
            numero = numero + 1
            pt = path_transform(self.cout, self.case(debris_x, debris_y))
            cases = descendre(pt, self.case(self.depart[0], self.depart[1]))

            chemin = [self.depart]
            for i, j in cases:
                x = self.origine_x + (j + 0.5) * self.resolution
                y = self.origine_y + (i + 0.5) * self.resolution
                chemin.append((x, y))
            chemin.append((debris_x, debris_y))

            longueur = 0.0
            for k in range(len(chemin) - 1):
                longueur = longueur + math.hypot(chemin[k + 1][0] - chemin[k][0], chemin[k + 1][1] - chemin[k][1])

            image = fond.copy()
            self.dessiner(image, chemin, debris_x, debris_y)
            self.dessiner(toute_la_carte, chemin, debris_x, debris_y)
            trajet = 'trajet_' + str(numero) + '.png'
            cv2.imwrite(os.path.join(self.dossier, trajet), cv2.flip(image, 0))

            texte = texte + '%d %.2f %.2f %s %s %.2f\n' % (numero, debris_x, debris_y, photo, trajet, longueur)

        cv2.imwrite(os.path.join(self.dossier, 'carte_debris.png'), cv2.flip(toute_la_carte, 0))
        fichier = open(os.path.join(self.dossier, 'debris.txt'), 'w')
        fichier.write(texte)
        fichier.close()


def main(args=None):
    rclpy.init(args=args)
    node = RapportDebris()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
