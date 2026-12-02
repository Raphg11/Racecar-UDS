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
from racecar_behaviors.goal_planner import brushfire, path_transform, descendre


class RapportDebris(Node):
    def __init__(self):
        super().__init__('rapport_debris')
        self.dossier = os.path.expanduser(self.declare_parameter('dossier', '~/rapport_debris').value)
        self.alpha = float(self.declare_parameter('alpha', 15.0).value)
        self.d_influence = float(self.declare_parameter('d_influence', 1.5).value)
        self.resolution = 0.2
        self.marge = 0.35
        os.makedirs(self.dossier, exist_ok=True)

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
            self.client_carte.call_async(GetMap.Request()).add_done_callback(self.carte_callback)

    def carte_callback(self, future):
        self.attente_carte = False
        if future.result().map.info.width > 0:
            self.carte = future.result().map

    def image_callback(self, msg):
        self.image = msg

    def photo_callback(self, msg):
        n = len(self.debris) + 1
        photo = 'debris_%d.png' % n
        if self.image is not None:
            cv2.imwrite(os.path.join(self.dossier, photo), self.bridge.imgmsg_to_cv2(self.image, 'bgr8'))
        self.debris.append((msg.point.x, msg.point.y, photo))
        self.get_logger().info('Photo %s enregistree' % photo)

    def fin_callback(self, msg):
        if not msg.data or self.fini or self.carte is None or self.depart is None:
            return
        self.fini = True

        info = self.carte.info
        h, w = info.height, info.width
        grille = np.array(self.carte.data).reshape(h, w)
        f = max(1, round(self.resolution / info.resolution))
        res = info.resolution * f
        blocs = grille[:h // f * f, :w // f * f].reshape(h // f, f, w // f, f)
        libre = ~np.any(blocs >= 50, axis=(1, 3)) & ~np.all(blocs < 0, axis=(1, 3))
        distance = brushfire(libre) * res
        cout = res * (1 + self.alpha * np.clip((self.d_influence - distance) / self.d_influence, 0, 1))
        cout[distance < self.marge] = math.inf
        ox, oy = info.origin.position.x, info.origin.position.y

        def case(x, y):
            i = min(max(int((y - oy) / res), 0), libre.shape[0] - 1)
            j = min(max(int((x - ox) / res), 0), libre.shape[1] - 1)
            if cout[i, j] < math.inf:
                return i, j
            libres = np.argwhere(cout < math.inf)
            return tuple(libres[np.argmin(np.hypot(libres[:, 0] - i, libres[:, 1] - j))])

        def pixel(x, y):
            return int((x - ox) / info.resolution), int((y - oy) / info.resolution)

        fond = np.full((h, w, 3), 128, dtype=np.uint8)
        fond[grille == 0] = (255, 255, 255)
        fond[grille >= 50] = (0, 0, 0)

        lignes = ['debris x y photo trajet longueur_m']
        tout = fond.copy()
        for n, (x, y, photo) in enumerate(self.debris, 1):
            pt = path_transform(cout, case(x, y))
            chemin = [(ox + (j + 0.5) * res, oy + (i + 0.5) * res) for i, j in descendre(pt, case(*self.depart))]
            chemin = [self.depart] + chemin + [(x, y)]
            longueur = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(chemin, chemin[1:]))

            image = fond.copy()
            for img in (image, tout):
                points = np.array([pixel(px, py) for px, py in chemin], dtype=np.int32)
                cv2.polylines(img, [points], False, (0, 0, 255), 2)
                cv2.circle(img, pixel(*self.depart), 6, (0, 200, 0), -1)
                cv2.circle(img, pixel(x, y), 6, (255, 0, 0), -1)
            trajet = 'trajet_%d.png' % n
            cv2.imwrite(os.path.join(self.dossier, trajet), cv2.flip(image, 0))
            lignes.append('%d %.2f %.2f %s %s %.2f' % (n, x, y, photo, trajet, longueur))

        cv2.imwrite(os.path.join(self.dossier, 'carte_debris.png'), cv2.flip(tout, 0))
        with open(os.path.join(self.dossier, 'debris.txt'), 'w') as fichier:
            fichier.write('\n'.join(lignes) + '\n')
        self.get_logger().info('Rapport ecrit dans %s (%d debris)' % (self.dossier, len(self.debris)))


def main(args=None):
    rclpy.init(args=args)
    node = RapportDebris()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
