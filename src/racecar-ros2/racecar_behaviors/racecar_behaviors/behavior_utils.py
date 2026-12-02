import math
from rclpy.time import Time


def angle_normalise(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def temps_du_scan(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9


def position_robot(tf_buffer):
    try:
        t = tf_buffer.lookup_transform('racecar/map', 'racecar/base_footprint', Time())
    except Exception:
        return None
    q = t.transform.rotation
    cap = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return t.transform.translation.x, t.transform.translation.y, cap


def position_debris(tf_buffer):
    try:
        t = tf_buffer.lookup_transform('racecar/base_footprint', 'racecar/object', Time())
    except Exception:
        return None
    return t.transform.translation.x, t.transform.translation.y


def espace_devant_derriere(msg, demi_largeur=0.3, lidar_vers_arriere=0.25):
    devant = 99.0
    derriere = 99.0
    for i in range(len(msg.ranges)):
        distance = msg.ranges[i]
        if math.isinf(distance) or math.isnan(distance) or distance < msg.range_min:
            continue
        angle = msg.angle_min + i * msg.angle_increment + math.pi
        x = distance * math.cos(angle)
        y = distance * math.sin(angle)
        if abs(y) > demi_largeur:
            continue
        if x > 0.0 and x < devant:
            devant = x
        if x < 0.0 and -x - lidar_vers_arriere < derriere:
            derriere = -x - lidar_vers_arriere
    return devant, derriere


# espace doit rester plus grand que l'arret d'urgence (0.75 m), sinon obstacle_detector bloque la manoeuvre
def manoeuvre(marche_avant, sens, devant, derriere, espace=0.85, vitesse=0.45, max_steering=0.52):
    if devant < espace and derriere < espace:
        marche_avant = devant > derriere
    elif marche_avant and devant < espace:
        marche_avant = False
    elif not marche_avant and derriere < espace:
        marche_avant = True

    if marche_avant:
        return marche_avant, vitesse, sens * max_steering
    return marche_avant, -vitesse, -sens * max_steering
