APP5 GRO830 - Equipe 11
Paquets et fichiers modifies ou ajoutes

racecar_behaviors
  Ajoutes
    racecar_behaviors/goal_planner.py      planification globale (transformee de chemin, Dijkstra depuis le but)
    racecar_behaviors/blob_approach.py     approche, centrage et photo des debris (arret 5,5 s)
    racecar_behaviors/u_turn.py            demi-tour au point UTURN_X, UTURN_Y (behavior_utils.py)
    racecar_behaviors/back_up.py           degagement quand l'arret d'urgence dure plus de 0,5 s (recul puis avance en braquant)
    racecar_behaviors/final_stop.py        arret au point de depart
    racecar_behaviors/rapport_debris.py    rapport de fin de mission (photos, trajets, report.txt)
    racecar_behaviors/behavior_utils.py    fonctions communes aux comportements
  Modifies
    racecar_behaviors/path_following.py    reecrit : suivi du chemin /plan (poursuite pure)
    racecar_behaviors/obstacle_detector.py arret a 0.75 m devant/derriere selon le sens du mouvement
    racecar_behaviors/blob_detector.py     position 3D du debris corrigee, min_area en parametre
    racecar_behaviors/libbehaviors.py      algorithme Brushfire
    launch/behaviors.launch.py             lancement des comportements et priorites
    launch/blob_detection.launch.py        couleur des debris (color_hue) et min_area
    setup.py                               nouveaux executables

racecar_navigation
  Modifie
    resource/dual_ekf_params.yaml          fusion IMU (vitesse de lacet) + odometrie des roues (vx, vy)
    launch/slam.launch.py                  argument delete_db pour effacer une carte

racecar_bringup
  Modifies
    launch/GRO830.launch.py                remappage de joy vers /joy
    launch/bringup.launch.py               port du LiDAR par identifiant

racecar_description
  Modifie
    urdf/racecar.gazebo                    steer_p_gain du plugin Ackermann (simulation)

racecar_teleop
  Modifie
    racecar_teleop/slash_teleop.py         LB + RT : mode lent a 0.4 m/s avant/arriere pour la cartographie

racecar_gazebo
  Modifie
    racecar_gazebo/cmd_vel_to_gazebo.py    conversion angle de braquage -> vitesse de lacet (simulation)

Priorites (cmd_vel_abtr_N)
  0 manette (LB + LT)
  1 obstacle_detector
  2 final_stop
  3 u_turn
  4 back_up
  5 blob_approach
  6 path_following

Resultats
  Le rapport de mission est ecrit dans ~/rapport_debris :
    debris_N.png   photo du debris N
    trajet_N.bmp   trajet depart -> debris N sur la carte
    carte_debris.png  tous les trajets
    report.txt     position x y dans la carte, photo, trajet
