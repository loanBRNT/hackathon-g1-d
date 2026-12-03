# Demande de review : code destiné au G1-D

## Équipe

- Nom de l'équipe : Lamano
- Membres (nom et compte GitHub) : BERNAT LoanBRNT, LACAN brooss116, MERAND, ROLLAND
- Contact pendant le hackathon (Discord) : notloan

## Rendu

- Dépôt : https://github.com/loanBRNT/hackathon-g1-d
- Tag de la version : `review-v1`
- Commit : celui du tag, `git rev-parse review-v1^{commit}` (un fichier ne peut pas contenir le hash du commit qui le contient)
- Version précédente relue, et ce qui a changé depuis : aucune, première demande.

## Ce que fait le code sur le robot

- En une phrase : après avoir vérifié la liaison en lecture seule, `scripts/check_arm.py` amène le bras droit devant la
  caméra D435i par deux positions articulaires fixes, l'y maintient 3 s, le ramène par le même chemin à sa pose de
  départ mesurée, puis cesse de publier.
- Organes commandés :
  - [x] poignets (droit : moteurs 26, 27, 28)
  - [ ] pinces (31, 33 : présentes dans chaque `rt/lowcmd` mais maintenues à leur position mesurée, jamais déplacées)
  - [x] épaules et coudes (droit : moteurs 22 à 25)
  - [ ] torse (12 : maintenu à sa position mesurée, jamais déplacé)
  - [ ] colonne (jamais publiée)
  - [ ] châssis (jamais publié)

  Comme dans votre `exemple_pont_g1d.py`, chaque `rt/lowcmd` contient les 35 emplacements : ceux qui ne bougent pas
  gardent la position mesurée au démarrage, avec vos gains (bras gauche compris).
- Messages DDS lus et publiés, et fréquence :
  - lu : `rt/lowstate` (`unitree_hg` `LowState_`), à la fréquence du robot (500 Hz en simulation) ;
  - publié : `rt/lowcmd` (`unitree_hg` `LowCmd_`, CRC calculé), 250 Hz, uniquement avec `--send` ;
  - aucun autre topic. `scripts/check_connection.py` ne publie rien (aucun `ChannelPublisher`).
- Vitesse maximale envoyée, par articulation : épaules et coude droits 0,5 rad/s ; poignets droits 1,0 rad/s ;
  toutes les autres articulations 0 rad/s (maintenues). Limites configurées pour le pont : `config/robot.yaml:22-38`
  (0,5 rad/s torse, épaules, coudes ; 1,0 rad/s poignets ; 2,0 rad/s pinces, comme votre exemple).

## Comment le lancer

- Commande exacte en **dry-run** :
  ```
  python scripts/check_arm.py --profile real --real --interface <interface Ethernet> --camera-serial <n° de série D435i>
  ```
  Vérification préalable en lecture seule :
  ```
  python scripts/check_connection.py --profile real --real --interface <interface Ethernet> --camera-serial <n° de série D435i>
  ```
- Commande exacte pour envoyer au robot (demande en plus une validation au clavier avant le premier envoi) :
  ```
  python scripts/check_arm.py --profile real --real --interface <interface Ethernet> --camera-serial <n° de série D435i> --send
  ```
  `--real` est obligatoire pour le domaine DDS 0 : sans lui, rien ne se connecte (`src/g1d_control/dds.py:26`).
- Dépendances, versions figées : `requirements.txt` (fermeture complète, SDK Unitree figé au commit
  `814556d15970dd2ecf1c9984e845ca02ab07e206`), installées par `./tools/setup_env.sh`.
- Système testé : Ubuntu 24.04.5 LTS, Python 3.10.22, x86_64. Le code tourne sur notre PC relié au robot en Ethernet ;
  rien n'est installé ni lancé sur le robot. La D435i est branchée en USB sur ce PC.

## Fichiers à relire

Exécutés par les commandes ci-dessus :

- `scripts/check_arm.py`
- `scripts/check_connection.py`
- `src/g1d_control/__init__.py`
- `src/g1d_control/config.py`
- `src/g1d_control/dds.py`
- `src/g1d_control/bridge.py`
- `src/g1d_control/camera/__init__.py`
- `src/g1d_control/camera/base.py`
- `src/g1d_control/camera/realsense.py`
- `config/robot.yaml`
- `config/real.yaml`
- `config/check_arm.yaml`

Hors périmètre (présents dans le dépôt, mais ne tournent pas au robot) :

- `src/g1d_control/camera/sim_stream.py` et `config/sim.yaml` : profil simulation uniquement (domaine 1 sur `lo`)
- `scripts/view_camera.py`, `scripts/list_cameras.py` : caméra seule, n'ouvrent pas DDS
- `tools/setup_env.sh`, `requirements.txt`, `pyproject.toml` : installation

## Sécurité : répondez à chaque ligne

| Question | Réponse et endroit dans le code |
|---|---|
| D'où part la toute première consigne envoyée ? | De la pose **mesurée** : `arm()` attend `rt/lowstate` (`src/g1d_control/bridge.py:103`), refuse un état aberrant, non fini, hors bornes ou tout à 0 (`bridge.py:109`), puis recopie la position mesurée des 35 emplacements dans la commande (`bridge.py:116`). `start()` refuse de publier sans `arm()` (`bridge.py:126`). `check_arm.py` refuse aussi de bouger si la pose mesurée est à plus de 0,35 rad de la pose de repos (`scripts/check_arm.py:164`, `config/check_arm.yaml:11`). |
| Comment les vitesses sont-elles bornées, et à combien ? | À chaque cycle de 4 ms, chaque consigne avance d'au plus `max_speed × période` vers sa cible (`bridge.py:190-191`). `max_speed` par moteur dans `config/robot.yaml:22-38` : 0,5 rad/s torse, épaules et coudes ; 1,0 rad/s poignets ; 2,0 rad/s pinces. |
| Comment les butées articulaires sont-elles respectées ? | Toute cible est bornée avant d'être prise en compte (`bridge.py:134`, `config.py:30`). Bornes de `config/robot.yaml:22-38` : celles de votre exemple pour poignets et pinces (pince ≤ 5,2 rad), celles de l'URDF Unitree moins une marge pour les autres. Seuls les emplacements de `config/robot.yaml` sont pilotables (`KeyError` pour les autres, `bridge.py:134`). |
| Que fait le robot si on appuie sur Ctrl-C ? | Pendant le mouvement : retour par les positions déjà atteintes, en sens inverse, à vitesse limitée, jusqu'à la pose de départ, puis arrêt de l'envoi (`scripts/check_arm.py:190-196`, `check_arm.py:102`). SIGTERM fait de même (`check_arm.py:135`). Un Ctrl-C pendant le retour ne l'interrompt pas ; le deuxième Ctrl-C du lancement arrête l'envoi tout de suite, et le robot relâche alors ses moteurs (`check_arm.py:112-114`). |
| Que fait le robot si votre capteur (Leap, caméra, manette…) se tait ? | Caméra sans image pendant 1 s (`config/check_arm.yaml:14`) : abandon (`check_arm.py:75`), puis même retour que pour Ctrl-C. Sans image au démarrage : rien n'est publié (`check_arm.py:156`). |
| Que fait le robot si `rt/lowstate` se tait ? | Après 0,5 s de silence (`config/robot.yaml:13`), le pont continue d'envoyer sa dernière consigne, sans la faire évoluer : le bras tient (`bridge.py:182-188`). `check_arm.py` abandonne (`check_arm.py:68`) et lance le retour ; tant que le silence dure, le retour ne progresse pas, et au bout du délai prévu (temps de trajet + 2 s, `check_arm.py:78`) l'envoi s'arrête (`check_arm.py:108`) : le robot relâche alors ses moteurs. |
| Le fil qui publie vers le robot est-il séparé du calcul ? À quelle cadence publie-t-il ? | Oui : fil dédié `_loop` (`bridge.py:164`), 250 Hz (`config/robot.yaml:12`), qui ne fait que publier. Le programme ne fait que poser des cibles (`bridge.py:132`). Une exception dans ce fil est affichée et l'envoi continue (`bridge.py:169`). Mesuré en simulation : écart maximal entre deux envois de 4,6 à 5,0 ms (sorties ci-dessous). |
| Le dry-run est-il le comportement par défaut ? | Oui : `LowCmdBridge(send=False)` par défaut (`bridge.py:71`), publication seulement si `send` (`bridge.py:195-196`), option volontaire `--send` (`check_arm.py:133`). En dry-run, tout est calculé et la consigne est affichée deux fois par seconde avec la position mesurée (`check_arm.py:58`). |
| Que fait le script à la fin, avant de cesser de publier ? | Il ramène le bras à la pose de départ mesurée par le même chemin, à vitesse limitée (`check_arm.py:195`), puis arrête le fil de publication (`check_arm.py:196`, `bridge.py:214`). Le robot relâche ensuite ses moteurs, le bras étant revenu à sa pose de repos. |

Sécurité supplémentaire : si une articulation s'écarte de plus de 0,4 rad de sa consigne (`config/robot.yaml:14`, bras
bloqué ou poussé), la consigne du bras prend la position mesurée (le moteur cesse de pousser) et se fige
(`bridge.py:199-207`) ; `check_arm.py` abandonne (`check_arm.py:66`) et lance le retour.

## Ce qui a été testé

Le simulateur `unitree_mujoco` n'a pas de modèle G1-D. Nous avons donc écrit un simulateur MuJoCo du G1-D à partir de
l'URDF officiel Unitree (`unitree_ros`, `g1_d_with_dex1_1.urdf`). Il n'est pas inclus dans ce dépôt, et nous pouvons le
fournir. Il se comporte comme le robot vu du réseau :
- il publie `rt/lowstate` à 500 Hz avec vos numéros d'emplacement et un CRC valide ;
- il applique `rt/lowcmd` avec la loi `kp`/`kd` du message, et ignore les messages au CRC faux ;
- il relâche les moteurs après 0,3 s sans ordre ;
- il diffuse une D435i simulée.

Toutes les commandes ci-dessous ont tourné avec le profil simulation (domaine 1, interface `lo`), qui est le profil par
défaut.

**1. Lecture seule** : `python scripts/check_connection.py`
```
[connection] READ-ONLY, DDS domain 1 on lo
      12 torso_Joint                  q=-0.000  dq=-0.000  tau=+0.00
      15 left_shoulder_pitch_joint    q=+0.089  dq=-0.001  tau=+0.00
      16 left_shoulder_roll_joint     q=-0.032  dq=-0.002  tau=+0.00
      17 left_shoulder_yaw_joint      q=+0.200  dq=+0.000  tau=+0.00
      18 left_elbow_joint             q=+1.373  dq=+0.003  tau=+0.00
      19 left_wrist_roll_joint        q=+0.191  dq=+0.000  tau=+0.00
      20 left_wrist_pitch_joint       q=+0.074  dq=+0.003  tau=+0.00
      21 left_wrist_yaw_joint         q=-0.043  dq=+0.002  tau=+0.00
      22 right_shoulder_pitch_joint   q=+0.089  dq=-0.001  tau=+0.00
      23 right_shoulder_roll_joint    q=+0.032  dq=+0.002  tau=+0.00
      24 right_shoulder_yaw_joint     q=-0.200  dq=-0.000  tau=+0.00
      25 right_elbow_joint            q=+1.373  dq=+0.003  tau=+0.00
      26 right_wrist_roll_joint       q=-0.191  dq=-0.000  tau=+0.00
      27 right_wrist_pitch_joint      q=+0.074  dq=+0.003  tau=+0.00
      28 right_wrist_yaw_joint        q=+0.043  dq=-0.002  tau=+0.00
      31 left_dex1_finger_joint_1     q=+5.194  dq=-0.000  tau=+0.00
      33 right_dex1_finger_joint_1    q=+5.199  dq=+0.000  tau=+0.00
  [PASS] rt/lowstate received     last 1 ms ago, mode_machine=5
  [PASS] rt/lowstate rate         500 Hz
  [PASS] rt/lowstate CRC          crc=0xf36f0e2a
  [PASS] driven joints plausible  within limits, not all 0
  [PASS] camera frames            sim 640x480, fx=615.0
  [PASS] camera frame rate        30.5 fps
  [PASS] camera depth             97% valid pixels
[connection] ALL CHECKS PASSED
$ echo $?
0
```

**2. Dry-run** : `python scripts/check_arm.py` (rien n'est publié : la position mesurée ne bouge pas, la consigne avance par pas bornés)
```
[check] DDS domain 1 on lo, dry-run: nothing published
[check] camera sim OK, rt/lowstate OK; start pose [0.09, 0.04, -0.2, 1.38, -0.19, 0.08, 0.04]
[check] command  22:+0.000 23:-0.223 24:+0.000 25:+1.119 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.087 23:+0.037 24:-0.201 25:+1.380 26:-0.192 27:+0.082 28:+0.038
[check] command  22:+0.000 23:-0.489 24:+0.000 25:+0.853 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.086 23:+0.038 24:-0.202 25:+1.380 26:-0.192 27:+0.083 28:+0.037
[check] command  22:+0.000 23:-0.755 24:+0.000 25:+0.587 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.086 23:+0.039 24:-0.202 25:+1.381 26:-0.192 27:+0.084 28:+0.036
[check] command  22:+0.000 23:-1.021 24:+0.000 25:+0.321 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.086 23:+0.039 24:-0.202 25:+1.382 26:-0.192 27:+0.085 28:+0.035
[check] waypoint 1/2 reached
[check] command  22:-0.078 23:-1.122 24:+0.078 25:+0.222 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.085 23:+0.040 24:-0.202 25:+1.383 26:-0.193 27:+0.086 28:+0.034
[check] command  22:-0.344 23:-0.856 24:+0.344 25:-0.044 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.085 23:+0.040 24:-0.202 25:+1.384 26:-0.193 27:+0.086 28:+0.033
[check] command  22:-0.400 23:-0.800 24:+0.610 25:-0.310 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.084 23:+0.041 24:-0.203 25:+1.384 26:-0.193 27:+0.087 28:+0.032
[check] waypoint 2/2 reached
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.084 23:+0.041 24:-0.203 25:+1.385 26:-0.193 27:+0.088 28:+0.032
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.084 23:+0.042 24:-0.203 25:+1.386 26:-0.193 27:+0.089 28:+0.031
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.083 23:+0.042 24:-0.203 25:+1.386 26:-0.193 27:+0.089 28:+0.030
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.083 23:+0.042 24:-0.204 25:+1.387 26:-0.193 27:+0.090 28:+0.029
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.083 23:+0.042 24:-0.204 25:+1.387 26:-0.193 27:+0.090 28:+0.028
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.082 23:+0.043 24:-0.204 25:+1.388 26:-0.194 27:+0.091 28:+0.028
[check] publishing stopped (2803 commands, worst period 5.0 ms, thread error: None)
$ echo $?
0
```

**3. Envoi, déroulement complet** : `python scripts/check_arm.py --send`
```
[check] DDS domain 1 on lo, PUBLISHING
[check] camera sim OK, rt/lowstate OK; start pose [0.08, 0.04, -0.21, 1.39, -0.19, 0.1, 0.02]
[check] command  22:+0.000 23:-0.213 24:+0.000 25:+1.134 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.015 23:-0.167 24:-0.002 25:+1.173 26:-0.005 27:+0.008 28:+0.004
[check] command  22:+0.000 23:-0.481 24:+0.000 25:+0.866 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.018 23:-0.417 24:+0.006 25:+0.910 26:-0.001 27:+0.011 28:+0.004
[check] command  22:+0.000 23:-0.745 24:+0.000 25:+0.602 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.051 23:-0.649 24:+0.032 25:+0.662 26:-0.001 27:+0.026 28:+0.023
[check] command  22:+0.000 23:-0.995 24:+0.000 25:+0.352 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.030 23:-0.906 24:+0.026 25:+0.397 26:-0.001 27:+0.016 28:+0.012
[check] waypoint 1/2 reached
[check] command  22:-0.060 23:-1.140 24:+0.060 25:+0.240 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.002 23:-1.109 24:+0.061 25:+0.285 26:-0.000 27:+0.012 28:+0.011
[check] command  22:-0.312 23:-0.888 24:+0.312 25:-0.012 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:-0.235 23:-0.869 24:+0.319 25:+0.037 26:-0.000 27:+0.013 28:+0.011
[check] command  22:-0.400 23:-0.800 24:+0.576 25:-0.276 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:-0.348 23:-0.771 24:+0.581 25:-0.226 26:-0.000 27:+0.015 28:+0.010
[check] waypoint 2/2 reached
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:-0.352 23:-0.779 24:+0.823 25:-0.373 26:-0.000 27:+0.016 28:+0.010
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:-0.353 23:-0.781 24:+0.827 25:-0.373 26:-0.000 27:+0.016 28:+0.009
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:-0.354 23:-0.782 24:+0.828 25:-0.374 26:+0.000 27:+0.017 28:+0.009
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:-0.354 23:-0.783 24:+0.828 25:-0.374 26:+0.000 27:+0.017 28:+0.009
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:-0.354 23:-0.783 24:+0.828 25:-0.374 26:+0.000 27:+0.017 28:+0.009
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:-0.354 23:-0.783 24:+0.828 25:-0.374 26:+0.000 27:+0.017 28:+0.009
[check] OK: image changed on 27% (arm in view?); images: /home/loan/hackaton/g1d_box_pick/outputs/check_arm/before.png, /home/loan/hackaton/g1d_box_pick/outputs/check_arm/at_pose.png
[check] publishing stopped (2810 commands, worst period 5.0 ms, thread error: None)
$ echo $?
0
```

**4. Ctrl-C pendant le mouvement** : `python scripts/check_arm.py --send`, Ctrl-C juste après « waypoint 1/2 reached »
```
[check] DDS domain 1 on lo, PUBLISHING
[check] camera sim OK, rt/lowstate OK; start pose [0.07, 0.05, -0.21, 1.4, -0.2, 0.1, 0.01]
[check] command  22:+0.000 23:-0.211 24:+0.000 25:+1.140 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.015 23:-0.165 24:-0.003 25:+1.179 26:-0.005 27:+0.008 28:+0.002
[check] command  22:+0.000 23:-0.461 24:+0.000 25:+0.890 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.018 23:-0.399 24:+0.005 25:+0.933 26:-0.001 27:+0.010 28:+0.004
[check] command  22:+0.000 23:-0.729 24:+0.000 25:+0.622 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.042 23:-0.636 24:+0.026 25:+0.679 26:-0.001 27:+0.021 28:+0.017
[check] command  22:+0.000 23:-0.995 24:+0.000 25:+0.356 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.031 23:-0.905 24:+0.025 25:+0.403 26:-0.001 27:+0.016 28:+0.012
[check] waypoint 1/2 reached
[check] ABORT: interrupted: going back to the start pose
[check] publishing stopped (1252 commands, worst period 4.6 ms, thread error: None)
$ echo $?
2
```
Position mesurée du bras droit juste après (bras revenu à sa pose de départ `[0.07, 0.05, -0.21, 1.4, -0.2, 0.1, 0.01]`) :
`22:+0.075 23:+0.048 24:-0.213 25:+1.398 26:-0.198 27:+0.103 28:+0.004`

**5. Profil robot sans `--real`** : `python scripts/check_arm.py --profile real`
```
[check] nothing published: real robot profile: pass --real / allow_real=True explicitly
$ echo $?
1
```

**6. Tests automatiques contre le simulateur** (dans notre dépôt de développement) : `python -m pytest -v`. Chaque
situation d'arrêt ci-dessus est provoquée pour de vrai : signal envoyé au processus, flux caméra coupé, simulateur tué,
bras bloqué contre la table, état aberrant.
```
tests/test_config.py::test_slot_numbering_matches_innocate PASSED
tests/test_config.py::test_gains_and_bounds_are_innocates PASSED
tests/test_config.py::test_limits_inside_urdf PASSED
tests/test_config.py::test_mjcf_matches_config PASSED
tests/test_config.py::test_profiles_never_mix_sim_and_robot PASSED
tests/test_config.py::test_realsense_selection PASSED
tests/test_config.py::test_frame_wire_format_roundtrip PASSED
tests/test_grasp.py::test_camera_mount_matches_simulation[config] PASSED
tests/test_grasp.py::test_camera_mount_matches_simulation[other] PASSED
tests/test_grasp.py::test_grasps_on_the_side_walls[config-0.0] PASSED
tests/test_grasp.py::test_grasps_on_the_side_walls[config-30.0] PASSED
tests/test_grasp.py::test_grasps_on_the_side_walls[other-0.0] PASSED
tests/test_grasp.py::test_grasps_on_the_side_walls[other-30.0] PASSED
tests/test_grasp.py::test_symmetric_crate_pose_gives_the_same_grasps PASSED
tests/test_grasp.py::test_crate_turned_by_90_deg_uses_the_other_walls PASSED
tests/test_grasp.py::test_upside_down_crate_is_refused PASSED
tests/test_grasp.py::test_simulated_crate_matches_task_config PASSED
tests/test_safety.py::test_bridge_refuses_implausible_state[0.0] PASSED
tests/test_safety.py::test_bridge_refuses_implausible_state[nan] PASSED
tests/test_safety.py::test_blocked_arm_freezes_the_command PASSED
tests/test_safety.py::test_check_arm_dry_run_does_not_move PASSED
tests/test_safety.py::test_check_arm_goes_to_the_camera_and_back PASSED
tests/test_safety.py::test_check_arm_interrupted_goes_back[ctrl-c] PASSED
tests/test_safety.py::test_check_arm_interrupted_goes_back[sigterm] PASSED
tests/test_safety.py::test_check_arm_second_interrupt_stops_at_once PASSED
tests/test_safety.py::test_check_arm_ctrl_c_during_the_way_back_does_not_stop_it PASSED
tests/test_safety.py::test_check_arm_refuses_a_start_pose_far_from_rest PASSED
tests/test_safety.py::test_check_arm_without_camera_publishes_nothing PASSED
tests/test_safety.py::test_check_arm_camera_lost_goes_back PASSED
tests/test_safety.py::test_check_arm_robot_silent_holds_then_stops PASSED
tests/test_safety.py::test_read_only_scripts_cannot_publish[scripts/check_connection.py] PASSED
tests/test_safety.py::test_read_only_scripts_cannot_publish[scripts/view_camera.py] PASSED
tests/test_safety.py::test_read_only_scripts_cannot_publish[scripts/list_cameras.py] PASSED
tests/test_safety.py::test_check_connection_passes_on_the_simulator PASSED
tests/test_safety.py::test_check_connection_fails_without_robot PASSED
tests/test_sim_dds.py::test_lowstate_like_the_robot PASSED
tests/test_sim_dds.py::test_bad_crc_is_ignored PASSED
tests/test_sim_dds.py::test_bridge_dry_run_publishes_nothing PASSED
tests/test_sim_dds.py::test_bridge_holds_the_measured_pose PASSED
tests/test_sim_dds.py::test_lowcmd_is_followed_rate_limited PASSED
tests/test_sim_dds.py::test_camera_stream PASSED
======================== 41 passed in 115.22s (0:01:55) ========================
```

**7. Linter** : `ruff check --select E,F,W,B,UP,SIM,I --line-length 120 --target-version py310 src/g1d_control scripts`
```
All checks passed!
```

## Ce qui n'a PAS été testé

- **Rien n'a tourné sur le vrai robot ni sur votre réseau.** Le format de `rt/lowstate` (numéros des emplacements,
  `mode_machine` recopié) vient de vos consignes et du SDK, pas d'une mesure sur le G1-D.
- **Le code de la vraie D435i (`camera/realsense.py`) n'a jamais lu d'image** : nous n'avions pas la caméra. Seules
  la logique de choix de l'appareil (n° de série ou port USB) et la détection « aucune caméra branchée » ont tourné.
- **Pas testé contre `unitree_mujoco`**, qui n'a pas de modèle G1-D : seulement contre notre simulateur.
- **Le trajet** n'a été validé que dans notre scène simulée : colonne en bas, table à 6 cm devant la base, départ
  depuis la pose de repos Unitree, au moins 7 cm de marge. Les **collisions du bras avec le corps du robot ne sont pas
  simulées** : le trajet garde la main droite du côté droit du torse, mais ce n'est pas une vérification de collision.
- **La dynamique réelle** (frottements, affaissement avec `kp` = 80) peut différer : le seuil d'écart de 0,4 rad n'a
  pas été réglé sur le robot.
- **Le comportement du robot** sans `rt/lowcmd` (relâchement après ~0,3 s) est repris de vos consignes ; le
  simulateur l'imite, nous ne l'avons pas observé.
- **Les emplacements non pilotés** (dont 4 et 10, `kp` = 80 comme dans votre exemple) sont remplis comme dans votre
  exemple ; leur rôle sur le G1-D n'est pas connu de nous.
