# Demande de review : code destiné au G1-D

## Équipe

- Nom de l'équipe : **À COMPLÉTER**
- Membres (nom et compte GitHub) : **À COMPLÉTER**
- Contact pendant le hackathon (Discord) : **À COMPLÉTER**

## Rendu

- Dépôt : **À COMPLÉTER** (URL GitHub)
- Tag de la version : `review-v2`
- Commit : celui du tag, `git rev-parse review-v2^{commit}` (un fichier ne peut pas contenir le hash du commit qui le contient)
- Version précédente relue : `review-v1` (commit `7965f87`), 18,5/20, GO. Ce qui a changé :
  - les six points de votre relecture sont corrigés (section suivante) ;
  - ajout de la localisation de la caisse, **en lecture seule et sans DDS** : `scripts/locate_crate.py` lit vos flux
    couleur et profondeur, et un service de pose (FoundationPose, sur le GPU de notre PC) renvoie la pose de la
    caisse. Aucun mouvement n'en dépend encore.

## Réponses à la relecture `review-v1`

| Point | Correction | Preuve |
|---|---|---|
| 🟠 1 Caméra débranchée | La caméra n'est plus débranchée : le code lit les flux que le robot diffuse déjà, `:55555` (JPEG) et `:55565` (profondeur zstd alignée) (`src/g1d_control/camera/robot_stream.py:26`), adresses dans `config/real.yaml`. Format repris du code source de `teleimager` | `test_depth_stream_format_of_teleimager`, `test_camera_stream_like_the_robot` ; sortie 1 ci-dessous |
| 🟠 2 Zone à droite | Rappel dans la validation demandée avant le premier envoi (`scripts/check_arm.py:184`), README et en-tête du script | – |
| 🟠 3 Tests et simulateur hors du dépôt | Ils sont dans le dépôt : `src/g1d_sim/`, `sim/`, `assets/` (URDF Unitree), `tests/` | Clone vierge, `./tools/setup_env.sh --sim`, `python -m pytest` : **56 passed** (sortie 7) |
| 🟡 1 Rafale après un retard | `next_t = max(next_t + self.period, time.monotonic())` (`src/g1d_control/bridge.py:218`) | `test_publishing_thread_does_not_burst_after_a_stall` : un retard de 100 ms, puis au plus 7 cycles dans les 20 ms suivantes (5 attendus) |
| 🟡 2 Publieur en dry-run | Le publieur `rt/lowcmd` n'est créé qu'avec `send=True` (`src/g1d_control/bridge.py:118-121`) | `test_dry_run_bridge_declares_no_writer` |
| 🟡 3 `ruff` | Docstrings au format Google sur tout le code relu ; configuration dans `pyproject.toml` (`E,F,W,B,UP,SIM,I,D`, `convention = "google"`) | `ruff check .` : `All checks passed!` (sortie 8) |

## Ce que fait le code sur le robot

- En une phrase : après une vérification de la liaison en lecture seule, `scripts/check_arm.py` amène le bras droit
  devant la caméra de tête par deux positions articulaires fixes, l'y maintient 3 s, le ramène par le même chemin à
  sa pose de départ mesurée, puis cesse de publier. Séparément, `scripts/locate_crate.py` calcule la pose de la
  caisse et des prises **sans rien envoyer au robot** (aucun canal DDS).
- Organes commandés :
  - [x] poignets (droit : moteurs 26, 27, 28)
  - [ ] pinces (31, 33 : présentes dans chaque `rt/lowcmd`, maintenues à leur position mesurée, jamais déplacées)
  - [x] épaules et coudes (droit : moteurs 22 à 25)
  - [ ] torse (12 : maintenu à sa position mesurée, jamais déplacé)
  - [ ] colonne (jamais publiée)
  - [ ] châssis (jamais publié)

  Comme dans votre `exemple_pont_g1d.py`, chaque `rt/lowcmd` contient les 35 emplacements : ceux qui ne bougent pas
  gardent la position mesurée au démarrage, avec vos gains (bras gauche compris).
- Messages DDS lus et publiés, et fréquence :
  - lu : `rt/lowstate` (`unitree_hg` `LowState_`), à la fréquence du robot (500 Hz en simulation) ;
  - publié : `rt/lowcmd` (`unitree_hg` `LowCmd_`, CRC calculé), 250 Hz, uniquement avec `--send` ;
  - aucun autre topic DDS. `scripts/check_connection.py` ne publie rien (aucun `ChannelPublisher`).
  - Hors DDS, en lecture seule : les flux que le robot diffuse déjà (`teleimager`, sockets ZeroMQ SUB) : couleur
    `tcp://192.168.123.164:55555` (une image JPEG par message) et profondeur alignée `:55565` (pour la localisation).
  - `scripts/locate_crate.py` envoie en plus les images, en HTTP, au service de pose qui tourne sur **notre** PC
    (`127.0.0.1:8080`). Ce service n'ouvre aucune caméra et ne contacte jamais le robot.
- Vitesse maximale envoyée, par articulation : épaules et coude droits 0,5 rad/s ; poignets droits 1,0 rad/s ;
  toutes les autres articulations 0 rad/s (maintenues). Limites du pont, par moteur : `config/robot.yaml:22-38`.
- **Zone de sécurité** : le point 1 tend le bras droit à environ 60 cm sur le côté. Personne à moins d'1 m à droite
  du robot ; le programme le rappelle dans la validation demandée avant le premier envoi (`scripts/check_arm.py:184`).

## Comment le lancer

- Commande exacte en **dry-run** :
  ```
  python scripts/check_arm.py --profile real --real --interface <interface Ethernet>
  ```
  Vérification préalable en lecture seule :
  ```
  python scripts/check_connection.py --profile real --real --interface <interface Ethernet>
  ```
- Commande exacte pour envoyer au robot (demande en plus une validation au clavier avant le premier envoi) :
  ```
  python scripts/check_arm.py --profile real --real --interface <interface Ethernet> --send
  ```
  Localisation de la caisse (lecture seule, service de pose lancé, voir `perception/README.md`) :
  ```
  python scripts/locate_crate.py --profile real
  ```
  `--real` est obligatoire pour le domaine DDS 0 : sans lui, rien ne se connecte (`src/g1d_control/dds.py:26`).
- Dépendances, versions figées : `requirements.txt` (fermeture complète, SDK Unitree figé au commit
  `814556d15970dd2ecf1c9984e845ca02ab07e206`), installées par `./tools/setup_env.sh`.
- Système testé : Ubuntu 24.04.5 LTS, Python 3.10.22, x86_64. Le code tourne sur notre PC relié au robot en
  Ethernet ; rien n'est installé ni lancé sur le robot, rien n'y est débranché. Service de pose : Docker + GPU NVIDIA
  (testé sur RTX 2000 Ada, 8 Go).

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
- `src/g1d_control/camera/robot_stream.py`
- `config/robot.yaml`
- `config/real.yaml`
- `config/check_arm.yaml`

Exécutés par `locate_crate.py` (lecture seule, aucun DDS) : `scripts/locate_crate.py`,
`src/g1d_control/localization.py`, `src/g1d_control/grasp.py`, `src/g1d_control/transforms.py`,
`src/g1d_control/camera/robot_stream.py`, `config/task.yaml`.

Hors périmètre (présents dans le dépôt, mais ne tournent pas au robot) :

- `perception/` : service de pose (Docker, GPU de notre PC) ; reçoit des images, ne contacte jamais le robot
- `src/g1d_sim/`, `sim/`, `assets/`, `tests/` : simulateur et tests (domaine 1 sur `lo`)
- `src/g1d_control/camera/sim_stream.py` et `config/sim.yaml` : profil simulation uniquement
- `src/g1d_control/camera/realsense.py`, `scripts/list_cameras.py` : D435i branchée en USB sur le PC, non utilisée
- `scripts/view_camera.py` : affichage de la caméra, n'ouvre pas DDS
- `tools/`, `requirements.txt`, `pyproject.toml` : installation et génération des modèles

## Sécurité : répondez à chaque ligne

| Question | Réponse et endroit dans le code |
|---|---|
| D'où part la toute première consigne envoyée ? | De la pose **mesurée** : `arm()` attend `rt/lowstate` (`src/g1d_control/bridge.py:128`), refuse un état aberrant, non fini, hors bornes ou tout à 0 (`src/g1d_control/bridge.py:134`), puis recopie la position mesurée des 35 emplacements dans la commande (`src/g1d_control/bridge.py:141`). `start()` refuse de publier sans `arm()` (`src/g1d_control/bridge.py:156`). `check_arm.py` refuse aussi de bouger si la pose mesurée est à plus de 0,35 rad de la pose de repos (`scripts/check_arm.py:180`, `config/check_arm.yaml:11`). |
| Comment les vitesses sont-elles bornées, et à combien ? | À chaque cycle de 4 ms, chaque consigne avance d'au plus `max_speed × période` vers sa cible (`src/g1d_control/bridge.py:232-233`). `max_speed` par moteur (`config/robot.yaml:22-38`) : 0,5 rad/s torse, épaules et coudes ; 1,0 rad/s poignets ; 2,0 rad/s pinces. |
| Comment les butées articulaires sont-elles respectées ? | Toute cible est bornée avant d'être prise en compte (`src/g1d_control/bridge.py:164`, `src/g1d_control/config.py:31`). Bornes par moteur (`config/robot.yaml:22-38`) : celles de votre exemple pour poignets et pinces (pince ≤ 5,2 rad), celles de l'URDF Unitree moins une marge pour les autres. Seuls ces emplacements sont pilotables : tout autre numéro lève `KeyError` (même ligne `src/g1d_control/bridge.py:164`). |
| Que fait le robot si on appuie sur Ctrl-C ? | Pendant le mouvement : retour par les positions déjà atteintes, en sens inverse, à vitesse limitée, jusqu'à la pose de départ, puis arrêt de l'envoi (`scripts/check_arm.py:206`, `scripts/check_arm.py:211`). SIGTERM fait de même (`scripts/check_arm.py:151`). Un Ctrl-C pendant le retour ne l'interrompt pas ; le deuxième Ctrl-C du lancement arrête l'envoi tout de suite, et le robot relâche alors ses moteurs (`scripts/check_arm.py:126-128`). |
| Que fait le robot si votre capteur (Leap, caméra, manette…) se tait ? | Caméra sans image pendant 2 s (`config/check_arm.yaml:14`) : abandon (`scripts/check_arm.py:89`), puis même retour que pour Ctrl-C. Sans image au démarrage : rien n'est publié (`scripts/check_arm.py:172`). La caméra ne sert qu'à vérifier, après coup, que le bras est entré dans l'image : aucun mouvement n'en dépend. |
| Que fait le robot si `rt/lowstate` se tait ? | Après 0,5 s de silence (`config/robot.yaml:13`), le pont continue d'envoyer sa dernière consigne sans la faire évoluer : le bras tient (`src/g1d_control/bridge.py:224-230`). `check_arm.py` abandonne (`scripts/check_arm.py:82`) et lance le retour ; tant que le silence dure, le retour ne progresse pas, et au bout du délai prévu (temps de trajet + 2 s, `scripts/check_arm.py:92`) l'envoi s'arrête (`scripts/check_arm.py:122`) : le robot relâche alors ses moteurs. |
| Le fil qui publie vers le robot est-il séparé du calcul ? À quelle cadence publie-t-il ? | Oui : fil dédié `_loop` (`src/g1d_control/bridge.py:206`), 250 Hz (`config/robot.yaml:12`), qui ne fait que publier. Le programme ne fait que poser des cibles (`src/g1d_control/bridge.py:162`). Une exception dans ce fil est affichée et l'envoi continue (`src/g1d_control/bridge.py:211`). Un retard ne provoque pas de rafale : le cycle suivant repart de l'instant présent (`src/g1d_control/bridge.py:218`). Mesuré en simulation : écart maximal entre deux envois de 4,9 à 7,1 ms (sorties ci-dessous ; 7,1 ms avec le service de pose sur le même GPU). |
| Le dry-run est-il le comportement par défaut ? | Oui : `LowCmdBridge(send=False)` par défaut (`src/g1d_control/bridge.py:89`) ; en dry-run le publieur `rt/lowcmd` n'est même pas créé (`src/g1d_control/bridge.py:118`) et rien n'est écrit (`src/g1d_control/bridge.py:237-238`), option volontaire `--send` (`scripts/check_arm.py:149`). En dry-run, tout est calculé et la consigne est affichée deux fois par seconde avec la position mesurée (`scripts/check_arm.py:76`). |
| Que fait le script à la fin, avant de cesser de publier ? | Il ramène le bras à la pose de départ mesurée par le même chemin, à vitesse limitée (`scripts/check_arm.py:211`), puis arrête le fil de publication (`scripts/check_arm.py:212`, `src/g1d_control/bridge.py:256`). Le robot relâche ensuite ses moteurs, le bras étant revenu à sa pose de repos. |

Sécurité supplémentaire : si une articulation s'écarte de plus de 0,4 rad de sa consigne (`config/robot.yaml:14`,
bras bloqué ou poussé), la consigne du bras prend la position mesurée (le moteur cesse de pousser) et se fige
(`src/g1d_control/bridge.py:241-249`) ; `check_arm.py` abandonne (`scripts/check_arm.py:80`) et
lance le retour.

## Ce qui a été testé

Le simulateur `unitree_mujoco` n'a pas de modèle G1-D. Nous avons donc écrit un simulateur MuJoCo du G1-D à partir
de l'URDF officiel Unitree (`unitree_ros`, `g1_d_with_dex1_1.urdf`), **inclus dans ce dépôt** (`src/g1d_sim/`). Il se
comporte comme le robot vu du réseau :
- il publie `rt/lowstate` à 500 Hz avec vos numéros d'emplacement et un CRC valide ;
- il applique `rt/lowcmd` avec la loi `kp`/`kd` du message, et ignore les messages au CRC faux ;
- il relâche les moteurs après 0,3 s sans ordre ;
- il diffuse la caméra comme `teleimager` : couleur JPEG et profondeur zstd alignée ;
- la caisse y est le modèle CAO de la vraie caisse, celui que cherche FoundationPose.

Toutes les commandes ci-dessous ont tourné avec le profil simulation (domaine 1, interface `lo`), qui est le profil
par défaut.

**1. Lecture seule** : `python scripts/check_connection.py`
```
[connection] READ-ONLY, DDS domain 1 on lo
      12 torso_Joint                  q=-0.000  dq=-0.000  tau=+0.00
      15 left_shoulder_pitch_joint    q=+0.088  dq=-0.001  tau=+0.00
      16 left_shoulder_roll_joint     q=-0.034  dq=-0.002  tau=+0.00
      17 left_shoulder_yaw_joint      q=+0.201  dq=+0.000  tau=+0.00
      18 left_elbow_joint             q=+1.375  dq=+0.002  tau=+0.00
      19 left_wrist_roll_joint        q=+0.192  dq=+0.000  tau=+0.00
      20 left_wrist_pitch_joint       q=+0.077  dq=+0.003  tau=+0.00
      21 left_wrist_yaw_joint         q=-0.041  dq=+0.002  tau=+0.00
      22 right_shoulder_pitch_joint   q=+0.088  dq=-0.001  tau=+0.00
      23 right_shoulder_roll_joint    q=+0.034  dq=+0.002  tau=+0.00
      24 right_shoulder_yaw_joint     q=-0.201  dq=-0.000  tau=+0.00
      25 right_elbow_joint            q=+1.375  dq=+0.002  tau=+0.00
      26 right_wrist_roll_joint       q=-0.192  dq=-0.000  tau=+0.00
      27 right_wrist_pitch_joint      q=+0.077  dq=+0.003  tau=+0.00
      28 right_wrist_yaw_joint        q=+0.041  dq=-0.002  tau=+0.00
      31 left_dex1_finger_joint_1     q=+5.194  dq=-0.000  tau=+0.00
      33 right_dex1_finger_joint_1    q=+5.199  dq=+0.000  tau=+0.00
  [PASS] rt/lowstate received     last 0 ms ago, mode_machine=5
  [PASS] rt/lowstate rate         501 Hz
  [PASS] rt/lowstate CRC          crc=0xd6cc46c6
  [PASS] driven joints plausible  within limits, not all 0
  [PASS] camera frames            robot_stream:tcp://127.0.0.1:55555 640x480
  [PASS] camera frame rate        31.5 fps (minimum 2)
  [PASS] camera depth             97% valid pixels
[connection] ALL CHECKS PASSED
$ echo $?
0
```

**2. Dry-run** : `python scripts/check_arm.py` (rien n'est publié : la position mesurée ne bouge pas, la consigne avance par pas bornés)
```
[check] DDS domain 1 on lo, dry-run: nothing published
[check] camera robot_stream:tcp://127.0.0.1:55555 OK, rt/lowstate OK; start pose [0.08, 0.04, -0.2, 1.39, -0.19, 0.09, 0.03]
[check] command  22:+0.000 23:-0.215 24:+0.000 25:+1.129 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.084 23:+0.042 24:-0.203 25:+1.386 26:-0.193 27:+0.089 28:+0.030
[check] command  22:+0.000 23:-0.467 24:+0.000 25:+0.877 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.083 23:+0.042 24:-0.203 25:+1.386 26:-0.193 27:+0.089 28:+0.030
[check] command  22:+0.000 23:-0.733 24:+0.000 25:+0.611 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.083 23:+0.042 24:-0.204 25:+1.387 26:-0.193 27:+0.090 28:+0.029
[check] command  22:+0.000 23:-0.983 24:+0.000 25:+0.361 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.082 23:+0.043 24:-0.204 25:+1.387 26:-0.193 27:+0.091 28:+0.028
[check] waypoint 1/2 reached
[check] command  22:-0.030 23:-1.170 24:+0.030 25:+0.270 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.082 23:+0.043 24:-0.204 25:+1.388 26:-0.194 27:+0.091 28:+0.027
[check] command  22:-0.292 23:-0.908 24:+0.292 25:+0.008 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.082 23:+0.043 24:-0.204 25:+1.388 26:-0.194 27:+0.092 28:+0.027
[check] command  22:-0.400 23:-0.800 24:+0.542 25:-0.242 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.081 23:+0.043 24:-0.205 25:+1.389 26:-0.194 27:+0.092 28:+0.026
[check] command  22:-0.400 23:-0.800 24:+0.792 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.081 23:+0.044 24:-0.205 25:+1.389 26:-0.194 27:+0.093 28:+0.025
[check] waypoint 2/2 reached
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.081 23:+0.044 24:-0.205 25:+1.390 26:-0.194 27:+0.093 28:+0.024
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.081 23:+0.044 24:-0.205 25:+1.390 26:-0.194 27:+0.094 28:+0.024
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.080 23:+0.044 24:-0.206 25:+1.390 26:-0.194 27:+0.094 28:+0.023
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.080 23:+0.044 24:-0.206 25:+1.391 26:-0.194 27:+0.094 28:+0.022
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.080 23:+0.044 24:-0.206 25:+1.391 26:-0.194 27:+0.095 28:+0.022
[check] publishing stopped (2804 commands, worst period 5.6 ms, thread error: None)
$ echo $?
0
```

**3. Envoi, déroulement complet** : `python scripts/check_arm.py --send`
```
[check] DDS domain 1 on lo, PUBLISHING
[check] camera robot_stream:tcp://127.0.0.1:55555 OK, rt/lowstate OK; start pose [0.08, 0.05, -0.21, 1.39, -0.2, 0.1, 0.02]
[check] command  22:+0.000 23:-0.214 24:+0.000 25:+1.134 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.015 23:-0.167 24:-0.003 25:+1.174 26:-0.005 27:+0.008 28:+0.004
[check] command  22:+0.000 23:-0.464 24:+0.000 25:+0.884 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.018 23:-0.402 24:+0.005 25:+0.928 26:-0.001 27:+0.010 28:+0.004
[check] command  22:+0.000 23:-0.730 24:+0.000 25:+0.618 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.045 23:-0.636 24:+0.028 25:+0.678 26:-0.001 27:+0.023 28:+0.018
[check] command  22:+0.000 23:-0.996 24:+0.000 25:+0.352 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.031 23:-0.907 24:+0.026 25:+0.398 26:-0.001 27:+0.016 28:+0.012
[check] waypoint 1/2 reached
[check] command  22:-0.060 23:-1.140 24:+0.060 25:+0.240 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.003 23:-1.110 24:+0.060 25:+0.286 26:-0.000 27:+0.012 28:+0.011
[check] command  22:-0.310 23:-0.890 24:+0.310 25:-0.010 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:-0.232 23:-0.871 24:+0.316 25:+0.040 26:-0.000 27:+0.013 28:+0.011
[check] command  22:-0.400 23:-0.800 24:+0.576 25:-0.276 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:-0.348 23:-0.771 24:+0.580 25:-0.224 26:-0.000 27:+0.015 28:+0.010
[check] waypoint 2/2 reached
[check] command  22:-0.400 23:-0.800 24:+0.800 25:-0.400 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:-0.352 23:-0.779 24:+0.825 25:-0.373 26:-0.000 27:+0.016 28:+0.010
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
[check] publishing stopped (2821 commands, worst period 7.1 ms, thread error: None)
$ echo $?
0
```

**4. Ctrl-C pendant le mouvement** : `python scripts/check_arm.py --send`, Ctrl-C juste après « waypoint 1/2 reached »
```
[check] DDS domain 1 on lo, PUBLISHING
[check] camera robot_stream:tcp://127.0.0.1:55555 OK, rt/lowstate OK; start pose [0.08, 0.05, -0.21, 1.39, -0.2, 0.1, 0.01]
[check] command  22:+0.000 23:-0.209 24:+0.000 25:+1.139 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.015 23:-0.164 24:-0.003 25:+1.177 26:-0.005 27:+0.008 28:+0.003
[check] command  22:+0.000 23:-0.461 24:+0.000 25:+0.887 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.018 23:-0.397 24:+0.005 25:+0.932 26:-0.001 27:+0.010 28:+0.004
[check] command  22:+0.000 23:-0.725 24:+0.000 25:+0.623 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.043 23:-0.633 24:+0.026 25:+0.680 26:-0.001 27:+0.022 28:+0.017
[check] command  22:+0.000 23:-0.975 24:+0.000 25:+0.373 26:+0.000 27:+0.000 28:+0.000
[check] measured 22:+0.029 23:-0.887 24:+0.025 25:+0.418 26:-0.001 27:+0.016 28:+0.012
[check] waypoint 1/2 reached
[check] ABORT: interrupted: going back to the start pose
[check] publishing stopped (1250 commands, worst period 4.9 ms, thread error: None)
$ echo $?
2
```
Position mesurée du bras droit juste après, lue avec `scripts/check_connection.py` (bras revenu à sa pose de départ) :
`22:+0.077 23:+0.048 24:-0.209 25:+1.395 26:-0.196 27:+0.101 28:+0.011`

**5. Profil robot sans `--real`** : `python scripts/check_arm.py --profile real`
```
[check] nothing published: real robot profile: pass --real / allow_real=True explicitly
$ echo $?
1
```

**6. Localisation de la caisse (lecture seule)** : `python scripts/locate_crate.py`, service de pose lancé
```
[locate] robot_stream:tcp://127.0.0.1:55555 640x480, depth valid 97%; service mesh [0.238, 0.17, 0.103] m
[locate] crate in torso_link: x= +40.1 y=  +0.1 z=  -6.9 cm  quality {'mask_iou': 0.99, 'min_iou': 0.6, 'fp_score': 45.4375, 'mask_source': 'colour'}
[locate] left  pre-grasp x= +27.6 y= +11.8 z=  +3.7 cm   grasp x= +34.6 y= +11.7 z=  -3.4 cm
[locate] right pre-grasp x= +27.6 y= -11.5 z=  +3.9 cm   grasp x= +34.7 y= -11.6 z=  -3.2 cm
[locate] outputs in /home/loan/hackaton/g1d_box_pick/outputs/locate_crate
$ echo $?
0
```
Écart avec la position réelle de la caisse dans le simulateur :
```
crate position error 4.3 mm, rotation error 0.66 deg (modulo 180 deg about z)
left grasp position error 3.7 mm
right grasp position error 5.8 mm
```

**7. Tests automatiques contre le simulateur**, depuis un **clone vierge** de ce dépôt (`git clone`,
`./tools/setup_env.sh --sim`, `python -m pytest -v`). Chaque situation d'arrêt ci-dessus est provoquée pour de vrai :
signal envoyé au processus, flux caméra coupé, simulateur tué, bras bloqué contre la table, état aberrant, message
caméra invalide. Le test de bout en bout de la localisation tourne quand le service de pose répond.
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
tests/test_grasp.py::test_task_config_matches_the_crate_model PASSED
tests/test_grasp.py::test_simulated_crate_is_generated_from_the_model PASSED
tests/test_grasp.py::test_crate_frame_is_the_centre_of_the_model PASSED
tests/test_localization.py::test_depth_stream_format_of_teleimager PASSED
tests/test_localization.py::test_capture_takes_the_median_depth_and_ignores_holes PASSED
tests/test_localization.py::test_client_and_service_speak_the_same_protocol PASSED
tests/test_localization.py::test_locate_crate_end_to_end PASSED
tests/test_safety.py::test_robot_stream_rejects_a_message_that_is_not_a_jpeg PASSED
tests/test_safety.py::test_bridge_refuses_implausible_state[0.0] PASSED
tests/test_safety.py::test_bridge_refuses_implausible_state[nan] PASSED
tests/test_safety.py::test_blocked_arm_freezes_the_command PASSED
tests/test_safety.py::test_dry_run_bridge_declares_no_writer PASSED
tests/test_safety.py::test_publishing_thread_does_not_burst_after_a_stall PASSED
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
tests/test_safety.py::test_read_only_scripts_cannot_publish[scripts/locate_crate.py] PASSED
tests/test_safety.py::test_read_only_scripts_cannot_publish[src/g1d_control/localization.py] PASSED
tests/test_safety.py::test_localization_opens_no_dds_at_all[scripts/locate_crate.py] PASSED
tests/test_safety.py::test_localization_opens_no_dds_at_all[src/g1d_control/localization.py] PASSED
tests/test_safety.py::test_localization_opens_no_dds_at_all[src/g1d_control/camera/robot_stream.py] PASSED
tests/test_safety.py::test_check_connection_passes_on_the_simulator PASSED
tests/test_safety.py::test_check_connection_fails_without_robot PASSED
tests/test_sim_dds.py::test_lowstate_like_the_robot PASSED
tests/test_sim_dds.py::test_bad_crc_is_ignored PASSED
tests/test_sim_dds.py::test_bridge_dry_run_publishes_nothing PASSED
tests/test_sim_dds.py::test_bridge_holds_the_measured_pose PASSED
tests/test_sim_dds.py::test_lowcmd_is_followed_rate_limited PASSED
tests/test_sim_dds.py::test_camera_stream_like_the_robot PASSED
tests/test_sim_dds.py::test_rgbd_stream PASSED
======================== 56 passed in 121.47s (0:02:01) ========================
```

**8. Linter** : `ruff check .` (configuration de `pyproject.toml`, docstrings Google comprises)
```
All checks passed!
```

## Ce qui n'a PAS été testé

- **Rien n'a tourné sur le vrai robot ni sur votre réseau.** Le format de `rt/lowstate` (numéros des emplacements,
  `mode_machine` recopié) vient de vos consignes et du SDK, pas d'une mesure sur le G1-D.
- **Les vrais flux caméra (`:55555`, `:55565`) n'ont jamais été lus.** Leur format vient du code source de
  `teleimager` (`src/teleimager/server.py`, `client.py`), nous n'avions pas votre mail sur la caméra de tête. Ils
  n'ont été testés que contre notre simulateur et une fausse caméra qui les imitent. Si le bras n'entre pas dans
  l'image, `check_arm.py` affiche `WARNING` au lieu de `OK`, sans autre effet.
- **Les intrinsèques de la caméra de tête et sa pose sur le torse** ne sont pas diffusées par `teleimager` : les
  valeurs de `config/robot.yaml` sont celles de la simulation. La localisation sur le robot n'aura de sens qu'avec vos
  valeurs de calibration (`camera.intrinsics`, `camera.T_parent_optical`). `check_arm.py` n'en dépend pas.
- **La localisation n'a tourné qu'en simulation** (caisse CAO, éclairage simulé). Sur le site, les seuils de couleur
  du masque initial devront être recalés sur une image réelle (`perception/README.md`).
- **L'image Docker du service n'a pas été reconstruite** avec le `Dockerfile` modifié. Le service a tourné dans une
  image locale qui contient le même commit de FoundationPose (`a1b694b`).
- **Aucune prise n'est exécutée** : les poses de prise sont calculées et affichées, l'IK n'est pas écrite.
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
