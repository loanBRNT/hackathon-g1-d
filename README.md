# G1-D : vérification de la connexion et premier mouvement

Code qui tourne **sur notre PC**, relié au G1-D en Ethernet. Rien n'est installé ni lancé sur les ordinateurs
du robot, pas de `ssh`. Le robot est piloté uniquement par DDS (`rt/lowstate` lu, `rt/lowcmd` écrit), selon
les consignes d'Innocate. Une RealSense D435i, branchée en USB sur le PC, filme la table.

## Contenu

```
config/robot.yaml          moteurs pilotables (numéros, gains et bornes d'Innocate), seuils de sécurité, D435i
config/real.yaml           profil robot : domaine DDS 0, interface Ethernet, D435i (n° de série ou port USB)
config/sim.yaml            profil simulation : domaine 1 sur `lo` (ne peut pas joindre le robot)
config/check_arm.yaml      trajet du bras droit de scripts/check_arm.py
src/g1d_control/dds.py     initialisation DDS + garde-fou simulation / robot
src/g1d_control/bridge.py  lecture de rt/lowstate et pont vers rt/lowcmd (toutes les sécurités sont ici)
src/g1d_control/camera/    D435i (pyrealsense2) ou flux simulé, même interface
scripts/check_connection.py  LECTURE SEULE : état du robot + caméra, verdict PASS / FAIL
scripts/view_camera.py       LECTURE SEULE : affiche couleur + profondeur
scripts/list_cameras.py      LECTURE SEULE : RealSense branchées (n° de série, port USB)
scripts/check_arm.py         BOUGE LE BRAS (avec --send) : bras droit devant la caméra, puis retour
tools/setup_env.sh           installation (venv local, versions exactes de requirements.txt)
requirements.txt             dépendances, versions exactes
DEMANDE-DE-REVIEW.md         demande de relecture
```

Les programmes en lecture seule ne créent aucun émetteur DDS : ils ne peuvent pas faire bouger le robot.

## Installation

```bash
./tools/setup_env.sh && source .venv/bin/activate
```
Ubuntu 24.04, Python 3.10. Versions exactes dans `requirements.txt` ; le SDK Unitree y est figé à un commit et
installé en éditable (un `pip install git+…` simple perd sa bibliothèque CRC).

## Le jour J

```bash
ip -brief link                                                      # nom de l'interface Ethernet
python scripts/list_cameras.py                                      # n° de série de la D435i
python scripts/check_connection.py --profile real --real --interface <if> --camera-serial <sn>
python scripts/check_arm.py        --profile real --real --interface <if> --camera-serial <sn>   # dry-run
python scripts/check_arm.py        --profile real --real --interface <if> --camera-serial <sn> --send  # après relecture
```
L'adresse IP est celle que donne Innocate sur place. `--real` est obligatoire pour joindre le domaine 0 :
sans lui, le programme s'arrête avant toute connexion (code 1).

## `scripts/check_arm.py`

Sans option, **dry-run** : il se connecte, lit les moteurs et la caméra, calcule tout le trajet et affiche deux
fois par seconde la commande qu'il enverrait et la position mesurée ; il n'envoie rien. Avec `--send`, sur le
robot, il attend en plus une validation au clavier avant le premier envoi.

Mouvement : le bras droit passe par les deux positions de `config/check_arm.yaml` (bras écarté sur le côté
à hauteur d'épaule, puis main devant la caméra), reste 3 s, revient par le même chemin, puis s'arrête.
L'image avant / pendant est enregistrée dans `outputs/check_arm/`.

| Situation | Ce que fait le programme | Code |
|---|---|---|
| Tout va bien | aller, 3 s devant la caméra, retour à la pose de départ, arrêt de l'envoi | 0 |
| Pas de `rt/lowstate`, état aberrant (NaN, hors bornes, tout à 0), pose de départ trop loin de la pose de repos, pas d'image | rien n'est envoyé | 1 |
| Ctrl-C ou SIGTERM pendant le mouvement | retour par les positions déjà atteintes, en sens inverse, jusqu'à la pose de départ, puis arrêt de l'envoi | 2 |
| Caméra sans image pendant 1 s | idem | 2 |
| Une articulation à plus de 0,4 rad de sa commande (bras bloqué, poussé) | la commande du bras prend la position mesurée (le moteur cesse de pousser), puis retour comme ci-dessus | 2 |
| Robot muet (`rt/lowstate` absent 0,5 s) | le pont continue d'envoyer la dernière commande (le bras tient) ; le retour ne peut pas se terminer : au bout du délai prévu pour l'étape de retour en cours (temps de trajet + 2 s), arrêt de l'envoi | 2 |
| Ctrl-C pendant le retour | le retour continue (message) ; le deuxième Ctrl-C du lancement arrête l'envoi immédiatement, et le robot relâche alors les moteurs là où ils sont | inchangé |

Après l'arrêt de l'envoi, le robot relâche ses moteurs en ~0,3 s : revenu à sa pose de repos, le bras ne fait
que s'y poser.

## Consignes d'Innocate → code

| Consigne | Où |
|---|---|
| Le premier ordre part de la position mesurée | `LowCmdBridge.arm()` : attend `rt/lowstate`, recopie les 35 moteurs, refuse un état aberrant ; `start()` refuse de démarrer sans `arm()` |
| Limite de vitesse | `LowCmdBridge._step()` : chaque commande avance d'au plus `max_speed × période` (0,5 rad/s épaules et coude, 1 rad/s poignets, 2 rad/s pinces) |
| Dry-run par défaut, option volontaire pour envoyer | `LowCmdBridge(send=False)` par défaut ; `--send` dans `check_arm.py` ; `--real` pour le domaine 0 (`dds.init_dds`) |
| Envoi régulier dans un fil à part | `LowCmdBridge._loop()` : 250 Hz, ne fait que publier ; une exception y est affichée et l'envoi continue |
| Bornes | `config/robot.yaml` `motors.*.limits` (celles de l'exemple d'Innocate pour poignets et pinces, pince ≤ 5,2 rad) |
| Gains | ceux de l'exemple d'Innocate, jamais modifiés (`config/robot.yaml`) |
| Arrêt propre | tableau ci-dessus |

## Comment ça a été testé

Avant le robot, tout a tourné contre un simulateur MuJoCo du G1-D (développé à part, non inclus ici) qui
publie `rt/lowstate` et applique `rt/lowcmd` comme le robot : mêmes numéros de moteurs, CRC vérifié (un message
au CRC faux est ignoré), loi `kp`/`kd` du message, moteurs relâchés après 0,3 s sans ordre, D435i simulée.
Les tests automatiques (dans notre dépôt de développement) couvrent chaque ligne du tableau des situations
ci-dessus, le dry-run (aucun mouvement) et l'absence d'émetteur DDS dans les programmes en lecture seule.

## À vérifier sur place

- La pose de repos du bras droit au démarrage : `check_arm.py` refuse de bouger si elle est à plus de 0,35 rad
  de `expected_start` (pose de repos Unitree). Le trajet n'a été validé qu'à partir de cette pose.
- Le trajet a été validé avec la colonne en bas et une table à 6 cm devant la base (≥ 7 cm de marge) :
  dégager l'espace devant et à droite du robot.
- La conversion de la pince (0–5,2 rad) n'est pas utilisée par ce programme (pinces non commandées, maintenues).
