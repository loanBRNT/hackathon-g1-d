# G1-D : connexion, premier mouvement et localisation de la caisse

Code qui tourne **sur notre PC**, relié au G1-D en Ethernet. Rien n'est installé ni lancé sur les ordinateurs
du robot, pas de `ssh`. Le robot est piloté uniquement par DDS (`rt/lowstate` lu, `rt/lowcmd` écrit), selon
les consignes d'Innocate. Les images sont lues sur les flux que le robot diffuse déjà (`teleimager` :
couleur `tcp://192.168.123.164:55555`, profondeur alignée `:55565`) : rien n'est débranché du robot.

## Contenu

```
config/robot.yaml          moteurs pilotables (numéros, gains et bornes d'Innocate), seuils de sécurité, caméra
                           (pose sur le torse, intrinsèques)
config/real.yaml           profil robot : domaine DDS 0, interface Ethernet, adresses des flux caméra du robot
config/sim.yaml            profil simulation : domaine 1 sur `lo` (ne peut pas joindre le robot)
config/check_arm.yaml      trajet du bras droit de scripts/check_arm.py
config/task.yaml           caisse (modèle CAO) et réglages des prises
config/pick.yaml           séquence de prise, fenêtre de position de la caisse
src/g1d_control/           code qui parle au robot ou lit ses flux
  dds.py                     initialisation DDS + garde-fou simulation / robot
  bridge.py                  lecture de rt/lowstate et pont vers rt/lowcmd (toutes les sécurités sont ici)
  camera/                    flux du robot (robot_stream.py, lecture seule), D435i USB ou simulation
  localization.py            capture RGB-D + client du service de pose (aucun DDS)
  grasp.py, transforms.py    prises sur les parois de la caisse, pose de la caméra sur le torse
  kinematics.py, pick.py     cinématique des bras (URDF), IK, compensation de gravité, plan de la prise
  motion.py                  mouvement supervisé et retour sécurisé (partagés par check_arm et pick_crate)
scripts/check_connection.py  LECTURE SEULE : état du robot + caméra, verdict PASS / FAIL
scripts/locate_crate.py      LECTURE SEULE, sans DDS : pose de la caisse et des prises dans le repère du torse
scripts/view_camera.py       LECTURE SEULE : affiche les images de la caméra
scripts/list_cameras.py      LECTURE SEULE : RealSense branchées sur le PC (non utilisé avec les flux du robot)
scripts/check_arm.py         BOUGE LE BRAS (avec --send) : bras droit devant la caméra, puis retour
scripts/pick_crate.py        BOUGE LES DEUX BRAS (avec --send) : prend la caisse, la lève 5 s, la lâche, retour
perception/                  service de pose FoundationPose (Docker, GPU du PC) et modèle CAO de la caisse
src/g1d_sim/, sim/, assets/  simulateur MuJoCo du G1-D qui parle le DDS et diffuse les images comme le robot
tests/                       tests contre le simulateur (python -m pytest)
tools/                       installation, génération du MJCF (robot, caisse)
requirements.txt             dépendances, versions exactes
DEMANDE-DE-REVIEW.md         demande de relecture
```

Les programmes en lecture seule ne créent aucun émetteur DDS (vérifié par un test) : ils ne peuvent pas faire bouger
le robot.

## Installation

```bash
./tools/setup_env.sh --sim && source .venv/bin/activate     # --sim : + simulateur et tests
```
Ubuntu 24.04, Python 3.10. Versions exactes dans `requirements.txt` ; le SDK Unitree y est figé à un commit et
installé en éditable (un `pip install git+…` simple perd sa bibliothèque CRC). Le service de pose : `perception/README.md`.

## Le jour J

```bash
ip -brief link                                                      # nom de l'interface Ethernet
python scripts/check_connection.py --profile real --real --interface <if>
python scripts/check_arm.py        --profile real --real --interface <if>          # dry-run
python scripts/check_arm.py        --profile real --real --interface <if> --send   # après relecture
python scripts/locate_crate.py     --profile real        # service de pose lancé (perception/README.md)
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

**Zone de sécurité : le point 1 tend le bras droit à environ 60 cm sur le côté. Personne à moins d'1 m à droite
du robot.** Le programme le rappelle dans la validation demandée avant le premier envoi.

| Situation | Ce que fait le programme | Code |
|---|---|---|
| Tout va bien | aller, 3 s devant la caméra, retour à la pose de départ, arrêt de l'envoi | 0 |
| Pas de `rt/lowstate`, état aberrant (NaN, hors bornes, tout à 0), pose de départ trop loin de la pose de repos, pas d'image | rien n'est envoyé | 1 |
| Ctrl-C ou SIGTERM pendant le mouvement | retour par les positions déjà atteintes, en sens inverse, jusqu'à la pose de départ, puis arrêt de l'envoi | 2 |
| Caméra sans image pendant 2 s | idem | 2 |
| Une articulation à plus de 0,4 rad de sa commande (bras bloqué, poussé) | la commande du bras prend la position mesurée (le moteur cesse de pousser), puis retour comme ci-dessus | 2 |
| Robot muet (`rt/lowstate` absent 0,5 s) | le pont continue d'envoyer la dernière commande (le bras tient) ; le retour ne peut pas se terminer : au bout du délai prévu pour l'étape de retour en cours (temps de trajet + 2 s), arrêt de l'envoi | 2 |
| Ctrl-C pendant le retour | le retour continue (message) ; le deuxième Ctrl-C du lancement arrête l'envoi immédiatement, et le robot relâche alors les moteurs là où ils sont | inchangé |

Après l'arrêt de l'envoi, le robot relâche ses moteurs en ~0,3 s : revenu à sa pose de repos, le bras ne fait
que s'y poser.

## `scripts/locate_crate.py` (lecture seule)

1. Il lit l'image couleur et la profondeur alignée diffusées par le robot, et prend la médiane de 5 profondeurs
   (scène immobile).
2. Il envoie l'image au service de pose (`perception/`, FoundationPose sur le GPU du PC), qui renvoie la pose de la
   caisse dans le repère de la caméra, avec un contrôle qualité.
3. Il calcule la caisse et les prises (pré-prise, prise, pour chaque pince) dans le repère du torse, avec la pose
   de la caméra de `config/robot.yaml`. Caméra et bras sont fixés au torse : aucune position articulaire n'est
   nécessaire.

Il n'ouvre aucun canal DDS. Les résultats vont dans `outputs/locate_crate/` (`capture/`, `result.json`, `vis.png`).
Codes de sortie :
- 0 : pose et prises calculées ;
- 1 : caméra ou service indisponible ;
- 2 : caisse non trouvée ;
- 3 : pose refusée par le contrôle qualité ;
- 4 : pas de prise possible (caisse pas debout, décalage hors de la paroi).

Les prises (`config/task.yaml`) sont prises par le dessus, sur la paroi de chaque côté :
- 16 mm sous le bord ;
- 5,5 cm vers le robot depuis le milieu de la paroi, pour éviter les poignées ;
- approche inclinée de 45° ;
- les dimensions de la caisse sont prises à la hauteur des doigts, parce que ses parois sont inclinées.

Aucune n'est encore exécutée : il faut d'abord l'IK.

**À fournir avant l'essai** : les intrinsèques de la caméra de tête (`camera.intrinsics`, s/n 243322071996) et sa
pose sur le torse (`camera.T_parent_optical`, matrice 4×4 de la calibration). Les valeurs actuelles sont celles
de la simulation.

## `scripts/pick_crate.py`

Avant tout envoi, le script :
- lit et vérifie `rt/lowstate`, et contrôle que les deux bras sont en pose de repos ;
- localise la caisse avec le service de pose ;
- vérifie qu'elle est **dans la fenêtre validée** ; sinon, il dit où la déplacer ;
- calcule **tous** les points de passage par IK et les vérifie : atteignables, sans saut de branche, dans les butées.

Ensuite, avec `--send` :
1. les deux bras s'écartent sur les côtés : **personne à moins d'1 m, à gauche comme à droite** ;
2. ils passent au-dessus de la caisse, puis descendent en ligne droite sur les deux petites parois ;
3. fermeture, levée de 5 cm, maintien 5 s ;
4. ouverture en l'air : la caisse retombe sur la table ;
5. retrait le long de l'axe d'approche, puis retour à la pose de départ.

En cas d'abandon (Ctrl-C, robot muet, bras bloqué) :
- **avant le lâcher** : retour par le même chemin, qui repose la caisse et ouvre les pinces avant de partir ;
- **après le lâcher** : retour direct par les points sûrs.

**Position de la caisse** (`config/pick.yaml`, `crate_window`), validée en simulation colonne en bas :
- centre entre **39 et 44 cm devant l'origine du torse**, soit **bord proche de la caisse à 9 à 14 cm de l'avant de la base** ;
- ±4 cm latéralement ;
- caisse tournée de ±10° au plus, sa longueur de gauche à droite.

Au-delà de 46 cm, c'est hors d'atteinte. En dessous de 38 cm, la pince touche la caisse avant de se fermer.

**Prise** (`config/task.yaml`) : approche inclinée de 45° (une approche verticale est hors d'atteinte), TCP au niveau
du bord, au milieu de chaque petite paroi. Les mors pincent la bande pleine au-dessus des fentes de poignée.

**Compensation de gravité** : avec les raideurs imposées (`kp` = 80 / 40), le bras s'affaisse de ~4 cm sous son
poids. Chaque consigne est donc `q + couple_gravité(q) / kp`. Les gains ne changent pas, aucun couple n'est envoyé.
Les couples sont calculés depuis l'URDF, avec la moitié de la caisse par pince pendant la levée, et sont identiques
à ceux de MuJoCo (test).

En simulation : `tools/pose_service.sh start` (service de pose), `python -m g1d_sim [--viewer] [--crate DX DY DYAW]`,
puis `python scripts/pick_crate.py --send`.
Le test de bout en bout vérifie, par la vérité du simulateur, que la caisse monte de plus de 4 cm.

## Tests

`python -m pytest` (~2 min) lance le simulateur dans un autre processus, sur son propre domaine DDS, et provoque
chaque situation d'arrêt de `check_arm.py` et du pont. Le test de bout en bout de la localisation tourne si le
service de pose répond sur `127.0.0.1:8080` ; sinon il est ignoré (et indiqué comme tel).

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

Avant le robot, tout a tourné contre le simulateur MuJoCo du G1-D de ce dépôt (`src/g1d_sim/`), qui
publie `rt/lowstate` et applique `rt/lowcmd` comme le robot : mêmes numéros de moteurs, CRC vérifié (un message
au CRC faux est ignoré), loi `kp`/`kd` du message, moteurs relâchés après 0,3 s sans ordre, caméra simulée diffusée comme le flux `teleimager` du robot.
Les tests automatiques (`tests/`) couvrent chaque ligne du tableau des situations
ci-dessus, le dry-run (aucun mouvement) et l'absence d'émetteur DDS dans les programmes en lecture seule.

## À vérifier sur place

- La pose de repos du bras droit au démarrage : `check_arm.py` refuse de bouger si elle est à plus de 0,35 rad
  de `expected_start` (pose de repos Unitree). Le trajet n'a été validé qu'à partir de cette pose.
- Le trajet a été validé avec la colonne en bas et une table à 6 cm devant la base (≥ 7 cm de marge) :
  dégager l'espace devant et à droite du robot.
- La conversion de la pince (0–5,2 rad) n'est pas utilisée par ce programme (pinces non commandées, maintenues).
- La caméra du flux du robot n'est pas forcément placée comme la caméra simulée : si le bras n'entre pas dans
  son champ, le programme affiche `WARNING: image changed on …` au lieu de `OK`. C'est une information,
  pas un abandon : le mouvement et le retour sont identiques.

## Développement

- Simulateur : `python -m g1d_sim` (`--viewer` pour la fenêtre MuJoCo). Depuis le terminal de VS Code installé en snap,
  passer par `tools/gui.sh python -m g1d_sim --viewer` : sinon des variables GTK du snap font planter les fenêtres.
- `sim/mjcf/g1d.xml` est généré depuis l'URDF Unitree (`tools/urdf_to_mjcf.py`), et `sim/mjcf/crate.xml` depuis le
  modèle CAO de la caisse (`tools/crate_to_mjcf.py`). Un test vérifie que `crate.xml` est à jour.
