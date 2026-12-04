# Service de pose de la caisse (FoundationPose)

Le service reçoit une image RGB-D et renvoie la pose de la caisse. Il tourne **sur notre PC**, dans Docker, avec
le GPU. Il **n'ouvre aucune caméra et ne parle jamais au robot** : c'est `scripts/locate_crate.py` qui lit les
flux du robot et lui envoie les images.

```
robot (teleimager)  --couleur :55555, profondeur :55565-->  scripts/locate_crate.py  --HTTP-->  ce service (GPU)
                                                           (lecture seule)          <--pose--
```

## Contenu

| Fichier | Rôle |
|---|---|
| `pose_service/pose_service.py` | service HTTP (`serve`) et rejeu hors ligne d'une capture (`replay`) |
| `pose_service/estimator.py` | FoundationPose : mise à l'échelle du maillage, lots adaptés à la mémoire GPU, `cluster_poses` en numpy |
| `pose_service/segmentation.py` | masque initial par la couleur ; calibration des seuils sur une image |
| `pose_service/geometry.py` | projections, contrôle qualité (IoU silhouette / masque), visualisation |
| `pose_service/check_mesh.py` | vérifie que le maillage fait 103 mm de haut, en mètres |
| `crate_model/` | modèle CAO de la caisse (`caisse.obj`, généré par `generate_caisse.py`) ; voir son README |
| `Dockerfile` | image autonome : FoundationPose (commit figé `a1b694b`), poids, maillage, service |
| `weights/` | poids de FoundationPose, **non versionnés** (licence NVIDIA, 247 Mo) |

## Poids

Télécharger depuis le [Google Drive officiel de FoundationPose](https://drive.google.com/drive/folders/1DFezOAD0oD1BblsXVxqDsl8fj0qzB82i)
les dossiers `2023-10-28-18-33-37` (refiner) et `2024-01-11-20-02-45` (scorer), dans `perception/weights/`.

## Lancer le service

Le plus simple : `tools/pose_service.sh start` (et `stop`, `status`, `logs`). Le script prend l'image autonome
`g1d-pose-service:1.0` si elle existe, sinon l'image de développement (`perception/Dockerfile.dev`).

En détail :

Image autonome (construction sans GPU, 20 à 40 min, puis `docker save | gzip` pour la transférer) :
```bash
cd perception && docker build -t g1d-pose-service:1.0 .
docker run -d --name pose_service --gpus all --network host -v "$PWD/../outputs/pose_service":/data g1d-pose-service:1.0
```

Pendant le développement, avec une image où FoundationPose est déjà installé (ici `g1d-pose-dev:local`,
FoundationPose dans `/opt/CaisseFoundationPose`), le code et les poids sont montés :
```bash
docker run -d --name pose_service --gpus all --network host --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD/perception":/opt/perception:ro -v "$PWD/perception/weights":/opt/CaisseFoundationPose/weights:ro \
  -v "$PWD/outputs/pose_service":/data -w /data g1d-pose-dev:local \
  python /opt/perception/pose_service/pose_service.py serve --fp-dir /opt/CaisseFoundationPose \
  --mesh /opt/perception/crate_model/caisse.obj
curl http://127.0.0.1:8080/health          # {"ok": true, "crate_size_m": [0.238, 0.17, 0.103]}
```

Le service écoute sur `127.0.0.1:8080` (ce PC seulement). Au démarrage, il compile les noyaux GPU (~10 s).
Ensuite, une estimation prend ~3 s sur une RTX 2000 Ada (8 Go).

## API

- `GET /health` : `{"ok": true, "crate_size_m": [...]}`.
- `POST /localize` : corps `.npz` avec `color` (H×W×3 uint8 RGB), `depth_mm` (H×W uint16, alignée sur la couleur),
  `K` (3×3), et `mask` (H×W uint8) en option. La réponse est un JSON :
  - `ok` : pose acceptée par le contrôle qualité ;
  - `error` ;
  - `T_cam_crate` : repère de la caisse (centre de la boîte extérieure, x = longueur, z vers le haut) dans le repère optique couleur ;
  - `T_cam_mesh` : repère de `caisse.obj`, origine au centre du fond ;
  - `quality` : `mask_iou`, `fp_score`, `mask_source` ;
  - `warnings`, `timing_s`, `archive`.
- `GET /vis.png` : visualisation de la dernière requête (masque en magenta, contour du modèle en jaune, axes).

Chaque requête est archivée dans `outputs/pose_service/<date>/` (`capture/`, `result.json`, `vis.png`). On la rejoue
hors ligne avec `pose_service.py replay <archive>/capture`.

## Contrôle qualité et limites

- **Contrôle qualité** : la silhouette du modèle recalé doit recouvrir le masque observé (IoU ≥ 0,6, réglable avec
  `--min-iou`). Si la caisse touche le bord de l'image, un avertissement est ajouté. Au moindre doute, regarder
  `vis.png`.
- **Masque par la couleur** : il est automatique, mais un objet de la même couleur peut le tromper. Recaler les seuils
  sur une image du site :
  ```bash
  python pose_service/segmentation.py --image capture/color.png --roi X Y W H --out hsv_crate.json
  ```
  puis lancer le service avec `--hsv hsv_crate.json`. Le client peut aussi envoyer son propre masque.
- **Ambiguïté de 180°** : seule l'échancrure de la face −y distingue l'avant de l'arrière. Les prises sur les deux
  petites faces ne dépendent pas de ce choix (voir `src/g1d_control/grasp.py`).
- **Scène immobile** pendant la capture : la profondeur envoyée est la médiane de 5 images.

## Licence

FoundationPose et ses poids sont sous *NVIDIA Source Code License* : usage limité à la recherche ou à
l'évaluation. Les poids ne sont pas versionnés.
