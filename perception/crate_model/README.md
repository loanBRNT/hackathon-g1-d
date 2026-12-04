# Caisse : modèle 3D paramétrique

Fichiers :
- `caisse.obj` + `caisse.mtl` + `caisse_texture.png` : maillage texturé en **mètres**, pour FoundationPose (`--mesh_file caisse.obj`).
- `caisse_mujoco.xml` : corps MuJoCo avec un freejoint. Le maillage sert au visuel ; la collision est faite de 25 boîtes, avec les fentes ouvertes pour pouvoir y passer un doigt.
- `caisse_info.json` : paramètres, volume, masse estimée.
- `generate_caisse.py` : régénère tout (numpy + Pillow). `render_preview.py` : rendu de contrôle.

Repère objet : origine au centre de la face inférieure extérieure, z vers le haut, x le long de la longueur (238 mm), y le long de la largeur (170 mm). La grande face échancrée est du côté **-y**. Le modèle n'a pas de symétrie de rotation : l'échancrure lève l'ambiguïté à 180°.

Valeurs à vérifier :
- `dip_depth` = 35 mm et `dip_len` = 40 mm ont été estimés sur les photos. Les mesurer, puis :
  `python3 generate_caisse.py --dip-depth <mm> --dip-len <mm>`
- Couleur : à reprendre sur une image de la D435, prise sous l'éclairage du site :
  `python3 generate_caisse.py --color-from frame_d435.png x0 y0 x1 y1` (rectangle sur une face de la caisse)
- Masse : 361 g, estimée avec du PP plein à 900 kg/m³. Peser la caisse et corriger la densité ou la masse dans le MJCF.

Non modélisés : les 4 petites nervures intérieures près des petites faces et le léger relief du fond.
