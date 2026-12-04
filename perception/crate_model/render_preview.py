#!/usr/bin/env python3
"""Rendu de controle (z-buffer simple) du maillage genere et des boites de collision MuJoCo."""
import math, sys, numpy as np
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0, '.')
import generate_caisse as G

def look_at(eye, target, up=(0, 0, 1)):
    f = np.array(target, float) - eye; f /= np.linalg.norm(f)
    r = np.cross(f, up); r /= np.linalg.norm(r); u = np.cross(r, f)
    return np.stack([r, -u, f])  # camera : x droite, y bas, z avant

def render(V, F, rgb, eye, target, W=640, Hh=480, fov=35, extra=None):
    Rc = look_at(np.array(eye, float), target)
    Pc = (V - eye) @ Rc.T
    fpx = W / 2 / math.tan(math.radians(fov) / 2)
    uv = np.stack([fpx * Pc[:, 0] / Pc[:, 2] + W / 2, fpx * Pc[:, 1] / Pc[:, 2] + Hh / 2], 1)
    zbuf = np.full((Hh, W), np.inf); img = np.ones((Hh, W, 3)) * 0.93
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    light = np.array([0.4, -0.5, 0.75]); light /= np.linalg.norm(light)
    view = (V[F].mean(1) - eye); view /= np.linalg.norm(view, axis=1, keepdims=True)
    shade = 0.35 + 0.65 * np.abs(n @ light)
    col_all = [np.array(rgb) / 255.0] * len(F) if extra is None else extra
    yy, xx = np.mgrid[0:Hh, 0:W]
    for k, (a, b, c) in enumerate(F):
        p = uv[[a, b, c]]; z = Pc[[a, b, c], 2]
        if (z <= 0).any(): continue
        x0, x1 = int(max(0, np.floor(p[:, 0].min()))), int(min(W - 1, np.ceil(p[:, 0].max())))
        y0, y1 = int(max(0, np.floor(p[:, 1].min()))), int(min(Hh - 1, np.ceil(p[:, 1].max())))
        if x1 < x0 or y1 < y0: continue
        X = xx[y0:y1 + 1, x0:x1 + 1] + 0.5; Y = yy[y0:y1 + 1, x0:x1 + 1] + 0.5
        d = (p[1, 0] - p[0, 0]) * (p[2, 1] - p[0, 1]) - (p[1, 1] - p[0, 1]) * (p[2, 0] - p[0, 0])
        if abs(d) < 1e-12: continue
        w1 = ((X - p[0, 0]) * (p[2, 1] - p[0, 1]) - (Y - p[0, 1]) * (p[2, 0] - p[0, 0])) / d
        w2 = ((p[1, 0] - p[0, 0]) * (Y - p[0, 1]) - (p[1, 1] - p[0, 1]) * (X - p[0, 0])) / d
        w0 = 1 - w1 - w2
        m = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        if not m.any(): continue
        zz = 1 / (w0 / z[0] + w1 / z[1] + w2 / z[2])
        sub = zbuf[y0:y1 + 1, x0:x1 + 1]; upd = m & (zz < sub)
        sub[upd] = zz[upd]
        img[y0:y1 + 1, x0:x1 + 1][upd] = col_all[k] * shade[k]
    return (np.clip(img, 0, 1) * 255).astype(np.uint8)

def box_mesh(boxes):
    V, F = [], []
    cube = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    for c, q, h in boxes:
        w, x, y, z = q
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        base = len(V); V += list((cube * h) @ R.T + c)
        for a, b, cc, d in quads: F += [(base + a, base + b, base + cc), (base + a, base + cc, base + d)]
    return np.array(V), np.array(F)

if __name__ == '__main__':
    d = np.load('caisse_model/caisse_mesh_mm.npz'); V, F = d['V'], d['F']
    rgb = G.P['rgb']; tgt = (0, 0, 45)
    views = [('Avant 3/4 (face echancree)', (330, -380, 260)), ('Arriere 3/4', (-330, 380, 230)),
             ('Dessus', (0, -120, 520)), ('Petite face (fente)', (480, 60, 110))]
    tiles = []
    for name, eye in views:
        im = Image.fromarray(render(V, F, rgb, np.array(eye, float), tgt))
        ImageDraw.Draw(im).text((10, 8), name, fill=(30, 30, 30)); tiles.append(im)
    boxes = G.write_mjcf('/tmp/_tmp.xml', 'caisse.obj')
    BV, BF = box_mesh(boxes)
    cols = [np.array([0.25, 0.55, 0.95])] * len(BF)
    im = Image.fromarray(render(BV, BF, rgb, np.array((330, -380, 260), float), tgt, extra=cols))
    ImageDraw.Draw(im).text((10, 8), 'Collision MuJoCo (boites)', fill=(30, 30, 30)); tiles.append(im)
    im = Image.fromarray(render(BV, BF, rgb, np.array((480, 60, 110), float), tgt, extra=cols))
    ImageDraw.Draw(im).text((10, 8), 'Collision MuJoCo, petite face', fill=(30, 30, 30)); tiles.append(im)
    sheet = Image.new('RGB', (640 * 3, 480 * 2), 'white')
    for k, t in enumerate(tiles): sheet.paste(t, ((k % 3) * 640, (k // 3) * 480))
    sheet.save('caisse_model/caisse_preview.png'); print('ok')
