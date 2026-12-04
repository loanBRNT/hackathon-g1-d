#!/usr/bin/env python3
"""
Modele parametrique de la caisse (OBJ texture + MJCF MuJoCo) pour FoundationPose.

Repere objet : origine au centre de la face inferieure exterieure, z vers le haut,
x le long de la grande longueur, y le long de la largeur.
La grande face echancree (bord abaisse) est du cote -y ("avant").
Unites de sortie : metres.

Usage :
    python3 generate_caisse.py                       # regenere tout
    python3 generate_caisse.py --dip-depth 33 --dip-len 38
    python3 generate_caisse.py --color-from d435.png 300 200 360 260   # couleur depuis une image D435 (x0 y0 x1 y1)
Dependances : numpy, Pillow.
"""
import argparse, json, math, os
import numpy as np
from PIL import Image

# ----------------------------------------------------------------------------- parametres (mm)
P = dict(
    L_top=238.0, W_top=170.0,      # cotes exterieures en haut
    L_bot=225.0, W_bot=155.0,      # cotes exterieures en bas
    H=103.0,                       # hauteur
    t_wall=3.0, t_floor=6.0,       # epaisseurs paroi / fond
    R=20.0,                        # rayon des aretes verticales (exterieur)
    slot_len=70.0, slot_h=20.0,    # fentes sur les petites faces
    slot_zc=80.0,                  # hauteur du centre des fentes
    dip_depth=35.0,                # ESTIME sur photo : profondeur de l'echancrure de la face avant
    dip_len=40.0,                  # ESTIME sur photo : longueur horizontale de chaque transition
    rgb=[160, 72, 42],             # couleur (a reprendre sur une image D435)
    density=900.0,                 # kg/m3, polypropylene (a remplacer par la masse pesee)
)

# ----------------------------------------------------------------------------- geometrie
def a_out(z): return P['L_bot'] / 2 + (P['L_top'] - P['L_bot']) / 2 * z / P['H']
def b_out(z): return P['W_bot'] / 2 + (P['W_top'] - P['W_bot']) / 2 * z / P['H']

def loop_xy(seg, s, z, inner):
    """Point (x, y) du contour a la hauteur z. Segments dans l'ordre trigonometrique (vu de dessus) :
    0:+x (petite face)  1:coin(+x,+y)  2:+y (arriere)  3:coin(-x,+y)
    4:-x (petite face)  5:coin(-x,-y)  6:-y (avant, echancree)  7:coin(+x,-y)"""
    a, b, R = a_out(z), b_out(z), P['R']
    t = P['t_wall'] if inner else 0.0
    r, cx, cy = R - t, a - R, b - R
    if seg == 0: return a - t, -cy + 2 * cy * s
    if seg == 2: return cx * (1 - 2 * s), b - t
    if seg == 4: return -(a - t), cy * (1 - 2 * s)
    if seg == 6: return -cx * (1 - 2 * s), -(b - t)
    th = {1: 0.0, 3: 0.5, 5: 1.0, 7: 1.5}[seg] * math.pi + s * math.pi / 2
    sx = 1 if seg in (1, 7) else -1
    sy = 1 if seg in (1, 3) else -1
    return sx * cx + r * math.cos(th), sy * cy + r * math.sin(th)

def front_height(d, Ltot):
    """Hauteur du bord le long de la face avant ; d = abscisse en haut depuis le coin (-x)."""
    dd = min(d, Ltot - d)
    D, Ld = P['dip_depth'], P['dip_len']
    if dd >= Ld: return P['H'] - D
    return P['H'] - D * (1 - math.cos(math.pi * dd / Ld)) / 2

def build_mesh():
    H, tf = P['H'], P['t_floor']
    Ltot = 2 * (a_out(H) - P['R'])
    # --- colonnes du contour
    cols = []  # (seg, s, h)
    def add(seg, svals):
        for s in svals: cols.append((seg, float(s), H))
    Ns, Nc, Nb = 24, 16, 24
    add(0, np.linspace(0, 1, Ns + 1)[:-1]); add(1, np.linspace(0, 1, Nc + 1)[:-1])
    add(2, np.linspace(0, 1, Nb + 1)[:-1]); add(3, np.linspace(0, 1, Nc + 1)[:-1])
    add(4, np.linspace(0, 1, Ns + 1)[:-1]); add(5, np.linspace(0, 1, Nc + 1)[:-1])
    Ld = P['dip_len']
    d = np.concatenate([np.linspace(0, Ld, 21)[:-1], np.linspace(Ld, Ltot - Ld, 13)[:-1],
                        np.linspace(Ltot - Ld, Ltot, 21)[:-1]])
    for dv in d: cols.append((6, dv / Ltot, front_height(dv, Ltot)))
    add(7, np.linspace(0, 1, Nc + 1)[:-1])
    Ncol, Nv = len(cols), 10
    v = np.linspace(0, 1, Nv + 1)

    V, F = [], []
    def newv(p): V.append(p); return len(V) - 1
    vo = np.zeros((Ncol, Nv + 1), int); vi = np.zeros((Ncol, Nv + 1), int)
    for c, (seg, s, h) in enumerate(cols):
        for r in range(Nv + 1):
            zo = v[r] * h; x, y = loop_xy(seg, s, zo, False); vo[c, r] = newv((x, y, zo))
            zi = tf + v[r] * (h - tf); x, y = loop_xy(seg, s, zi, True); vi[c, r] = newv((x, y, zi))
    # --- parois (hors petites faces), bord superieur, fond, plancher
    for c in range(Ncol):
        c2 = (c + 1) % Ncol
        if cols[c][0] not in (0, 4):
            for r in range(Nv):
                F += [(vo[c, r], vo[c2, r], vo[c2, r + 1]), (vo[c, r], vo[c2, r + 1], vo[c, r + 1])]
                F += [(vi[c, r], vi[c2, r + 1], vi[c2, r]), (vi[c, r], vi[c, r + 1], vi[c2, r + 1])]
        F += [(vo[c, Nv], vo[c2, Nv], vi[c2, Nv]), (vo[c, Nv], vi[c2, Nv], vi[c, Nv])]
    cb = newv((0, 0, 0)); cf = newv((0, 0, tf))
    for c in range(Ncol):
        c2 = (c + 1) % Ncol
        F += [(cb, vo[c2, 0], vo[c, 0]), (cf, vi[c, 0], vi[c2, 0])]
    # --- petites faces avec fente : triangulation "fermeture eclair" entre le bord et la fente
    hs, rs = (P['slot_len'] - P['slot_h']) / 2, P['slot_h'] / 2
    st = []  # contour de la fente (p, z) dans le sens trigo
    for k in range(24): st.append((-hs + 2 * hs * k / 24, -rs))
    for k in range(24): t = -math.pi / 2 + math.pi * k / 24; st.append((hs + rs * math.cos(t), rs * math.sin(t)))
    for k in range(24): st.append((hs - 2 * hs * k / 24, rs))
    for k in range(24): t = math.pi / 2 + math.pi * k / 24; st.append((-hs + rs * math.cos(t), rs * math.sin(t)))
    st = np.array(st) + [0, P['slot_zc']]
    zc = P['slot_zc']

    def start_at_min_angle(pts):
        ang = np.arctan2(pts[:, 1] - zc, pts[:, 0])
        k = int(np.argmin(ang)); idx = np.roll(np.arange(len(pts)), -k)
        a = np.unwrap(ang[idx]); return idx, a

    def zipper(A2, B2, ida, idb, outward):
        ia, aa = start_at_min_angle(A2); ib, ab = start_at_min_angle(B2)
        A = [ida[k] for k in ia] + [ida[ia[0]]]; aa = np.append(aa, aa[0] + 2 * math.pi)
        B = [idb[k] for k in ib] + [idb[ib[0]]]; ab = np.append(ab, ab[0] + 2 * math.pi)
        PA = [A2[k] for k in ia] + [A2[ia[0]]]; PB = [B2[k] for k in ib] + [B2[ib[0]]]
        n, m, i, j, tris = len(ia), len(ib), 0, 0, []
        while i < n or j < m:
            if j == m or (i < n and aa[i + 1] <= ab[j + 1]):
                t = (A[i], A[i + 1], B[j]); q = (PA[i], PA[i + 1], PB[j]); i += 1
            else:
                t = (A[i], B[j + 1], B[j]); q = (PA[i], PB[j + 1], PB[j]); j += 1
            area = (q[1][0] - q[0][0]) * (q[2][1] - q[0][1]) - (q[1][1] - q[0][1]) * (q[2][0] - q[0][0])
            assert area > -1e-9, "pli dans la triangulation de la petite face"
            tris.append(t if outward else (t[0], t[2], t[1]))
        return tris

    for seg, sign in ((0, 1), (4, -1)):
        cidx = [c for c in range(Ncol) if cols[c][0] == seg]
        cidx.append(cidx[-1] + 1)  # colonne de jonction avec le coin suivant
        slot_ids = {}
        for surf, vid in (('o', vo), ('i', vi)):
            loop_ids, loop_pts = [], []
            def push(c, r):
                x, y, z = V[vid[c, r]]; loop_ids.append(vid[c, r]); loop_pts.append((sign * y, z))
            for c in cidx: push(c, 0)
            for r in range(1, Nv + 1): push(cidx[-1], r)
            for c in reversed(cidx[:-1]): push(c, Nv)
            for r in range(Nv - 1, 0, -1): push(cidx[0], r)
            ids = []
            for p, z in st:
                x = a_out(z) - (P['t_wall'] if surf == 'i' else 0)
                ids.append(newv((sign * x, sign * p, z)))
            slot_ids[surf] = ids
            F += zipper(np.array(loop_pts), st, loop_ids, ids, outward=(surf == 'o'))
        so, si = slot_ids['o'], slot_ids['i']; M = len(so)
        for k in range(M):
            k2 = (k + 1) % M
            F += [(so[k], si[k], si[k2]), (so[k], si[k2], so[k2])]
    V = np.array(V, float); F = np.array(F, int)
    used = np.unique(F); remap = -np.ones(len(V), int); remap[used] = np.arange(len(used))
    return V[used], remap[F]

# ----------------------------------------------------------------------------- verifications
def orient_and_check(V, F):
    from collections import defaultdict, deque
    edges = defaultdict(list)
    for f, (a, b, c) in enumerate(F):
        for u, w in ((a, b), (b, c), (c, a)): edges[(min(u, w), max(u, w))].append((f, u < w))
    bad = [k for k, l in edges.items() if len(l) != 2]
    assert not bad, f"maillage non etanche : {len(bad)} aretes non partagees par 2 faces"
    adj = defaultdict(list)
    for l in edges.values():
        (f1, d1), (f2, d2) = l; adj[f1].append((f2, d1 == d2)); adj[f2].append((f1, d1 == d2))
    flip = -np.ones(len(F), int); flip[0] = 0; q = deque([0])
    while q:
        f = q.popleft()
        for g, same in adj[f]:
            want = flip[f] ^ int(same)
            if flip[g] < 0: flip[g] = want; q.append(g)
            else: assert flip[g] == want, "maillage non orientable"
    assert (flip >= 0).all(), "plusieurs composantes connexes"
    F = F.copy(); F[flip == 1] = F[flip == 1][:, [0, 2, 1]]
    vol = np.einsum('ij,ij->i', V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6
    if vol < 0: F = F[:, [0, 2, 1]]; vol = -vol
    return F, vol

def split_creases(V, F, angle_deg=35):
    """Duplique les sommets sur les aretes vives pour avoir des normales propres."""
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    area = np.linalg.norm(fn, axis=1, keepdims=True); fn = fn / np.maximum(area, 1e-12)
    cosT = math.cos(math.radians(angle_deg))
    inc = [[] for _ in range(len(V))]
    for f in range(len(F)):
        for k in range(3): inc[F[f, k]].append((f, k))
    NV, NN, F2 = [], [], F.copy()
    for vtx, lst in enumerate(inc):
        groups = []
        for f, k in lst:
            for g in groups:
                if fn[f] @ g['n0'] > cosT: g['m'].append((f, k)); break
            else: groups.append({'n0': fn[f], 'm': [(f, k)]})
        for g in groups:
            n = sum(fn[f] * area[f, 0] for f, _ in g['m']); n /= np.linalg.norm(n)
            idx = len(NV); NV.append(V[vtx]); NN.append(n)
            for f, k in g['m']: F2[f, k] = idx
    return np.array(NV), np.array(NN), F2

# ----------------------------------------------------------------------------- export
def write_obj(path, V, N, F, rgb):
    base = os.path.splitext(os.path.basename(path))[0]
    tex = base + '_texture.png'
    Image.new('RGB', (64, 64), tuple(int(c) for c in rgb)).save(os.path.join(os.path.dirname(path), tex))
    kd = ' '.join(f'{c / 255:.4f}' for c in rgb)
    with open(os.path.splitext(path)[0] + '.mtl', 'w') as f:
        f.write(f'newmtl caisse\nKa 0 0 0\nKd {kd}\nKs 0 0 0\nNs 1\nd 1\nillum 1\nmap_Kd {tex}\n')
    with open(path, 'w') as f:
        f.write(f'# caisse parametrique, unites : metres\nmtllib {base}.mtl\no caisse\n')
        for p in V / 1000.0: f.write(f'v {p[0]:.6f} {p[1]:.6f} {p[2]:.6f}\n')
        f.write('vt 0.5 0.5\n')
        for n in N: f.write(f'vn {n[0]:.5f} {n[1]:.5f} {n[2]:.5f}\n')
        f.write('usemtl caisse\n')
        for a, b, c in F + 1: f.write(f'f {a}/1/{a} {b}/1/{b} {c}/1/{c}\n')

def quat_from_axes(ax, ay, az):
    Rm = np.stack([ax, ay, az], 1); t = np.trace(Rm)
    if t > 0:
        s = math.sqrt(t + 1) * 2; return np.array([s / 4, (Rm[2, 1] - Rm[1, 2]) / s, (Rm[0, 2] - Rm[2, 0]) / s, (Rm[1, 0] - Rm[0, 1]) / s])
    i = int(np.argmax(np.diag(Rm)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1 + Rm[i, i] - Rm[j, j] - Rm[k, k]) * 2
    q = np.zeros(4); q[0] = (Rm[k, j] - Rm[j, k]) / s; q[1 + i] = s / 4
    q[1 + j] = (Rm[j, i] + Rm[i, j]) / s; q[1 + k] = (Rm[k, i] + Rm[i, k]) / s
    return q

def wall_box(seg, s0, s1, z0, z1):
    """Boite de collision collee a la paroi entre les abscisses s0..s1 du segment et z0..z1."""
    t = P['t_wall']; zm = (z0 + z1) / 2
    def mid(s, z):
        xo, yo = loop_xy(seg, s, z, False); xi, yi = loop_xy(seg, s, z, True)
        return np.array([(xo + xi) / 2, (yo + yi) / 2, z])
    pa, pb = mid(s0, zm), mid(s1, zm)
    c = (pa + pb) / 2
    up = mid((s0 + s1) / 2, z1) - mid((s0 + s1) / 2, z0)
    ay = pb - pa; ay /= np.linalg.norm(ay)
    az = up - (up @ ay) * ay; az /= np.linalg.norm(az)
    ax = np.cross(ay, az)
    half = [t / 2, np.linalg.norm(pb - pa) / 2, np.linalg.norm(up) / 2 * (up / np.linalg.norm(up)) @ az]
    return c, quat_from_axes(ax, ay, az), half

def write_mjcf(path, mesh_file):
    H, D, Ld, tf = P['H'], P['dip_depth'], P['dip_len'], P['t_floor']
    Ltot = 2 * (a_out(H) - P['R'])
    boxes = []
    a0, b0 = a_out(0) - P['t_wall'], b_out(0) - P['t_wall']
    boxes.append((np.array([0, 0, tf / 2]), np.array([1, 0, 0, 0]), [a0, b0, tf / 2]))
    boxes.append(wall_box(2, 0, 1, 0, H))                                   # face arriere
    zl = H - D
    boxes.append(wall_box(6, 0, 1, 0, zl))                                  # face avant, partie basse
    for s0, s1 in ((0, 0.5 * Ld / Ltot), (1 - 0.5 * Ld / Ltot, 1)):         # face avant, epaulements
        boxes.append(wall_box(6, s0, s1, zl, front_height(0.25 * Ld, Ltot)))
    for seg in (0, 4):                                                       # petites faces trouees
        cy = b_out(P['slot_zc']) - P['R']
        z0, z1 = P['slot_zc'] - P['slot_h'] / 2, P['slot_zc'] + P['slot_h'] / 2
        sh = (P['slot_len'] / 2) / (2 * cy)
        boxes.append(wall_box(seg, 0, 1, 0, z0)); boxes.append(wall_box(seg, 0, 1, z1, H))
        boxes.append(wall_box(seg, 0, 0.5 - sh, z0, z1)); boxes.append(wall_box(seg, 0.5 + sh, 1, z0, z1))
    for seg in (1, 3, 5, 7):                                                 # coins : 3 boites par coin
        for k in range(3): boxes.append(wall_box(seg, k / 3, (k + 1) / 3, 0, H))
    rgba = ' '.join(f'{c / 255:.3f}' for c in P['rgb']) + ' 1'
    L = [f'<mujoco model="caisse">',
         f'  <compiler angle="radian"/>',
         f'  <asset>',
         f'    <mesh name="caisse_visual" file="{mesh_file}"/>',
         f'    <material name="caisse_mat" rgba="{rgba}"/>',
         f'  </asset>',
         f'  <worldbody>',
         f'    <body name="caisse" pos="0.45 0 0.75">',
         f'      <freejoint name="caisse_free"/>',
         f'      <geom name="caisse_visual" type="mesh" mesh="caisse_visual" material="caisse_mat" contype="0" conaffinity="0" group="1" density="0"/>']
    for k, (c, q, h) in enumerate(boxes):
        c, h = c / 1000, np.array(h) / 1000
        L.append(f'      <geom name="caisse_col{k}" type="box" pos="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" '
                 f'quat="{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}" size="{h[0]:.5f} {h[1]:.5f} {h[2]:.5f}" '
                 f'density="{P["density"]}" friction="0.6 0.005 0.0001" group="3" rgba="0.2 0.6 1 0.4"/>')
    L += ['    </body>', '  </worldbody>', '</mujoco>']
    open(path, 'w').write('\n'.join(L) + '\n')
    return boxes

# ----------------------------------------------------------------------------- main
if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='caisse_model')
    ap.add_argument('--dip-depth', type=float); ap.add_argument('--dip-len', type=float)
    ap.add_argument('--color-from', nargs=5, metavar=('IMG', 'X0', 'Y0', 'X1', 'Y1'))
    args = ap.parse_args()
    if args.dip_depth is not None: P['dip_depth'] = args.dip_depth
    if args.dip_len is not None: P['dip_len'] = args.dip_len
    if args.color_from:
        img = np.asarray(Image.open(args.color_from[0]).convert('RGB'))
        x0, y0, x1, y1 = map(int, args.color_from[1:])
        P['rgb'] = [int(c) for c in np.median(img[y0:y1, x0:x1].reshape(-1, 3), 0)]
    os.makedirs(args.out, exist_ok=True)
    V, F = build_mesh()
    F, vol = orient_and_check(V, F)
    NV, NN, F2 = split_creases(V, F)
    write_obj(os.path.join(args.out, 'caisse.obj'), NV, NN, F2, P['rgb'])
    write_mjcf(os.path.join(args.out, 'caisse_mujoco.xml'), 'caisse.obj')
    np.savez(os.path.join(args.out, 'caisse_mesh_mm.npz'), V=V, F=F)
    ext = V.max(0) - V.min(0)
    info = dict(params=P, n_vertices=int(len(V)), n_faces=int(len(F)), watertight=True,
                volume_cm3=round(vol / 1000, 1), mass_estimate_g=round(vol / 1e9 * P['density'] * 1000),
                bbox_mm=[round(x, 1) for x in ext])
    json.dump(info, open(os.path.join(args.out, 'caisse_info.json'), 'w'), indent=2)
    print(json.dumps(info, indent=2))
