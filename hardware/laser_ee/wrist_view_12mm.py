"""앞 12 mm 노출 구성의 손목 카메라 화면 시뮬. T형 시편을 레이저 앞면에서 20 mm 거리에 둔다.
시편 자세는 토치 각 45°/10° 기준이고, 롤은 충돌 없이 용접선이 가장 잘 보이는 값을 고른다(팔 도달 여부는 미검사)."""
import sys, os, json, math
sys.stdout.reconfigure(encoding='utf-8')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
OUT = sys.argv[1]
sys.argv = ['x', OUT]
import numpy as np, trimesh
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
import concept4 as C
ROOT = r'C:\project\irc2026'
W, H = 640, 480
TO_G = np.diag([1.0, -1.0, -1.0, 1.0])
c = json.load(open(ROOT + r'\config\wrist_camera.json', encoding='utf-8'))
T = np.array(c['mount']['T_link_cam'])
p = T[:3, 3] * 1000 + T[:3, :3] @ np.array([0, 0, c['mount'].get('lens_front_m', .027) * 1000])
f0 = T[:3, 2]
PALETTE = {'motor': (.16, .16, .18), 'laser': (.2, .2, .24), 'bezel': (.84, .86, .9), 'label': (.8, .76, .66), 'clip': (.72, .74, .78), 'cap': (.7, .7, .74), 'button': (.7, .7, .74)}
parts = []
for n, m, _ in C.build(0):
    if n in ('mount', 'cam'):
        continue
    g = m.copy(); g.apply_transform(TO_G)
    col = PALETTE.get(n)
    if col is None:
        col = (.88, .89, .91)
        if 'accent' in n:
            col = (.42, .22, .75)
        elif n.startswith(('pbolt', 'earscrew', 'hs')):
            col = (.3, .3, .33)
        elif n.startswith(('phex', 'earhex', 'hh')):
            col = (.05, .05, .06)
        elif n.startswith('band'):
            col = (.72, .74, .77)
    parts.append((n, g, col))
Fp = np.array([C.F[0], -C.F[1], 0.0]); ad = np.array([C.A[0], -C.A[1], 0.0])
SPOT = Fp + 20 * ad
# 시편(시편 좌표: 용접선 y축, 바닥 윗면 z=0, 세움판 x>=0)
base = trimesh.creation.box(extents=(74.8, 90.6, 5.0)); base.apply_translation((6 - 37.4, 0, -2.5))
wall = trimesh.creation.box(extents=(6.0, 90.6, 40.0)); wall.apply_translation((3, 0, 20))
tau = math.radians(10)
u = np.array([-math.cos(math.pi / 4), 0, math.sin(math.pi / 4)])
u = math.cos(tau) * u - math.sin(tau) * np.array([0, 1.0, 0]); u /= np.linalg.norm(u)


def wp_pose(phi):
    """시편 좌표 -> 그리퍼 좌표. u(시편) -> -ad(그리퍼), 축 둘레 롤 phi."""
    a = -ad
    e1 = np.cross(a, [0, 0, 1.0]); e1 /= np.linalg.norm(e1); e2 = np.cross(a, e1)
    w1 = np.cross(u, [0, 1.0, 0]); w1 /= np.linalg.norm(w1); w2 = np.cross(u, w1)
    A = np.column_stack([u, w1, w2]); B = np.column_stack([a, math.cos(phi) * e1 + math.sin(phi) * e2, -math.sin(phi) * e1 + math.cos(phi) * e2])
    R = B @ A.T
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = SPOT
    return M


allv = np.vstack([m.vertices for _, m, _ in parts])
best = None
cands = []
for deg in range(0, 360, 15):
    M = wp_pose(math.radians(deg))
    q = (np.linalg.inv(M) @ np.c_[allv, np.ones(len(allv))].T).T[:, :3]
    inb = (np.abs(q[:, 0] - (6 - 37.4)) < 37.4) & (np.abs(q[:, 1]) < 45.3) & (q[:, 2] > -5) & (q[:, 2] < 0)
    inw = (q[:, 0] > 0) & (q[:, 0] < 6) & (np.abs(q[:, 1]) < 45.3) & (q[:, 2] > 0) & (q[:, 2] < 40)
    gap = np.min(np.where((np.abs(q[:, 1]) < 45.3) & (q[:, 0] < 6), q[:, 2], 1e3)) if True else 0
    hits = int(inb.sum() + inw.sum())
    # 카메라가 시편 위쪽에 있는가
    cam_q = (np.linalg.inv(M) @ np.r_[p, 1])[:3]
    cands.append((deg, hits, round(float(gap), 1), cam_q.round(0).tolist()))
print('roll candidates(deg, 침투 정점수, 시편 위 최저 높이, 시편좌표 카메라)')
for x in cands:
    print(x)
free = [x for x in cands if x[1] == 0 and x[3][2] > 20 and x[3][0] < 0]
free = sorted(free, key=lambda x: -x[2])
phi_deg = free[0][0] if free else min(cands, key=lambda x: x[1])[0]
print('chosen', phi_deg)
M = wp_pose(math.radians(phi_deg))
b2, w2_ = base.copy(), wall.copy(); b2.apply_transform(M); w2_.apply_transform(M)
scene = parts + [('base', b2, (.2, .21, .24)), ('wall', w2_, (.27, .28, .31))]
seam = (M @ np.c_[np.zeros(41), np.linspace(-45.3, 45.3, 41), np.zeros(41) + .05, np.ones(41)].T).T[:, :3]


def view(foc, pitch):
    x0 = np.cross(f0, [0, 0, 1.0]); x0 /= np.linalg.norm(x0)
    f = trimesh.transformations.rotation_matrix(math.radians(-pitch), x0)[:3, :3] @ f0
    x = np.cross(f, [0, 0, 1.0]); x /= np.linalg.norm(x)
    y = np.cross(x, f)
    Z = np.full((H, W), np.inf); I = np.ones((H, W, 3)) * .80
    Ld = -f + .4 * y + .3 * x; Ld /= np.linalg.norm(Ld)
    for nm, m, col in scene:
        r = m.vertices - p; zv = r @ f
        px = W / 2 + foc * (r @ x) / zv; py = H / 2 - foc * (r @ y) / zv
        sh = .42 + .58 * np.abs(m.face_normals @ Ld)
        for i, t in enumerate(m.faces):
            zs = zv[t]
            if (zs < 5).any():
                continue
            xs, ys = px[t], py[t]
            xa, xb = max(int(xs.min()), 0), min(int(xs.max()) + 1, W - 1)
            ya, yb = max(int(ys.min()), 0), min(int(ys.max()) + 1, H - 1)
            if xb < xa or yb < ya:
                continue
            den = (ys[1] - ys[2]) * (xs[0] - xs[2]) + (xs[2] - xs[1]) * (ys[0] - ys[2])
            if abs(den) < 1e-6:
                continue
            X, Y = np.meshgrid(np.arange(xa, xb + 1), np.arange(ya, yb + 1))
            l1 = ((ys[1] - ys[2]) * (X - xs[2]) + (xs[2] - xs[1]) * (Y - ys[2])) / den
            l2 = ((ys[2] - ys[0]) * (X - xs[2]) + (xs[0] - xs[2]) * (Y - ys[2])) / den
            l3 = 1 - l1 - l2
            ins = (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
            if not ins.any():
                continue
            zz = 1 / (l1 / zs[0] + l2 / zs[1] + l3 / zs[2] + 1e-12)
            sub = Z[ya:yb + 1, xa:xb + 1]
            hit = ins & (zz < sub)
            sub[hit] = zz[hit]
            I[ya:yb + 1, xa:xb + 1][hit] = np.array(col) * sh[i]

    def pr(q):
        q = np.atleast_2d(q)
        r = q - p; z = r @ f
        return W / 2 + foc * (r @ x) / z, H / 2 - foc * (r @ y) / z, z
    return I, pr, Z


LENS = [('렌즈 세로 70° (현재 트윈 설정)', 240 / math.tan(math.radians(35)), 0), ('렌즈 대각 130° (부품 사양, 왜곡 무시)', 400 / math.tan(math.radians(65)), 0),
        ('렌즈 가로 30° (시뮬 수집 설정)', 320 / math.tan(math.radians(15)), 0), ('렌즈 가로 30° + 카메라 8° 더 숙임', 320 / math.tan(math.radians(15)), 8)]
fb = fm.FontProperties(fname=r'C:\Windows\Fonts\malgunbd.ttf', size=11.5)
fs = fm.FontProperties(fname=r'C:\Windows\Fonts\malgun.ttf', size=9)
fig, axs = plt.subplots(2, 2, figsize=(13, 10.1), facecolor='white')
for ax, (nm, foc, pit) in zip(axs.ravel(), LENS):
    I, pr, Z = view(foc, pit)
    ax.imshow(I)
    sx, sy, sz = pr(seam)
    ok = (sx >= 0) & (sx < W) & (sy >= 0) & (sy < H)
    vis = np.zeros(len(seam), bool)
    for i in np.nonzero(ok)[0]:
        vis[i] = sz[i] <= Z[int(sy[i]), int(sx[i])] + 1.5
    ax.plot(sx[vis], sy[vis], '.', color='#ffb000', ms=3.5)
    bm = np.array([Fp + s * ad for s in np.arange(0, 20.5, .5)])
    bx, by, bz = pr(bm)
    v2 = [(0 <= a < W and 0 <= b_ < H and d <= Z[int(b_), int(a)] + 1.0) for a, b_, d in zip(bx, by, bz)]
    v2 = np.array(v2)
    ax.plot(bx[v2], by[v2], '.', color='#ff2020', ms=2.6)
    tx, ty, tz = pr(SPOT[None])
    inspot = 0 <= tx[0] < W and 0 <= ty[0] < H and tz[0] <= Z[int(np.clip(ty[0], 0, H - 1)), int(np.clip(tx[0], 0, W - 1))] + 1.5
    if inspot:
        ax.plot(tx, ty, 'o', color='#ff1010', ms=6, mec='white', mew=.7)
    fx, fy, _ = pr(Fp[None])
    ax.set_xlim(0, W); ax.set_ylim(H, 0); ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(nm, fontproperties=fb, loc='left')
    print(nm, '앞면 px', round(float(fx[0])), round(float(fy[0])), '용접점 보임', inspot, '용접선 보임 %', round(float(vis.mean() * 100)), '빔 보임 mm', round(float(v2.sum() * .5), 1))
fig.text(.012, .008, '빨강 점: 레이저가 시편에 닿는 점(앞면에서 20 mm), 주황: 용접선. 빔은 표시용이며 실제로는 잘 보이지 않습니다. 카메라 위치·렌즈는 실측 전 값입니다.', fontproperties=fs, color='#444')
plt.tight_layout(rect=(0, .025, 1, 1))
plt.savefig(OUT + '/wrist_view_12mm.png', dpi=95)
print('saved')
