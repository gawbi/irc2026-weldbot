"""앞 12 mm 노출 구성의 손목 카메라 화면. 카메라 위치는 공식 마운트 설정(실물 마운트 기준 CAD 값), 렌즈 화각만 바꿔 본다."""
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
parts = []
for n, m, _ in C.build(0):
    if n in ('mount', 'cam', 'motor', 'body', 'foot', 'backplate', 'pillar_far', 'pillar_near', 'pillar_accent') or n.startswith(('pbolt', 'phex')):
        continue
    g = m.copy(); g.apply_transform(TO_G)
    if n.startswith(('rail', 'hub', 'hs', 'hh')):
        col = (.95, .6, .25)
    elif n in ('bezel',):
        col = (.82, .84, .88)
    elif n == 'laser':
        col = (.2, .2, .24)
    elif n == 'label':
        col = (.8, .76, .66)
    elif n == 'clip':
        col = (.3, .75, .85)
    elif n in ('cap', 'button'):
        col = (.7, .7, .74)
    else:
        col = (.58, .63, .86)
    parts.append((n, g, col))
Fp = np.array([C.F[0], -C.F[1], 0.0]); ad = np.array([C.A[0], -C.A[1], 0.0])


def view(foc, pitch):
    x0 = np.cross(f0, [0, 0, 1.0]); x0 /= np.linalg.norm(x0)
    f = trimesh.transformations.rotation_matrix(math.radians(-pitch), x0)[:3, :3] @ f0
    x = np.cross(f, [0, 0, 1.0]); x /= np.linalg.norm(x)
    y = np.cross(x, f)
    Z = np.full((H, W), np.inf); I = np.ones((H, W, 3)) * .93
    for nm, m, col in parts:
        r = m.vertices - p; zv = r @ f
        px = W / 2 + foc * (r @ x) / zv; py = H / 2 - foc * (r @ y) / zv
        sh = .45 + .55 * np.abs(m.face_normals @ np.array([.3, .3, .9]))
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
        r = q - p; z = r @ f
        return W / 2 + foc * (r @ x) / z, H / 2 - foc * (r @ y) / z
    return I, pr


LENS = [('렌즈 세로 70° (현재 트윈 설정)', 240 / math.tan(math.radians(35)), 0), ('렌즈 대각 130° (부품 사양, 왜곡 무시)', 400 / math.tan(math.radians(65)), 0),
        ('렌즈 가로 30° (시뮬 수집 설정)', 320 / math.tan(math.radians(15)), 0), ('렌즈 가로 30° + 카메라 8° 더 숙임', 320 / math.tan(math.radians(15)), 8)]
fb = fm.FontProperties(fname=r'C:\Windows\Fonts\malgunbd.ttf', size=11)
fs = fm.FontProperties(fname=r'C:\Windows\Fonts\malgun.ttf', size=9)
fig, axs = plt.subplots(2, 2, figsize=(12, 9.4), facecolor='white')
for ax, (nm, foc, pit) in zip(axs.ravel(), LENS):
    I, pr = view(foc, pit)
    ax.imshow(I)
    beam = np.array([Fp + s * ad for s in np.arange(0, 41, 1.0)])
    xs, ys = zip(*[pr(q) for q in beam])
    ax.plot(xs, ys, '-', color='#ff2020', lw=1.4)
    sx, sy = pr(Fp + 20 * ad)
    ax.plot(sx, sy, '+', color='#ff0000', ms=14, mew=2.2)
    fx, fy = pr(Fp)
    ax.plot(fx, fy, 'o', mfc='none', mec='#008a2e', ms=12, mew=1.8)
    ax.set_xlim(0, W); ax.set_ylim(H, 0); ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(nm, fontproperties=fb, loc='left')
    ax.text(8, 22, '초록 원: 레이저 앞면 중심 / 빨강 +: 앞면에서 20 mm', fontproperties=fs, bbox=dict(fc='white', ec='#bbb', lw=.4, alpha=.92, boxstyle='round,pad=.2'))
    print(nm, 'front px', round(fx), round(fy), 'spot px', round(sx), round(sy))
plt.tight_layout()
plt.savefig(OUT + '/wrist_view_v5.png', dpi=90)
print('saved')
