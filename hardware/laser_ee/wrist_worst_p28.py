"""p28 마운트 기준 손목 카메라 최악 경우. 앞 12 mm 노출 구성, 렌즈 3종, 집게 각도, 시편 롤."""
import sys, os, json, math
sys.stdout.reconfigure(encoding='utf-8')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
OUT = sys.argv[1]
sys.argv = ['x', OUT]
import numpy as np, trimesh
import concept4 as C
ROOT = r'C:\project\irc2026'
WR = ROOT + r'\hardware\wrist_cam_mount\\'
TO_G = np.diag([1.0, -1.0, -1.0, 1.0])
VN = 1600
VF = VN / 2 / math.tan(math.radians(74))
c = json.load(open(ROOT + r'\config\wrist_camera.json', encoding='utf-8'))['mount']
Tc = np.array(c['T_link_cam'])
p = Tc[:3, 3] * 1000 + Tc[:3, :3] @ np.array([0, 0, c.get('lens_front_m', .027) * 1000])
f = Tc[:3, 2]
x = np.cross(f, [0, 0, 1.0]); x /= np.linalg.norm(x)
y = np.cross(x, f)
Tm = np.array(c['T_link_mount']); Tm[:3, 3] *= 1000
mp28 = trimesh.load(WR + 'wrist_cam_mount_p28(main).stl'); mp28.apply_transform(Tm)
m27 = trimesh.load(WR + 'wrist_camera_mount_so101_v1.stl'); m27.apply_transform(Tm)
print('p28 vs 27 경계 차 mm', np.abs(mp28.bounds - m27.bounds).max().round(3), '렌즈 위치', p.round(1), '시선', f.round(3))
LENS = {'세로70°': 240 / math.tan(math.radians(35)), '대각130°': 400 / math.tan(math.radians(65)), '가로30°': 320 / math.tan(math.radians(15))}


def group(n):
    if n.startswith(('rail', 'hub', 'hs', 'hh')):
        return 1      # 집게
    if n in ('laser', 'bezel', 'label', 'cap', 'clip', 'button'):
        return 2      # 레이저
    if n in ('motor', 'body', 'foot', 'backplate', 'pillar_far', 'pillar_near', 'pillar_accent') or n.startswith(('pbolt', 'phex')):
        return 3      # 몸체·기둥·모터
    if n == 'mount28':
        return 5
    return 4          # 브래킷·링


def render(parts):
    Z = np.full((VN, VN), np.inf); Id = np.zeros((VN, VN), np.uint8)
    for g, m in parts:
        r = m.vertices - p; zv = r @ f
        px = VN / 2 + VF * (r @ x) / np.where(zv > .5, zv, np.nan); py = VN / 2 - VF * (r @ y) / np.where(zv > .5, zv, np.nan)
        for t in m.faces:
            zs = zv[t]
            if (zs < 1.0).any():
                continue
            xs, ys = px[t], py[t]
            if np.isnan(xs).any() or np.isnan(ys).any():
                continue
            xa, xb = max(int(xs.min()), 0), min(int(xs.max()) + 1, VN - 1)
            ya, yb = max(int(ys.min()), 0), min(int(ys.max()) + 1, VN - 1)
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
            Id[ya:yb + 1, xa:xb + 1][hit] = g
    return Z, Id


def cover(Id, foc):
    u, v = np.meshgrid((np.arange(640) + .5 - 320) / foc, (240 - (np.arange(480) + .5)) / foc)
    a = np.clip((VN / 2 + VF * u).astype(int), 0, VN - 1); b = np.clip((VN / 2 - VF * v).astype(int), 0, VN - 1)
    s = Id[b, a]
    return {k: round(float((s == g).mean() * 100), 1) for k, g in (('전체', -1), ('집게', 1), ('레이저', 2), ('몸체등', 3), ('브래킷', 4), ('마운트', 5))} | {'전체': round(float((s > 0).mean() * 100), 1)}


def proj(q):
    r = np.atleast_2d(q) - p; z = r @ f
    return (r @ x) / z, (r @ y) / z, z


def unocc(q, Z, margin=1.3):
    u, v, z = proj(q)
    a = (VN / 2 + VF * u).astype(int); b = (VN / 2 - VF * v).astype(int)
    ok = (a >= 0) & (a < VN) & (b >= 0) & (b < VN) & (z > 1)
    out = np.zeros(len(q), bool)
    out[ok] = z[ok] <= Z[b[ok], a[ok]] + margin
    return out


def inframe(q, foc):
    u, v, z = proj(q)
    return (np.abs(u * foc) < 320) & (np.abs(v * foc) < 240) & (z > 1)


Fp = np.array([C.F[0], -C.F[1], 0.0]); ad = np.array([C.A[0], -C.A[1], 0.0])
SPOT = Fp + 20 * ad
a_ = np.cross(ad, [0, 0, 1.0]); a_ /= np.linalg.norm(a_); b_ = np.cross(ad, a_)
ths = np.linspace(0, 2 * np.pi, 96, endpoint=False)
rim = np.array([Fp + 7.05 * (math.cos(t) * a_ + math.sin(t) * b_) for t in ths])
rim = rim[[(p - q) @ (q - Fp) > 0 for q in rim]]
# 시편 롤별 용접선
tau = math.radians(10)
u0 = np.array([-math.cos(math.pi / 4), 0, math.sin(math.pi / 4)])
u0 = math.cos(tau) * u0 - math.sin(tau) * np.array([0, 1.0, 0]); u0 /= np.linalg.norm(u0)


def wp_pose(phi):
    a = -ad
    e1 = np.cross(a, [0, 0, 1.0]); e1 /= np.linalg.norm(e1); e2 = np.cross(a, e1)
    w1 = np.cross(u0, [0, 1.0, 0]); w1 /= np.linalg.norm(w1); w2 = np.cross(u0, w1)
    A = np.column_stack([u0, w1, w2]); B = np.column_stack([a, math.cos(phi) * e1 + math.sin(phi) * e2, -math.sin(phi) * e1 + math.cos(phi) * e2])
    M = np.eye(4); M[:3, :3] = B @ A.T; M[:3, 3] = SPOT
    return M


FREE = [60, 75, 90, 105, 120, 135, 150, 165, 180, 195, 255, 270, 285]
seam0 = np.c_[np.zeros(61), np.linspace(-30, 30, 61), np.zeros(61) + .05, np.ones(61)]
results = {}
for jaw in (0, 5, 10, 20, 30, 40, 60, 80, 90, 110):
    parts = [(5, mp28)]
    for n, m, _ in C.build(jaw):
        if n in ('mount', 'cam'):
            continue
        g = m.copy(); g.apply_transform(TO_G)
        parts.append((group(n), g))
    Z, Id = render(parts)
    vr = unocc(rim, Z); vs = bool(unocc(SPOT[None], Z)[0])
    row = {'테두리가림없음': round(float(vr.mean() * 100)), '용접점가림없음': vs}
    for ln, foc in LENS.items():
        row[ln] = cover(Id, foc)
        row[ln + '_끝화면안'] = round(float(inframe(rim[vr], foc).mean() * 100)) if vr.any() else 0
        worst = 101; wr = None
        for ph in FREE:
            q = (wp_pose(math.radians(ph)) @ seam0.T).T[:, :3]
            v = unocc(q, Z) & inframe(q, foc)
            pct = float(v.mean() * 100)
            if pct < worst:
                worst, wr = pct, ph
        row[ln + '_용접선60mm최악'] = (round(worst), wr)
    results[jaw] = row
    print(jaw, row)
json.dump(results, open(OUT + '/worst_p28.json', 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
