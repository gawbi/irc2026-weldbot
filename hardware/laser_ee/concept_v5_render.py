"""측면 예상도(외관 시안). 좌표: x→, u=-y↑, w=-z(보는 사람 쪽 +). 단위 mm."""
import sys, json, math, os
sys.stdout.reconfigure(encoding='utf-8')
import numpy as np, trimesh, manifold3d as mf
from scipy import ndimage as ndi
from shapely.geometry import Polygon, LineString, Point, box as sbox, MultiPolygon
from shapely.ops import unary_union
from shapely import affinity
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from PIL import Image

ROOT = r'C:\project\irc2026'
MESH = ROOT + r'\soarm101_7dof_description\meshes\\'
WR = ROOT + r'\hardware\wrist_cam_mount\\'
OUT = sys.argv[1]
TILT = 36.0
F = np.array([float(os.environ.get('CONCEPT_FX', '97.5')), 1.5])      # 사용자가 그린 위치
LASER_D, LASER_L = 14.0, 89.0     # 사용자 실측
BUTTON_T, BUTTON_H = 43.0, 1.5    # 버튼 40~46 mm(사용자 실측), 높이는 미측정
RING_ID, WALL = 14.4, 3.0
RO = RING_ID / 2 + WALL
EAR_H = 9.5
EAR_W = 13.0
FRONT = tuple(float(v) for v in os.environ.get('CONCEPT_FRONT', '12,21').split(','))   # 앞쪽 2중 고정(1)
REAR = tuple(float(v) for v in os.environ.get('CONCEPT_REAR', '24,33').split(','))    # 앞쪽 2중 고정(2)
P2 = np.array([23.375, 20.2])
al = math.radians(TILT)
A = np.array([math.cos(al), -math.sin(al)])     # 빔 방향
N = np.array([math.sin(al), math.cos(al)])      # 버튼 쪽


def lp(t, p=0.0):
    return F - t * A + p * N


RX = trimesh.transformations.rotation_matrix(math.pi, (1, 0, 0))


def mat(xyz, rpy):
    M = trimesh.transformations.euler_matrix(*rpy, 'sxyz')
    M[:3, 3] = xyz
    return M


def stock(name, xyz, rpy, parent=np.eye(4), scale=1000):
    m = trimesh.load(MESH + name)
    m.apply_scale(scale)
    m.apply_transform(RX @ parent @ mat(xyz, rpy))
    return m


def to_m(m):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def to_t(man):
    g = man.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=True)


def round2(g, r_out, r_in=None):
    r_in = r_out if r_in is None else r_in
    return g.buffer(r_out, 32).buffer(-r_out - r_in, 32).buffer(r_in, 32)


def extrude(g, w0, w1):
    polys = list(g.geoms) if isinstance(g, MultiPolygon) else [g]
    meshes = []
    for p in polys:
        cont = [np.array(p.exterior.coords)[:-1]] + [np.array(i.coords)[:-1] for i in p.interiors]
        cs = mf.CrossSection(cont, mf.FillRule.EvenOdd)
        ma = mf.Manifold.extrude(cs, w1 - w0).translate((0, 0, w0))
        meshes.append(to_t(ma))
    return trimesh.util.concatenate(meshes)


def bez(p0, p1, p2, n=30):
    t = np.linspace(0, 1, n)[:, None]
    return (1 - t) ** 2 * np.array(p0) + 2 * (1 - t) * t * np.array(p1) + t ** 2 * np.array(p2)


def laser_frame():
    M = np.eye(4)
    M[:3, 0] = (N[0], N[1], 0)
    M[:3, 2] = (A[0], A[1], 0)
    M[:3, 1] = np.cross(M[:3, 2], M[:3, 0])
    M[:3, 3] = (F[0], F[1], 0)
    return M


L = laser_frame()


def cyl_t(t0, t1, r0, r1=None, seg=128):
    """t 는 앞면에서 뒤로 거리. r0 은 t1(뒤) 쪽 반지름."""
    r1 = r0 if r1 is None else r1
    m = mf.Manifold.cylinder(t1 - t0, r0, r1, seg).translate((0, 0, -t1))
    return to_t(m.transform(L[:3, :4].tolist()))


def box_t(p0, p1, y0, y1, t0, t1):
    m = mf.Manifold.cube((p1 - p0, y1 - y0, t1 - t0)).translate((p0, y0, -t1))
    return to_t(m.transform(L[:3, :4].tolist()))


def disc(x, u, r, w0, w1, seg=48):
    return to_t(mf.Manifold.cylinder(w1 - w0, r, r, seg).translate((x, u, w0)))


# ---- 형상 ----
# 보라색 기둥: 양쪽 벽(w 8~12)이 브래킷 혀를 끼움. 위쪽은 레이저 아래면을 따라 경사
def line_u(x, perp):
    return F[1] + (F[0] - x) * math.tan(al) - perp / math.cos(al)


pillar_side = Polygon([(36.8, -35), (45.6, -35), (46.6, -24), (45.6, -14), (45.6, line_u(45.6, RO + 3.0)), (36.8, line_u(36.8, RO + 3.0))])
pillar_side = round2(pillar_side, 1.6)
foot = round2(Polygon([(36, -35), (50, -35), (53, -29), (47, -20), (36, -16)]), 2.0)
tongue = round2(Polygon([(38.9, -19), (46.2, -19), (46.2, line_u(46.2, RO + 1.2)), (38.9, line_u(38.9, RO + 1.2))]), 1.0)
# 브래킷(가운데 판 w ±7.7): 레이저 아래를 따라가는 곡선 판 + 리브
t_top = [lp(t, -RO + 1.0) for t in (66, 40, 8)]
cr_out = np.vstack([
    [(39.0, -31.0)],
    [lp((F[0] - 7.3 * N[0] - 39.0) / A[0], -7.3)], [lp(FRONT[0], -7.3)],
    bez(lp(FRONT[0], -RO - 2), (70, -24), (46, -33.0))])
CLIP_T = (43.0, 89.0)      # 펜 클립: 뒤끝에서 46 mm(사용자 실측)
CLIP_H = 3.3               # 몸통 위로 나온 높이(실측 전)
SPINE_D = 12.6             # 등뼈 바닥(축에서)
gusset = Polygon([lp(FRONT[0] + 14, -RO + 1), lp(FRONT[0], -RO + 1), lp(FRONT[0] + 5, -14.5), lp(FRONT[0] + 14, -14.5)])     # 앞쪽 링 뿌리 보강(사용자 표시 위치)
cradle = round2(unary_union([Polygon(cr_out).buffer(0), gusset]).intersection(sbox(39, -60, 200, 200)), 2.0)
ribs = []
for p0, p1, p2 in (((43, 12), (47, 19), lp(58, -RO)), ((44, -6), (54, 11), lp(38, -RO)), ((44, -24), (60, -5), lp(16, -RO))):
    ribs.append(LineString(bez(p0, p1, p2)))
inner = cradle.buffer(-3.6)
win = inner.difference(unary_union([r.buffer(2.1) for r in ribs])).difference(sbox(30, -40, 47.5, 40))
wins = [g for g in (win.geoms if hasattr(win, 'geoms') else [win]) if g.area > 16]
wins = [round2(g, 0.9, 0.9) for g in wins]
cradle_w = cradle.difference(unary_union(wins))
# 집게 포크(양쪽 판 w 14~18.5)
Cb = lp(BUTTON_T)
tip = [Cb + 10.0 * N - 6.5 * A, Cb + 17.5 * N - 6.5 * A, Cb + 17.5 * N + 6.5 * A, Cb + 10.0 * N + 6.5 * A]
rail = Polygon(sbox(35.5, 11, 39.5, 29.5)).union(Polygon(tip)).convex_hull
rail = round2(rail, 3.0)
sl0, sl1 = (43.5, 24.0), (58.0, 30.5)
slot = LineString([sl0, sl1]).buffer(2.7, 32)
rail_s = rail.difference(slot)
accent = rail.buffer(-1.4).difference(affinity.translate(rail.buffer(-1.4), 0.75, -2.0)).difference(slot.buffer(1.0))
bridge_side = Polygon(tip)
ear_rear = Polygon([lp(REAR[0], RO - 1), lp(REAR[0], RO + EAR_H), lp(REAR[1], RO + EAR_H), lp(REAR[1], RO - 1)])
ear_front = Polygon([lp(FRONT[0], RO - 1), lp(FRONT[0], RO + EAR_H), lp(FRONT[1], RO + EAR_H), lp(FRONT[1], RO - 1)])
laser_side = Polygon([lp(0, 7), lp(0, -7), lp(LASER_L, -7), lp(LASER_L, 7)])
motor_top_ok = Polygon([lp(REAR[0], -RO), lp(REAR[1], -RO), lp(REAR[1], RO), lp(REAR[0], RO)]).distance(sbox(11, -15, 35.8, 30.4))


def rot2(g, deg):
    return affinity.rotate(g, deg, origin=tuple(P2))


print('뒤 링-모터 틈', round(motor_top_ok, 1), '| 레이저 아래면-기둥 윗면', round(laser_side.distance(pillar_side), 2))
for q in (0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110):
    b = rot2(bridge_side, q)
    print(f'열림 {q}° 다리-뒤귀 {b.distance(ear_rear):.1f} 다리-레이저 {b.distance(laser_side):.1f}  다리-앞귀 {b.distance(ear_front):.1f}')
r = Cb + (LASER_D / 2 + BUTTON_H) * N - P2
tv = np.array([r[1], -r[0]]) / np.linalg.norm(r)
print('누름 반경', round(float(np.linalg.norm(r)), 1), '비스듬함', round(math.degrees(math.acos(abs(tv @ N))), 1), '1도당 누름 mm', round(float(np.linalg.norm(r) * math.radians(1) * abs(tv @ N)), 2))
print('브래킷 면적 mm2', round(cradle_w.area), '창 수', len(wins), '기둥 면적', round(pillar_side.area))
vol = cradle_w.area * 15.4 + 2 * pillar_side.area * 4 + 2 * rail_s.area * 4.5 + bridge_side.area * 28 + 2 * (math.pi * (RO ** 2 - 7.2 ** 2) * 13)
print('새 부품 부피 대략 cm3', round(vol / 1000, 1))

# 재질
WHITE = dict(c=(.86, .87, .89), a=.40, d=.62, s=.20, p=40)
WHITE2 = dict(c=(.78, .79, .82), a=.40, d=.62, s=.18, p=40)
PURPLE = dict(c=(.40, .20, .74), a=.42, d=.68, s=.25, p=50)
DARK = dict(c=(.13, .13, .15), a=.45, d=.65, s=.30, p=30)
ANOD = dict(c=(.20, .21, .24), a=.40, d=.70, s=.55, p=45)
SILV = dict(c=(.72, .74, .77), a=.42, d=.60, s=.70, p=60)
LABEL = dict(c=(.80, .76, .66), a=.42, d=.62, s=.35, p=40)
COPP = dict(c=(.76, .46, .22), a=.42, d=.62, s=.65, p=55)
STEEL = dict(c=(.32, .33, .36), a=.45, d=.60, s=.55, p=50)
BLACK = dict(c=(.05, .05, .06), a=.5, d=.5, s=.1, p=20)
REDP = dict(c=(.80, .10, .10), a=.5, d=.6, s=.5, p=50)
CAMM = dict(c=(.60, .61, .64), a=.42, d=.6, s=.15, p=30)


def build(jaw_deg):
    parts = []
    T = trimesh.transformations.rotation_matrix(math.radians(jaw_deg), (0, 0, 1), (P2[0], P2[1], 0))

    def add(m, mat_, name, jaw=False):
        m = m.copy()
        if jaw:
            m.apply_transform(T)
        parts.append((name, m, mat_))

    # 카메라 + 마운트(원본)
    c = json.load(open(ROOT + r'\config\wrist_camera.json', encoding='utf-8'))['mount']
    Tm = np.array(c['T_link_mount']); Tm[:3, 3] *= 1000
    mn = trimesh.load(WR + 'wrist_camera_mount_so101_v1.stl'); mn.apply_transform(RX @ Tm)
    Tc = np.array(c['T_link_cam']); Tc[:3, 3] *= 1000
    cm = trimesh.load(WR + 'wrist_camera_so101_v1.stl'); cm.apply_scale(1000); cm.apply_transform(RX @ Tc)
    add(mn, CAMM, 'mount'); add(cm, DARK, 'cam')
    # 먼 쪽 포크
    add(extrude(rail_s, -21, -16.5), WHITE2, 'rail_far', True)
    # 모터 + 몸체(원본에서 x<=37.5 만)
    mo = stock('0_sts3215.stl', (23.3749986, -7.70000096, 0), (0, 0, -1.57079633))
    add(mo, DARK, 'motor')
    b = stock('wrist_roll_follower_so101.stl', (-.949706453, 0, -.218220737), (-1.57079633, 0, -1.57079633))
    bm = to_m(b) ^ mf.Manifold.cube((137.5, 200, 200)).translate((-100, -100, -100))
    add(to_t(bm), WHITE, 'body')
    # 기둥(양쪽 벽) + 발
    add(extrude(pillar_side, -15.4, -11.7), WHITE2, 'pillar_far')
    add(backplate(), WHITE2, 'backplate')
    add(extrude(foot, -13, 13), WHITE, 'foot')
    # 브래킷
    add(extrude(cradle_w, -7.7, 7.7), WHITE, 'cradle')
    add(extrude(tongue, -11.4, 11.4), WHITE, 'tongue')
    # 레이저
    add(cyl_t(0, LASER_L, 7.0), ANOD, 'laser')
    add(cyl_t(0, 16.0, 7.1), SILV, 'bezel')
    add(cyl_t(16.0, 31.0, 7.08), LABEL, 'label')
    add(cyl_t(LASER_L - 4, LASER_L, 7.1), SILV, 'cap')
    add(box_t(-3.0, 3.0, -7 - CLIP_H, -6.6, CLIP_T[0], CLIP_T[1]), SILV, 'clip')    # +z(손목 카메라 쪽)
    bt = trimesh.creation.cylinder(radius=2.5, height=3.0, sections=48)
    Mb = L.copy(); Mb[:3, :3] = L[:3, :3] @ trimesh.transformations.rotation_matrix(math.pi / 2, (0, 1, 0))[:3, :3]
    Mb[:3, 3] = (Cb[0] + (7.0 + BUTTON_H - 1.5) * N[0], Cb[1] + (7.0 + BUTTON_H - 1.5) * N[1], 0)
    bt.apply_transform(Mb)
    add(bt, SILV, 'button')
    # 링 + 귀 + 은색 띠 + 노즐
    for nm, (t0, t1) in (('front', FRONT), ('rear', REAR)):
        add(cyl_t(t0, t1, RO), WHITE, f'ring_{nm}')
        add(box_t(RO - 1.5, RO + EAR_H, -EAR_W / 2, EAR_W / 2, t0, t1), WHITE, f'ear_{nm}')
        add(cyl_t(t0 + 0.0, t0 + 1.5, RO + 0.12), SILV, f'band_{nm}0')
        add(cyl_t(t1 - 1.5, t1, RO + 0.12), SILV, f'band_{nm}1')
    # 기둥 앞쪽 벽(가까운 쪽)
    add(extrude(pillar_side, 11.7, 15.4), WHITE, 'pillar_near')
    # 보라색 포인트: 기둥 세로 띠
    add(extrude(round2(sbox(38.6, -30, 40.0, line_u(40, RO + 5)), .4), 15.4, 15.65), PURPLE, 'pillar_accent')
    # 조임 나사(귀)
    for nm, (t0, t1) in (('front', FRONT), ('rear', REAR)):
        q = lp((t0 + t1) / 2, RO + EAR_H / 2 + 0.5)
        add(disc(q[0], q[1], 2.75, EAR_W / 2, EAR_W / 2 + 2.9), STEEL, f'earscrew_{nm}')
        add(disc(q[0], q[1], 1.3, EAR_W / 2 + 2.9, EAR_W / 2 + 3.0, 6), BLACK, f'earhex_{nm}')
    # 기둥 볼트 4개
    for u in (-26, -12, 2, 16):
        add(disc(42.8, u, 2.75, 15.0, 15.6), STEEL, f'pbolt{u}')
        add(disc(42.8, u, 1.3, 15.6, 15.7, 6), BLACK, f'phex{u}')
    # 가까운 쪽 포크 + 보라 띠
    add(extrude(rail_s, 16.5, 21), WHITE, 'rail_near', True)
    add(extrude(accent, 21, 21.25), PURPLE, 'rail_accent', True)
    # 원본 혼 판(나사 구멍 그대로)
    j = stock('moving_jaw_so101.stl', (0, 0, -18.9), (3.14159265, 0, -1.57079633), trimesh.transformations.translation_matrix((23.3749924, -20.2, 18.6999937)))
    jm = to_m(j) ^ mf.Manifold.cube((139.5, 200, 200)).translate((-100, -100, -100))
    jt = to_t(jm)
    add(jt, WHITE, 'hub', True)
    for (x, u) in ((18.4, 25), (28.4, 25), (18.4, 15), (28.4, 15), (23.4, 20)):
        q = (T @ np.array([x, u, 0, 1]))[:2]
        add(disc(q[0], q[1], 2.0, 24.2, 24.6), STEEL, f'hs{x}{u}')
        add(disc(q[0], q[1], 1.0, 24.6, 24.7, 6), BLACK, f'hh{x}{u}')
    return parts


def render(parts, bounds, S):
    x0, x1, y0, y1 = bounds
    W, H = int((x1 - x0) * S), int((y1 - y0) * S)
    img = np.ones((H, W, 3)) * np.array([.945, .95, .96])
    grad = np.linspace(1.015, .965, H)[:, None, None]
    img = img * grad
    Zg = np.full((H, W), -1e9)
    Ld = np.array([-.38, .58, .72]); Ld /= np.linalg.norm(Ld)
    Hv = Ld + np.array([0, 0, 1]); Hv /= np.linalg.norm(Hv)
    shadows = []
    for name, m, ma in parts:
        tri = m.triangles; nrm = m.face_normals
        keep = nrm[:, 2] > 1e-3
        tri, nrm = tri[keep], nrm[keep]
        if len(tri) == 0:
            continue
        px = (tri[:, :, 0] - x0) * S
        py = (tri[:, :, 1] - y0) * S
        pz = tri[:, :, 2]
        Z = np.full((H, W), -1e9); Nn = np.zeros((H, W, 3))
        for i in range(len(tri)):
            a, b, c = px[i]; d, e, f = py[i]
            xa, xb = max(int(min(a, b, c)), 0), min(int(max(a, b, c)) + 1, W - 1)
            ya, yb = max(int(min(d, e, f)), 0), min(int(max(d, e, f)) + 1, H - 1)
            if xb < xa or yb < ya:
                continue
            den = (e - f) * (a - c) + (c - b) * (d - f)
            if abs(den) < 1e-9:
                continue
            X, Y = np.meshgrid(np.arange(xa, xb + 1) + .5, np.arange(ya, yb + 1) + .5)
            l1 = ((e - f) * (X - c) + (c - b) * (Y - f)) / den
            l2 = ((f - d) * (X - c) + (a - c) * (Y - f)) / den
            l3 = 1 - l1 - l2
            ins = (l1 >= -1e-3) & (l2 >= -1e-3) & (l3 >= -1e-3)
            if not ins.any():
                continue
            zz = l1 * pz[i, 0] + l2 * pz[i, 1] + l3 * pz[i, 2]
            sub = Z[ya:yb + 1, xa:xb + 1]
            hit = ins & (zz > sub)
            sub[hit] = zz[hit]
            Nn[ya:yb + 1, xa:xb + 1][hit] = nrm[i]
        mask = Z > -1e8
        if not mask.any():
            continue
        # 모서리 라운드 느낌: 자기 실루엣 기준 거리로 법선 기울이기
        dist = ndi.distance_transform_edt(mask)
        w = 0.9 * S
        gy, gx = np.gradient(ndi.gaussian_filter(np.minimum(dist, w * 1.2), S * .12))
        t = np.clip(dist / w, 0, 1)
        k = (1 - t) ** 1.5 * 1.15
        n = Nn.copy()
        gn = np.sqrt(gx ** 2 + gy ** 2) + 1e-6
        n[..., 0] -= k * gx / gn
        n[..., 1] -= k * gy / gn
        n /= np.linalg.norm(n, axis=2, keepdims=True) + 1e-9
        dif = np.clip(n @ Ld, 0, 1)
        sp = np.clip(n @ Hv, 0, 1) ** ma['p']
        col = np.array(ma['c'])[None, None] * (ma['a'] + ma['d'] * dif)[..., None] + ma['s'] * sp[..., None]
        zmean = float(np.median(Z[mask]))
        shadows.append((mask, zmean, name))
        vis = mask & (Z > Zg)
        img[vis] = col[vis]
        Zg[vis] = Z[vis]
    # 그림자
    for mask, zm, name in shadows:
        sh = ndi.gaussian_filter(np.roll(np.roll(mask.astype(float), int(.55 * S), axis=1), -int(.75 * S), axis=0), .85 * S)
        cover = (Zg < zm - 0.6) & ~mask
        img[cover] *= (1 - .30 * sh[cover])[..., None]
    return np.clip(img, 0, 1)[::-1]


def backplate():
    g = sbox(-15.4, -20, 15.4, line_u(37.7, RO + 3.0)).difference(Point(0, 0).buffer(11.5, 64))
    m = extrude(round2(g, 1.0, .6), 36.8, 38.6)
    M = np.array([[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 0, 1]], float)
    m.apply_transform(M)
    return m


def part_clear(parts, names):
    return [p for p in parts if p[0] not in names]



def fview(parts, keep):
    M = np.array([[0, 0, -1, 0], [0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1]], float)
    out = []
    for n, m, ma in parts:
        if not keep(n):
            continue
        c = m.copy(); c.apply_transform(M)
        out.append((n, c, ma))
    return out


def wrist_coverage(parts):
    '''손목 카메라에서 본 점유율(대략).'''
    c = json.load(open(ROOT + r'\config\wrist_camera.json', encoding='utf-8'))['mount']
    Tm = np.array(c['T_link_cam']); R = Tm[:3, :3]
    pc = Tm[:3, 3] * 1000 + R @ np.array([0, 0, c.get('lens_front_m', .027) * 1000])
    f = R[:, 2]; up = np.array([0, 0, 1.0]); xx = np.cross(f, up); xx /= np.linalg.norm(xx); yy = np.cross(xx, f)
    W, Hh = 320, 240; fp = Hh / 2 / math.tan(math.radians(35))
    def proj(p):
        r_ = p - pc; z = r_ @ f
        return W / 2 + fp * (r_ @ xx) / z, Hh / 2 - fp * (r_ @ yy) / z, z
    groups = {'laser': ('laser', 'bezel', 'label', 'cap', 'clip', 'button'), 'bracket': ('cradle', 'tongue', 'ring', 'ear', 'band', 'pillar', 'backplate', 'foot', 'pbolt', 'phex', 'earscrew', 'earhex'), 'jaw': ('rail', 'hub', 'hs', 'hh')}
    masks = {}
    for g, pre in groups.items():
        im = Image.new('L', (W, Hh), 0)
        from PIL import ImageDraw
        dr = ImageDraw.Draw(im)
        for n, m, _ in parts:
            if not n.startswith(pre):
                continue
            v = m.vertices * np.array([1, -1, -1])
            x, y, z = proj(v)
            for t in m.faces:
                if (z[t] > 5).all():
                    dr.polygon([(x[t[0]], y[t[0]]), (x[t[1]], y[t[1]]), (x[t[2]], y[t[2]])], fill=255)
        masks[g] = np.array(im) > 0
    print('손목 카메라 점유 %', {k: round(float(v.mean() * 100), 1) for k, v in masks.items()}, '전체', round(float(np.any(list(masks.values()), axis=0).mean() * 100), 1))
    for nm, q in (('레이저 앞면', F), ('용접점', F + 20 * A)):
        x, y, z = proj(np.array([[q[0], -q[1], 0.0]]))
        print(nm, '화소', round(float(x[0])*2), round(float(y[0])*2), '(640x480)')
    return masks



def shift(parts, groups):
    out = []
    for n, m, ma in parts:
        c = m.copy()
        for pre, d in groups:
            if n.startswith(pre):
                c.apply_translation((d[0], d[1], 0))
                break
        out.append((n, c, ma))
    return out


if __name__ == '__main__':
    from shapely.geometry import MultiPoint
    pr = build(0)
    mo_ = [m for n, m, _ in pr if n == 'motor'][0]
    hull = MultiPoint(mo_.vertices[:, :2]).convex_hull
    print('브래킷-모터 틈', round(cradle_w.distance(hull), 2))
    print('앞끝 x', round(max(lp(FRONT[0], RO + EAR_H)[0], F[0] + 7 * N[0]), 1), '레이저 뒤끝', lp(LASER_L).round(1).tolist())
    B1 = (-20, 126, -44, 72)
    im = render(pr, B1, 16)
    dx = np.array([34.0, 0.0])
    lz = tuple(dx - 56 * A)
    ex = shift(pr, [('rail', (0, 72)), ('hub', (0, 72)), ('hs', (0, 72)), ('hh', (0, 72)),
                    ('laser', lz), ('bezel', lz), ('label', lz), ('cap', lz), ('clip', lz), ('button', lz),
                    ('cradle', tuple(dx)), ('tongue', tuple(dx)), ('ring', tuple(dx)), ('ear', tuple(dx)), ('band', tuple(dx))])
    B2 = (-20, 158, -44, 132)
    im2 = render(ex, B2, 7)
    fp = fm.FontProperties(fname=r'C:\Windows\Fonts\malgun.ttf', size=10.5)
    fb = fm.FontProperties(fname=r'C:\Windows\Fonts\malgunbd.ttf', size=12)
    fs = fm.FontProperties(fname=r'C:\Windows\Fonts\malgun.ttf', size=9)
    fig = plt.figure(figsize=(17, 9.4), facecolor='white')
    gs = fig.add_gridspec(2, 2, width_ratios=[2.05, 1], height_ratios=[1.28, 1], wspace=.03, hspace=.13, left=.012, right=.992, top=.945, bottom=.03)
    ax = fig.add_subplot(gs[:, 0])
    ax.imshow(im, extent=B1, interpolation='lanczos')
    ax.set_title('측면 예상도: 버튼 누른 상태 (축척 맞음, 외관 시안)', fontproperties=fb, loc='left')
    ax.axhline(0, color='#3a7bd5', lw=.9, ls=(0, (6, 4)), alpha=.65)
    ax.text(-18, 1.2, '손목 롤 축', color='#2a5fb0', fontproperties=fs)
    w0 = F + 20 * A
    ax.plot([F[0], w0[0]], [F[1], w0[1]], color='#e01818', lw=1.5)
    ax.plot(w0[0], w0[1], '+', color='#e01818', ms=13, mew=1.8)
    cl = np.array([lp(CLIP_T[0], -3), lp(CLIP_T[1], -3), lp(CLIP_T[1], 3), lp(CLIP_T[0], 3), lp(CLIP_T[0], -3)])
    ax.plot(cl[:, 0], cl[:, 1], color='#e8e8e8', lw=1.1, ls=(0, (3, 2)))

    def call(txt, xy, xt):
        ax.annotate(txt, xy=xy, xytext=xt, fontproperties=fp, color='#222', ha='left', va='center',
                    arrowprops=dict(arrowstyle='-', color='#555', lw=.8, shrinkB=2), bbox=dict(fc='white', ec='#bbb', lw=.5, boxstyle='round,pad=.28', alpha=.95))
    call('앞쪽 2중 C자 링 + M3 조임', tuple(lp(29, RO + 7)), (92, 44))
    call('펜 클립: 뒤끝에서 46 mm (점선, 레이저 뒤쪽 면)', tuple(lp(72, 0)), (-17, 66))
    call('C타입 단자: 뒤쪽을 비워 충전 가능', tuple(lp(LASER_L, 0)), (-17, 58))
    call('포크형 집게: 레이저 양옆 통과,\n끝의 패드가 버튼을 누름', (68, 34), (76, 60))
    call('집게 축: 원래 자리', tuple(P2), (-17, 38))
    call('기둥: 브래킷을 끼우고 관통 볼트 4개', (42.8, -12), (-17, -39))
    call('앞쪽 링 뿌리 보강', tuple(lp(19, -12.5)), (88, -30))
    call('레이저 끝 12 mm 노출:\n손목 카메라 확인용', tuple(F - 5 * A + 5 * N), (106, 24))
    call('용접점: 앞면에서 20 mm', tuple(w0), (92, -39))
    ax.set_xlim(B1[0], B1[1]); ax.set_ylim(B1[2], B1[3]); ax.set_xticks(range(-20, 121, 20)); ax.set_yticks(range(-40, 71, 20))
    ax.tick_params(labelsize=8, colors='#777', length=2); ax.grid(False)
    for sp in ax.spines.values():
        sp.set_color('#ddd')
    a2 = fig.add_subplot(gs[0, 1]); a2.imshow(im2, extent=B2, interpolation='lanczos')
    a2.set_title('체결 순서 (분해도)', fontproperties=fb, loc='left'); a2.axis('off'); a2.set_xlim(B2[0], B2[1]); a2.set_ylim(B2[2], B2[3])
    for txt, xy in (('1 몸체를 롤 혼에: Ø23 통로로 나사 5개', (-18, -41)), ('2 모터 장착', (-18, 35)),
                    ('3 브래킷을 앞에서 끼우고 관통 볼트 4개', (66, -30)), ('4 레이저를 뒤에서 삽입, 링 나사 2개', (84, 74)),
                    ('5 집게를 위에서 얹어 혼 나사 5개', (84, 108))):
        a2.text(xy[0], xy[1], txt, fontproperties=fs, color='#222', bbox=dict(fc='white', ec='#ccc', lw=.4, boxstyle='round,pad=.2', alpha=.95))
    # C타입 단자 쪽에서 본 방향: 아래=버튼, 오른쪽=펜 클립
    a3 = fig.add_subplot(gs[1, 1]); a3.set_aspect('equal'); a3.axis('off')
    a3.set_title('C타입 단자 쪽에서 본 방향 (앞쪽 링 단면)', fontproperties=fb, loc='left')
    ring = Point(0, 0).buffer(RO, 64).union(sbox(-EAR_W / 2, -RO - EAR_H, EAR_W / 2, -RO + 1.5)).union(sbox(-7.7, RO - 2, 7.7, 15))
    ring = ring.difference(Point(0, 0).buffer(RING_ID / 2, 64)).difference(sbox(-1.25, -40, 1.25, 0))

    def fill(g, **k):
        for pg in (g.geoms if hasattr(g, 'geoms') else [g]):
            xs, ys = pg.exterior.xy
            a3.fill(xs, ys, **k)
            for h in pg.interiors:
                xs, ys = h.xy
                a3.fill(xs, ys, color='white', zorder=k.get('zorder', 1) + .1)
    fill(ring, fc='#d9dbe0', ec='#555', lw=1, zorder=2)
    fill(Point(0, 0).buffer(7, 64), fc='#2a2c31', ec='#111', lw=.8, zorder=3)
    fill(sbox(6.8, -3, 7 + CLIP_H, 3), fc='#b9bcc2', ec='#444', lw=.8, zorder=4)
    fill(sbox(-2.5, -8.5, 2.5, -6.6), fc='#b9bcc2', ec='#444', lw=.8, zorder=4)
    hy = -(RO + EAR_H / 2 + .5)
    a3.plot([-EAR_W / 2 - 3, EAR_W / 2], [hy, hy], color='#222', lw=2.6, zorder=5)
    fill(sbox(-EAR_W / 2 - 3, hy - 2.75, -EAR_W / 2, hy + 2.75), fc='#3b3d42', ec='#111', lw=.6, zorder=5)
    fill(sbox(EAR_W / 2 - 2.8, hy - 2.9, EAR_W / 2, hy + 2.9), fc='#8b8e94', ec='#333', lw=.6, zorder=6)
    for sg in (-1, 1):
        fill(sbox(min(sg * 16.5, sg * 21), -25, max(sg * 16.5, sg * 21), 8), fc='#eceef1', ec='#aaa', lw=.7, zorder=1)
    a3.fill([-21, 21, 21, -21], [-17.5, -17.5, -10, -10], fc='#eceef1', ec='#bbb', lw=.5, zorder=.5) if False else None

    def lab(t, xy, xt):
        a3.annotate(t, xy=xy, xytext=xt, fontproperties=fs, color='#222', va='center', arrowprops=dict(arrowstyle='-', color='#666', lw=.7))
    lab('펜 클립 (오른쪽)', (9.5, 0), (24, 4))
    lab('레이저 버튼 (아래)', (0, -8), (-44, -6))
    lab('M3 조임 나사 + 너트', (5, hy), (24, -20))
    lab('틈 2.5 mm', (0, -RO - 4), (-44, -20))
    lab('브래킷', (5, 13), (24, 17))
    a3.annotate('', xy=(43, 28), xytext=(25, 28), arrowprops=dict(arrowstyle='->', color='#2a5fb0', lw=1.3))
    a3.text(25, 30, '손목 카메라 쪽', fontproperties=fs, color='#2a5fb0')
    a3.set_xlim(-46, 46); a3.set_ylim(-34, 34)
    fig.savefig(OUT + '/concept_v5_side.png', dpi=118)
    print('saved')
