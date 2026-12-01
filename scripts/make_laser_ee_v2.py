"""SO-102 레이저 엔드이펙터 2차 STL 생성.

  python scripts/make_laser_ee_v2.py      # hardware/laser_ee_v2/ 에 STL 과 검사 결과 생성

부품(그리퍼 링크 mm 좌표 기준):
  1_body    : 원본 몸체 앞부분을 기둥(양쪽 벽 + 뒤판)으로 교체. Ø23 공구 통로 유지.
  2_jaw     : 원본 혼 판 + 레이저 양옆을 지나는 포크 + 버튼 패드. 집게 축은 원래 자리.
  3_bracket : 앞쪽 C자 링 2개 + 굵은 리브 판 + 기둥에 끼우는 혀 + 클립 멈춤턱.

레이저(사용자 실측): 길이 89, 지름 14, 버튼 앞면에서 40~46 mm, 버튼 높이 1.5 mm(사용자 지정),
펜 클립 뒤끝에서 46 mm까지. 클립 폭·높이는 미측정(폭 6, 높이 3.3 mm 가정).
필요 패키지: numpy, trimesh, manifold3d, shapely, rtree
"""
import json
import math
import os

import manifold3d as mf
import numpy as np
import trimesh
from shapely.geometry import LineString, MultiPolygon, Point, Polygon, box as sbox
from shapely.ops import unary_union

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MESH = os.path.join(ROOT, "soarm101_7dof_description", "meshes")
WRIST = os.path.join(ROOT, "hardware", "wrist_cam_mount")
OUT = os.path.join(ROOT, "hardware", "laser_ee_v2")

# 내부 좌표: x=롤 축 방향, u=-y(스케치 위쪽), w=-z. 그리퍼 링크에서 x축 180° 회전.
RX = trimesh.transformations.rotation_matrix(math.pi, (1, 0, 0))
TILT = 36.0
F = np.array([97.5, 1.5])          # 레이저 앞면 중심
LASER_D, LASER_L = 14.0, 89.0
BUTTON_T, BUTTON_H, BUTTON_D = 43.0, 1.5, 6.0
CLIP_T, CLIP_W, CLIP_H = (43.0, 89.0), 6.0, 3.3
RING_ID, WALL = 14.4, 3.0
RO = RING_ID / 2 + WALL
EAR_H, EAR_W, SLIT = 9.5, 13.0, 2.5
RINGS = ((12.0, 21.0), (24.0, 33.0))
M3_CLEAR, M3_HEAD_D, M3_HEAD_DEPTH = 3.4, 6.2, 2.5
NUT_AF, NUT_DEPTH = 5.8, 2.8
WALL_IN, WALL_OUT = 11.7, 15.4     # 기둥 벽(|w|)
TONGUE = 11.4                      # 브래킷 혀 반폭
WEB = 7.7                          # 브래킷 판 반폭
RAIL_IN, RAIL_OUT = 16.5, 21.0     # 포크(|w|)
PILLAR_X1 = 47.6                   # 기둥 앞면
BOLT_X, BOLT_U = 43.2, (-28.0, -16.0, -4.0, 7.0)
BAND = 5.0                         # 브래킷 테두리 두께
RIB_W = 6.5                        # 가운데 리브 폭
P2 = np.array([23.3749924, 20.2])  # 집게 축

al = math.radians(TILT)
A = np.array([math.cos(al), -math.sin(al)])
N = np.array([math.sin(al), math.cos(al)])
L = np.eye(4)
L[:3, 0] = (N[0], N[1], 0)
L[:3, 2] = (A[0], A[1], 0)
L[:3, 1] = np.cross(L[:3, 2], L[:3, 0])    # = +w
L[:3, 3] = (F[0], F[1], 0)


def lp(t, p=0.0):
    return F - t * A + p * N


def line_u(x, perp):
    return F[1] + (F[0] - x) * math.tan(al) - perp / math.cos(al)


def mat(xyz, rpy):
    M = trimesh.transformations.euler_matrix(*rpy, "sxyz")
    M[:3, 3] = xyz
    return M


def to_m(m):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def to_t(man):
    g = man.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)


def xf(man, M):
    return man.transform(np.asarray(M)[:3, :4].tolist())


def box3(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def stock(name, parent):
    m = trimesh.load(os.path.join(MESH, name))
    m.apply_scale(1000)
    m.apply_transform(RX @ parent)
    return m


def rnd(g, r_out, r_in=None):
    r_in = r_out if r_in is None else r_in
    return g.buffer(r_out, 32).buffer(-r_out - r_in, 32).buffer(r_in, 32)


def extrude(g, w0, w1):
    out = None
    for p in (g.geoms if isinstance(g, MultiPolygon) else [g]):
        cont = [np.array(p.exterior.coords)[:-1]] + [np.array(i.coords)[:-1] for i in p.interiors]
        m = mf.Manifold.extrude(mf.CrossSection(cont, mf.FillRule.EvenOdd), w1 - w0).translate((0, 0, w0))
        out = m if out is None else out + m
    return out


def lbox(p0, p1, y0, y1, t0, t1):
    return xf(mf.Manifold.cube((p1 - p0, y1 - y0, t1 - t0)).translate((p0, y0, -t1)), L)


def lcyl(t0, t1, r, seg=128):
    return xf(mf.Manifold.cylinder(t1 - t0, r, r, seg).translate((0, 0, -t1)), L)


def w_cyl(d, x, u, w0, w1, seg=40):
    return mf.Manifold.cylinder(w1 - w0, d / 2, d / 2, seg).translate((x, u, w0))


def x_cyl(d, x0, x1, u=0.0, w=0.0, seg=96):
    R = trimesh.transformations.rotation_matrix(math.pi / 2, (0, 1, 0))
    R[:3, 3] = (x0, u, w)
    return xf(mf.Manifold.cylinder(x1 - x0, d / 2, d / 2, seg), R)


def bez(p0, p1, p2, n=40):
    t = np.linspace(0, 1, n)[:, None]
    return (1 - t) ** 2 * np.array(p0) + 2 * (1 - t) * t * np.array(p1) + t ** 2 * np.array(p2)


def bolt_holes():
    h = None
    rn = NUT_AF / math.sqrt(3)
    for u in BOLT_U:
        c = w_cyl(M3_CLEAR, BOLT_X, u, -WALL_OUT - 1, WALL_OUT + 1)
        c = c + w_cyl(M3_HEAD_D, BOLT_X, u, WALL_OUT - M3_HEAD_DEPTH, WALL_OUT + 1)
        c = c + mf.Manifold.cylinder(NUT_DEPTH + 1, rn, rn, 6).translate((BOLT_X, u, -WALL_OUT - 1))
        h = c if h is None else h + c
    return h


def body():
    b = stock("wrist_roll_follower_so101.stl", mat((-0.949706453, 0, -0.218220737), (-1.57079633, 0, -1.57079633)))
    m = to_m(b) ^ box3(-100, 37.0, -100, 100, -100, 100)
    top = lambda x: line_u(x, RO + 3.0)
    side = rnd(Polygon([(36.8, -35), (PILLAR_X1, -35), (PILLAR_X1, top(PILLAR_X1)), (36.8, top(36.8))]), 1.6)
    m = m + extrude(side, WALL_IN, WALL_OUT) + extrude(side, -WALL_OUT, -WALL_IN)
    # 뒤판: Ø23 통로를 둘러싸는 틀(모터 앞면 x=35.8 과 1 mm 틈)
    g = sbox(-WALL_OUT, -35, WALL_OUT, top(37.7)).difference(Point(0, 0).buffer(11.5, 96))
    bp = extrude(g, 36.8, 38.6)
    M = np.array([[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 0, 1]], float)
    m = m + xf(bp, M)
    m = m + box3(36.8, PILLAR_X1, -35, -33.4, -WALL_OUT, WALL_OUT)       # 혀를 받치는 바닥
    # 공구 통로: 원본 바닥 턱까지 Ø23 로 비운다(모터 받침면 u=-15 보다 위쪽만 깎임)
    m = m - x_cyl(23.0, 12.0, 60.0)
    return m - bolt_holes()


def ring_cuts(t0, t1):
    slit = lbox(0, RO + EAR_H + 1, -SLIT / 2, SLIT / 2, t0 - 1, t1 + 1)
    tm = (t0 + t1) / 2
    hx = RO + EAR_H / 2 + 0.5
    R = trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0))
    R[:3, 3] = (hx, EAR_W, -tm)
    hole = xf(xf(mf.Manifold.cylinder(2 * EAR_W, M3_CLEAR / 2, M3_CLEAR / 2, 32), R), L)
    rn = NUT_AF / math.sqrt(3)
    R2 = trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0))
    R2[:3, 3] = (hx, -EAR_W / 2 + NUT_DEPTH, -tm)
    nut = xf(xf(mf.Manifold.cylinder(NUT_DEPTH + 1, rn, rn, 6).rotate((0, 0, 30)), R2), L)
    return slit + hole + nut


def bracket_profile():
    fr = RINGS[0][0]
    outer = np.vstack([[(39.0, -33.1)], [lp((F[0] - 7.3 * N[0] - 39.0) / A[0], -7.3)], [lp(fr, -7.3)],
                       bez(lp(fr, -RO - 6.0), (72, -20), (47, -33.1))])
    gusset = Polygon([lp(fr + 16, -RO + 1), lp(fr, -RO + 1), lp(fr + 4, -19.0), lp(fr + 18, -19.0)])
    out = rnd(unary_union([Polygon(outer).buffer(0), gusset]).intersection(sbox(39, -60, 200, 200)), 2.0)
    # 사용자 스케치: 기둥에서 수평으로 나와 레이저 아래로 올라가는 굵은 리브
    path = np.vstack([[(44.0, 2.5), (55.0, 2.5)], bez((55.0, 2.5), (63.0, 3.0), tuple(lp(36, -9.0)))])
    rib = LineString(path).buffer(RIB_W / 2, 32)
    win = out.buffer(-BAND).difference(rib).difference(sbox(30, -60, PILLAR_X1 + 3.0, 60))
    wins = [g for g in (win.geoms if hasattr(win, "geoms") else [win]) if g.area > 12]
    wins = [rnd(g, 2.6, 2.6) for g in wins]
    return out, unary_union(wins) if wins else None, rib


def bracket():
    out, wins, _ = bracket_profile()
    web = out.difference(wins) if wins is not None else out
    m = extrude(web, -WEB, WEB)
    tongue = rnd(Polygon([(38.9, -33.1), (PILLAR_X1, -33.1), (PILLAR_X1, line_u(PILLAR_X1, RO + 3.3)), (38.9, line_u(38.9, RO + 3.3))]), 1.0)
    m = m + extrude(tongue, -TONGUE, TONGUE)
    for t0, t1 in RINGS:
        m = m + lcyl(t0, t1, RO)
        m = m + lbox(RO - 1.5, RO + EAR_H, -EAR_W / 2, EAR_W / 2, t0, t1)
    # 클립 멈춤턱: 클립 앞끝(t=43)이 닿아 레이저 삽입 깊이가 정해짐. 레이저 프레임 y=+w, 클립은 w<0 쪽.
    m = m + lbox(-12.0, 2.0, -10.5, -7.6, 40.7, 42.7) + lbox(-12.0, -7.3, -10.5, -6.0, 40.7, 42.7)
    m = m - lcyl(-5, LASER_L + 30, RING_ID / 2)
    for t0, t1 in RINGS:
        m = m - ring_cuts(t0, t1)
    return m - bolt_holes()


def jaw_tip():
    h = LASER_D / 2 + BUTTON_H
    Cb = lp(BUTTON_T)
    hl = 6.5
    return [Cb + (h + 1.5) * N - hl * A, Cb + (h + 8.5) * N - hl * A, Cb + (h + 8.5) * N + hl * A, Cb + (h + 1.5) * N + hl * A], h, hl


def jaw():
    pts, h, hl = jaw_tip()
    j = stock("moving_jaw_so101.stl", trimesh.transformations.translation_matrix((P2[0], -P2[1], 18.6999937)) @ mat((0, 0, -18.9), (3.14159265, 0, -1.57079633)))
    m = to_m(j) ^ box3(-100, 39.5, -100, 100, -100, 100)
    m = m - box3(35.9, 41, -100, 100, -RAIL_IN + 0.05, RAIL_IN - 0.05)    # 혼 판 앞쪽의 가로 벽 제거, 기둥 벽과 틈 확보
    root = sbox(35.9, 11, 39.5, 29.5)
    rail = rnd(root.union(Polygon(pts)).convex_hull, 3.0)
    c0, c1 = np.array(root.centroid.coords[0]), np.mean(pts, axis=0)
    s0, s1 = c0 + .30 * (c1 - c0), c0 + .68 * (c1 - c0)
    rail = rail.difference(LineString([tuple(s0), tuple(s1)]).buffer(2.6, 32))
    m = m + extrude(rail, RAIL_IN, RAIL_OUT) + extrude(rail, -RAIL_OUT, -RAIL_IN)
    t0, t1 = BUTTON_T - hl, BUTTON_T + hl
    m = m + lbox(h + 1.5, h + 8.5, -RAIL_OUT, RAIL_OUT, t0, t1)
    m = m + lbox(h, h + 1.6, -8, 8, t0, t1)
    return m


def jaw_pose(deg):
    return trimesh.transformations.rotation_matrix(math.radians(deg), (0, 0, 1), (P2[0], P2[1], 0))


def laser_model():
    m = lcyl(0, LASER_L, LASER_D / 2, 96)
    clip = lbox(-CLIP_W / 2, CLIP_W / 2, -LASER_D / 2 - CLIP_H, -6.6, CLIP_T[0], CLIP_T[1])
    Cb = lp(BUTTON_T)
    Rb = L.copy()
    Rb[:3, :3] = L[:3, :3] @ trimesh.transformations.rotation_matrix(math.pi / 2, (0, 1, 0))[:3, :3]
    Rb[:3, 3] = (Cb[0] + 6.5 * N[0], Cb[1] + 6.5 * N[1], 0)
    btn = xf(mf.Manifold.cylinder(LASER_D / 2 + BUTTON_H - 6.5, BUTTON_D / 2, BUTTON_D / 2, 48), Rb)
    return m, clip, btn


def main():
    os.makedirs(OUT, exist_ok=True)
    parts = {"1_body": body(), "2_jaw": jaw(), "3_bracket": bracket()}
    las, clip, btn = laser_model()
    motor = to_m(stock("0_sts3215.stl", mat((23.3749986, -7.70000096, 0), (0, 0, -1.57079633))))
    cfg = json.load(open(os.path.join(ROOT, "config", "wrist_camera.json"), encoding="utf-8"))["mount"]
    Tm = np.array(cfg["T_link_mount"]); Tm[:3, 3] *= 1000
    mnt = trimesh.load(os.path.join(WRIST, "wrist_cam_mount_p28(main).stl")); mnt.apply_transform(RX @ Tm)
    Tc = np.array(cfg["T_link_cam"]); Tc[:3, 3] *= 1000
    cam = trimesh.load(os.path.join(WRIST, "wrist_camera_so101_v1.stl")); cam.apply_scale(1000); cam.apply_transform(RX @ Tc)
    mount, camera = to_m(mnt), to_m(cam)
    rep = {"laser_mm": dict(length=LASER_L, dia=LASER_D, button_t=BUTTON_T, button_h=BUTTON_H, clip_t=CLIP_T, measured_by_user=["length", "dia", "button_t", "clip_t"], assumed=["clip_w", "clip_h", "button_d"]),
           "tilt_deg": TILT, "front_center_gripper_mm": [F[0], -F[1], 0.0], "parts": {}}
    meshes = {k: to_t(v) for k, v in parts.items()}
    # 내보내기: 조립 좌표(그리퍼 링크) + 출력 방향
    Rb_p = np.linalg.inv(mat((-0.949706453, 0, -0.218220737), (-1.57079633, 0, -1.57079633))) @ np.linalg.inv(RX)
    Rj_p = trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0)) @ np.linalg.inv(RX)
    Rk_p = np.linalg.inv(L)
    for k, Pm in (("1_body", Rb_p), ("2_jaw", Rj_p), ("3_bracket", Rk_p)):
        a = meshes[k].copy(); a.apply_transform(RX); a.export(os.path.join(OUT, f"{k}_assembly_frame.stl"))
        pm = meshes[k].copy(); pm.apply_transform(Pm); pm.apply_translation((0, 0, -pm.bounds[0][2]))
        pm.export(os.path.join(OUT, f"{k}_print.stl"))
        rep["parts"][k] = dict(extent_mm=meshes[k].extents.round(1).tolist(), print_extent_mm=pm.extents.round(1).tolist(), volume_cm3=round(abs(meshes[k].volume) / 1000, 1),
                               solid_PLA_g=round(abs(meshes[k].volume) / 1000 * 1.24, 1), watertight=bool(meshes[k].is_watertight), bodies=int(meshes[k].body_count))
    iv = lambda a, b: round((a ^ b).volume(), 2)
    b_, j_, k_ = parts["1_body"], parts["2_jaw"], parts["3_bracket"]
    orig_jaw = to_m(stock("moving_jaw_so101.stl", trimesh.transformations.translation_matrix((P2[0], -P2[1], 18.6999937)) @ mat((0, 0, -18.9), (3.14159265, 0, -1.57079633))))
    orig_body = to_m(stock("wrist_roll_follower_so101.stl", mat((-0.949706453, 0, -0.218220737), (-1.57079633, 0, -1.57079633))))
    rep["fixed_overlap_mm3"] = {"bracket-body": iv(k_, b_), "bracket-laser": iv(k_, las), "bracket-clip": iv(k_, clip), "bracket-button": iv(k_, btn), "bracket-motor": iv(k_, motor),
                                "bracket-mount": iv(k_, mount), "bracket-camera": iv(k_, camera), "body-laser": iv(b_, las), "body-motor": iv(b_, motor), "stock_body-motor(baseline)": iv(orig_body, motor), "laser-mount": iv(las, mount), "laser-camera": iv(las, camera)}
    base_motor = iv(orig_jaw, motor)
    sweep = {}
    for deg in list(range(0, 46)) + list(range(50, 131, 5)):
        j = xf(j_, jaw_pose(deg))
        row = dict(bracket=iv(j, k_), laser=iv(j, las), clip=iv(j, clip), button=iv(j, btn), body=iv(j, b_), mount=iv(j, mount), camera=iv(j, camera), motor=round(max(0.0, iv(j, motor) - base_motor - 1), 2))
        row = {a: v for a, v in row.items() if v > 0.01}
        if row:
            sweep[deg] = row
    rep["jaw_sweep_overlap_mm3"] = sweep
    press = {}
    for deg in (-1, -2, -3, -5, -7, -9):
        j = xf(j_, jaw_pose(deg))
        press[deg] = dict(button=iv(j, btn), laser=iv(j, las), bracket=iv(j, k_))
    rep["press_overlap_mm3"] = press
    r = lp(BUTTON_T) + (LASER_D / 2 + BUTTON_H) * N - P2
    tv = np.array([r[1], -r[0]]) / np.linalg.norm(r)
    rep["press"] = dict(radius_mm=round(float(np.linalg.norm(r)), 1), oblique_deg=round(math.degrees(math.acos(abs(tv @ N))), 1), mm_per_deg=round(float(np.linalg.norm(r) * math.radians(1) * abs(tv @ N)), 2))
    # 공구 통로: Ø23, 나사 머리 앞(x=11.5)부터 기둥 앞까지
    corr = x_cyl(23.0, 11.6, PILLAR_X1 + 1)
    rep["tool_corridor_body_overlap_mm3"] = iv(corr, b_)
    # 고정 구멍: 벽 두께
    ro = RO
    hx = ro + EAR_H / 2 + 0.5
    rep["walls_mm"] = dict(ear_nut_to_top=round(ro + EAR_H - (hx + NUT_AF / 2), 2), ear_nut_to_bore=round(hx - NUT_AF / 2 - RING_ID / 2, 2), bolt_to_front=round(PILLAR_X1 - BOLT_X - M3_CLEAR / 2, 2), bolt_to_back=round(BOLT_X - 38.9 - M3_CLEAR / 2, 2), head_recess_to_front=round(PILLAR_X1 - BOLT_X - M3_HEAD_D / 2, 2), ring_wall=WALL)
    # 인쇄용 조립 미리보기
    pv = [meshes["1_body"], meshes["2_jaw"], meshes["3_bracket"], to_t(las), to_t(clip), to_t(btn), to_t(motor), mnt, cam]
    all_ = trimesh.util.concatenate(pv); all_.apply_transform(RX); all_.export(os.path.join(OUT, "90_preview_do_not_print.stl"))
    # 최소 틈
    def gap(a_m, b_m, n=12000):
        pts, _ = trimesh.sample.sample_surface(a_m, n, seed=1)
        _, dd, _ = trimesh.proximity.closest_point(b_m, pts)
        return round(float(dd.min()), 2)
    jm = meshes["2_jaw"]; km = meshes["3_bracket"]; bm = meshes["1_body"]; lm = to_t(las); cm = to_t(clip)
    gaps = {}
    for deg in (0, 5, 10, 20, 30, 40):
        j = jm.copy(); j.apply_transform(jaw_pose(deg))
        gaps[deg] = dict(bracket=gap(j, km), laser=gap(j, lm), clip=gap(j, cm), body=gap(j, bm), mount=gap(j, mnt))
    rep["jaw_gaps_mm"] = gaps
    rep["fixed_gaps_mm"] = dict(bracket_motor=gap(km, to_t(motor)), bracket_body=gap(km, bm), bracket_clip=gap(km, cm), bracket_mount=gap(km, mnt))
    rep["stock_jaw_body_gap_mm"] = gap(to_t(orig_jaw), to_t(orig_body))
    # 손계산: 브래킷 판의 세로 단면 굽힘(폭 15.4 mm, 버튼 반력을 앞쪽 링 위치에 건 보수적 가정)
    out_, wins_, _ = bracket_profile()
    web_ = out_.difference(wins_) if wins_ is not None else out_
    F_N = 10.0
    x_load = lp(sum(RINGS[0]) / 2)[0]
    sec = {}
    for xs in (52, 60, 68, 76, 82):
        cut = web_.intersection(LineString([(xs, -80), (xs, 80)]))
        segs = list(cut.geoms) if hasattr(cut, "geoms") else [cut]
        spans = [(min(g.coords[0][1], g.coords[1][1]), max(g.coords[0][1], g.coords[1][1])) for g in segs if g.length > 0.1]
        a = sum(b - c for c, b in spans)
        yc = sum((b - c) * (b + c) / 2 for c, b in spans) / a
        I = sum(2 * WEB * ((b - c) ** 3 / 12 + (b - c) * ((b + c) / 2 - yc) ** 2) for c, b in spans)
        ymax = max(max(abs(b - yc), abs(c - yc)) for c, b in spans)
        M = F_N * max(x_load - xs, 0)
        sec[xs] = dict(spans_mm=[round(b - c, 1) for c, b in spans], stress_MPa_at_10N=round(M * ymax / I, 2))
    rep["bending_estimate"] = sec
    json.dump(rep, open(os.path.join(OUT, "design_report.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    print(json.dumps(rep, ensure_ascii=False, default=str))


if __name__ == "__main__":
    main()
