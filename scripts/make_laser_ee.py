"""SO-102 레이저 엔드이펙터 부품 생성(스케치안, 2026-11-05).

구조(그리퍼 링크 좌표, x=손목 롤 축, 집게 축 P 는 원래 자리):
  1_body   : 원본 몸체(wrist_roll_follower)에서 고정 집게만 잘라 냄. 모터·혼·카메라 나사 자리는 원본 그대로.
             앞면에 M3 자가태핑 구멍 4개 추가.
  2_jaw    : 원본 움직이는 집게의 혼 판(나사 구멍 포함)만 남기고, 레이저 양옆을 지나 버튼 위로 넘어가는 포크를 붙임.
  3_bracket: C자 링 2개(opti_stl/03 방식: 틈 + 조임 귀 + M3 나사·너트)로 레이저를 잡는 브래킷. 몸체 앞면에 M3 4개로 고정.

  python scripts/make_laser_ee.py                # hardware/laser_ee/ 에 STL 생성 + 간섭 검사
  python scripts/make_laser_ee.py --tilt 35 --laser-d 14 --button-t 45

필요 패키지: numpy, trimesh, manifold3d. 레이저 치수의 기본값은 opti_stl 미리보기의 값으로, 실측값이 아니다.
"""
import argparse
import json
import math
import os

import manifold3d as mf
import numpy as np
import trimesh

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MESH = os.path.join(ROOT, "soarm101_7dof_description", "meshes")
WRIST = os.path.join(ROOT, "hardware", "wrist_cam_mount")
OUT = os.path.join(ROOT, "hardware", "laser_ee")

# URDF 의 원본 메시 배치(mm 환산)
P = np.array([23.3749924, -20.2, 18.6999937])       # 집게 관절 원점. 회전축 = -z(열림 = -y 쪽)
BODY_XYZ, BODY_RPY = (-0.949706453, 0, -0.218220737), (-1.57079633, 0, -1.57079633)
JAW_XYZ, JAW_RPY = (0, 0, -18.9), (3.14159265, 0, -1.57079633)
MOTOR_XYZ, MOTOR_RPY = (23.3749986, -7.70000096, 0), (0, 0, -1.57079633)

CUT_BODY_X = 44.0       # 몸체는 x <= 44 만 남김(고정 집게 뿌리 블록까지)
CUT_JAW_X = 39.5        # 집게는 혼 판만 남김(그 앞의 가로 벽은 제거)
M3_CLEAR, M3_PILOT = 3.4, 2.7
M3_HEAD_D, M3_HEAD_DEPTH = 6.2, 2.5
NUT_AF, NUT_DEPTH = 5.8, 2.8
BASE_Z, BASE_U = 8.5, (-19.0, -31.0)    # 앞면 M3 위치: z=±8.5, -y=-19/-31
PILOT_DEPTH = 10.0


def mat(xyz, rpy):
    A = trimesh.transformations.euler_matrix(*rpy, "sxyz")
    A[:3, 3] = xyz
    return A


def to_m(m):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                               tri_verts=np.asarray(m.faces, np.uint32)))


def to_t(man):
    g = man.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=True)


def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def xf(man, A):
    return man.transform(np.asarray(A)[:3, :4].tolist())


def cyl_x(d, x0, x1, y, z, n=48):
    R = trimesh.transformations.rotation_matrix(math.pi / 2, (0, 1, 0))
    R[:3, 3] = (x0, y, z)
    return xf(mf.Manifold.cylinder(x1 - x0, d / 2, d / 2, n), R)


def stock(name, xyz, rpy, parent=np.eye(4)):
    m = trimesh.load(os.path.join(MESH, name))
    m.apply_scale(1000)
    m.apply_transform(parent @ mat(xyz, rpy))
    return m


def jaw_pose(deg):
    """집게 각도(deg, + = 열림). 회전축 -z."""
    A = trimesh.transformations.rotation_matrix(math.radians(deg), (0, 0, -1), P)
    return A


class Design:
    def __init__(s, a):
        s.a = a
        al = math.radians(a.tilt)
        s.ax = np.array([math.cos(al), math.sin(al), 0.0])      # 레이저 빔 방향
        s.n = np.array([math.sin(al), -math.cos(al), 0.0])      # 버튼 쪽(스케치 윗면)
        s.F = np.array([a.tip_x, a.tip_y, 0.0])                 # 레이저 앞면 중심 = TCP 기준
        # 레이저 프레임: x=버튼 쪽, z=빔 방향, 원점=앞면 중심
        s.L = np.eye(4)
        s.L[:3, 0] = s.n
        s.L[:3, 1] = np.cross(s.ax, s.n)
        s.L[:3, 2] = s.ax
        s.L[:3, 3] = s.F

    def lf(s, man):
        return xf(man, s.L)

    def lbox(s, x0, x1, y0, y1, t_near, t_far):
        """t = 앞면에서 뒤로의 거리"""
        return s.lf(box(x0, x1, y0, y1, -t_far, -t_near))

    def lpoint(s, x, y, t):
        return s.F + x * s.n + y * s.L[:3, 1] - t * s.ax

    def ring(s, t0, t1):
        a = s.a
        ro = a.ring_id / 2 + a.ring_wall
        c = s.lf(mf.Manifold.cylinder(t1 - t0, ro, ro, 96).translate((0, 0, -t1)))
        ear = s.lbox(ro - 1.5, ro + a.ear_h, -a.ear_w / 2, a.ear_w / 2, t0, t1)
        return c + ear, ro

    def ring_cuts(s, t0, t1, ro):
        """틈 + M3 관통 + 너트 자리(-y 쪽). 나사 머리는 +y 쪽."""
        a = s.a
        slit = s.lbox(0, ro + a.ear_h + 1, -a.slit / 2, a.slit / 2, t0 - 1, t1 + 1)
        tm = (t0 + t1) / 2
        hx = ro + a.ear_h / 2 + 0.5
        R = trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0))
        R[:3, 3] = (hx, a.ear_w, -tm)
        hole = s.lf(xf(mf.Manifold.cylinder(2 * a.ear_w, M3_CLEAR / 2, M3_CLEAR / 2, 32), R))
        rn = NUT_AF / math.sqrt(3)
        R2 = trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0))
        R2[:3, 3] = (hx, -a.ear_w / 2 + NUT_DEPTH, -tm)
        nut = s.lf(xf(mf.Manifold.cylinder(NUT_DEPTH + 1, rn, rn, 6).rotate((0, 0, 30)), R2))   # 납작한 면이 귀 위쪽을 향함
        return slit + hole + nut

    def bracket(s):
        a = s.a
        r1, ro = s.ring(-a.lip, a.front_ring_len)      # t<0 은 레이저 앞면보다 앞(빔만 통과하는 턱)
        r2, _ = s.ring(a.rear_t, a.rear_t + a.rear_ring_len)
        t_end = a.rear_t + a.rear_ring_len
        spine = s.lbox(-ro - 3.5, -a.ring_id / 2 - 0.2, -6, 6, -a.lip, t_end)
        # 받침판(몸체 앞면 고정) + 다리 3개(나사 머리를 피해 z ±4.5)
        x0, x1 = CUT_BODY_X, CUT_BODY_X + a.base_t
        plate = box(x0, x1, 14.0, 35.0, -13, 13)
        def hull_leg(u, t):
            q = s.lpoint(-ro - 1.5, 0, t)
            end = xf(box(-2.5, 2.5, -3.5, 3.5, -4.5, 4.5), trimesh.transformations.translation_matrix((q[0], q[1], 0)))
            st = box(x0, x1, -u - 3.5, -u + 3.5, -4.5, 4.5)
            return mf.Manifold.batch_hull([st, end])
        top_u, bot_u = -17.5, -31.5
        legs = hull_leg(top_u, a.rear_t + 2) + hull_leg(bot_u, 12) + hull_leg(top_u, 12)
        b = r1 + r2 + spine + plate + legs
        # 레이저 구멍(앞쪽 턱은 빔만 통과)
        bore = s.lf(mf.Manifold.cylinder(t_end + 40, a.ring_id / 2, a.ring_id / 2, 96).translate((0, 0, -(t_end + 40))))
        lip = s.lf(mf.Manifold.cylinder(a.lip + 2, a.lip_d / 2, a.lip_d / 2, 64).translate((0, 0, -1)))
        b = b - bore - lip
        b = b - s.ring_cuts(-a.lip, a.front_ring_len, ro) - s.ring_cuts(a.rear_t, a.rear_t + a.rear_ring_len, ro)
        # 몸체 고정 구멍(+x 쪽에 머리 자리)
        for z in (-BASE_Z, BASE_Z):
            for u in BASE_U:
                b = b - cyl_x(M3_CLEAR, x0 - 1, x1 + 1, -u, z, 32)
                b = b - cyl_x(M3_HEAD_D, x1 - M3_HEAD_DEPTH, x1 + 20, -u, z, 40)
        return b

    def body(s):
        m = to_m(stock("wrist_roll_follower_so101.stl", BODY_XYZ, BODY_RPY))
        m = m - box(CUT_BODY_X, 200, -100, 100, -100, 100)
        for z in (-BASE_Z, BASE_Z):
            for u in BASE_U:
                m = m - cyl_x(M3_PILOT, CUT_BODY_X - PILOT_DEPTH, CUT_BODY_X + 1, -u, z, 32)
        return m

    def jaw(s):
        """q=0(원본 메시 자세)에서 패드가 버튼 윗면에 닿도록 만든다."""
        a = s.a
        hub = to_m(stock("moving_jaw_so101.stl", JAW_XYZ, JAW_RPY, trimesh.transformations.translation_matrix(P)))
        hub = hub - box(CUT_JAW_X, 300, -300, 300, -300, 300)
        t0, t1 = a.button_t - a.pad_len / 2, a.button_t + a.pad_len / 2
        h = a.laser_d / 2 + a.button_h
        pad = s.lbox(h, h + 2.0, -a.pad_w / 2, a.pad_w / 2, t0, t1)
        bridge = s.lbox(h + 1.5, h + 1.5 + a.bridge_t, -a.rail_out, a.rail_out, t0 + 1, t1 - 1)
        out = hub + pad + bridge
        for sg in (-1, 1):
            # 레이저 프레임의 y = 월드 -z 이므로 부호를 뒤집어 같은 쪽끼리 잇는다
            yr = sorted((-sg * a.rail_in, -sg * a.rail_out))
            end = s.lbox(h + 1.5, h + 1.5 + a.bridge_t, *yr, t0 + 1, t1 - 1)
            zh = sorted((sg * 15.0, sg * 21.5))
            st = box(36.0, CUT_JAW_X, -28.5, -11.5, *zh)       # 모터 앞면(x=35.8) 앞쪽에서 시작
            out = out + mf.Manifold.batch_hull([st, end])
        return out

    def laser(s):
        a = s.a
        L = s.lf(mf.Manifold.cylinder(a.laser_l, a.laser_d / 2, a.laser_d / 2, 64).translate((0, 0, -a.laser_l)))
        return L


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tilt", type=float, default=35.0, help="레이저가 롤 축에서 기우는 각도(deg)")
    ap.add_argument("--tip-x", type=float, default=135.0, help="레이저 앞면 중심 x(mm, 그리퍼 링크)")
    ap.add_argument("--tip-y", type=float, default=0.0)
    ap.add_argument("--laser-d", type=float, default=14.0)
    ap.add_argument("--laser-l", type=float, default=88.0)
    ap.add_argument("--button-t", type=float, default=45.0, help="레이저 앞면에서 버튼 중심까지(mm)")
    ap.add_argument("--button-h", type=float, default=1.5, help="몸통 위로 나온 버튼 높이(mm)")
    ap.add_argument("--ring-id", type=float, default=14.4)
    ap.add_argument("--ring-wall", type=float, default=3.0)
    ap.add_argument("--ear-h", type=float, default=9.5)
    ap.add_argument("--ear-w", type=float, default=13.0)
    ap.add_argument("--slit", type=float, default=2.5)
    ap.add_argument("--lip", type=float, default=2.0)
    ap.add_argument("--lip-d", type=float, default=10.0)
    ap.add_argument("--front-ring-len", type=float, default=14.0)
    ap.add_argument("--rear-t", type=float, default=72.0)
    ap.add_argument("--rear-ring-len", type=float, default=12.0)
    ap.add_argument("--base-t", type=float, default=6.0)
    ap.add_argument("--pad-len", type=float, default=16.0)
    ap.add_argument("--pad-w", type=float, default=16.0)
    ap.add_argument("--bridge-t", type=float, default=7.0)
    ap.add_argument("--rail-in", type=float, default=12.5)
    ap.add_argument("--rail-out", type=float, default=16.5)
    ap.add_argument("--out", default=OUT)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    d = Design(a)
    parts = {"1_body": d.body(), "2_jaw": d.jaw(), "3_bracket": d.bracket()}
    laser = d.laser()
    motor = to_m(stock("0_sts3215.stl", MOTOR_XYZ, MOTOR_RPY))
    cfg = json.load(open(os.path.join(ROOT, "config", "wrist_camera.json"), encoding="utf-8"))["mount"]
    T = np.array(cfg["T_link_mount"]); T[:3, 3] *= 1000
    mnt = trimesh.load(os.path.join(WRIST, "wrist_camera_mount_so101_v1.stl")); mnt.apply_transform(T)
    Tc = np.array(cfg["T_link_cam"]); Tc[:3, 3] *= 1000
    cam = trimesh.load(os.path.join(WRIST, "wrist_camera_so101_v1.stl")); cam.apply_scale(1000); cam.apply_transform(Tc)
    mount, camera = to_m(mnt), to_m(cam)

    # 인쇄 방향·조립 좌표 STL
    report = {"params": vars(a), "parts": {}}
    meshes = {k: to_t(v) for k, v in parts.items()}
    for k, m in meshes.items():
        report["parts"][k] = {"extent_mm": m.extents.round(1).tolist(), "volume_cm3": round(abs(m.volume) / 1000, 1),
                              "watertight": bool(m.is_watertight), "bodies": int(m.body_count)}
        m.export(os.path.join(a.out, f"{k}_assembly_frame.stl"))
    # 출력 방향: 몸체=원본 STL 방향(혼 면 아래), 집게=+y 위(원본 물방울 구멍 방향), 브래킷=레이저 축 수직(앞쪽 턱 아래)
    Rb = np.linalg.inv(mat(BODY_XYZ, BODY_RPY))
    Rj = trimesh.transformations.rotation_matrix(-math.pi / 2, (1, 0, 0))
    Rk = np.eye(4)
    Rk[:3, 0] = d.n
    Rk[:3, 1] = np.cross(d.ax, d.n)
    Rk[:3, 2] = d.ax
    Rk = np.linalg.inv(Rk)
    for k, A in (("1_body", Rb), ("2_jaw", Rj), ("3_bracket", Rk)):
        pm = meshes[k].copy()
        pm.apply_transform(A)
        pm.apply_translation((0, 0, -pm.bounds[0][2]))
        pm.export(os.path.join(a.out, f"{k}_print.stl"))
        report["parts"][k]["print_extent_mm"] = pm.extents.round(1).tolist()
    preview = [meshes[k] for k in meshes] + [to_t(laser), to_t(motor), mnt, cam]
    trimesh.util.concatenate(preview).export(os.path.join(a.out, "90_preview_do_not_print.stl"))
    # 간섭: 고정 부품끼리
    fixed = {"body": parts["1_body"], "bracket": parts["3_bracket"], "motor": motor, "laser": laser, "mount": mount, "camera": camera}
    names = list(fixed)
    clash = {}
    def iv(x, y):
        return (x ^ y).volume()
    for i, p in enumerate(names):
        for q in names[i + 1:]:
            if {p, q} in ({"body", "motor"}, {"mount", "camera"}, {"body", "mount"}, {"body", "camera"}):
                continue
            v = iv(fixed[p], fixed[q])
            if v > 1e-3:
                clash[f"{p}-{q}"] = round(v, 2)
    report["fixed_clash_mm3"] = clash
    # 간섭: 집게 스윕. 원본 혼 판과 모터 메시의 겹침은 원본에도 있는 기준값이라 뺀다.
    stock_jaw = to_m(stock("moving_jaw_so101.stl", JAW_XYZ, JAW_RPY, trimesh.transformations.translation_matrix(P)))
    base_motor = iv(xf(stock_jaw, jaw_pose(0)), motor)
    report["stock_jaw_motor_overlap_mm3"] = round(base_motor, 2)
    sweep = {}
    for deg in list(range(0, 46)) + list(range(50, 131, 5)):   # 포크가 귀를 지나는 0~45° 는 1° 간격
        j = xf(parts["2_jaw"], jaw_pose(deg))
        row = {k: round(iv(j, v), 2) for k, v in fixed.items()}
        row["motor"] = round(max(0.0, row["motor"] - base_motor - 1.0), 2)
        sweep[deg] = {k: v for k, v in row.items() if v > 1e-3}
    report["jaw_sweep_clash_mm3"] = sweep
    press = {}
    for deg in (-1, -2, -3, -4):
        j = xf(parts["2_jaw"], jaw_pose(deg))
        press[deg] = round(iv(j, laser), 2)
    report["press_into_laser_mm3"] = press
    # 패드와 버튼의 관계(q=0 기준)
    q = d.lpoint(a.laser_d / 2 + a.button_h, 0, a.button_t)
    r = q[:2] - P[:2]
    tang = np.array([r[1], -r[0]]) / np.linalg.norm(r)      # 닫힘(-q) 방향 접선… 부호는 아래서 맞춤
    A = jaw_pose(-1.0)
    q2 = (A @ np.r_[q, 1])[:3]
    v = (q2 - q) / np.linalg.norm(q2 - q)
    report["press"] = {"radius_mm": round(float(np.linalg.norm(r)), 1),
                       "button_center_world_mm": q.round(1).tolist(),
                       "angle_to_button_normal_deg": round(math.degrees(math.acos(abs(v @ d.n))), 1),
                       "mm_per_deg_along_button": round(float(np.linalg.norm(q2 - q) * abs(v @ d.n)), 2),
                       "moves_toward_button": bool(v @ d.n < 0)}
    # 카메라 관측
    Tc_m = np.array(cfg["T_link_cam"]); Rc = Tc_m[:3, :3]; pc = Tc_m[:3, 3] * 1000
    report["tcp"] = {"laser_front_mm": d.F.tolist(), "beam_dir": d.ax.round(4).tolist(),
                     "point_20mm_mm": (d.F + 20 * d.ax).round(1).tolist(),
                     "roll_radius_front_mm": round(float(np.hypot(d.F[1], d.F[2])), 1)}
    json.dump(report, open(os.path.join(a.out, "design_report.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    print(json.dumps({k: report[k] for k in ("parts", "stock_jaw_motor_overlap_mm3", "fixed_clash_mm3", "press_into_laser_mm3", "press", "tcp")}, ensure_ascii=False, indent=1))
    print("sweep:", {k: v for k, v in sweep.items() if v})


if __name__ == "__main__":
    main()
