"""v6 레이저 엔드이펙터: v2 몸체·집게 + 손목 카메라에 덜 보이는 브래킷.

  python scripts/make_laser_ee_v6.py      # hardware/laser_ee_v6/ 에 STL, 렌더, report.json 생성

v2 브래킷의 옆판(손목 카메라 화면의 6.6%)을 없애고, 카메라에서 가려지는 곳에만 재료를 둔다.
  - 혀와 뿌리: 기둥 벽과 집게 레일 뒤(카메라 그늘). 앞끝은 그늘 경계를 따르는 비스듬한 평면 하나.
  - 링 연결 빔: 레이저 너머 반대편(+w) 옆, 레이저 자체의 그늘 안.
  - 레이저 받침: 버튼 바로 뒤 레이저 아래(+w 쪽 반), 버튼 누름 힘을 직접 받음.
  - 링 아래 삼각 보강판(가운데 창): 링 1 바닥에서 혀 앞면까지, 레이저 바로 아래 w ±3.
  - 앞면 멈춤 턱(before 모델 방식): 앞쪽 링을 레이저 앞면까지 늘이고 앞에 링 모양 턱을 둔다.
    레이저를 뒤에서 밀어 넣으면 앞면이 턱에 닿아 위치가 정해진다. 클립은 어디에도 닿지 않는다.
    FRONT_STOP["mode"]="finger" 이면 이전 시안(반대편 옆 손가락, 앞쪽 12 mm 노출)을 만든다.
링 2개(앞면 12~21, 24~33 mm, 내경 14.4)의 조임 귀·나사 구멍, 몸체·집게는 v2와 같다.
좌표와 형상 함수는 make_laser_ee_v2.py 를 그대로 쓴다(내부 좌표: x=롤 축, u=-y, w=-z).
필요 패키지: numpy, trimesh, manifold3d, shapely, mujoco, pillow
"""
import json
import math
import re
import sys
from pathlib import Path

import mujoco
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont
from shapely.geometry import LineString, Polygon

import make_laser_ee_v2 as C
from make_laser_ee_v5 import stitch_collinear_boundary

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "hardware" / "laser_ee_v6"
W_IMG, H_IMG = 640, 480

# 설계 값(mm). 앞끝 x 는 손목 카메라 그늘 계산(집게 0°)에서 정했다.
FAR_W = (8.5, 13.0)            # 반대편 빔/판의 w 범위 (집게 패드 돌기 |w|<=8, 집게 레일 |w|>=16.5)
FAR_BAND_P = (-2.3, 0.5, 11.0)  # 링 구간 빔: 안쪽 아래 p, 바깥 아래 p, 위 p (레이저 그늘 안)
# 뒤판 옆모습 (p, t) 꼭짓점: 빔 끝에서 패드 아래로 내려가고(p<=5), 뿌리까지 사다리꼴로 이어짐
FAR_REAR = ((11.0, 32.5), (11.0, 33.5), (5.0, 34.5), (5.0, 54.0), (-20.0, 54.0), (-20.0, 47.0), (-2.3, 32.5))
ROOT_W = (-11.4, 13.0)          # 뿌리 w 범위
ROOT_FRONT = (50.5, 0.6, 65.15)  # 앞끝 평면 하나: w=-11.4 에서 x, w 1 mm 당 x 증가, 최대 x(=w 13 에서의 값)
# 앞면 멈춤: mode "lip" = 앞쪽 링을 앞면까지 늘이고 링 모양 턱(before 모델 방식), "finger" = 반대편 옆 손가락.
# t_front: 턱 앞면(레이저 앞면 t=0 앞으로 두께만큼), r_in: 빛이 나가는 구멍 반지름,
# finger 용: r_out 바깥 반지름, ang 각도 범위(+w 에서 +p 쪽으로 도)
FRONT_STOP = dict(mode="lip", t_front=-1.6, r_in=4.5, r_out=9.6, ang=(-10.0, 40.0))
# 링 아래 삼각 보강판(사용자 요청): 레이저 바로 아래 가운데. 링 1 바닥 -> 혀 앞면, 위쪽은 레이저 밑면.
# w: 두께 범위, t_ring: 링 바닥 쪽 꼭짓점(앞면 기준 mm), u_tongue: 혀 앞면(x=47.6)에서의 아래 꼭짓점 u, window: 가운데 창 테두리 폭(None 이면 꽉 참)
GUSSET = dict(w=(-3.0, 3.0), t_ring=16.0, u_tongue=0.0, window=3.5)
LASER_GAP = 0.2                 # 레이저 몸통과 받침 사이 (내경 14.4 와 같은 여유)


def lprism(poly_pw, t0, t1):
    """레이저 좌표 (p, w) 단면을 레이저 축을 따라 t0~t1 로 늘인다."""
    return C.xf(C.extrude(poly_pw, -t1, -t0), C.L)


def root_profile(x_front):
    lu = C.line_u
    top = 6.6  # 레이저 통로(반지름 7.2)로 깎아 받침면을 만든다
    pts = [(38.9, lu(38.9, top)), (x_front, lu(x_front, top)), (x_front, lu(x_front, top) - 7.0), (47.6, -6.0), (38.9, -6.0)]
    return C.rnd(Polygon(pts), 1.2)


def root_window():
    # 뿌리 삼각판의 경량 창. 혀(x<=47.6) 와 레이저 받침 윗부분은 남긴다.
    # w>=-0.25 쪽에만 낸다(w=0 에서의 앞끝 단면 기준)
    g = root_profile(ROOT_FRONT[0] + ROOT_FRONT[1] * (0 - ROOT_W[0])).buffer(-3.2).intersection(C.sbox(49.0, -60, 120, 80))
    g = g.difference(C.sbox(30, C.line_u(55, 6.6) - 5.0, 120, 80))
    g = C.rnd(g, 1.5) if not g.is_empty else g
    return g if not g.is_empty and g.area > 8 else None


def gusset():
    g = GUSSET
    top_front, top_rear = C.lp(C.RINGS[0][0] + 1.0, -6.9), C.lp(66.0, -6.9)  # 뿌리 윗면(-6.6)과 같은 면을 피함
    bottom_ring = C.lp(g["t_ring"], -C.RO + 0.5)
    poly = Polygon([tuple(top_front), tuple(top_rear), (C.PILLAR_X1 - 3.0, C.line_u(C.PILLAR_X1 - 3.0, 13.0)),
                    (C.PILLAR_X1 - 3.0, g["u_tongue"]), tuple(bottom_ring)])
    poly = C.rnd(poly, 1.5)
    if g["window"]:
        win = poly.buffer(-g["window"]).intersection(C.sbox(C.PILLAR_X1 + 1.0, -60, 200, 80))
        win = win.difference(LineString([tuple(C.lp(-50)), tuple(C.lp(200))]).buffer(7.2 + g["window"]))  # 레이저 밑면 띠는 남김
        if not win.is_empty and win.area > 10:
            poly = poly.difference(C.rnd(win, 2.0))
    return C.extrude(poly, *g["w"])


def tongue():
    poly = Polygon([(38.9, -33.1), (C.PILLAR_X1, -33.1), (C.PILLAR_X1, C.line_u(C.PILLAR_X1, C.RO + 3.3)), (38.9, C.line_u(38.9, C.RO + 3.3))])
    return C.extrude(C.rnd(poly, 1.0), -C.TONGUE, C.TONGUE)


def bracket():
    m = tongue()
    # 뿌리: 가장 긴 단면을 늘인 뒤, 카메라에 보이는 앞쪽을 비스듬한 평면 하나로 잘라낸다
    x0, k, xcap = ROOT_FRONT
    root = C.extrude(root_profile(xcap), *ROOT_W)
    xf = lambda w: min(x0 + k * (w - ROOT_W[0]), xcap)
    wcap = min(ROOT_W[0] + (xcap - x0) / k, 39.0)
    cut = Polygon([(xf(-40), -40), (xf(wcap), wcap), (xcap, 40), (140, 40), (140, -40)])
    R = np.eye(4); R[:3, :3] = trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0))[:3, :3]  # (x, w) 단면을 u 방향으로
    root = root - C.xf(C.extrude(cut, -80, 80), R)
    win = root_window()
    if win is not None:
        root = root - C.extrude(win, -0.25, ROOT_W[1] + 1)
    m = m + root
    for t0, t1 in C.RINGS:
        m = m + C.lcyl(t0, t1, C.RO) + C.lbox(C.RO - 1.5, C.RO + C.EAR_H, -C.EAR_W / 2, C.EAR_W / 2, t0, t1)
    w0, w1 = FAR_W
    p_in, p_out, p_top = FAR_BAND_P
    m = m + lprism(C.rnd(Polygon([(p_in, w0), (p_top, w0), (p_top, w1), (p_out, w1)]), 0.8), C.RINGS[0][0] + 0.5, FAR_REAR[1][1])  # 링 앞면과 같은 면을 피함
    # 뒤판: (p, -t) 단면을 w 방향으로 늘인다. Rx(90°): (a, b, c) -> 레이저 좌표 (p=a, w=-c, z=b)
    prof = C.rnd(Polygon([(p, -t) for p, t in FAR_REAR]), 1.0)
    R = np.eye(4); R[:3, :3] = trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0))[:3, :3]
    m = m + C.xf(C.extrude(prof, -w1, -w0), C.L @ R)
    m = m + gusset()
    fs = FRONT_STOP
    if fs["mode"] == "lip":
        # 앞쪽 링을 레이저 앞면 앞까지 늘인 관. 턱은 아래 레이저 통로를 t=0 부터만 깎아서 남는다
        m = m + C.lcyl(fs["t_front"], C.RINGS[0][0] + 0.5, C.RO)
    else:
        # 링 1 앞면에서 레이저 앞면 앞까지 이어지는 부채꼴 손가락(반대편 옆, 카메라 그늘)
        a = np.radians(np.linspace(*fs["ang"], 24))
        sector = Polygon([(fs["r_out"] * math.sin(v), fs["r_out"] * math.cos(v)) for v in a] + [(fs["r_in"] * math.sin(v), fs["r_in"] * math.cos(v)) for v in a[::-1]])
        m = m + lprism(C.rnd(sector, 0.5), fs["t_front"], C.RINGS[0][0] + 0.5)
    # 빼는 형상: 레이저 통로(앞면 t=0 부터 뒤로), 뒤에서 넣을 때의 클립·버튼 통로, 링 슬릿·나사, 기둥 볼트, 기둥 벽
    m = m - C.lcyl(0, 200, C.RING_ID / 2)
    m = m - C.lcyl(-5, 0.5, FRONT_STOP["r_in"])  # 빛이 나가는 앞쪽 가운데
    m = m - C.lbox(-3.4, 3.4, -10.7, -6.2, 42.7, 200)
    m = m - C.lbox(5.0, 9.2, -3.5, 3.5, 39.5, 200)
    for r0, r1 in C.RINGS:
        m = m - C.ring_cuts(r0, r1)
    if FRONT_STOP["mode"] == "lip":
        # 늘인 앞쪽 관도 링 1 과 같은 슬릿으로 갈라 함께 조여지게 한다
        m = m - C.lbox(0, C.RO + C.EAR_H + 1, -C.SLIT / 2, C.SLIT / 2, FRONT_STOP["t_front"] - 1, C.RINGS[0][0] + 0.5)
    m = m - C.bolt_holes()
    for s in (1, -1):
        lo, hi = sorted((s * (C.TONGUE + 0.01), s * 40))
        m = m - C.box3(30, C.PILLAR_X1 + 0.5, -60, 80, lo, hi)
    return m


def cam_frame(cfg):
    T = np.array(cfg["T_link_cam"])
    return T, T[:3, 3] + T[:3, 2] * cfg.get("lens_front_m", 0.027)


def build_scene(meshes, cfg, colors):
    assets, geoms = [], []
    for name, mesh in meshes.items():
        mesh.export(OUT / f"{name}_assembly_mm.stl")
        assets.append(f'<mesh name="{name}" file="{name}_assembly_mm.stl" scale=".001 .001 .001"/>')
        geom = f'<geom name="{name}" type="mesh" mesh="{name}" rgba="{colors[name]} 1" contype="0" conaffinity="0"/>'
        if name == "jaw":
            geom = ('<body name="jaw" pos=".0233749924 -.0202 0"><joint name="jaw_hinge" axis="0 0 -1" range="-2.5 110"/>'
                    + geom.replace('type="mesh"', 'pos="-.0233749924 .0202 0" type="mesh"') + "</body>")
        geoms.append(geom)
    cams = []
    views = [("top", [0, 0, 1], [0, 1, 0]), ("front", [1, 0, 0], [0, 0, 1]), ("right", [0, -1, 0], [0, 0, 1]),
             ("left", [0, 1, 0], [0, 0, 1]), ("bottom", [0, 0, -1], [0, -1, 0]), ("perspective", [1, -1, 1], [0, 0, 1])]
    fmt = lambda a: " ".join(f"{v:.6g}" for v in a)
    for name, direction, up in views:
        z = np.array(direction, float); z /= np.linalg.norm(z)
        x = np.cross(up, z); x /= np.linalg.norm(x); y = np.cross(z, x)
        cams.append(f'<camera name="{name}" pos="{fmt(np.array([.05, -.01, .02]) + .4 * z)}" xyaxes="{fmt(x)} {fmt(y)}" projection="orthographic" fovy=".20"/>')
    T, pos = cam_frame(cfg)
    cams.append(f'<camera name="wrist" pos="{fmt(pos)}" xyaxes="{fmt(T[:3, 0])} {fmt(-T[:3, 1])}" fovy="70"/>')
    xml = ('<mujoco><option gravity="0 0 0"/><visual><global offwidth="1100" offheight="1000"/><headlight ambient=".4 .4 .4" diffuse=".6 .6 .6"/></visual>'
           '<asset><texture type="skybox" builtin="flat" rgb1=".94 .95 .97" rgb2=".94 .95 .97" width="32" height="192"/>' + "".join(assets)
           + "</asset><worldbody>" + "".join(geoms + cams) + "</worldbody></mujoco>")
    (OUT / "scene.xml").write_text(xml, encoding="utf-8")
    return [v[0] for v in views]


def wrist_stats(xml_path, angle, save=None, highlight="bracket"):
    m = mujoco.MjModel.from_xml_path(str(xml_path)); d = mujoco.MjData(m)
    d.qpos[0] = math.radians(angle); mujoco.mj_forward(m, d)
    with mujoco.Renderer(m, H_IMG, W_IMG) as r:
        r.update_scene(d, camera="wrist"); rgb = r.render()
        r.enable_segmentation_rendering(); r.update_scene(d, camera="wrist"); seg = r.render()[..., 0]
    names = [m.geom(i).name for i in range(m.ngeom)]
    pct = {n: round(100 * float((seg == i).mean()), 2) for i, n in enumerate(names) if (seg == i).any()}
    pct["all_parts"] = round(100 * float((seg >= 0).mean()), 2)
    if save:
        Image.fromarray(rgb).save(save)
        if highlight in names:
            k = seg == names.index(highlight); o = rgb.copy()
            o[k] = (o[k] * 0.4 + np.array([230, 40, 40]) * 0.6).astype(np.uint8)
            Image.fromarray(o).save(str(save).replace(".png", "_bracket_red.png"))
    return pct


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    body, jaw, brk = C.body(), C.jaw(), bracket()
    laser, clip, button = C.laser_model()
    parts = {"body": body, "jaw": jaw, "bracket": brk}
    meshes = {k: C.to_t(v) for k, v in parts.items()}
    meshes.update({k: C.to_t(v) for k, v in (("laser", laser), ("clip", clip), ("button", button))})
    meshes["motor"] = C.stock("0_sts3215.stl", C.mat((23.3749986, -7.70000096, 0), (0, 0, -math.pi / 2)))
    cfg = json.loads((ROOT / "config/wrist_camera.json").read_text(encoding="utf-8"))["mount"]
    for key, filename, tf, scale in (("camera_mount", "wrist_cam_mount_p28(main).stl", "T_link_mount", 1), ("camera", "wrist_camera_so101_v1.stl", "T_link_cam", 1000)):
        mesh = trimesh.load(ROOT / "hardware/wrist_cam_mount" / filename); mesh.apply_scale(scale)
        T = np.array(cfg[tf]); T[:3, 3] *= 1000
        mesh.apply_transform(C.RX @ T); meshes[key] = mesh  # 내부 좌표로 맞춘 뒤 아래에서 RX 로 되돌림
    motor_m = C.to_m(meshes["motor"]); mount_m = C.to_m(meshes["camera_mount"]); cam_m = C.to_m(meshes["camera"])

    report = {"status": "형상 검사만 함. 출력·하중·공차 시험 전", "based_on": "v2 (body, jaw 동일)",
              "laser_front_exposure_mm": 0 if FRONT_STOP["mode"] == "lip" else 12, "ring_ranges_mm": C.RINGS, "front_stop": "레이저 앞면(t=0)이 앞면 멈춤에 닿음",
              "design": {"far_w": FAR_W, "far_band_p": FAR_BAND_P, "far_rear": FAR_REAR, "root_w": ROOT_W, "root_front": ROOT_FRONT, "front_stop": FRONT_STOP, "gusset": GUSSET}, "parts": {}}
    for k, v in parts.items():
        report["parts"][k] = {"volume_cm3": round(v.volume() / 1000, 2), "solid_PLA_g": round(v.volume() * 0.00124, 2), "components": len(v.decompose())}
    v2b = C.bracket()
    report["parts"]["v2_bracket_for_reference"] = {"volume_cm3": round(v2b.volume() / 1000, 2), "solid_PLA_g": round(v2b.volume() * 0.00124, 2)}

    gap = lambda a, b: round(a.min_gap(b, 10.0), 2)
    fixed = {"body": body, "laser": laser, "clip": clip, "button": button, "motor": motor_m, "camera_mount": mount_m, "camera": cam_m}
    report["fixed_overlap_mm3"] = {k: round((brk ^ o).volume(), 3) for k, o in fixed.items()}
    report["fixed_min_gap_mm"] = {k: gap(brk, o) for k, o in fixed.items()}
    sweep, jaw_gap = {}, {}
    for deg in [-3, -2.5, -2, -1] + list(range(0, 111)):
        j = C.xf(jaw, C.jaw_pose(deg))
        row = {k: round((j ^ o).volume(), 3) for k, o in (("bracket", brk), ("body", body), ("laser", laser), ("clip", clip), ("button", button), ("camera_mount", mount_m), ("camera", cam_m))}
        sweep[str(deg)] = {k: v for k, v in row.items() if v > 0}
        if deg in (-2.5, -2, -1, 0, 2, 5, 10, 20, 40, 80, 110):
            jaw_gap[str(deg)] = {"bracket": gap(j, brk), "body": gap(j, body)}
    report["jaw_overlap_mm3_nonzero"] = {k: v for k, v in sweep.items() if v}
    # 레이저 넣기: 레이저+클립+버튼을 축을 따라 0~90 mm 뒤로 뺀 위치마다 겹침 검사(집게는 레이저를 넣은 뒤 단다)
    las_all = laser + clip + button
    A3 = np.array([C.A[0], C.A[1], 0.0])
    ins = {}
    for s in np.arange(0, 90.1, 1.0):
        M = np.eye(4); M[:3, 3] = -s * A3
        moved = C.xf(las_all, M)
        hit = {k: round((moved ^ o).volume(), 3) for k, o in (("bracket", brk), ("body", body), ("motor", motor_m), ("camera_mount", mount_m), ("camera", cam_m))}
        hit = {k: v for k, v in hit.items() if v > 0}
        if hit:
            ins[f"{s:.0f}"] = hit
    report["insertion_path_overlap_mm3"] = ins or "없음 (축 방향 0~90 mm 전 구간)"
    report["jaw_min_gap_mm"] = jaw_gap

    # 출력용 STL: v2 와 같은 방향(브래킷은 레이저 축 수직)
    print_tf = {"body": np.linalg.inv(C.mat((-.949706453, 0, -.218220737), (-math.pi / 2, 0, -math.pi / 2))) @ np.linalg.inv(C.RX),
                "jaw": trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0)) @ np.linalg.inv(C.RX),
                "bracket": np.linalg.inv(C.L)}
    print_names = {"body": "01_body_print.stl", "jaw": "02_jaw_print.stl", "bracket": "03_bracket_v6_print.stl"}
    report["print_files"] = {}
    for name, tf in print_tf.items():
        pm = meshes[name].copy(); pm.apply_transform(tf)   # meshes 는 아직 내부 좌표 (v2 와 같은 변환)
        pm.apply_translation((0, 0, -pm.bounds[0, 2]))
        # Boolean 으로 생긴 극소 틈 정리(v5 와 같은 방법), 좌표 정밀도 때문에 ASCII 로 저장
        pm.merge_vertices(digits_vertex=5)
        pm.update_faces(pm.nondegenerate_faces()); pm.update_faces(pm.unique_faces()); pm.remove_unreferenced_vertices()
        stitch_collinear_boundary(pm)
        pm.export(OUT / print_names[name], file_type="stl_ascii")
        re_ = trimesh.load(OUT / print_names[name])
        report["print_files"][name] = {"file": print_names[name], "extent_mm": [round(v, 1) for v in re_.extents], "watertight": bool(re_.is_watertight),
                                       "winding_consistent": bool(re_.is_winding_consistent), "volume_cm3": round(re_.volume / 1000, 2)}
        assert re_.is_watertight and re_.volume > 0

    # 조립 좌표(그리퍼 링크, mm) 와 MuJoCo 장면
    colors = {"body": ".36 .4 .46", "jaw": ".45 .49 .55", "bracket": ".55 .6 .68", "laser": ".12 .13 .15", "clip": ".3 .32 .35", "button": ".15 .15 .15",
              "motor": ".12 .13 .15", "camera_mount": ".42 .46 .52", "camera": ".15 .17 .2"}
    for mesh in meshes.values():
        mesh.apply_transform(C.RX)
    views = build_scene(meshes, cfg, colors)
    trimesh.util.concatenate(list(meshes.values())).export(OUT / "90_preview_DO_NOT_PRINT.stl")

    m = mujoco.MjModel.from_xml_path(str(OUT / "scene.xml")); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    with mujoco.Renderer(m, height=1000, width=1100) as r:
        for name in views:
            r.update_scene(d, camera=name); Image.fromarray(r.render()).save(OUT / f"{name}.png")
        d.qpos[0] = math.radians(20); mujoco.mj_forward(m, d)
        r.update_scene(d, camera="perspective"); Image.fromarray(r.render()).save(OUT / "jaw_open_20deg.png")
    report["wrist_camera_pct_of_frame"] = {str(a): wrist_stats(OUT / "scene.xml", a, OUT / f"wrist_{a}deg.png") for a in (0, 20)}

    # v2 브래킷으로 같은 장면을 렌더해 비교
    v2t = C.to_t(v2b); v2t.apply_transform(C.RX); v2t.export(OUT / "_v2_bracket_tmp.stl")
    xml = (OUT / "scene.xml").read_text(encoding="utf-8").replace('file="bracket_assembly_mm.stl"', 'file="_v2_bracket_tmp.stl"')
    (OUT / "_scene_v2_tmp.xml").write_text(xml, encoding="utf-8")
    report["wrist_camera_pct_of_frame_v2_bracket"] = {str(a): wrist_stats(OUT / "_scene_v2_tmp.xml", a, OUT / f"_v2_wrist_{a}deg.png") for a in (0, 20)}
    for f in ("_v2_bracket_tmp.stl", "_scene_v2_tmp.xml"):
        (OUT / f).unlink()

    T, pos = cam_frame(cfg)
    front = np.array([.0975, -.0015, 0]); axis = np.array([math.cos(math.radians(36)), math.sin(math.radians(36)), 0])
    f = (H_IMG / 2) / math.tan(math.radians(35)); report["camera_projection_640x480"] = {}
    for name, pt in (("laser_front", front), ("work_point_20mm", front + .020 * axis)):
        loc = T[:3, :3].T @ (pt - pos); px = np.array([W_IMG / 2, H_IMG / 2]) + f * loc[:2] / loc[2]
        report["camera_projection_640x480"][name] = [round(float(v), 1) for v in px]

    (OUT / "report.json").write_text(json.dumps(report, indent=1, ensure_ascii=False), encoding="utf-8")

    font = ImageFont.truetype("C:/Windows/Fonts/malgun.ttf", 24)
    board = Image.new("RGB", (1650, 1640), "#f0f2f6"); draw = ImageDraw.Draw(board)
    draw.text((22, 12), "v6 | 카메라 그늘에 둔 브래킷 (몸체·집게는 v2)", font=font, fill="#202830")
    for i, (name, label) in enumerate((("perspective", "전체"), ("top", "상단"), ("front", "정면"), ("right", "우측"), ("left", "좌측"), ("bottom", "하단"))):
        x = (i % 3) * 550; y = 55 + (i // 3) * 520
        board.paste(Image.open(OUT / f"{name}.png").resize((550, 500)), (x, y)); draw.text((x + 16, y + 8), label, font=font, fill="#202830")
    y = 1095
    for i, (fn, label) in enumerate(((f"_v2_wrist_0deg_bracket_red.png", "손목 카메라: v2 브래킷(빨강)"), ("wrist_0deg_bracket_red.png", "손목 카메라: v6 브래킷(빨강)"))):
        board.paste(Image.open(OUT / fn).resize((640, 480)).crop((0, 0, 640, 480)).resize((560, 420)), (40 + i * 600, y + 40))
        p = report["wrist_camera_pct_of_frame_v2_bracket" if i == 0 else "wrist_camera_pct_of_frame"]["0"]["bracket"]
        draw.text((40 + i * 600, y + 6), f"{label}  화면의 {p}%", font=font, fill="#202830")
    board.save(OUT / "overview.png")
    for fn in OUT.glob("_v2_wrist_*"):
        if "bracket_red" not in fn.name:
            fn.unlink()
    print(json.dumps({k: report[k] for k in ("parts", "fixed_min_gap_mm", "insertion_path_overlap_mm3", "jaw_overlap_mm3_nonzero", "jaw_min_gap_mm", "wrist_camera_pct_of_frame", "wrist_camera_pct_of_frame_v2_bracket")}, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
