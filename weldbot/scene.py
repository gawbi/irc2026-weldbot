"""URDF(SO-ARM101 7축) → MuJoCo 씬(MJCF) 생성.

- 대회 테이블(180x75cm) 위에 로봇 베이스를 원점으로 둔다. 테이블 상판 = z 0.
- 그리퍼 링크에 모의 용접 토치(torch)와 토치 팁 사이트(torch_tip)를 붙인다.
  토치 축은 wrist_roll 축(gripper_link +x)과 일치 → 롤이 여유 자유도가 된다.
- 공작물(맞대기/필릿/겹치기/원형)과 용접선(seam) 정답을 함께 정의한다.
"""
from __future__ import annotations

import copy
import json
import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field, asdict

import mujoco
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DESC_DIR = os.path.join(ROOT, "soarm101_7dof_description")
URDF_PATH = os.path.join(DESC_DIR, "urdf", "soarm101_7dof.urdf")
MESH_DIR = os.path.join(DESC_DIR, "meshes")
BUILD_DIR = os.path.join(ROOT, "build")

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex",
              "wrist_yaw", "wrist_roll"]
ALL_JOINTS = ARM_JOINTS + ["gripper"]

# 대회 규정: 테이블 제한 크기 180 x 75 cm. 로봇은 긴 변 중앙, 뒤쪽 가장자리에서 10cm 안쪽.
TABLE_X = (-0.10, 0.65)   # 75 cm
TABLE_Y = (-0.90, 0.90)   # 180 cm

# 토치(모의): gripper_link 원점에서 +x 로 TOOL_LEN 만큼 떨어진 곳이 토치 팁.
TOOL_LEN = 0.135
TOOL_RADIUS = 0.006


@dataclass
class Box:
    name: str
    center: list
    half: list
    rgba: list = field(default_factory=lambda: [0.55, 0.57, 0.6, 1])


@dataclass
class Cyl:
    name: str
    center: list
    radius: float
    half_h: float
    rgba: list = field(default_factory=lambda: [0.55, 0.57, 0.6, 1])


@dataclass
class Seam:
    """용접선. points: 폴리라인(테이블 좌표, m). na/nb: 이음을 이루는 두 면의 바깥 법선."""
    id: str
    joint_type: str            # butt | fillet | lap | corner
    points: list
    na: list
    nb: list
    closed: bool = False
    note: str = ""

    def normals_at(self, i: int):
        na = np.asarray(self.na, float)
        nb = np.asarray(self.nb, float)
        if na.ndim == 2:        # 점마다 법선이 다른 경우(원형)
            return na[i], nb[i]
        return na, nb


@dataclass
class Workpiece:
    name: str
    title: str
    boxes: list
    cyls: list
    seams: list

    def to_json(self):
        payload = {
            "name": self.name, "title": self.title,
            "boxes": [{**asdict(b), **({"yaw": b.yaw} if hasattr(b, "yaw") else {})} for b in self.boxes],   # 회전(UI 표시)
            "cyls": [asdict(c) for c in self.cyls],
            "seams": [asdict(s) for s in self.seams],
        }

        if self.name in ("t_plate_pac", "corner3_pac"):
            from .t_plate import enrich_json
            enrich_json(payload, self)
        return payload


STEEL = [0.62, 0.64, 0.68, 1]
STEEL2 = [0.50, 0.53, 0.58, 1]


def make_workpiece(kind: str = "fillet", x0: float = 0.27, y0: float = 0.0,
                   yaw_deg: float = 0.0, block_mm=None) -> Workpiece:
    """시연용 공작물. x0,y0 = 용접선 중심(테이블 좌표). yaw = 용접선 방향 회전."""
    t = 0.004  # 판 두께 4mm
    if kind == "corner3_pac":
        from .corner3 import make_corner
        return make_corner(x0, y0, yaw_deg)
    if kind == "t_plate_pac":
        from .t_plate import make_t_plate
        return make_t_plate(x0, y0, yaw_deg)
    if kind == "butt":
        gap = 0.0015
        boxes = [Box("plate_a", [x0 - 0.025 - gap / 2, y0, t / 2], [0.025, 0.065, t / 2], STEEL),
                 Box("plate_b", [x0 + 0.025 + gap / 2, y0, t / 2], [0.025, 0.065, t / 2], STEEL2)]
        pts = [[x0, y0 - 0.05, t], [x0, y0 + 0.05, t]]
        seams = [Seam("S1", "butt", pts, [0, 0, 1], [0, 0, 1], note="맞대기 이음, 판두께 4mm, 갭 1.5mm")]
        cyls = []
        title = "맞대기(Butt) 이음 - 평판 2장"
    elif kind == "fillet":
        wall_x = x0 + 0.002
        boxes = [Box("base_plate", [x0, y0, t / 2], [0.045, 0.07, t / 2], STEEL),
                 Box("web_plate", [wall_x + t / 2, y0, t + 0.025], [t / 2, 0.06, 0.025], STEEL2)]
        pts = [[wall_x, y0 - 0.05, t], [wall_x, y0 + 0.05, t]]
        seams = [Seam("S1", "fillet", pts, [0, 0, 1], [-1, 0, 0], note="T 필릿 이음, 수평 자세(2F)")]
        cyls = []
        title = "T-필릿(Fillet) 이음 - 수직판"
    elif kind == "lap":
        boxes = [Box("bottom_plate", [x0 - 0.01, y0, t / 2], [0.04, 0.07, t / 2], STEEL),
                 Box("top_plate", [x0 + 0.025, y0, t + t / 2], [0.025, 0.065, t / 2], STEEL2)]
        edge_x = x0
        pts = [[edge_x, y0 - 0.05, t], [edge_x, y0 + 0.05, t]]
        seams = [Seam("S1", "lap", pts, [0, 0, 1], [-1, 0, 0], note="겹치기 이음, 윗판 모서리")]
        cyls = []
        title = "겹치기(Lap) 이음"
    elif kind == "circle":
        r = 0.022
        boxes = [Box("base_plate", [x0, y0, t / 2], [0.05, 0.06, t / 2], STEEL)]
        cyls = [Cyl("boss", [x0, y0, t + 0.012], r, 0.012, STEEL2)]
        n = 24
        pts, na, nb = [], [], []
        # 로봇 쪽 반원(90°→270°). 뒤쪽 반원은 토치가 로봇을 향해야 해서 기구학적으로 불가
        # (실제 용접 셀은 회전 포지셔너로 공작물을 돌린다) — WORKLOG E2 참고
        for k in range(n + 1):
            a = math.pi / 2 + math.pi * k / n
            c, s = math.cos(a), math.sin(a)
            pts.append([x0 + r * c, y0 + r * s, t])
            na.append([0, 0, 1])
            nb.append([c, s, 0])
        seams = [Seam("S1", "fillet", pts, na, nb, closed=False, note="원형 보스 둘레 필릿(로봇 쪽 반원)")]
        title = "원형 필릿 - 보스 둘레(반원)"
    elif kind.startswith("blocks"):                    # PAC 타공판 지그 + 구멍 고정 블록(weldbot/pac_board.py)
        from .pac_board import make_blocks
        return make_blocks(kind, x0, y0, yaw_deg)
    elif kind in ("block", "block_pac"):               # 블록 1개 밑동 필릿 — 연속 자세(어디에 어떤 각도로 놓아도, E81)
        from .block_free import make_block
        return make_block(kind, x0, y0, yaw_deg, block_mm=block_mm)
    elif kind == "block_base":                         # 블록 1개 밑동 필릿(로봇 쪽 면) — 어디에 꽂아도
        from .pac_board import make_block_base
        return make_block_base(x0, y0, yaw_deg)
    else:
        raise ValueError(f"unknown workpiece kind: {kind}")

    wp = Workpiece(kind, title, boxes, cyls, seams)
    if abs(yaw_deg) > 1e-9:
        wp = _rotate_workpiece(wp, x0, y0, math.radians(yaw_deg))
    return wp


def _rotate_workpiece(wp: Workpiece, cx: float, cy: float, yaw: float) -> Workpiece:
    """공작물을 (cx,cy) 기준 z축 회전. 박스는 회전된 OBB가 되므로 quat를 기록한다."""
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

    def rp(p):
        p = np.asarray(p, float)
        q = p.copy()
        q[:2] = R[:2, :2] @ (p[:2] - [cx, cy]) + [cx, cy]
        return q.tolist()

    wp = copy.deepcopy(wp)
    for b in wp.boxes:
        b.center = rp(b.center)
        b.yaw = yaw  # type: ignore[attr-defined]
    for cy_ in wp.cyls:
        cy_.center = rp(cy_.center)
    for sm in wp.seams:
        sm.points = [rp(p) for p in sm.points]
        for attr in ("na", "nb"):
            v = np.asarray(getattr(sm, attr), float)
            setattr(sm, attr, (v @ R.T).tolist())
    return wp


def _urdf_for_mujoco() -> str:
    from .laser_tool import urdf_text
    u = urdf_text(URDF_PATH)
    u = u.replace("package://soarm101_7dof_description/meshes/", "")
    tag = ('<robot name="soarm101_7dof"><mujoco><compiler meshdir="%s" discardvisual="false" '
           'balanceinertia="true" fusestatic="false" strippath="false"/></mujoco>' % MESH_DIR)
    return u.replace('<robot name="soarm101_7dof">', tag, 1)


_ROBOT_XML_CACHE: str | None = None


def _robot_mjcf() -> ET.Element:
    """URDF→MJCF 변환 결과를 프로세스 내 캐시. 임시 파일은 프로세스마다 고유(병렬 실행 경쟁 방지)."""
    global _ROBOT_XML_CACHE
    if _ROBOT_XML_CACHE is None:
        import tempfile
        os.makedirs(BUILD_DIR, exist_ok=True)
        m = mujoco.MjModel.from_xml_string(_urdf_for_mujoco())
        fd, p = tempfile.mkstemp(prefix="_robot_raw_", suffix=".xml", dir=BUILD_DIR)
        os.close(fd)
        try:
            mujoco.mj_saveLastXML(p, m)
            _ROBOT_XML_CACHE = open(p, encoding="utf-8").read()
        finally:
            os.remove(p)
    return ET.fromstring(_ROBOT_XML_CACHE)


# 서보(STS3215) 근사 파라미터. sim2real 도메인 랜덤화의 기준값.
SERVO = dict(kp=18.0, kv=0.6, force=2.94, armature=0.012, damping=0.25, frictionloss=0.03)


# 실물과 동일(calibrate_camera.py). 10-26 PAC 타공판 지그(폭 300 mm, y ±0.15, 세로 벽 x ≈ 0.38~0.40 높이 0.23 m)를 깔아도
# 덮이거나 벽에 가리지 않게 (0.15/0.40, ±0.12) → (0.15/0.33, ±0.20). 기존 공작물(y ±0.15 안)과도 겹치지 않음
ARUCO_LAYOUT = {0: (0.15, -0.20), 1: (0.15, 0.20), 2: (0.33, -0.20), 3: (0.33, 0.20)}
ARUCO_SIZE = 0.05


def _aruco_png(mid: int) -> str:
    """DICT_4X4_50 마커 PNG(흰 테두리 1칸 포함)를 build/ 에 만들고 경로 반환."""
    import cv2
    os.makedirs(BUILD_DIR, exist_ok=True)
    p = os.path.join(BUILD_DIR, f"aruco_{mid}.png")
    if not os.path.exists(p):
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        img = cv2.aruco.generateImageMarker(d, mid, 240)
        img = cv2.copyMakeBorder(img, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
        cv2.imwrite(p, cv2.cvtColor(img, cv2.COLOR_GRAY2RGB))
    return p


def tool_mount(path: str | None = None, name: str | None = None) -> dict:
    """공구(용접봉·토치) 장착 변환(gripper_link 기준) + 치수. 우선순위:
    공구별 보정 config/tool_calibration_<name>.json > 공통 보정 config/tool_calibration.json(보정 때 쓴 공구와 같을 때만)
    > 프로파일 명목값(config/tools.json, E60)."""
    try:
        from .tools import get_tool
        prof = get_tool(name)
    except Exception:
        prof = {"name": name or "mock_torch", "length": TOOL_LEN, "radius": TOOL_RADIUS}
    base = {"pos": [0.0, 0.0, 0.0], "quat": [1.0, 0.0, 0.0, 0.0], **prof}
    from .laser_tool import assembly
    rig = assembly()
    if rig and prof["name"] == "laser_aprime":
        base.update(pos=rig["tool_pos"], quat=rig["tool_quat"], length=rig["laser_length_m"])
        return base
    files = [path] if path else [os.path.join(ROOT, "config", f"tool_calibration_{prof['name']}.json"),
                                 os.path.join(ROOT, "config", "tool_calibration.json")]
    for i, f in enumerate(files):
        if f and os.path.exists(f):
            try:
                c = json.load(open(f, encoding="utf-8"))
                if path is None and i == 1 and c.get("tool", "mock_torch") != prof["name"]:
                    continue        # 다른 공구로 잰 장착값은 쓰지 않는다(관절 영점은 hardware 가 따로 읽음)
                base.update({k: c[k] for k in ("pos", "quat", "length") if k in c})
                break
            except Exception:
                pass
    return base


# 기구학 캘리브레이션용 토치 마커: 토치 좌표(+x=토치 축) 기준 중심 위치, 한 변(m), ID
TOOL_MARKER = {"id": 10, "size": 0.025, "pos": [0.110, 0.0, 0.025]}   # 토치 위 25 mm 깃발(집게 가림 회피, E54)


def build_scene_xml(wp: Workpiece | None = None, servo: dict | None = None, markers: bool = False,
                    tool_marker: bool = False, tool: dict | None = None, positioner=None, wristcam=True,
                    base_raise: float = 0.0) -> str:
    """positioner: (cx, cy) 이면 공작물을 세로축 회전 포지셔너(턴테이블, STS3215 1개 가정) 위에 올린다(E58 시제품).
    관절 'positioner' 는 로봇 관절 뒤 qpos[7], 액추에이터 'act_positioner'."""
    servo = {**SERVO, **(servo or {})}
    root = _robot_mjcf()
    root.set("model", "weldbot_soarm101_7dof")

    comp = root.find("compiler")
    if comp is None:
        comp = ET.SubElement(root, "compiler")
    comp.set("angle", "radian")
    comp.set("meshdir", MESH_DIR)

    opt = root.find("option")
    if opt is None:
        opt = ET.Element("option")
        root.insert(1, opt)
    opt.set("timestep", "0.002")
    opt.set("integrator", "implicitfast")

    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth="1280", offheight="960")
    ET.SubElement(vis, "headlight", ambient="0.25 0.25 0.25", diffuse="0.35 0.35 0.35", specular="0.1 0.1 0.1")

    asset = root.find("asset")
    from weldbot.sim_surfaces import surfaces
    table_finish=surfaces()['table']
    ET.SubElement(asset, "material", name="table_mat", rgba=" ".join(map(str,table_finish['rgba'])),
                  specular="0.05", shininess="0.1")
    ET.SubElement(asset, "material", name="printed", rgba="0.93 0.93 0.95 1")
    ET.SubElement(asset, "material", name="motor", rgba="0.12 0.12 0.14 1")

    # URDF 머티리얼 이름(printed/motor) → 색
    for g in root.iter("geom"):
        if g.get("material") in ("printed", "motor"):
            continue
        if g.get("mesh", "").startswith("0_sts3215"):
            g.set("material", "motor")
        elif g.get("mesh"):
            g.set("material", "printed")

    world = root.find("worldbody")
    ET.SubElement(world, "light", pos="0.2 -0.4 1.2", dir="-0.1 0.3 -1", diffuse="0.45 0.45 0.45", specular="0.1 0.1 0.1")
    ET.SubElement(world, "light", pos="0.5 0.5 1.0", dir="-0.3 -0.3 -1", diffuse="0.2 0.2 0.2", castshadow="false")
    ET.SubElement(world, "geom", name="floor", type="plane", size="2 2 0.05", pos="0 0 -0.75",
                  rgba="0.25 0.27 0.3 1", contype="0", conaffinity="0")
    tx, ty = TABLE_X, TABLE_Y
    ET.SubElement(world, "geom", name="table", type="box",
                  pos=f"{(tx[0]+tx[1])/2} {(ty[0]+ty[1])/2} -0.015",
                  size=f"{(tx[1]-tx[0])/2} {(ty[1]-ty[0])/2} 0.015", material="table_mat",
                  contype="1", conaffinity="1")
    # 고정 상단 카메라(용접선 인식용): 공작물 위 55cm, 아래를 내려다봄
    ET.SubElement(world, "camera", name="top_cam", pos="0.27 0 0.55", xyaxes="0 -1 0 1 0 0", fovy="45")
    # 비스듬한 보조 카메라(테이블 건너편 → 로봇 쪽): VLM 이음 종류 판정용 (E23: 상단 8/20 → 비스듬 20/20)
    ET.SubElement(world, "camera", name="oblique_cam", pos="0.470 0.073 0.159",
                  xyaxes="-0.342 0.940 0 -0.540 -0.196 0.820", fovy="45")
    ET.SubElement(world, "camera", name="demo_cam", pos="0.62 -0.42 0.42",
                  xyaxes="0.62 0.78 0 -0.38 0.3 0.87", fovy="45")

    if markers:
        # 테이블 위 ArUco 마커(스캔마다 카메라 자세 재추정용, E49b). 흰 테두리 포함 한 변 = ARUCO_SIZE·320/240
        side = ARUCO_SIZE * 320 / 240
        for mid, (mx, my) in ARUCO_LAYOUT.items():
            ET.SubElement(asset, "texture", name=f"aruco{mid}", type="2d", file=_aruco_png(mid))
            ET.SubElement(asset, "material", name=f"aruco{mid}", texture=f"aruco{mid}", texrepeat="1 1",
                          texuniform="false", specular="0", shininess="0")
            # 이미지 위쪽이 월드 +x 를 향하도록(상단 카메라 영상에서 마커가 정방향) z축 90° 회전
            ET.SubElement(world, "geom", name=f"aruco{mid}", type="plane", size=f"{side/2} {side/2} 0.001",
                          pos=f"{mx} {my} 0.0004", euler="0 0 1.5707963", material=f"aruco{mid}",
                          contype="0", conaffinity="0")

    from .pac_board import is_pac
    pac = is_pac(wp)
    if pac:                                            # PAC 시연 지그: 타공판·받침 메시 + 충돌 상자 + 상단 카메라(Innomaker) 교체
        from . import pac_board
        pac_board.add_to_xml(root, ET)
    if base_raise > 0:
        # 로봇 받침대(E68): base_link 를 base_raise 만큼 올리고 그 아래 받침 상자(충돌 포함). 긴 용접봉일수록 작업면이
        # 상대적으로 낮아야 닿는다 → 받침대 높이별 작업 영역 평가용.
        for b in root.iter("body"):
            if b.get("name") == "base_link":
                px, py, pz = (float(v) for v in (b.get("pos") or "0 0 0").split())
                b.set("pos", f"{px} {py} {pz + base_raise}")
                break
        if not pac:                                    # PAC 는 받침 STL(+충돌 상자)이 대신함
            ET.SubElement(world, "geom", name="riser", type="box", pos=f"0 0 {base_raise / 2:.4f}",
                          size=f"0.06 0.06 {base_raise / 2:.4f}", rgba="0.3 0.3 0.32 1", contype="1", conaffinity="1")

    if wp is not None:
        wpb = ET.SubElement(world, "body", name="workpiece", pos="0 0 0")
        if positioner is not None:
            cx, cy = positioner
            ET.SubElement(wpb, "joint", name="positioner", type="hinge", axis="0 0 1", pos=f"{cx:.5f} {cy:.5f} 0",
                          range="-7 7")
            ET.SubElement(wpb, "geom", name="turntable", type="cylinder", pos=f"{cx:.5f} {cy:.5f} -0.003",
                          size="0.075 0.0025", rgba="0.25 0.25 0.28 1", contype="0", conaffinity="0")
        for i, mesh in enumerate(getattr(wp, "meshes", [])):
            name = f"workpiece_mesh_{i}"
            ET.SubElement(asset, "mesh", name=name, file=mesh["file"], scale=" ".join(map(str, mesh["scale"])))
            ET.SubElement(wpb, "geom", name=name, type="mesh", mesh=name,
                          pos=" ".join(map(str, mesh["pos"])), euler=f"0 0 {mesh['yaw']}",
                          rgba=" ".join(map(str, mesh["rgba"])), contype="0", conaffinity="0", group="1")
        if wp.name in ("t_plate_pac", "corner3_pac"):
            from .t_plate import booth_boxes, light_boxes, booth
            for light in booth().get("lights", []):
                if not light.get("enabled", True):
                    continue
                ET.SubElement(world, "light", name=light["name"] + "_light", pos=" ".join(map(str, light["position_m"])),
                              dir="0 0 -1", diffuse="0.6 0.57 0.52", specular="0.08 0.08 0.08")
            for b in booth_boxes() + light_boxes():
                ET.SubElement(world, "geom", name=b.name, type="box", pos=" ".join(map(str, b.center)),
                              size=" ".join(map(str, b.half)), rgba=" ".join(map(str, b.rgba)),
                              contype="1" if getattr(b,"collision",True) else "0", conaffinity="1" if getattr(b,"collision",True) else "0")
        for b in wp.boxes:
            yaw = getattr(b, "yaw", 0.0)
            ET.SubElement(wpb, "geom", name=b.name, type="box",
                          pos=" ".join(f"{v:.5f}" for v in b.center),
                          size=" ".join(f"{v:.5f}" for v in b.half),
                          euler=f"0 0 {yaw:.6f}", rgba=" ".join(map(str, b.rgba if not getattr(wp, "meshes", []) else [*b.rgba[:3], 0])),
                          contype="1", conaffinity="1")
        for c in wp.cyls:
            ET.SubElement(wpb, "geom", name=c.name, type="cylinder",
                          pos=" ".join(f"{v:.5f}" for v in c.center),
                          size=f"{c.radius:.5f} {c.half_h:.5f}", rgba=" ".join(map(str, c.rgba)),
                          contype="1", conaffinity="1")

    # 토치: gripper_link 에 부착
    grip = None
    for body in root.iter("body"):
        if body.get("name") == "gripper_link":
            grip = body
    assert grip is not None
    # 토치는 gripper_link 의 자식 바디 'torch'. 장착 변환(pos, quat)은 기구학 캘리브레이션 결과
    # (config/tool_calibration.json)가 있으면 그것을 쓴다(kincal.py). 없으면 롤 축 위 정렬(명목).
    # tool: None(활성 프로파일) | "프로파일 이름" | dict(이름 + 덮어쓸 값, 예: 기구학 캘리브레이션의 pos/quat)
    if isinstance(tool, str):
        tool = {"name": tool}
    tool = tool or {}
    tool = {**tool_mount(name=tool.get("name")), **tool}
    L = tool["length"]
    rad = float(tool.get("radius", TOOL_RADIUS))
    tb = ET.SubElement(grip, "body", name="torch", pos=" ".join(f"{v:.6f}" for v in tool["pos"]),
                       quat=" ".join(f"{v:.8f}" for v in tool["quat"]))
    ET.SubElement(tb, "inertial", pos=f"{L/2:.4f} 0 0", mass=f"{float(tool.get('mass', 0.03)):.4f}",
                  diaginertia="1e-6 1e-5 1e-5")
    ET.SubElement(tb, "geom", name="torch_body", type="capsule",
                  fromto=f"0.06 0 0 {L-0.022:.4f} 0 0", size=f"{rad:.4f}",
                  rgba=" ".join(map(str, tool.get("rgba", [0.15, 0.2, 0.35, 1]))), contype="1", conaffinity="1", group="2")
    ET.SubElement(tb, "geom", name="torch_nozzle", type="cylinder",
                  fromto=f"{L-0.022:.4f} 0 0 {L-0.002:.4f} 0 0", size=f"{min(0.0045, rad):.4f}",
                  rgba="0.8 0.55 0.2 1", contype="1", conaffinity="1", group="2")   # 10-26: 충돌 검사 포함(빠져 있어 면 사이 이동에서 노즐이 블록을 9.4 mm 관통한 계획이 검증 통과)
    if tool.get("name") == "laser_aprime":
        for geom in list(tb.findall("geom")):tb.remove(geom)
        ET.SubElement(tb, "geom", name="laser_pointer_body", type="cylinder",
                      fromto=f"0 0 0 {L} 0 0", size=str(rad), rgba="0.025 0.025 0.03 1",
                      contype="1", conaffinity="1", group="2")
    ET.SubElement(tb, "site", name="torch_tip", pos=f"{L} 0 0", size="0.003", rgba="1 0.3 0 1")
    if tool_marker:
        # 기구학 캘리브레이션용 ArUco(ID 10) — 토치 몸체 윗면(토치 좌표 +z)에 부착, 위치는 TOOL_MARKER
        ET.SubElement(asset, "texture", name="aruco_tool", type="2d", file=_aruco_png(TOOL_MARKER["id"]))
        ET.SubElement(asset, "material", name="aruco_tool", texture="aruco_tool", texrepeat="1 1",
                      texuniform="false", specular="0", shininess="0")
        side = TOOL_MARKER["size"] * 320 / 240
        mp = TOOL_MARKER["pos"]
        ET.SubElement(tb, "geom", name="tool_marker", type="box", size=f"{side/2} {side/2} 0.0005",
                      pos=f"{mp[0]} {mp[1]} {mp[2]}", material="aruco_tool", contype="0", conaffinity="0")
    ET.SubElement(grip, "camera", name="wrist_cam", pos="0.05 0 0.035", xyaxes="0 -1 0 0.3 0 1",
                  fovy="70")          # 학습(ACT) 데이터용 가상 손목 카메라 — 그대로 유지
    # 실물 손목 카메라(손목 요 링크의 구멍 2개 + 브래킷, E62)
    if wristcam is not False:
        from .wristcam import add_to_mjcf, load_config
        add_to_mjcf(root, ET, load_config(wristcam if isinstance(wristcam, dict) else None), L)

    # 관절 동특성(서보 근사)
    for j in root.iter("joint"):
        j.set("armature", f"{servo['armature']}")
        j.set("damping", f"{servo['damping']}")
        j.set("frictionloss", f"{servo['frictionloss']}")

    # base_link 는 월드에 용접된 바디라 MuJoCo 부모-자식 충돌 필터가 적용되지 않는다 → 명시 제외
    contact = ET.SubElement(root, "contact")
    ET.SubElement(contact, "exclude", body1="base_link", body2="shoulder_link")
    if positioner is not None and wp is not None:
        ET.SubElement(contact, "exclude", body1="world", body2="workpiece")   # 턴테이블 위 공작물은 테이블과 미끄러짐 없음

    act = ET.SubElement(root, "actuator")
    for jn in ALL_JOINTS:
        ET.SubElement(act, "position", name=f"act_{jn}", joint=jn, kp=f"{servo['kp']}",
                      kv=f"{servo['kv']}", forcerange=f"-{servo['force']} {servo['force']}",
                      inheritrange="1")
    if positioner is not None and wp is not None:
        ET.SubElement(act, "position", name="act_positioner", joint="positioner", kp="20", kv="1.0",
                      forcerange=f"-{servo['force']} {servo['force']}", ctrlrange="-7 7")

    sens = ET.SubElement(root, "sensor")
    for jn in ALL_JOINTS:
        ET.SubElement(sens, "jointpos", name=f"pos_{jn}", joint=jn)

    kf = ET.SubElement(root, "keyframe")
    extra = [0.0] if (positioner is not None and wp is not None) else []
    ET.SubElement(kf, "key", name="home", qpos=" ".join(f"{v}" for v in HOME_Q + extra),
                  ctrl=" ".join(f"{v}" for v in HOME_Q + extra))
    return ET.tostring(root, encoding="unicode")


# 홈(대기) 자세: 팁 ≈ (0.24, 0, 0.16) m, 토치 전방-하향. 8만 샘플 탐색으로 선정(WORKLOG E3).
HOME_Q = [0.0, 0.0, 0.8, -1.0, 0.0, 0.0, 0.0]


def robot_mount() -> dict:
    """로봇 받침대(E68): config/robot_mount.json {"base_raise_m": 0.06}. 없으면 0(테이블에 바로)."""
    p = os.path.join(ROOT, "config", "robot_mount.json")
    try:
        return {"base_raise_m": float(json.load(open(p)).get("base_raise_m", 0.0))} if os.path.exists(p) else {"base_raise_m": 0.0}
    except Exception:
        return {"base_raise_m": 0.0}


def build_model(wp: Workpiece | None = None, servo: dict | None = None, save: bool = True, markers: bool = False,
                tool_marker: bool = False, tool: dict | None = None, positioner=None, wristcam=True, base_raise: float | None = None):
    if base_raise is None:
        from .pac_board import is_pac, robot_raise
        base_raise = robot_raise() if is_pac(wp) else robot_mount()["base_raise_m"]
    xml = build_scene_xml(wp, servo, markers=markers, tool_marker=tool_marker, tool=tool, positioner=positioner,
                          wristcam=wristcam, base_raise=base_raise)
    if save:
        os.makedirs(BUILD_DIR, exist_ok=True)
        with open(os.path.join(BUILD_DIR, "scene.xml"), "w", encoding="utf-8") as f:
            f.write(xml)
    return mujoco.MjModel.from_xml_string(xml)


if __name__ == "__main__":
    wp = make_workpiece("fillet")
    m = build_model(wp)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    print("nq", m.nq, "nu", m.nu, "ngeom", m.ngeom)
    print("tip", d.site("torch_tip").xpos, "axis", d.site("torch_tip").xmat.reshape(3, 3)[:, 0])
    print(json.dumps(wp.to_json(), ensure_ascii=False)[:300])
