"""SO-ARM101 7축 + 최종 엔드이펙터(01_body·02_jaw·03_bracket_v6) + 레이저를 STL로 조립해 캡처한다.

색: 로봇 프린트 부품 보라, 서보(STS3215 ×7)·레이저 검정, 엔드이펙터 핫핑크.
조립 좌표(gripper_link 기준, 명목값 — 실측 아님):
  - 01_body: A′ 베이스(hardware/laser_tool/base_link.stl, 카메라 체결면 유지형)에 ICP 정합(중앙 오차 0.9 mm),
    회전은 90° 단위로 고정. 본체 안에 그리퍼 서보(ID 7)가 URDF 원래 자리에 들어간다.
  - 02_jaw: 서보 축(URDF gripper 관절 축) 위. 혼 쪽 팔의 4구멍(10×10) 중심 = 서보 축.
  - 03_bracket_v6: 4구멍 줄(간격 12·12·11 mm)이 본체 앞 레일 4구멍과 같은 간격 → 레일 +z 면에 볼트 고정.
    이 자세에서 조와 브래킷 STL의 회전이 같아져(같은 CAD 좌표에서 나온 부품) 조 각도도 이 값으로 둔다.
  - 손목 카메라: config/wrist_camera.json 마운트를 +z로 1.9 mm 올림(새 본체 윗면 높이).
  - 레이저: 브래킷 클램프(보어 Ø14) 축, Ø13 × 90 mm(config/laser_tool_assembly.json 명목값), 앞끝이 클램프 밖 5 mm.

사용: .venv/bin/python scripts/render_ee_assembly.py [--out ppt/ppt_final/3d_assembly] [--size 1600]
"""
import argparse
import os
import xml.etree.ElementTree as ET

os.environ.setdefault("MUJOCO_GL", "egl")
import json

import mujoco
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation as Rot

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = os.path.join(ROOT, "ros2_ws/src/soarm101_7dof_description")
URDF = os.path.join(PKG, "urdf/soarm101_7dof.urdf")
EE = os.path.join(ROOT, "hardware/end_effector")
CAM = os.path.join(ROOT, "hardware/wrist_cam_mount")

PURPLE = (0.36, 0.10, 0.78, 1)
BLACK = (0.045, 0.045, 0.05, 1)
HOT_PINK = (1.0, 0.13, 0.55, 1)
LASER = (0.02, 0.02, 0.02, 1)

# gripper_link 기준 변환(4×4, m)
T_BODY = np.array([[0, 0, 1, 0.023153], [-1, 0, 0, 0.002604], [0, -1, 0, -0.002074], [0, 0, 0, 1]], float)
_R = np.array([[0.588764, 0, 0.808305], [-0.808305, 0, 0.588764], [0, -1, 0]])
T_BRACKET = np.eye(4); T_BRACKET[:3, :3] = _R; T_BRACKET[:3, 3] = [0.058673, -0.003421, 0.027426]
JAW_PIVOT_MM = np.array([-22.25, 0.0, 7.15])          # 조 STL 안의 혼 4구멍 중심
SERVO_AXIS = np.array([0.0233749924, -0.0202, -0.0006])  # 서보 출력축 위의 조 중앙면(혼에 1.5 mm 묻히던 것 보정)
CAM_DZ = 0.0019  # 새 본체 윗면(+z)이 예전 wrist_roll_follower 모터 끝면보다 1.9 mm 높다 → 손목 카메라 마운트를 그만큼 올림
CLAMP_AXIS = (np.array([0.0709, -0.0203, 0.0282]), np.array([0.0984, -0.0002, 0.0282]))


def jaw_T(extra_deg: float = 0.0) -> np.ndarray:
    """조 변환. extra_deg 만큼 서보 축(gripper z)으로 더 돌린다(0 = CAD 자세)."""
    R = Rot.from_euler("z", np.radians(extra_deg)).as_matrix() @ _R
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = SERVO_AXIS - R @ (JAW_PIVOT_MM * 1e-3)
    return T


def _pq(T):
    q = Rot.from_matrix(T[:3, :3]).as_quat()
    return " ".join(f"{v:.6f}" for v in T[:3, 3]), f"{q[3]:.6f} {q[0]:.6f} {q[1]:.6f} {q[2]:.6f}"


def robot_mjcf() -> ET.Element:
    urdf = ET.parse(URDF).getroot()
    for link in urdf.iter("link"):
        for tag in ("visual", "collision"):
            for v in list(link.findall(tag)):
                mesh = v.find("geometry/mesh")
                fn = mesh.get("filename") if mesh is not None else ""
                # 기본 그리퍼 몸체·움직이는 조는 새 엔드이펙터로 바뀌었으므로 뺀다(서보 STS3215-7은 유지)
                if tag == "collision" or fn.endswith(("wrist_roll_follower_so101.stl", "moving_jaw_so101.stl")):
                    link.remove(v)
                elif mesh is not None:
                    mesh.set("filename", fn.replace("package://soarm101_7dof_description/meshes/", ""))
    mj = ET.SubElement(urdf, "mujoco")
    ET.SubElement(mj, "compiler", meshdir=os.path.join(PKG, "meshes"), discardvisual="false",
                  balanceinertia="true", fusestatic="false", strippath="false")
    m = mujoco.MjModel.from_xml_string(ET.tostring(urdf, encoding="unicode"))
    p = os.path.join(ROOT, "build", f"_ee_asm_{os.getpid()}.xml")
    os.makedirs(os.path.dirname(p), exist_ok=True)
    mujoco.mj_saveLastXML(p, m)
    try:
        return ET.parse(p).getroot()
    finally:
        os.remove(p)


def build_xml(size: int, jaw_deg: float, bg=(0.93, 0.95, 0.98)) -> str:
    root = robot_mjcf()
    root.find("compiler").set("meshdir", os.path.join(PKG, "meshes"))
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth=str(size), offheight=str(size))
    ET.SubElement(vis, "quality", shadowsize="8192", offsamples="8")
    ET.SubElement(vis, "headlight", ambient="0.42 0.42 0.44", diffuse="0.45 0.45 0.45", specular="0.08 0.08 0.08")
    ET.SubElement(vis, "map", znear="0.002", haze="0")
    ET.SubElement(vis, "rgba", haze=f"{bg[0]} {bg[1]} {bg[2]} 1")
    asset = root.find("asset")
    c = " ".join(map(str, bg))
    ET.SubElement(asset, "texture", name="sky", type="skybox", builtin="flat", rgb1=c, rgb2=c, width="32", height="32")
    for name, rgba, spec, shin in (("m_purple", PURPLE, 0.25, 0.35), ("m_motor", BLACK, 0.45, 0.6),
                                   ("m_pink", HOT_PINK, 0.3, 0.4), ("m_laser", LASER, 0.6, 0.8),
                                   ("m_cam", (0.08, 0.08, 0.09, 1), 0.4, 0.5)):
        ET.SubElement(asset, "material", name=name, rgba=" ".join(map(str, rgba)), specular=str(spec), shininess=str(shin))
    for nm, f, s in (("ee_body", os.path.join(EE, "01_body_print.stl"), 0.001),
                     ("ee_jaw", os.path.join(EE, "02_jaw_print.stl"), 0.001),
                     ("ee_bracket", os.path.join(EE, "03_bracket_v6_print.stl"), 0.001)):
        ET.SubElement(asset, "mesh", name=nm, file=f, scale=f"{s} {s} {s}")
    wc = json.load(open(os.path.join(ROOT, "config/wrist_camera.json"), encoding="utf-8")).get("mount") or {}
    if wc.get("mount_stl"):
        ET.SubElement(asset, "mesh", name="cam_mount", file=os.path.join(CAM, wc["mount_stl"]), scale="0.001 0.001 0.001")
        ET.SubElement(asset, "mesh", name="cam_module", file=os.path.join(CAM, wc["camera_stl"]))

    # 원래 URDF 기하 색칠: 서보 메시 = 검정, 나머지 = 보라
    mesh_files = {m.get("name"): m.get("file", "") for m in asset.iter("mesh")}
    wb = root.find("worldbody")
    for g in wb.iter("geom"):
        if g.get("type") == "mesh":
            g.set("material", "m_motor" if "sts3215" in mesh_files.get(g.get("mesh"), "") else "m_purple")
        g.attrib.pop("rgba", None)
        g.set("contype", "0"); g.set("conaffinity", "0")

    grip = next(b for b in wb.iter("body") if b.get("name") == "gripper_link")
    for nm, T in (("ee_body", T_BODY), ("ee_bracket", T_BRACKET), ("ee_jaw", jaw_T(jaw_deg))):
        p, q = _pq(T)
        ET.SubElement(grip, "geom", name=nm, type="mesh", mesh=nm, pos=p, quat=q, material="m_pink",
                      contype="0", conaffinity="0", mass="0")
    a0, a1 = CLAMP_AXIS
    u = (a1 - a0) / np.linalg.norm(a1 - a0)
    front = (T_BRACKET @ np.array([0.02116, -0.0008, 0.0324, 1]))[:3]  # 클램프 보어 앞 턱(스토퍼)에 맞닿음
    back = front - 0.09 * u
    ET.SubElement(grip, "geom", name="laser", type="cylinder", size="0.0065",
                  fromto=" ".join(f"{v:.5f}" for v in np.r_[back, front]), material="m_laser",
                  contype="0", conaffinity="0", mass="0")
    ET.SubElement(grip, "geom", name="laser_lens", type="cylinder", size="0.004",
                  fromto=" ".join(f"{v:.5f}" for v in np.r_[front, front + 0.0008 * u]),
                  rgba="0.25 0.9 0.35 1", contype="0", conaffinity="0", mass="0")
    for nm, key, mesh, mat in (("cam_mount", "T_link_mount", "cam_mount", "m_purple"),
                               ("cam_module", "T_link_cam", "cam_module", "m_cam")):
        if key in wc:
            Tc = np.array(wc[key]); Tc[2, 3] += CAM_DZ
            p, q = _pq(Tc)
            ET.SubElement(grip, "geom", name=nm, type="mesh", mesh=mesh, pos=p, quat=q, material=mat,
                          contype="0", conaffinity="0", mass="0")
    # 조명: 위·앞 방향광 2개(그림자 1개)
    ET.SubElement(wb, "light", directional="true", castshadow="true", pos="0.3 -0.4 1.2", dir="-0.25 0.35 -1",
                  diffuse="0.55 0.55 0.55", specular="0.25 0.25 0.25")
    ET.SubElement(wb, "light", directional="true", castshadow="false", pos="-0.5 0.6 0.6", dir="0.5 -0.6 -0.5",
                  diffuse="0.25 0.25 0.27", specular="0.05 0.05 0.05")
    return ET.tostring(root, encoding="unicode")


POSES = {
    # 참고 사진처럼 앞·아래로 뻗은 자세(rad): pan, lift, elbow, wrist_flex, wrist_yaw, wrist_roll
    "reach": [0.0, -1.3, 1.6, -0.72, 0.0, -1.55],
    "home": [0.0, 0.0, 0.8, -1.0, 0.0, 0.0],
}


def bbox(m, d, bodies=None):
    lo = np.full(3, np.inf); hi = -lo
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        if bodies and m.body(m.geom_bodyid[g]).name not in bodies:
            continue
        mid = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        w = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        lo = np.minimum(lo, w.min(0)); hi = np.maximum(hi, w.max(0))
    return lo, hi


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "ppt/ppt_final/3d_assembly"))
    ap.add_argument("--size", type=int, default=1600)
    ap.add_argument("--pose", default="reach", choices=list(POSES))
    ap.add_argument("--jaw-deg", type=float, default=-20.0,
                    help="조를 CAD 자세에서 더 돌릴 각도(도). CAD 자세(0)는 브래킷과 1.9 mm 겹쳐서 간섭 없는 -20을 기본으로")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rs = min(2 * a.size, 3200)                     # 넓게 렌더한 뒤 물체 영역으로 잘라 정사각형으로 맞춘다
    xml = build_xml(rs, a.jaw_deg)
    open(os.path.join(a.out, "assembly.xml"), "w", encoding="utf-8").write(xml)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    q = POSES[a.pose]
    for i, jn in enumerate(["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll"]):
        d.qpos[m.jnt_qposadr[m.joint(jn).id]] = q[i]
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, rs, rs)
    lo, hi = bbox(m, d)
    elo, ehi = bbox(m, d, {"gripper_link", "jaw_link"})
    ee_geoms = {g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name in ("gripper_link", "jaw_link")}
    shots = [  # 이름, 중심, 거리 배율, 방위각, 고도각
        ("01_hero", (lo + hi) / 2, 1.6, 300, -18),
        ("02_side", (lo + hi) / 2, 1.6, 270, -3),
        ("03_front_left", (lo + hi) / 2, 1.6, 225, -20),
        ("04_back", (lo + hi) / 2, 1.6, 30, -22),
        ("05_top", (lo + hi) / 2, 1.6, 270, -88),
        ("06_ee_closeup_a", (elo + ehi) / 2, 1.5, 300, -20),
        ("07_ee_closeup_b", (elo + ehi) / 2, 1.5, 200, -10),
        ("08_ee_closeup_c", (elo + ehi) / 2, 1.5, 60, -40),
        ("09_ee_closeup_d", (elo + ehi) / 2, 1.5, 120, -15),
    ]
    span = np.linalg.norm(hi - lo); espan = np.linalg.norm(ehi - elo)
    for name, look, k, az, el in shots:
        cam = mujoco.MjvCamera()
        cam.lookat[:] = look
        cam.distance = k * (espan if "ee_" in name else span)
        cam.azimuth = az; cam.elevation = el
        r.update_scene(d, cam)
        r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = True
        r.scene.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = True
        img = r.render().copy()
        r.enable_segmentation_rendering(); r.update_scene(d, cam); seg = r.render()[..., 0]; r.disable_segmentation_rendering()
        mask = np.isin(seg, list(ee_geoms)) if "ee_" in name else seg >= 0
        ys, xs = np.nonzero(mask)
        cx, cy = (xs.min() + xs.max()) / 2, (ys.min() + ys.max()) / 2
        half = max(xs.max() - xs.min(), ys.max() - ys.min()) * (0.62 if "ee_" in name else 0.56)
        box = (int(cx - half), int(cy - half), int(cx + half), int(cy + half))
        bgc = tuple(int(c) for c in img[0, 0])
        canvas = Image.new("RGB", (box[2] - box[0], box[3] - box[1]), bgc)
        canvas.paste(Image.fromarray(img), (-box[0], -box[1]))
        canvas.resize((a.size, a.size), Image.LANCZOS).save(os.path.join(a.out, f"{name}.png"))
        print("saved", name)

if __name__ == "__main__":
    main()
