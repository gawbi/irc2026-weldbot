"""손목 카메라 마운트 변형 생성: 공식 SO-101 Hex-Nut 마운트(TheRobotStudio, Apache-2.0)의 그리퍼 쪽(M3 구멍 2개, 8.1 mm)은
그대로 두고, 카메라 판의 M2 나사 구멍만 실제 카메라 기판에 맞게 다시 뚫는다.
공식 파일: 32×32 기판용 M2 자가태핑 구멍 Ø2.0 × 4, 27 × 27 mm 정사각(판 35 mm 폭·약 4 mm 두께, 렌즈 구멍 Ø21).
  python scripts/make_wrist_cam_mount.py --pitch 28              # 28 × 28 mm 기판
  python scripts/make_wrist_cam_mount.py --pitch-x 28 --pitch-y 25 --pilot 1.8
결과: hardware/wrist_cam_mount/wrist_cam_mount_p<pitch>.stl (공식 파일과 같은 좌표계 → config 의 배치 그대로 사용)
"""
import argparse, os, sys
import numpy as np
import trimesh
import manifold3d as mf
from scipy.spatial.transform import Rotation as Rot

HW = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "hardware", "wrist_cam_mount")
SRC = os.path.join(HW, "wrist_camera_mount_so101_v1.stl")
# 공식 시뮬 XML 의 마운트 → 카메라 기판 변환(카메라 +z = 시선, 기판 면 z=0, 판은 z 0~4 mm)
Q_CAM = [0.37978693649389456, -0.5964584309361936, -0.37978833153177, -0.596456240026065]   # w x y z
T_CAM_MM = np.array([-0.04941, -0.03813, 0.0175]) * 1000
OLD = [(13.5, 13.5), (-13.5, 13.5), (-13.5, -13.5), (13.5, -13.5)]
PLATE_HALF = 17.5            # 판 반폭(mm)
PLATE_T = 4.0                # 판 두께(mm, 단면 측정)


def to_manifold(m):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def to_trimesh(man):
    g = man.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(g.vert_properties)[:, :3], faces=np.asarray(g.tri_verts))


def cyl_cam(x, y, d, z0, z1):
    """카메라 좌표 (x, y)에서 z0~z1 원기둥 → 마운트 STL 좌표."""
    R = Rot.from_quat([Q_CAM[1], Q_CAM[2], Q_CAM[3], Q_CAM[0]]).as_matrix()
    c = mf.Manifold.cylinder(z1 - z0, d / 2, d / 2, 48).translate((x, y, z0))
    M = np.c_[R, T_CAM_MM]
    return c.transform(M.tolist())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pitch", type=float, help="정사각 구멍 간격(mm)")
    ap.add_argument("--pitch-x", type=float); ap.add_argument("--pitch-y", type=float)
    ap.add_argument("--pilot", type=float, default=2.0, help="구멍 지름: M2 자가태핑 1.8~2.0, M2 관통 2.3~2.4")
    ap.add_argument("--out")
    a = ap.parse_args()
    px = a.pitch_x or a.pitch or 27.0; py = a.pitch_y or a.pitch or 27.0
    edge = PLATE_HALF - max(px, py) / 2 - a.pilot / 2
    if edge < 1.2:
        sys.exit(f"구멍 가장자리 살이 {edge:.1f} mm — 판(35 mm 폭)에 비해 간격이 너무 큼(38×38 기판은 ANHOYA 마운트 참고)")
    src = trimesh.load(SRC)
    man = to_manifold(src)
    plug = None
    for x, y in OLD:                                     # 기존 구멍 메우기(판 두께만큼)
        c = cyl_cam(x, y, 2.6, 0.0, PLATE_T)
        plug = c if plug is None else plug + c
    man = man + plug
    for sx in (-1, 1):
        for sy in (-1, 1):
            man = man - cyl_cam(sx * px / 2, sy * py / 2, a.pilot, -1.0, PLATE_T + 1.0)
    out = to_trimesh(man)
    tag = f"{px:g}" if px == py else f"{px:g}x{py:g}"
    path = a.out or os.path.join(HW, f"wrist_cam_mount_p{tag}.stl")
    out.export(path)
    # 검증: 판 단면에서 구멍 다시 측정
    R = Rot.from_quat([Q_CAM[1], Q_CAM[2], Q_CAM[3], Q_CAM[0]]).as_matrix()
    s = out.section(plane_origin=T_CAM_MM + R @ [0, 0, 2.0], plane_normal=R[:, 2])
    p2, T = s.to_2D()
    holes = []
    for poly in p2.polygons_full:
        for ring in poly.interiors:
            xy = np.array(ring.coords); c = xy.mean(0); d = 2 * np.mean(np.linalg.norm(xy - c, axis=1))
            if d < 10:
                holes.append((round(d, 2), np.round(R.T @ ((T @ np.r_[c, 0, 1])[:3] - T_CAM_MM), 2)[:2].tolist()))
    print(f"{path}\n  watertight={out.is_watertight}  부피 {out.volume/1000:.1f} cm³ (원본 {src.volume/1000:.1f})  구멍 가장자리 살 {edge:.1f} mm")
    print("  카메라 판 구멍(Ø, 카메라 좌표 mm):", sorted(holes, key=lambda h: (h[1][0], h[1][1])))


if __name__ == "__main__":
    main()
