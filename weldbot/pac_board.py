"""PAC 2026 시연 지그(로보시지 타공판 + 로봇 받침) 환경 + 타공판 구멍에 핀으로 고정하는 네모 블록 공작물.

출처: github donghee-ai/pac2026 의 지그 STL(assets/jig: pegboard·stand·stand_conn, SolidWorks → pac 좌표 변환본)을
assets/pac_board/ 로 복사. pac 좌표(mm) = 원점 타공판 밑면 가운데, +Y = 세로 벽 쪽(로봇에서 먼 쪽), Z 위.
조립(pac2026 weld/sim.py 와 같음): 로봇은 받침(높이 72.6 mm) 윗면, 받침은 연결부로 타공판 앞 가장자리 가운데에 체결.
IRC 좌표(로봇 정면 +x)로는 Rz(-90°) + 평행이동(받침 윗면 가운데 = 로봇 밑면 가운데).

타공판 구멍(STL 측정): Ø3.5, x 22.7 mm × 12열(-124.9 …), y 25.0 mm × 11행(-126.7 …), y = 23.3 행 없음(판 커넥터 Ø7 줄).
블록: 구멍 칸 단위(nx·22.7 × ny·25.0 mm, 이웃과 0.2 mm 틈), 밑면 Ø3.0 핀(대각 구멍 2개 — 시뮬 상자에는 생략,
출력용 STL 은 pac2026/sim7/blocks.py). 모따기 없는 네모 블록 → 맞대기 이음매는 틈 0.2 mm 의 머리카락 선.
상단 카메라: SO-ARM 공식 권장 Innomaker U20CAM-1080P(가로 103°), 타공판 가운데 위 0.45 m(pac2026/sim7 평가: 지그 전체·
용접선 100 % 보임(팔 비킨 자세), 팔과 117 mm 이상).
"""
from __future__ import annotations

import math
import os
from functools import lru_cache

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ASSET = os.path.join(ROOT, "assets", "pac_board")

BOARD_T = 14.3                         # mm 타공판 두께
STAND_H = 72.6                         # mm 받침 높이(로봇 놓는 면)
STAND_TOP_Y = -(23.16 + 118.16) / 2 - 173.49     # mm 받침 윗면 가운데 pac Y
PX, PY, X0, Y0 = 22.7, 25.0, -124.9, -126.7
NCOL, NROW, MISSING_ROWS = 12, 11, {6}
GAP = 0.2                              # mm 블록 사이 틈
CAM_H = 0.45                           # m 타공판 윗면 → 상단 카메라 렌즈
CAM_HFOV = 103.0                       # deg (Innomaker U20CAM-1080P)
CAM_VFOV = math.degrees(2 * math.atan(math.tan(math.radians(CAM_HFOV / 2)) * 9 / 16))   # 16:9 세로 화각 ≈ 70.9°
KINDS = ("blocks_butt", "blocks_step", "block_base")
BLOCK_RGBA = [[0.62, 0.64, 0.68, 1], [0.50, 0.53, 0.58, 1]]


def is_pac(wp) -> bool:
    return wp is not None and str(getattr(wp, "name", "")).startswith(("blocks", "block_", "t_plate_pac", "corner3_pac"))


@lru_cache(maxsize=1)
def robot_footprint():
    """로봇 base_link 메시(받침 없이 원점)의 월드 bbox → ((cx, cy) m, 밑면 z m)."""
    import mujoco
    from .scene import build_scene_xml
    m = mujoco.MjModel.from_xml_string(build_scene_xml(None, wristcam=False, base_raise=0.0))
    d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    bid = m.body("base_link").id
    P = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == bid and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            mid = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            P.append(d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)
    P = np.concatenate(P); lo, hi = P.min(0), P.max(0)
    return (float((lo[0] + hi[0]) / 2), float((lo[1] + hi[1]) / 2)), float(lo[2])


def robot_raise() -> float:
    """로봇 밑면을 받침 윗면(72.6 mm)에 올리는 base_raise(m)."""
    return STAND_H / 1000 - robot_footprint()[1]


def jig_t() -> np.ndarray:
    """pac → IRC 평행이동(m). 회전은 Rz(-90°): (x, y) → (y, -x)."""
    (cx, cy), _ = robot_footprint()
    return np.array([cx - STAND_TOP_Y / 1000, cy, 0.0])


def to_irc(p_mm) -> np.ndarray:
    p = np.asarray(p_mm, float) / 1000
    return np.array([p[1], -p[0], p[2]]) + jig_t()


def to_pac(p_m) -> np.ndarray:
    q = np.asarray(p_m, float) - jig_t()
    return np.array([-q[1], q[0], q[2]]) * 1000


def board_center() -> np.ndarray:
    return to_irc([0, 0, BOARD_T])


@lru_cache(maxsize=None)
def _bbox(name, zmin=None):
    import trimesh
    V = trimesh.load(os.path.join(ASSET, f"{name}.stl"), force="mesh").vertices
    if zmin is not None:
        V = V[V[:, 2] > zmin]
    return V.min(0), V.max(0)


def _box_irc(lo, hi):
    """pac bbox(mm) → IRC 상자 (중심 m, 반크기 m)."""
    c = to_irc((np.asarray(lo) + hi) / 2); h = (np.asarray(hi) - lo) / 2000
    return c, np.array([h[1], h[0], h[2]])


def add_to_xml(root, ET):
    """build_scene_xml 에서 호출: 지그 메시(보기) + 충돌 상자(타공판 판·세로 벽·받침·연결부) + 상단 카메라 교체."""
    asset, world = root.find("asset"), root.find("worldbody")
    t = jig_t()
    jig = ET.SubElement(world, "body", name="pac_jig", pos=" ".join(f"{v:.5f}" for v in t), quat="0.7071068 0 0 -0.7071068")
    from weldbot.sim_surfaces import surfaces
    black=" ".join(map(str,surfaces()['pegboard']['rgba']))
    for name, rgba in (("pegboard", black), ("stand", "0.62 0.45 0.85 1"), ("stand_conn", "0.1 0.1 0.11 1")):
        ET.SubElement(asset, "mesh", name=f"pac_{name}", file=os.path.join(ASSET, f"{name}.stl"), scale="0.001 0.001 0.001")
        ET.SubElement(jig, "geom", name=f"pac_{name}", type="mesh", mesh=f"pac_{name}", rgba=rgba,
                      contype="0", conaffinity="0", group="1")
    # 충돌: 메시 볼록 껍질은 L자(판+벽) 사이를 메워 버리므로 상자로 근사(보이지 않음, group 3)
    blo, bhi = _bbox("pegboard"); wlo, whi = _bbox("pegboard", zmin=BOARD_T + 5)
    boxes = {"pac_col_board": (np.r_[blo[:2], 0.0], np.r_[bhi[:2], BOARD_T]), "pac_col_wall": (wlo, whi),
             "pac_col_stand": _bbox("stand"), "pac_col_conn": _bbox("stand_conn")}
    for name, (lo, hi) in boxes.items():
        c, h = _box_irc(lo, hi)
        ET.SubElement(world, "geom", name=name, type="box", pos=" ".join(f"{v:.5f}" for v in c),
                      size=" ".join(f"{v:.5f}" for v in h), rgba="0 0 0 0", contype="1", conaffinity="1", group="3")
    for cam in world.findall("camera"):
        if cam.get("name") == "top_cam":                    # 상단 카메라 → Innomaker, 타공판 가운데 위
            p = board_center() + [0, 0, CAM_H]
            cam.set("pos", " ".join(f"{v:.4f}" for v in p)); cam.set("fovy", f"{CAM_VFOV:.2f}")
        if cam.get("name") == "oblique_cam":                # 시연 구성은 상단·손목 카메라 2개뿐(10-26 사용자) → 보조 카메라 없음
            world.remove(cam)
    # 상단 카메라 본체(32×32 UVC 모듈 STL, m 단위, STL +z = 시선): 시선이 아래(-z)가 되게 x축 180°, 원점은 렌즈 앞면 뒤 27 mm
    lens = board_center() + [0, 0, CAM_H]
    ET.SubElement(asset, "mesh", name="pac_topcam_mesh", file=os.path.join(ROOT, "hardware", "wrist_cam_mount", "wrist_camera_so101_v1.stl"))
    tb = ET.SubElement(world, "body", name="pac_topcam", pos=" ".join(f"{v:.5f}" for v in lens + [0, 0, 0.027]), quat="0 1 0 0")
    ET.SubElement(tb, "geom", name="pac_topcam_body", type="mesh", mesh="pac_topcam_mesh", rgba="0.12 0.12 0.15 1",
                  contype="0", conaffinity="0", group="1")


def hole_xy(col, row):
    return np.array([X0 + PX * col, Y0 + PY * row])


def _footprint(col, row, nx, ny):
    lo = hole_xy(col, row) - [PX / 2, PY / 2]; hi = hole_xy(col + nx - 1, row + ny - 1) + [PX / 2, PY / 2]
    return lo + GAP / 2, hi - GAP / 2


def _has_hole(col, row, nx, ny):
    return any(r not in MISSING_ROWS for r in range(row, row + ny)) and 0 <= col and col + nx <= NCOL and 0 <= row and row + ny <= NROW


def make_blocks(kind="blocks_butt", x0=0.25, y0=0.0, yaw_deg=0.0):
    """블록 2개(타공판 구멍에 핀 고정). (x0, y0) = 원하는 이음매 가운데(IRC m) → 가장 가까운 구멍 격자 배치로 맞춤.
    yaw 0 = 이음매가 로봇 앞을 가로지름(IRC y 방향), 90 = 로봇에서 바깥으로(IRC x 방향). 그 사이 각도는 가까운 쪽으로.
    blocks_butt: 같은 높이 25 mm → 윗면 맞대기(틈 0.2 mm). blocks_step: 15/35 mm → 낮은 윗면과 높은 옆면 필릿(낮은 블록이 로봇 쪽)."""
    from .scene import Box, Seam, Workpiece
    radial = (abs(((yaw_deg + 90) % 180) - 90) > 45)
    tgt = to_pac([x0, y0, 0.0])[:2]
    best = None
    if not radial:                                          # 가로지름: pac Y 로 쌓기(가까운 A 행 r..r+1, 먼 B 행 r+2..r+3), 3칸 폭
        nx, ny = 3, 2
        for r in range(0, NROW - 2 * ny + 1):
            for c in range(0, NCOL - nx + 1):
                if not (_has_hole(c, r, nx, ny) and _has_hole(c, r + ny, nx, ny)):
                    continue
                s = np.array([X0 + PX * (c + 1), Y0 + PY * (r + ny - 0.5)])
                if best is None or np.linalg.norm(s - tgt) < best[0]:
                    best = (np.linalg.norm(s - tgt), [(c, r, nx, ny), (c, r + ny, nx, ny)])
    else:                                                   # 바깥 방향: pac X 로 나란히(2칸 폭 × 3칸 길이)
        nx, ny = 2, 3
        for r in range(0, NROW - ny + 1):
            for c in range(0, NCOL - 2 * nx + 1):
                if not (_has_hole(c, r, nx, ny) and _has_hole(c + nx, r, nx, ny)):
                    continue
                s = np.array([X0 + PX * (c + nx - 0.5), Y0 + PY * (r + 1)])
                if best is None or np.linalg.norm(s - tgt) < best[0]:
                    best = (np.linalg.norm(s - tgt), [(c, r, nx, ny), (c + nx, r, nx, ny)])
    cells = best[1]
    heights = [25.0, 25.0] if kind == "blocks_butt" else [15.0, 35.0]
    boxes, fps = [], []
    for k, ((c, r, bx, by), h) in enumerate(zip(cells, heights)):
        lo, hi = _footprint(c, r, bx, by); fps.append((lo, hi))
        cen, half = _box_irc(np.r_[lo, BOARD_T], np.r_[hi, BOARD_T + h])
        boxes.append(Box(f"block_{'ab'[k]}", cen.round(5).tolist(), half.round(5).tolist(), BLOCK_RGBA[k]))
    (la, ha), (lb, hb) = fps
    if not radial:
        yc = (ha[1] + lb[1]) / 2; xa, xb = max(la[0], lb[0]), min(ha[0], hb[0])
        p0, p1 = [xa, yc], [xb, yc]; toward_a = np.array([0, -1.0, 0])        # pac: A 쪽 = -Y
    else:
        xc = (ha[0] + lb[0]) / 2; ya, yb = max(la[1], lb[1]), min(ha[1], hb[1])
        p0, p1 = [xc, ya], [xc, yb]; toward_a = np.array([-1.0, 0, 0])
    ztop = BOARD_T + min(heights)
    P = [to_irc([*p0, ztop]), to_irc([*p1, ztop])]       # 진행 방향은 계획기가 정함(reverse)
    n_a = np.array([toward_a[1], -toward_a[0], 0.0])       # pac 방향 → IRC 방향(회전만)
    if kind == "blocks_butt":
        seams = [Seam("S1", "butt", [p.round(5).tolist() for p in P], [0, 0, 1], [0, 0, 1],
                      note="블록 맞대기(타공판 구멍 핀 고정, 높이 25 mm, 틈 0.2 mm)")]
        title = "블록 맞대기 - 타공판 고정 블록 2개"
    else:                                                   # 낮은 블록 = A, 높은 블록 옆면 바깥 법선 = A 쪽
        seams = [Seam("S1", "fillet", [p.round(5).tolist() for p in P], [0, 0, 1], n_a.round(6).tolist(),
                      note="블록 단차 필릿(낮은 15 mm 윗면 + 높은 35 mm 옆면)")]
        title = "블록 단차 필릿 - 타공판 고정 블록 2개"
    wp = Workpiece(kind, title, boxes, [], seams)
    wp.cells = cells                                       # 구멍 격자 배치(출력·실물 배치 안내용)
    return wp


def vision_geometry(wp) -> dict:
    """상단 카메라 용접선 역투영에 쓸 지그 규격 높이(vision.detect_seams 인자). 블록 높이는 공작물 정의에서."""
    tops = sorted(b.center[2] + b.half[2] for b in wp.boxes)
    z0 = BOARD_T / 1000
    lo, hi = _bbox("pegboard"); wlo, _ = _bbox("pegboard", zmin=BOARD_T + 5)
    roi = [to_irc([x, y, 0])[:2].round(4).tolist() for x, y in ((lo[0] + 3, lo[1] + 3), (hi[0] - 3, lo[1] + 3),
                                                                 (hi[0] - 3, wlo[1] - 3), (lo[0] + 3, wlo[1] - 3))]
    g = dict(z_base=z0, plate_t=tops[0] - z0, roi_xy=roi)       # 관심 영역 = 타공판 윗면(세로 벽 앞까지)
    if wp.name in ("blocks_step", "t_plate_pac", "corner3_pac"):
        return dict(g, web_height=tops[-1] - tops[0], type_hint="fillet")
    return dict(g, type_hint="butt")


# ---------------------------------------------------------------- 블록 1개 밑동 필릿(어디에 옮겨 꽂아도) ----
BLOCK_NX, BLOCK_NY, BLOCK_H = 3, 2, 25.0          # 칸 수(68.1 × 50 mm), 높이 mm
FACES = ("front", "left", "right", "back")          # front = 로봇 쪽 면(pac -Y), back = 세로 벽 쪽


def block_candidates(nx=BLOCK_NX, ny=BLOCK_NY):
    """핀으로 꽂을 수 있는 모든 배치 [(col, row, nx, ny)] — 방향 2가지(가로 nx×ny, 세로 ny×nx)."""
    out = []
    for a, b in ((nx, ny), (ny, nx)) if nx != ny else ((nx, ny),):
        for r in range(NROW - b + 1):
            for c in range(NCOL - a + 1):
                if _has_hole(c, r, a, b):
                    out.append((c, r, a, b))
    return out


def _cell_of(x0, y0, yaw_deg, nx, ny):
    a, b = (ny, nx) if abs(((yaw_deg + 90) % 180) - 90) > 45 else (nx, ny)
    tgt = to_pac([x0, y0, 0.0])[:2]
    best = min(((c, r, aa, bb) for c, r, aa, bb in block_candidates(nx, ny) if (aa, bb) == (a, b)),
               key=lambda k: np.linalg.norm((hole_xy(k[0], k[1]) + hole_xy(k[0] + k[2] - 1, k[1] + k[3] - 1)) / 2 - tgt))
    return best


def block_workpiece(cell, h=BLOCK_H, face="front", kind="block_base"):
    """구멍 격자 배치 cell=(col,row,nx,ny) 의 블록 1개 + 밑동 필릿(블록 옆면 ↔ 타공판 윗면) 이음매."""
    from .scene import Box, Seam, Workpiece
    c, r, a, b = cell
    lo, hi = _footprint(c, r, a, b)
    cen, half = _box_irc(np.r_[lo, BOARD_T], np.r_[hi, BOARD_T + h])
    z = BOARD_T
    edge = {"front": ([lo[0], lo[1]], [hi[0], lo[1]], (0, -1)), "back": ([lo[0], hi[1]], [hi[0], hi[1]], (0, 1)),
            "left": ([lo[0], lo[1]], [lo[0], hi[1]], (-1, 0)), "right": ([hi[0], lo[1]], [hi[0], hi[1]], (1, 0))}[face]
    p0, p1, n = edge
    P = [to_irc([*p0, z]).round(5).tolist(), to_irc([*p1, z]).round(5).tolist()]
    nb = [n[1], -n[0], 0.0]                                 # pac 방향 → IRC 방향(회전만): 블록 옆면 바깥 법선
    seam = Seam("S1", "fillet", P, [0, 0, 1], nb, note=f"블록 밑동 필릿({face} 면 ↔ 타공판), 블록 {a}×{b}칸 h{h:.0f}")
    wp = Workpiece(kind, f"블록 밑동 필릿 - 타공판 구멍 ({c},{r}) {a}×{b}칸", [Box("block", cen.round(5).tolist(), half.round(5).tolist(), BLOCK_RGBA[0])], [], [seam])
    wp.cells = [cell]; wp.face = face; wp.block_h = h
    return wp


def make_block_base(x0=0.25, y0=0.0, yaw_deg=0.0, face="front"):
    """(x0, y0) = 원하는 블록 가운데(IRC m) → 가장 가까운 구멍 격자 배치. yaw 0 = 긴 변이 로봇 앞 가로, 90 = 세로."""
    return block_workpiece(_cell_of(x0, y0, yaw_deg, BLOCK_NX, BLOCK_NY), face=face)


def _cell_corners_irc(cell, h):
    lo, hi = _footprint(*cell)
    return np.array([to_irc([x, y, z]) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (BOARD_T, BOARD_T + h)])


def locate_block(img_rgb, K, R, t, h=BLOCK_H, nx=BLOCK_NX, ny=BLOCK_NY, robot_mask=None):
    """상단 카메라 영상 → 블록이 꽂힌 구멍 격자 배치. 모든 후보 배치의 '보일 윤곽'(블록 8 꼭짓점 투영의 볼록 껍질)과
    영상의 밝은 덩어리(타공판 윗면 ROI 안, 판보다 밝은 부분)를 IoU 로 비교해 최댓값을 고른다(원근으로 보이는 옆면까지 모델이 포함).
    반환: dict(cell, iou, second_iou, blob_px) — iou 가 낮거나 1·2위 차이가 작으면 신뢰 낮음."""
    import cv2
    H, W = img_rgb.shape[:2]
    Kc, Rc, tc = np.asarray(K, float), np.asarray(R, float), np.asarray(t, float)

    def proj(P):
        pc = (np.asarray(P) - tc) @ Rc; z = -pc[:, 2]
        return np.stack([Kc[0, 2] + Kc[0, 0] * pc[:, 0] / z, Kc[1, 2] - Kc[1, 1] * pc[:, 1] / z], 1)

    blo, bhi = _bbox("pegboard"); wlo, _ = _bbox("pegboard", zmin=BOARD_T + 5)
    roi_w = [to_irc([x, y, BOARD_T]) for x, y in ((blo[0] + 3, blo[1] + 3), (bhi[0] - 3, blo[1] + 3), (bhi[0] - 3, wlo[1] - 3), (blo[0] + 3, wlo[1] - 3))]
    roi = np.zeros((H, W), np.uint8); cv2.fillPoly(roi, [np.round(proj(roi_w)).astype(np.int32)], 1)
    if robot_mask is not None:
        roi[robot_mask > 0] = 0
    g = cv2.GaussianBlur(cv2.cvtColor(img_rgb, cv2.COLOR_RGB2GRAY), (5, 5), 0)
    vals = g[roi > 0]
    if vals.size < 100:
        return {"ok": False, "error": "타공판 영역이 보이지 않음"}
    thr, _ = cv2.threshold(vals.reshape(-1, 1).astype(np.uint8), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    board_lvl = float(np.median(vals))
    m = ((g > max(thr, board_lvl + 12)) & (roi > 0)).astype(np.uint8)       # 판(어두움)보다 확실히 밝은 곳
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    if n <= 1:
        return {"ok": False, "error": "블록(밝은 덩어리)을 찾지 못함", "board_level": board_lvl}
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA])); blob = (lab == k)
    scores = []
    for cell in block_candidates(nx, ny):
        uv = proj(_cell_corners_irc(cell, h))
        poly = np.zeros((H, W), np.uint8); cv2.fillConvexPoly(poly, np.round(cv2.convexHull(uv.astype(np.float32))[:, 0]).astype(np.int32), 1)
        pb = poly > 0
        inter = float((pb & blob).sum()); uni = float((pb | blob).sum())
        scores.append((inter / max(uni, 1), cell))
    scores.sort(key=lambda s: -s[0])
    return {"ok": True, "cell": scores[0][1], "iou": round(scores[0][0], 3), "second_iou": round(scores[1][0], 3),
            "blob_px": int(blob.sum()), "board_level": round(board_lvl, 1), "threshold": float(thr)}
