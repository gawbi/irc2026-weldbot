"""영상만으로 2D 용접선(필릿: 블록 밑동) 찾기 — CAD·카메라 보정·관절각 없이 픽셀만 쓴다.

VLA/ACT 학습용 '용접선 마스크' 입력과 손목 카메라 화면 표시에 쓰려는 것(10-27). 3D 용접선이 필요하면 vision.detect_seams
(상단·보정 카메라) 또는 wrist_locate(모델 정합)를 쓴다.

관찰(시뮬 상단·손목 카메라, block_pac):
  - 블록 = 채도 낮은 밝은 회색 덩어리. 타공판은 어둡고, 테이블은 갈색(채도 높음), 그리퍼는 밝지만 화면 아래 테두리에 붙어 있다.
  - 블록 윗면은 밝고 넓으며, 로봇 쪽 옆면은 그보다 어둡고 좁은 띠로 보인다(손목 카메라).
  - 용접선 = 로봇 쪽 옆면이 받침면과 만나는 선 = 옆면 띠에서 윗면과 '먼 쪽' 긴 변.
    옆면이 안 보이면(상단 카메라, 거의 수직) 블록 윤곽에서 로봇 쪽(robot_dir) 변.
"""
from __future__ import annotations

import cv2
import numpy as np


def _best_blob(m, min_area=150, max_aspect=3.0, min_solidity=0.85):
    """좌·우·아래 테두리에 닿지 않고(그리퍼·토치) 볼록하며 길쭉하지 않은(그리퍼 손가락) 가장 큰 연결 성분."""
    n, lab, st, _ = cv2.connectedComponentsWithStats(m, 8)
    h, w = m.shape
    best, best_a = None, 0
    for k in range(1, n):
        x, y, bw, bh, a = st[k]
        if a < min_area or y + bh >= h - 1 or x <= 0 or x + bw >= w - 1:
            continue
        comp = (lab == k).astype(np.uint8)
        cnt = max(cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0], key=cv2.contourArea)
        solidity = a / max(cv2.contourArea(cv2.convexHull(cnt)), 1)
        (_, _), (rw, rh), _ = cv2.minAreaRect(cnt)
        if solidity > min_solidity and max(rw, rh) <= max_aspect * max(min(rw, rh), 1) and a > best_a:
            best, best_a = comp, a
    return best


def _border_connected(m):
    """좌·우·아래 테두리에 닿는 연결 성분(그리퍼·토치 등 로봇 몸체 — 밝은 부분이 끊겨 보여도 어두운 부분으로 이어짐)."""
    n, lab, st, _ = cv2.connectedComponentsWithStats(m, 8)
    h, w = m.shape
    ids = [k for k in range(1, n) if st[k, 1] + st[k, 3] >= h - 1 or st[k, 0] <= 0 or st[k, 0] + st[k, 2] >= w - 1]
    return np.isin(lab, ids)


def segment_block(img_rgb: np.ndarray, s_max: int = 40, v_core: int = 110, v_body: int = 45):
    """블록 마스크. 1) 가장 밝은 면(코어: 채도 낮고 V > v_core, 로봇 몸체와 이어진 것 제외) 2) 코어 둘레 띠의
    어두운 쪽(20%) = 받침판 밝기 3) 판보다 밝은(판 + 코어와의 차 20%) 저채도 화소 중 코어와 이어진 성분 = 블록.
    고정 문턱으로는 손목(그늘 옆면 65~, 판 25~35)과 상단(판이 더 밝음)을 함께 못 맞춰서 영상마다 판 밝기에 맞춘다.
    로봇 몸체 = 낮은 문턱(v_body)에서 좌·우·아래 테두리와 이어진 덩어리(그리퍼 손가락의 밝은 면이 따로 떨어져 보여도)."""
    hsv = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2HSV)
    low_s = hsv[:, :, 1] < s_max
    v = hsv[:, :, 2]
    body = _border_connected((low_s & (v > v_body)).astype(np.uint8))
    core = _best_blob(cv2.morphologyEx((low_s & (v > v_core) & ~body).astype(np.uint8), cv2.MORPH_OPEN,
                                       np.ones((3, 3), np.uint8)))
    if core is None:
        return None
    r = int(max(8, 0.3 * np.sqrt(core.sum())))
    ring = cv2.dilate(core, np.ones((2 * r + 1, 2 * r + 1), np.uint8)) - core
    plate = float(np.percentile(v[ring > 0], 20))
    thr = plate + max(15.0, 0.2 * (float(v[core > 0].mean()) - plate))
    cand = cv2.morphologyEx((low_s & (v > thr)).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab = cv2.connectedComponents(cand | core, connectivity=8)
    ids = np.unique(lab[core > 0])
    block = np.isin(lab, ids[ids > 0]).astype(np.uint8)
    # 판이 국소적으로 밝아 이어진 경우 대비: 코어에서 너무 먼 화소(2r 밖)는 버린다
    return block & cv2.dilate(core, np.ones((4 * r + 1, 4 * r + 1), np.uint8))


def split_faces(gray, block, min_frac=0.06, merge_levels=12):
    """블록 안을 밝기 군집(최대 3면 — 평면이라 면마다 거의 한 값)으로 나눔 → [(마스크, 평균 밝기, 중심 uv)]."""
    vals = gray[block > 0].astype(np.float32).reshape(-1, 1)
    k = 3 if len(vals) >= 30 else 1
    _, lbl, cen = cv2.kmeans(vals, k, None, (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.5), 3,
                             cv2.KMEANS_PP_CENTERS)
    cen = cen.ravel()
    order = np.argsort(cen)
    groups = []                                            # 가까운 군집 합침(한 면이 두 군집으로 쪼개지는 경우)
    for j in order:
        if groups and cen[j] - cen[groups[-1][-1]] < merge_levels:
            groups[-1].append(j)
        else:
            groups.append([j])
    lab_img = np.full(gray.shape, -1, np.int32)
    lab_img[block > 0] = lbl.ravel()
    faces = []
    for g in groups:
        fm = np.isin(lab_img, g).astype(np.uint8)
        fm = cv2.morphologyEx(fm, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, cl, st, cc = cv2.connectedComponentsWithStats(fm, 8)
        if n < 2:
            continue
        j = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        if st[j, cv2.CC_STAT_AREA] >= min_frac * block.sum():
            face = (cl == j).astype(np.uint8)
            faces.append((face, float(gray[face > 0].mean()), cc[j]))
    return faces


def _rect_edges(mask):
    """마스크 최소 외접 사각형의 네 변 [(p, q), ...] (픽셀)."""
    cnt = max(cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0], key=cv2.contourArea)
    box = cv2.boxPoints(cv2.minAreaRect(cnt))
    return [(box[i], box[(i + 1) % 4]) for i in range(4)]


def _quad_edges(mask):
    """면(평행사변형으로 보이는 사각 면)의 실제 네 변 — 볼록 껍질을 꼭짓점 4개가 될 때까지 다각형 근사.
    최소 외접 '직사각형'은 기울어진 평행사변형에서 변 방향이 틀어진다(손목 카메라 옆면)."""
    cnt = max(cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
    hull = cv2.convexHull(cnt)
    peri = cv2.arcLength(hull, True)
    for eps in np.linspace(0.01, 0.15, 29):
        poly = cv2.approxPolyDP(hull, eps * peri, True).reshape(-1, 2).astype(np.float32)
        if len(poly) <= 4:
            break
    if len(poly) != 4:
        return _rect_edges(mask)
    return [(poly[i], poly[(i + 1) % 4]) for i in range(4)]


def detect_seam_2d(img_rgb: np.ndarray, robot_dir=(0.0, 1.0), min_face_frac: float = 0.06):
    """→ {"line": [[u0, v0], [u1, v1]] 또는 None, "mode": "side_face"|"outline", "mask": 블록 마스크}

    robot_dir: 화면에서 로봇(토치) 쪽 방향 — 상단·손목 카메라 모두 로봇·토치가 화면 아래라 기본 (0, 1).
    옆면이 보이면(블록 화소의 min_face_frac 이상인 면이 둘 이상) 가장 밝은 면 = 윗면, 나머지 중 로봇 쪽(robot_dir)으로
    가장 나간 면 = 용접 옆면 → 그 면의 네 변 중 윗면 중심에서 가장 먼 변(윗면과 맞닿은 변의 맞은편 = 받침면과 만나는 변).
    옆면이 안 보이면 블록 윤곽 변 중 로봇 쪽 변."""
    block = segment_block(img_rgb)
    if block is None:
        return {"line": None, "mode": None, "mask": None}
    gray = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2GRAY)
    rd = np.asarray(robot_dir, float)
    faces = split_faces(gray, block, min_face_frac)
    if len(faces) >= 2:
        faces = sorted(faces, key=lambda f: f[1])
        top_c = np.asarray(faces[-1][2])                        # 가장 밝은 면 = 윗면
        side = max(faces[:-1], key=lambda f: float(np.asarray(f[2]) @ rd))[0]
        p, q = max(_quad_edges(side), key=lambda e: np.linalg.norm((e[0] + e[1]) / 2 - top_c))
        mode = "side_face"
    else:
        p, q = max(_rect_edges(block), key=lambda e: float(((e[0] + e[1]) / 2) @ rd))
        mode = "outline"
    return {"line": [p.tolist(), q.tolist()], "mode": mode, "mask": block}


def draw_seam(img_rgb, line, color=(255, 40, 40), thickness=2):
    out = img_rgb.copy()
    if line is not None:
        cv2.line(out, tuple(map(int, line[0])), tuple(map(int, line[1])), color, thickness)
    return out


def seam_mask(shape_hw, line, thickness=3):
    """학습용 용접선 마스크(1 채널) — 선이 없으면 빈 마스크."""
    m = np.zeros(shape_hw, np.uint8)
    if line is not None:
        cv2.line(m, tuple(map(int, line[0])), tuple(map(int, line[1])), 255, thickness)
    return m
