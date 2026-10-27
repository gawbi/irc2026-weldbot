"""용접선(seam) 인식: 고전 CV(정밀 기하) + VLM(이음 종류 의미 판단) 결합.

파이프라인 (실기 USB 카메라·시뮬 카메라 공통):
 1) 공작물 분할: 테이블 대비 저채도(금속) 영역 → 최대 연결 성분
 2) 내부 에지: Canny → HoughLinesP / HoughCircles (외곽선은 침식 마스크로 제외)
 3) 이음 종류 추정: 평행선 쌍(간격≈판두께)=필릿, 어두운 단일선=맞대기, 밝기 단차=겹치기, 원=원형
 4) 카메라 모델(K, R, t)로 픽셀 → 판 윗면 평면(z) 투영 → 테이블 좌표 용접선
VLM(Qwen3.6 비전)은 같은 이미지를 보고 이음 종류를 판정/교차검증한다(agent 쪽).
"""
from __future__ import annotations

import math

import cv2
import numpy as np

from .render import pixel_to_plane
from .scene import Seam

PLATE_T = 0.004


def segment_workpiece(img_rgb: np.ndarray, roi: np.ndarray | None = None) -> np.ndarray:
    """roi: 관심 영역 마스크(지그를 알 때, 예: PAC 타공판 윗면) — 그 밖(로봇 받침·테이블)은 공작물 후보에서 뺀다."""
    hsv = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2HSV)
    s = hsv[:, :, 1].astype(np.float32)
    v = hsv[:, :, 2].astype(np.float32)
    # 금속판: 채도 낮고(회색/청회색) 밝음. 테이블: 갈색(채도 높음)
    # 테이블 기준색(이미지 테두리 중앙값)과의 Lab 색차로 분리 — 조명/판 색이 달라도 강건
    lab = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2LAB).astype(np.float32)
    border = np.concatenate([lab[:8].reshape(-1, 3), lab[-8:].reshape(-1, 3),
                             lab[:, :8].reshape(-1, 3), lab[:, -8:].reshape(-1, 3)])
    ref = np.median(border, axis=0)
    # 색차는 색도(a*, b*) 위주 + 밝기 차는 1/4 가중: 테이블은 무늬·조명으로 밝기가 117~167 로 흔들려
    # 전체 ΔE>25 기준이면 테이블 띠가 공작물로 잡혀 외곽선이 '내부 선'이 됐다(E55c: 회전된 겹치기 48 mm 오검출)
    dab = np.linalg.norm(lab[:, :, 1:] - ref[1:], axis=2)
    dE = dab + 0.25 * np.abs(lab[:, :, 0] - ref[0])
    mask = ((dE > 14) & (v > 60)).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    if roi is not None:
        mask = mask & roi
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask)
    if n <= 1:
        return np.zeros_like(mask)
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    out = (lab == i).astype(np.uint8) * 255
    # 구멍 메우기(갭/어두운 선 포함)
    cnts, _ = cv2.findContours(out, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    full = np.zeros_like(out)
    cv2.drawContours(full, cnts, -1, 255, -1)
    return full


def _merge_lines(lines, ang_tol=np.deg2rad(4), dist_tol=4.0):
    """비슷한 방향·위치의 선분을 하나로 합친다 → [(p0, p1, length, angle, offset)]"""
    segs = []
    for x1, y1, x2, y2 in lines:
        a = math.atan2(y2 - y1, x2 - x1) % math.pi
        n = np.array([-math.sin(a), math.cos(a)])
        off = n @ np.array([x1, y1])
        segs.append([a, off, np.array([x1, y1], float), np.array([x2, y2], float)])
    groups = []
    for a, off, p, q in segs:
        for g in groups:
            da = abs((a - g["a"] + math.pi / 2) % math.pi - math.pi / 2)
            # 위치 비교는 '선분 중점 → 그룹 직선' 거리로: 0°/180° 근처는 같은 방향인데 법선이 뒤집혀 offset 부호가
            # 반대가 되고, 원점 기준 offset 은 각도 차에 민감하다(E55c: 한 직선이 두 조각으로 남아 짧은 조각 선택)
            ng = np.array([-math.sin(g["a"]), math.cos(g["a"])])
            dist = abs(ng @ ((p + q) / 2) - g["off"])
            if da < ang_tol and dist < dist_tol:
                g["pts"] += [p, q]
                break
        else:
            groups.append({"a": a, "off": off, "pts": [p, q]})
    out = []
    for g in groups:
        d = np.array([math.cos(g["a"]), math.sin(g["a"])])
        P = np.array(g["pts"])
        s = P @ d
        p0, p1 = P[np.argmin(s)], P[np.argmax(s)]
        out.append(dict(p0=p0, p1=p1, length=float(s.max() - s.min()), a=g["a"], off=g["off"]))
    return sorted(out, key=lambda x: -x["length"])


def detect_seams(img_rgb: np.ndarray, K, R, t, debug: bool = False, web_height: float = 0.050,
                 type_hint: str | None = None, z_base: float = 0.0, plate_t: float | None = None,
                 roi_xy: list | None = None):
    """→ (seams: list[Seam], info: dict, debug_img)

    type_hint: 'fillet'|'butt'|'lap' — 공작물 종류를 알고 있으면(CAD/사용자 지정) CV 판정 대신 사용하고
        그 종류에 맞는 높이로 역투영(E51: 상단 단일 카메라는 종류 오판 시 필릿 루트 위치가 6 mm 틀어짐).
    web_height: 필릿 수직판 높이(m). 위에서 보이는 평행선은 수직판 '윗모서리'라서 바닥판 높이로
    역투영하면 원근 오차가 생긴다(E25: 횡 1.6 mm) → 윗면 높이 평면으로 역투영한 뒤 바닥으로 내린다.
    z_base·plate_t: 공작물이 놓인 면 높이와 판(블록) 두께 — 기본은 테이블 위 4 mm 판. PAC 타공판 블록은 지그 규격으로
        z_base = 타공판 윗면 14.3 mm, plate_t = 블록 높이(필릿은 낮은 블록), web_height = 높은 블록 - 낮은 블록.
    roi_xy: 관심 영역 다각형(월드 xy, z_base 높이) — 영상으로 투영해 그 안만 공작물로 본다(지그 규격)."""
    PLATE_T = z_base + (plate_t if plate_t is not None else globals()["PLATE_T"])   # 이 함수 안의 '판 윗면 높이'
    T_ONLY = PLATE_T - z_base                                                          # 판 두께(겹치기 윗판 = 같은 두께)
    h, w = img_rgb.shape[:2]
    roi = None
    if roi_xy is not None:
        P = np.array([[x, y, z_base] for x, y in roi_xy], float)
        pc = (P - np.asarray(t).reshape(1, 3)) @ np.asarray(R)        # 월드 → MuJoCo 카메라(R = 카메라→월드, -z 전방)
        z = -pc[:, 2]
        uv = np.stack([K[0][2] + K[0][0] * pc[:, 0] / z, K[1][2] - K[1][1] * pc[:, 1] / z], 1)   # pixel_to_plane 의 역
        roi = np.zeros((h, w), np.uint8); cv2.fillPoly(roi, [np.round(uv).astype(np.int32)], 255)
    mask = segment_workpiece(img_rgb, roi)
    info = {"workpiece_px": int((mask > 0).sum())}
    dbg = img_rgb.copy()
    if info["workpiece_px"] < 500:
        return [], {**info, "error": "공작물을 찾지 못함"}, dbg
    inner = cv2.erode(mask, np.ones((9, 9), np.uint8))
    gray = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2GRAY)
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    edges = cv2.Canny(gray, 20, 60)
    edges[inner == 0] = 0
    seams = []
    # --- 원형 이음
    circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, dp=1.2, minDist=40, param1=60, param2=22,
                               minRadius=12, maxRadius=90)
    if circles is not None:
        edges_d = cv2.dilate(cv2.Canny(gray, 20, 60), np.ones((3, 3), np.uint8))
        for cx, cy, r in circles[0][:3]:
            if inner[int(min(max(cy, 0), h - 1)), int(min(max(cx, 0), w - 1))] == 0:
                continue
            # 둘레의 에지 지지율 검증(오검출 제거)
            angs = np.linspace(0, 2 * np.pi, 90, endpoint=False)
            xs = np.clip((cx + r * np.cos(angs)).astype(int), 0, w - 1)
            ys = np.clip((cy + r * np.sin(angs)).astype(int), 0, h - 1)
            support = float((edges_d[ys, xs] > 0).mean())
            if support < 0.6:
                continue
            info["circle_support"] = round(support, 2)
            c3 = pixel_to_plane(cx, cy, K, R, t, PLATE_T)
            e3 = pixel_to_plane(cx + r, cy, K, R, t, PLATE_T)
            rad = float(np.linalg.norm(e3[:2] - c3[:2]))
            pts, na, nb = [], [], []
            n = 24
            for k in range(n + 1):
                a = math.pi / 2 + math.pi * k / n
                pts.append([c3[0] + rad * math.cos(a), c3[1] + rad * math.sin(a), PLATE_T])
                na.append([0, 0, 1]); nb.append([math.cos(a), math.sin(a), 0])
            seams.append(Seam("V1", "fillet", pts, na, nb, note=f"원형 r={rad*1000:.1f}mm (비전)"))
            info["circle_px"] = [float(cx), float(cy), float(r)]
            cv2.circle(dbg, (int(cx), int(cy)), int(r), (255, 80, 0), 2)
            break
    if seams:
        return seams, {**info, "joint_type": "circle"}, dbg
    # --- 직선 이음
    lines = cv2.HoughLinesP(edges, 1, np.pi / 360, threshold=30, minLineLength=40, maxLineGap=8)
    if lines is None:
        return [], {**info, "error": "내부 에지 직선 없음"}, dbg
    groups = _merge_lines(np.asarray(lines).reshape(-1, 4))

    def interior(g, off=7):
        """선 양쪽 off px 이 모두 공작물 내부여야 '내부 선'(외곽선 제외)."""
        d_ = np.array([math.cos(g["a"]), math.sin(g["a"])]); n_ = np.array([-d_[1], d_[0]])
        hits = 0; tot = 0
        for s_ in np.linspace(0.15, 0.85, 12):
            p = g["p0"] + s_ * (g["p1"] - g["p0"])
            for sg in (-1, 1):
                x, y = (p + sg * off * n_).round().astype(int)
                tot += 1
                hits += 0 <= x < w and 0 <= y < h and mask[y, x] > 0
        return hits / tot > 0.9
    groups = [g for g in groups if interior(g)]
    if not groups:
        return [], {**info, "error": "내부 용접선 후보 없음"}, dbg
    main = groups[0]
    # 같은 방향의 평행선(간격 2~12px) → 필릿 웹판의 양 모서리
    # 간격은 '후보 선분 중점 → main 직선' 거리(원점 기준 offset 은 0°/180° 근처에서 부호가 뒤집히고 각도 차에 민감, 리뷰 #6)
    n_main = np.array([-math.sin(main["a"]), math.cos(main["a"])])

    def gap_px(g):
        return abs(n_main @ ((g["p0"] + g["p1"]) / 2) - main["off"])
    par = [g for g in groups[1:6] if abs((g["a"] - main["a"] + math.pi / 2) % math.pi - math.pi / 2) < np.deg2rad(4)
           and 2 < gap_px(g) < 14 and g["length"] > 0.5 * main["length"]]
    # 어두운 선(갭)인지: 선 위 밝기 vs 양옆
    d = np.array([math.cos(main["a"]), math.sin(main["a"])])
    n = np.array([-d[1], d[0]])

    def sample(off):
        vals = []
        for s in np.linspace(0.2, 0.8, 15):
            p = main["p0"] + s * (main["p1"] - main["p0"]) + off * n
            x, y = int(round(p[0])), int(round(p[1]))
            if 0 <= x < w and 0 <= y < h:
                vals.append(float(gray[y, x]))
        return float(np.mean(vals)) if vals else 0.0
    on, left, right = sample(0), sample(-5), sample(5)
    if par:
        jt = "fillet"
        cand = [main, par[0]]
    elif on < min(left, right) - 12:
        jt = "butt"
        cand = [main]
    else:
        jt = "lap"
        cand = [main]
    if type_hint in ("fillet", "butt", "lap") and type_hint != jt:
        info["cv_joint_type_raw"] = jt
        jt = type_hint
        cand = [main, par[0]] if (jt == "fillet" and par) else [main]
    info.update(joint_type=jt, line_contrast=[round(left, 1), round(on, 1), round(right, 1)],
                n_lines=len(groups))
    # 3D 투영: 선 후보 중 로봇에 가까운 쪽(필릿=웹판의 앞 모서리=루트)
    best = None
    z_line = PLATE_T + (web_height if jt == "fillet" else (T_ONLY if jt == "lap" else 0.0))
    if jt == "fillet" and not par and info.get("cv_joint_type_raw") == "butt":
        # 힌트는 필릿인데 평행선 쌍 없이 '어두운 선' 하나만 보임 → 수직판 윗모서리가 아니라 루트(그늘)
        z_line = PLATE_T
    for g in cand:
        P0 = pixel_to_plane(*g["p0"], K, R, t, z_line)
        P1 = pixel_to_plane(*g["p1"], K, R, t, z_line)
        P0[2] = P1[2] = PLATE_T
        r = 0.5 * (np.hypot(*P0[:2]) + np.hypot(*P1[:2]))
        if best is None or r < best[0]:
            best = (r, P0, P1, g)
    _, P0, P1, g = best
    if P0[1] > P1[1]:
        P0, P1 = P1, P0
    if jt == "fillet" and not par and info.get("cv_joint_type_raw") == "lap":
        # 평행선 쌍 없이 '밝기 단차' 선 하나 → 카메라가 수직판 뒤쪽이면 보이는 것은 판 뒷면의 아래 모서리이고
        # 루트는 가려져 있다(E51). 카메라가 판 뒤에 있으면 판 두께만큼 로봇 쪽으로 옮긴다.
        dv = (P1 - P0) / max(np.linalg.norm(P1 - P0), 1e-9)
        to_robot = np.array([-dv[1], dv[0], 0.0])
        mid0 = 0.5 * (P0 + P1)
        if to_robot[:2] @ (-mid0[:2]) < 0:
            to_robot = -to_robot
        cam_side = float(to_robot[:2] @ (np.asarray(t)[:2] - mid0[:2]))
        if cam_side < 0:                                   # 카메라가 로봇 반대편(판 뒤)
            P0 = P0 + T_ONLY * to_robot; P1 = P1 + T_ONLY * to_robot
            info["root_occluded_shift_mm"] = T_ONLY * 1000
    # 끝단 여유(아크 시작/종료는 판 끝에서 10 mm 안쪽 — 끝단 녹아내림 방지)
    dvec = (P1 - P0) / max(np.linalg.norm(P1 - P0), 1e-9)
    P0, P1 = P0 + 0.010 * dvec, P1 - 0.010 * dvec
    tdir = dvec
    # 면 법선: na=+z, nb=수평면에서 용접선에 수직이면서 로봇 쪽을 향함
    nb = np.array([-tdir[1], tdir[0], 0.0])
    mid = 0.5 * (P0 + P1)
    if nb[:2] @ (-mid[:2]) < 0:
        nb = -nb
    if jt == "butt":
        na_, nb_ = [0, 0, 1], [0, 0, 1]
    else:
        na_, nb_ = [0, 0, 1], nb.tolist()
    seams.append(Seam("V1", jt, [P0.tolist(), P1.tolist()], na_, nb_,
                      note=f"비전 검출 {jt}, 길이 {np.linalg.norm(P1-P0)*1000:.1f}mm"))
    for gg in cand:
        cv2.line(dbg, tuple(int(v) for v in gg["p0"]), tuple(int(v) for v in gg["p1"]), (255, 60, 0), 2)
    cv2.line(dbg, tuple(int(v) for v in g["p0"]), tuple(int(v) for v in g["p1"]), (0, 255, 80), 2)
    return seams, info, dbg


def seam_error_mm(det: Seam, gt: Seam) -> dict:
    """검출 용접선 vs 정답: 점-선 거리 평균/최대, 길이 비."""
    D = np.asarray(det.points, float)
    G = np.asarray(gt.points, float)
    if len(G) == 2:
        # 직선: 무한 직선까지 횡오차(끝점 위치는 길이로 따로 평가)
        g0, gd = G[0], (G[1] - G[0]) / np.linalg.norm(G[1] - G[0])
        v = D - g0
        lat = np.linalg.norm(v - np.outer(v @ gd, gd), axis=1)
        ang = math.degrees(math.acos(min(1.0, abs(float(gd @ ((D[-1] - D[0]) / np.linalg.norm(D[-1] - D[0])))))))
        dev = {"mean": round(float(lat.mean()) * 1000, 2), "max": round(float(lat.max()) * 1000, 2),
               "angle_deg": round(ang, 2)}
    else:
        from .sim import bead_deviation
        dev = bead_deviation(D, G)
    L = lambda s: float(np.sum(np.linalg.norm(np.diff(np.asarray(s.points, float), axis=0), axis=1)))
    return {**dev, "len_ratio": round(L(det) / max(L(gt), 1e-9), 3), "type_ok": det.joint_type == gt.joint_type}


# ---------------------------------------------------------------------- VLM 교차판정
VLM_PROMPT = (
    "이 사진은 용접할 강판 공작물을 찍은 것이다. "
    "이음(joint) 종류를 다음 중 하나로 판정하라:\n"
    "- butt: 같은 높이의 판 두 장이 가는 틈(어두운 선)을 두고 맞닿음\n"
    "- fillet: 바닥판 위에 수직판이 서 있음(위에서 보면 좁고 긴 띠)\n"
    "- lap: 판 한 장이 다른 판 위에 겹쳐 있음(밝기가 다른 두 영역의 경계)\n"
    "- circle: 바닥판 위에 원통형 보스가 있음(원)\n"
    '반드시 JSON 한 줄로만 답하라: {"joint_type": "...", "confidence": 0~1, "reason": "한 문장"}'
)


def crop_workpiece(img_rgb, margin=30):
    mask = segment_workpiece(img_rgb)
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return img_rgb
    h, w = img_rgb.shape[:2]
    x0, x1 = max(xs.min() - margin, 0), min(xs.max() + margin, w)
    y0, y1 = max(ys.min() - margin, 0), min(ys.max() + margin, h)
    return img_rgb[y0:y1, x0:x1]


def vlm_classify(img_rgb, url="http://127.0.0.1:8080/v1", model="weldbot-llm", timeout=60, crop=True):
    """로컬 VLM(Qwen3.6 + mmproj, llama.cpp)으로 이음 종류 판정 → dict(joint_type, confidence, reason)."""
    import base64
    import json as _json
    import re as _re
    import httpx
    crop = crop_workpiece(img_rgb) if crop else img_rgb
    crop = cv2.resize(crop, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC) if max(crop.shape[:2]) < 300 else crop
    ok, buf = cv2.imencode(".png", crop[:, :, ::-1])
    b64 = base64.b64encode(buf.tobytes()).decode()
    body = {"model": model, "temperature": 0.0, "max_tokens": 200,
            "messages": [{"role": "user", "content": [
                {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{b64}"}},
                {"type": "text", "text": VLM_PROMPT}]}]}
    r = httpx.post(url + "/chat/completions", json=body, timeout=timeout).json()
    txt = r["choices"][0]["message"]["content"]
    m = _re.search(r"\{.*\}", txt, _re.S)
    try:
        out = _json.loads(m.group(0)) if m else {}
    except Exception:
        out = {}
    jt = str(out.get("joint_type", "")).lower().strip()
    if jt not in ("butt", "fillet", "lap", "circle"):
        jt = next((k for k in ("butt", "fillet", "lap", "circle") if k in txt.lower()), "unknown")
    return {"joint_type": jt, "confidence": float(out.get("confidence", 0) or 0), "reason": out.get("reason", txt[:120])}


def fuse_joint_type(cv_type: str, vlm: dict | None, cv_info: dict | None = None,
                    conf_th: float = 0.7) -> tuple[str, str]:
    """이음 '종류'(의미)는 비스듬한 시점 영상을 본 VLM 이, mm 단위 '위치'(기하)는 상단 카메라 CV 가 맡는다.
    E23: 상단 영상 VLM 8/20 vs 비스듬한 영상 VLM 20/20, CV 16~18/20 → VLM 이 확신(≥0.7)하면 VLM 채택."""
    if vlm is None or vlm.get("joint_type") in (None, "unknown"):
        return cv_type, "cv"
    if vlm["joint_type"] == cv_type:
        return cv_type, "agree"
    if vlm.get("confidence", 0) >= conf_th:
        return vlm["joint_type"], "vlm"
    return cv_type, "cv"
