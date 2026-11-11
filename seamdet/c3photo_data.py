"""corner3 사진(scripts/seam_yolo_view.py 의 '사진 찍기') → 상단 YOLO-pose 데이터. 학습은 다른 컴퓨터(3090)에서.

  # 1) 자동 초안 + 미리보기: datasets/yolo_photos/<이름>/labels_top_auto.json, labels_preview.jpg
  .venv/bin/python -m seamdet.c3photo_data draft --tag corner3
  # 2) 8792 '사진 라벨(corner3)' 탭에서 초안 확인(맞으면 Enter, 틀리면 다시 찍기) → labels_top.json
  # 3) 데이터셋 + 3090 학습 묶음
  .venv/bin/python -m seamdet.c3photo_data build --tag corner3

라벨 = 안쪽 V(밝은 바닥판이 벽과 만나는 선)의 점 3개: 왼쪽 끝, 모서리, 오른쪽 끝(영상 좌표 0..1).
자동 초안(autolabel): 벽 두 변을 단면 60개씩 서브픽셀로 재서(벽 안쪽 면이 보이면 바닥→안쪽 면 떨어짐의 중간,
벽을 옆에서 보면 흰 벽 윗변 띠가 시작되는 곳) RANSAC 직선 → 교점 = 모서리, 바닥판 바깥 변과의 교점 = 끝.
밝기 문턱(185) 윤곽만 쓰면 모서리 근처 그늘 때문에 선이 휘고 모서리가 위로 떠서 바꿈.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
PHOTOS = ROOT / "datasets/yolo_photos"


def _floor_quad(g):
    """밝은 바닥판(> 185) 덩어리 → 대략 사각형 꼭짓점 4개와 윤곽점."""
    h, w = g.shape
    roi = np.zeros_like(g)
    roi[int(h * 0.18):int(h * 0.88), :int(w * 0.95)] = 1          # 위 팔·아래 검은 바닥 제외
    m = ((g > 185) & (roi > 0)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None, None
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    cnt = max(cv2.findContours((lab == k).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0],
              key=cv2.contourArea)
    hull = cv2.convexHull(cnt)
    for eps in np.linspace(0.01, 0.1, 40):
        p = cv2.approxPolyDP(hull, eps * cv2.arcLength(hull, True), True)
        if len(p) == 4:
            return p[:, 0, :].astype(float), cnt[:, 0, :].astype(float)
    return None, None


def _fit_contour_edge(C, A, Z):
    """윤곽점 중 변 A→Z 가운데 20~80% 만으로 직선(바닥–타공판 경계: 대비가 커서 문턱값 윤곽으로 충분)."""
    L = np.linalg.norm(Z - A)
    d = (Z - A) / L
    t = (C - A) @ d
    dist = np.abs((C - A) @ np.array([-d[1], d[0]]))
    sel = C[(t > 0.2 * L) & (t < 0.8 * L) & (dist < 8)]
    if len(sel) < 10:
        return None
    vx, vy, x0, y0 = cv2.fitLine(sel.astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
    return np.array([x0, y0]), np.array([vx, vy])


def _sample(g, q):
    """선형 보간 밝기(서브픽셀)."""
    return cv2.remap(g, q[:, 0].astype(np.float32)[None], q[:, 1].astype(np.float32)[None],
                     cv2.INTER_LINEAR)[0]


def _crossing(prof, s, j0, j1, level):
    """prof[j0..j1] 에서 level 을 처음 지나는 위치(s, 선형 보간)."""
    for j in range(j0, j1):
        a, b = prof[j], prof[j + 1]
        if (a - level) * (b - level) <= 0 and a != b:
            return s[j] + (level - a) / (b - a) * (s[j + 1] - s[j])
    return None


def _seam_point(prof, s):
    """바닥 안쪽(-) → 바깥(+) 단면에서 바닥–벽 만나는 위치. 두 경우:
    - 벽 안쪽 면이 보임: 바닥(~210) → 안쪽 면 띠(~115~135)로 뚝 떨어짐 → 그 떨어짐의 중간 밝기 지점
    - 벽을 옆에서 봄: 바닥 → 얇은 흰 띠(벽 윗변, ~5 px) → 어두운 타공판 → 흰 띠가 시작되는(바닥 쪽) 지점"""
    i0 = int(np.searchsorted(s, -8))
    floor = float(np.median(prof[:i0]))
    drop = np.nonzero((prof < floor - 45) & (s > -10))[0]
    if len(drop) == 0:
        return None, None
    j = int(drop[0])
    pre = prof[max(0, j - 9):j]
    near = float(np.median(prof[max(0, j - 16):max(1, j - 9)]))
    if len(pre) and pre.max() > near + 7:                       # 흰 띠가 바로 앞에 있음 = 옆에서 본 벽
        k0 = max(0, j - 9) + int(np.argmax(pre))
        top = float(prof[k0])
        x = _crossing(prof, s, max(0, j - 16), k0, (near + top) / 2)
        return x, "edge"
    band = float(np.median(prof[j:j + 4]))
    hi = float(np.median(prof[max(0, j - 4):j])) if j >= 1 else floor
    x = _crossing(prof, s, max(0, j - 6), min(len(s) - 2, j + 2), (hi + band) / 2)
    return x, "face"


def _ransac_line(P, thr=1.2, iters=300, rng=np.random.default_rng(0)):
    best = None
    for _ in range(iters):
        a, b = P[rng.choice(len(P), 2, replace=False)]
        d = b - a
        if np.linalg.norm(d) < 5:
            continue
        d = d / np.linalg.norm(d)
        r = np.abs((P - a) @ np.array([-d[1], d[0]]))
        inl = r < thr
        if best is None or inl.sum() > best.sum():
            best = inl
    Q = P[best]
    vx, vy, x0, y0 = cv2.fitLine(Q.astype(np.float32), cv2.DIST_L2, 0, 0.01, 0.01).ravel()
    return np.array([x0, y0]), np.array([vx, vy]), best


def _intersect(l1, l2):
    (p1, d1), (p2, d2) = l1, l2
    t = np.linalg.solve(np.array([d1, -d2]).T, p2 - p1)
    return p1 + d1 * t[0]


def autolabel(bgr, debug=False):
    """안쪽 V 의 점 3개(왼쪽 끝, 모서리, 오른쪽 끝; 0..1). 벽 두 변은 단면 60개에서 서브픽셀 경계 → RANSAC 직선,
    모서리 = 두 직선 교점, 끝 = 각 직선과 바닥판 바깥 변(벽 없는 변) 직선의 교점."""
    g8 = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (3, 3), 0)
    g = g8.astype(np.float32)
    h, w = g.shape
    quad, C = _floor_quad(cv2.GaussianBlur(g8, (5, 5), 0))
    if quad is None:
        return (None, None) if debug else None
    bi = int(np.argmax(quad[:, 1]))                          # 아래 꼭짓점 = V 모서리 쪽
    B, Lv, Rv = quad[bi], quad[(bi - 1) % 4], quad[(bi + 1) % 4]
    if Lv[0] > Rv[0]:
        Lv, Rv = Rv, Lv
    T = quad[(bi + 2) % 4]
    centre = quad.mean(0)
    seams, dbg = [], {"points": [], "kinds": []}
    for A in (Lv, Rv):                                        # 벽 변: 바깥 꼭짓점 → 아래 꼭짓점
        d = (B - A) / np.linalg.norm(B - A)
        n = np.array([-d[1], d[0]])
        if np.dot(n, (A + B) / 2 - centre) < 0:
            n = -n
        s = np.arange(-25, 41, 0.5)
        pts, kinds = [], []
        for t in np.linspace(0.12, 0.88, 60):
            p = A + (B - A) * t
            q = p[None] + n[None] * s[:, None]
            if q.min() < 0 or q[:, 0].max() >= w - 1 or q[:, 1].max() >= h - 1:
                continue
            x, kind = _seam_point(_sample(g, q), s)
            if x is not None:
                pts.append(p + n * x)
                kinds.append(kind)
        if len(pts) < 15:
            return (None, dbg) if debug else None
        P = np.array(pts)
        p0, d0, inl = _ransac_line(P)
        seams.append((p0, d0))
        dbg["points"].append((P, inl))
        dbg["kinds"].append(max(set(kinds), key=kinds.count))
    corner = _intersect(seams[0], seams[1])
    ends = []
    for (p0, d0), A in zip(seams, (Lv, Rv)):
        side = _fit_contour_edge(C, A, T)                     # 벽 없는 바깥 변(바깥 꼭짓점 → 위 꼭짓점)
        ends.append(_intersect((p0, d0), side) if side is not None else A)
    out = [[float(p[0] / w), float(p[1] / h)] for p in (ends[0], corner, ends[1])]
    return (out, dbg) if debug else out


def index(tag):
    return [json.loads(l) for l in (PHOTOS / tag / "index.jsonl").read_text().splitlines() if l.strip()]


def preview(tag, labels, out, title):
    """라벨을 그린 사진 모음(번호 = 사진 라벨 탭 번호). labels: {stamp: [[u,v]×3] | None}."""
    tiles = []
    for i, r in enumerate(index(tag)):
        im = cv2.imread(str(PHOTOS / tag / r["files"]["top"]["file"]))
        h, w = im.shape[:2]
        pts = labels.get(r["stamp"])
        if pts:
            Q = np.array([(int(round(u * w)), int(round(v * h))) for u, v in pts])
            cv2.polylines(im, [Q], False, (0, 255, 255), 1, cv2.LINE_AA)
            for k, p in enumerate(Q):
                cv2.circle(im, tuple(int(c) for c in p), 3, ((0, 255, 0), (255, 0, 255), (0, 255, 255))[k], -1)
            cx = int(np.clip(Q[:, 0].mean() - 150, 0, w - 300))
        else:
            cx = 170
        c = im[150:400, cx:cx + 300].copy()
        cv2.putText(c, f"{i}{'' if pts else ' (none)'}", (6, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2)
        tiles.append(cv2.resize(c, (360, 300)))
    while len(tiles) % 4:
        tiles.append(np.zeros_like(tiles[0]))
    sheet = np.vstack([np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)])
    bar = np.zeros((36, sheet.shape[1], 3), np.uint8)
    cv2.putText(bar, title, (8, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.imwrite(str(out), np.vstack([bar, sheet]))


def draft(a):
    out = {}
    for r in index(a.tag):
        out[r["stamp"]] = autolabel(cv2.imread(str(PHOTOS / a.tag / r["files"]["top"]["file"])))
    (PHOTOS / a.tag / "labels_top_auto.json").write_text(json.dumps(out, indent=0))
    preview(a.tag, out, PHOTOS / a.tag / "labels_preview_auto.jpg",
            "AUTO DRAFT  green=left end  magenta=corner  yellow=right end  (inner V: floor meets wall)")
    print(json.dumps({"photos": len(out), "drafted": sum(v is not None for v in out.values())}))


N_KPT = 11            # 왼쪽 끝 k=0 … 모서리 k=5 … 오른쪽 끝 k=10 (좌우 뒤집기 = k ↔ 10-k)
PAD = 22              # 상자 여백(px)


def v_points(pts01, w, h, n=N_KPT):
    L, C, R = [np.array([u * w, v * h]) for u, v in pts01]
    half = n // 2
    a = [L + (C - L) * k / half for k in range(half)]
    b = [C + (R - C) * k / half for k in range(half + 1)]
    return np.array(a + b)


def yolo_v(pts, vis, w, h):
    x0, y0 = max(0, pts[:, 0].min() - PAD), max(0, pts[:, 1].min() - PAD)
    x1, y1 = min(w - 1, pts[:, 0].max() + PAD), min(h - 1, pts[:, 1].max() + PAD)
    vals = [f"{v:.6f}" for v in ((x0 + x1) / 2 / w, (y0 + y1) / 2 / h, (x1 - x0) / w, (y1 - y0) / h)]
    for (x, y), v in list(zip(pts, [True] * len(pts))) + list(zip(pts, vis)):
        vals += [f"{x / w:.6f}", f"{y / h:.6f}", "2" if v else "0"]
    return "0 " + " ".join(vals)


def paste_v(img, cut, pts, rng):
    """tplate_data.paste 와 같되 붙이는 위치를 V 선(두 선분) 위에서 고른다."""
    from seamdet.tplate_data import paste
    k = rng.uniform(-0.5, len(pts) - 0.5)
    i = int(np.clip(np.floor(k), 0, len(pts) - 2))
    target = pts[i] + (pts[i + 1] - pts[i]) * (k - i)
    fake = np.array([target, target])          # paste 는 pts[0]→pts[-1] 사이에서 목표를 고름 → 한 점으로
    out, _ = paste(img, cut, fake, rng)
    diff = np.abs(out.astype(np.int16) - img.astype(np.int16)).sum(2) > 30
    occ = []
    for x, y in pts:
        x, y = int(round(x)), int(round(y))
        occ.append(diff[max(0, y - 2):y + 3, max(0, x - 3):x + 4].mean() > 0.5)
    return out, np.array(occ)


def arm_cutouts(n_max=300):
    """T판 녹화(상단)에서 팔 조각 RGBA. 에피소드 첫 프레임 대비 차이(tplate_data.arm_cutout)."""
    from seamdet.tplate_data import arm_cutout, episodes, iter_frames
    cuts, root = [], ROOT / "datasets/real_tplate_v1"
    eps = episodes(str(root))
    for ep, row in eps.iterrows():
        ref = None
        for i, rgb in iter_frames(str(root), row):
            if ref is None:
                ref = rgb
            elif i % 40 == 20:
                c = arm_cutout(rgb, ref)
                if c is not None:
                    cuts.append(c)
        if len(cuts) >= n_max:
            break
    return cuts


def build(a):
    from seamdet.tplate_data import hand_cutout
    tag_dir = PHOTOS / a.tag
    labels = json.loads((tag_dir / "labels_top.json").read_text())
    rows = index(a.tag)
    val_idx = {int(x) for x in a.val.split(",")}
    out = ROOT / a.out
    for sp in ("train", "val"):
        for d in ("images", "labels"):
            (out / d / sp).mkdir(parents=True, exist_ok=True)
    print("팔 조각 모으는 중(T판 녹화)…", flush=True)
    cuts = arm_cutouts()
    rng = np.random.default_rng(0)
    counts = {"train": [0, 0, 0], "val": [0, 0, 0]}   # 원본, 합성 가림, 음성
    meta = {"tag": a.tag, "n_kpt": N_KPT, "val_photos": sorted(val_idx), "photos": []}
    for i, r in enumerate(rows):
        pts01 = labels.get(r["stamp"])
        if not pts01:
            continue
        sp = "val" if i in val_idx else "train"
        bgr = cv2.imread(str(tag_dir / r["files"]["top"]["file"]))
        h, w = bgr.shape[:2]
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        pts = v_points(pts01, w, h)
        full = np.ones(N_KPT, bool)
        reps = 1 if sp == "val" else a.repeat
        for j in range(reps):                                   # 원본(학습은 여러 번 → 증강이 매번 다름)
            stem = f"c3_{i:02d}_orig{j}"
            cv2.imwrite(str(out / "images" / sp / f"{stem}.jpg"), bgr)
            (out / "labels" / sp / f"{stem}.txt").write_text(yolo_v(pts, full, w, h) + "\n")
            counts[sp][0] += 1
        for j in range(a.synthetic if sp == "train" else a.synthetic // 2):
            img, occ = rgb, np.zeros(N_KPT, bool)
            for _ in range(1 + (rng.random() < 0.35)):
                cut = hand_cutout(rng) if rng.random() < 0.35 else cuts[rng.integers(len(cuts))]
                img, o = paste_v(img, cut, pts, rng)
                occ |= o
            stem = f"c3_{i:02d}_syn{j:02d}"
            cv2.imwrite(str(out / "images" / sp / f"{stem}.jpg"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
            (out / "labels" / sp / f"{stem}.txt").write_text(yolo_v(pts, ~occ, w, h) + "\n")
            counts[sp][1] += 1
        meta["photos"].append({"index": i, "stamp": r["stamp"], "split": sp, "points": pts01})
    neg = sorted((ROOT / "datasets/tplate_yolo/top/images/train").glob("real_tplate_v1_*.jpg"))
    rng.shuffle(neg)
    for k, f in enumerate(neg[:a.negatives]):                   # T판 장면 = 음성(빈 라벨)
        sp = "val" if k < a.negatives // 6 else "train"
        stem = f"neg_{f.stem}"
        (out / "images" / sp / f"{stem}.jpg").write_bytes(f.read_bytes())
        (out / "labels" / sp / f"{stem}.txt").write_text("")
        counts[sp][2] += 1
    flip = list(range(N_KPT))[::-1] + list(range(N_KPT, 2 * N_KPT))[::-1]
    (out / "data.yaml").write_text(
        f"path: .\ntrain: images/train\nval: images/val\nkpt_shape: [{2 * N_KPT}, 3]\n"
        f"flip_idx: {flip}\nnames:\n  0: corner3_seam\n")
    meta["counts"] = counts
    (out / "meta.json").write_text(json.dumps(meta, indent=1, ensure_ascii=False))
    print(json.dumps({"원본/합성/음성": counts}, ensure_ascii=False))


def evaluate(a):
    """검증 세트: 끝·모서리 오차(px), 키포인트 최대 오차, 가림 판정(원본/합성 가림 나눠), 음성 오검출."""
    from weldbot.seam_yolo import SeamLineYolo
    m = SeamLineYolo(a.weights)
    D = ROOT / a.out
    rows = {"orig": [], "syn": [], "neg": []}
    for f in sorted((D / "images/val").glob("*.jpg")):
        lab = (D / "labels/val" / (f.stem + ".txt")).read_text().split()
        bgr = cv2.imread(str(f))
        h, w = bgr.shape[:2]
        d = m.predict(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        if not lab:
            rows["neg"].append({"fp": bool(d["ok"])})
            continue
        k = np.asarray(lab[5:], float).reshape(-1, 3) * [w, h, 1]
        gt, vis = k[:N_KPT, :2], k[N_KPT:, 2] > 0
        kind = "syn" if "_syn" in f.stem else "orig"
        if not d["ok"]:
            rows[kind].append({"miss": True})
            continue
        e = np.linalg.norm(d["pts"] - gt, axis=1)
        ok = (m.occlusion(d["vis"]) < 0.5) == vis
        rows[kind].append({"ends": [float(e[0]), float(e[-1])], "corner": float(e[N_KPT // 2]), "max": float(e.max()),
                           "ok": ok.tolist(), "occ": (~vis).tolist()})
    out = {"weights": str(a.weights)}
    for kind in ("orig", "syn"):
        r = [x for x in rows[kind] if "max" in x]
        if not rows[kind]:
            continue
        ends = np.concatenate([x["ends"] for x in r]) if r else np.zeros(1)
        corner = np.array([x["corner"] for x in r]) if r else np.zeros(1)
        ok, occ = np.concatenate([x["ok"] for x in r]), np.concatenate([x["occ"] for x in r]).astype(bool)
        out[kind] = {"images": len(rows[kind]), "missed": sum("miss" in x for x in rows[kind]),
                     "end_px_median": round(float(np.median(ends)), 2), "end_px_max": round(float(ends.max()), 2),
                     "corner_px_median": round(float(np.median(corner)), 2), "corner_px_max": round(float(corner.max()), 2),
                     "kpt_px_max": round(float(max(x["max"] for x in r)), 2),
                     "occluded_kpt_recall": round(float(ok[occ].mean()), 4) if occ.any() else None,
                     "visible_kpt_acc": round(float(ok[~occ].mean()), 4), "occluded_kpts": int(occ.sum())}
    out["neg"] = {"images": len(rows["neg"]), "false_detections": sum(x["fp"] for x in rows["neg"])}
    print(json.dumps(out, indent=1, ensure_ascii=False))
    (Path(a.weights).parent.parent / "eval_val.json").write_text(json.dumps(out, indent=1))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    d = sub.add_parser("draft")
    d.add_argument("--tag", default="corner3")
    b = sub.add_parser("build")
    b.add_argument("--tag", default="corner3")
    b.add_argument("--out", default="datasets/c3photo_yolo/top")
    b.add_argument("--val", default="3,10,17", help="검증으로 뺄 사진 번호(학습에 안 씀)")
    b.add_argument("--repeat", type=int, default=4, help="학습 원본 반복 수(증강이 매번 달라짐)")
    b.add_argument("--synthetic", type=int, default=40, help="사진 1장당 합성 가림 수(검증은 절반)")
    b.add_argument("--negatives", type=int, default=180, help="T판 장면 음성 수")
    e = sub.add_parser("eval")
    e.add_argument("--weights", default="outputs/seamdet/corner3_photo_top/weights/last.pt")
    e.add_argument("--out", default="datasets/c3photo_yolo/top")
    a = ap.parse_args()
    {"draft": draft, "build": build, "eval": evaluate}[a.cmd](a)


if __name__ == "__main__":
    main()
