"""T판 상단 카메라 YOLO-pose 데이터: 용접선(세로판 윗변 막대) 위 키포인트 N개 + 가림 여부 자동 라벨.
선의 양 끝은 막대 끝이 아니라 바닥판 옆변과 만나는 점이다(clip_to_plate — 막대는 위에서 보면 바닥판보다 길게 찍힌다).

  .venv/bin/python -m seamdet.tplate_data --out datasets/tplate_yolo/top

라벨 만드는 법(사람 라벨 없음):
  - 판 위치: 에피소드 첫 프레임에서 템플릿 검출(아래 SeamDetector, YOLO 이전 방식)로 막대 양 끝을 찾는다.
    핀 지그라서 판은 에피소드 안에서 움직이지 않으므로 그 끝점을 그 에피소드 전 프레임에 쓴다.
  - 선 끝: 막대 양 끝을 바닥판 옆변 위치로 자른다(clip_to_plate). 상자는 전과 같이 막대 끝 기준.
  - 키포인트: 오른쪽 끝(시작, k=0)부터 왼쪽 끝(k=N-1)까지 등간격 N개.
  - 가림: 키포인트 주변 작은 창을 첫 프레임(팔이 홈 자세라 막대가 다 보임)과 비교해 많이 달라졌으면 가림.
    가린 점은 visibility 0 → Ultralytics 에서 그 점의 신뢰도(kobj)가 0 으로 학습되어 '가림 확률'로 쓸 수 있다.
"""
from __future__ import annotations

import argparse
import glob
import json
from pathlib import Path
import random
import sys

import av
import cv2
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

N_KPT = 11
TEMPLATE_CONFIG = ROOT / "config/seam_tplate.json"


class SeamDetector:
    """YOLO 이전 T판 템플릿 검출(세로판 윗변 막대). 이 라벨 생성에서만 쓴다 — 실행·녹화의 끝점은 YOLO(weldbot/seam_endpoint.py).
    config/seam_tplate.json 의 템플릿 영상을 640x480 회색조에서 matchTemplate 으로 찾고, 템플릿 안 막대 양 끝 오프셋을 더한다."""

    def __init__(self, config=TEMPLATE_CONFIG):
        self.cfg = json.loads(Path(config).read_text())
        self.template = cv2.imread(str(ROOT / self.cfg["template"]), cv2.IMREAD_GRAYSCALE)
        if self.template is None:
            raise FileNotFoundError(self.cfg["template"])
        self.size = tuple(self.cfg["image_size"])

    def detect(self, rgb):
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY) if rgb.ndim == 3 else rgb
        if (gray.shape[1], gray.shape[0]) != self.size:
            gray = cv2.resize(gray, self.size, interpolation=cv2.INTER_AREA)
        _, score, _, (x, y) = cv2.minMaxLoc(cv2.matchTemplate(gray, self.template, cv2.TM_CCOEFF_NORMED))
        right = (x + self.cfg["right"][0], y + self.cfg["right"][1])
        left = (x + self.cfg["left"][0], y + self.cfg["left"][1])
        return {"right": right, "left": left, "score": float(score), "ok": score >= self.cfg["min_score"]}
BOX_PAD = (6, 52, 6, 42)  # 막대 기준 판 상자 여백(px, 640x480): 왼, 위, 오른, 아래 — ep0 프레임에서 잼


def episodes(root):
    files = sorted(glob.glob(f"{root}/meta/episodes/*/*.parquet"))
    return pd.concat(pd.read_parquet(f) for f in files).set_index("episode_index")


def iter_frames(root, row, role="top"):
    k = f"videos/observation.images.{role}/"
    path = f"{root}/videos/observation.images.{role}/chunk-{int(row[k + 'chunk_index']):03d}/file-{int(row[k + 'file_index']):03d}.mp4"
    t0, n = float(row[k + "from_timestamp"]), int(row["length"])
    first = round(t0 * 30)
    with av.open(path) as c:
        s = c.streams.video[0]
        c.seek(max(0, int((t0 - 1.0) / s.time_base)), stream=s, backward=True)
        for f in c.decode(s):
            i = round(f.time * 30) - first
            if i < 0:
                continue
            if i >= n:
                break
            yield i, f.to_ndarray(format="rgb24")


def refine_ends(rgb, right, left, margin=40):
    """템플릿 끝점을 실제 밝은 막대 끝에 맞춘다. 막대는 길고 밋밋해서 템플릿이 막대 방향으로 최대 ~11 px 밀려 맞는
    에피소드가 있었다(타공판 구멍 무늬에 끌림). 선을 따라 ±margin 까지 밝기를 재서(법선 ±5 px 최댓값) 가장 긴 밝은 구간의
    양 끝을 쓰고, 법선 방향 어긋남(중앙값)도 보정한다. 대비가 약하거나 길이가 15% 넘게 바뀌면 원래 값을 쓴다."""
    g = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY).astype(np.float32)
    h, w = g.shape
    R, L = np.asarray(right, float), np.asarray(left, float)
    length = np.linalg.norm(L - R)
    d = (L - R) / length
    n = np.array([-d[1], d[0]])
    ts = np.arange(-margin, length + margin)
    offs = np.arange(-5, 6)
    P = R[None, None] + d[None, None] * ts[:, None, None] + n[None, None] * offs[None, :, None]
    xi = np.clip(np.round(P[..., 0]).astype(int), 0, w - 1)
    yi = np.clip(np.round(P[..., 1]).astype(int), 0, h - 1)
    vals = g[yi, xi]
    prof, off = vals.max(1), offs[vals.argmax(1)]
    bg = np.median(np.r_[prof[:15], prof[-15:]])
    fg = np.median(prof[margin + 20:-margin - 20])
    if fg - bg < 25:
        return right, left
    idx = np.nonzero(prof > (bg + fg) / 2)[0]
    runs = np.split(idx, np.nonzero(np.diff(idx) > 3)[0] + 1)
    r = max(runs, key=len)
    t0, t1 = ts[r[0]], ts[r[-1]]
    if abs((t1 - t0) - length) > 0.15 * length:
        return right, left
    shift = n * float(np.median(off[margin + 20:-margin - 20]))
    return tuple(R + d * t0 + shift), tuple(R + d * t1 + shift)


def plate_edges(rgb, right, left, margin=45, offsets=range(12, 38, 2)):
    """바닥판 양 옆변이 막대 선과 만나는 위치(오른쪽 끝에서 선 따라 px) 와 줄별 측정값.
    막대(세로판 윗변)는 바닥판보다 카메라에 가까워서 위에서 보면 더 길게 찍힌다(실측 약 1.13배, 한쪽 9~19 px).
    선과 나란한 줄들(막대 양쪽 12~36 px = 바닥판 위)에서 가운데부터 바깥으로 가며 밝기가 배경 쪽으로 떨어지는
    지점을 찾고(줄마다 배경이 달라 문턱도 줄·끝마다 따로), 줄들의 중앙값을 쓴다. 세로판 옆면이 비치는 줄이나
    타공판 구멍에 걸린 줄은 중앙값에서 빠진다."""
    g = cv2.GaussianBlur(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), (3, 3), 0).astype(np.float32)
    R, L = np.asarray(right, float), np.asarray(left, float)
    length = float(np.linalg.norm(L - R))
    d = (L - R) / length
    n = np.array([-d[1], d[0]])
    ts = np.arange(-margin, length + margin + 1.0)
    mid = len(ts) // 2
    core = slice(int(margin + 0.25 * length), int(margin + 0.75 * length))
    rows = []
    for off in [o * sign for sign in (-1, 1) for o in offsets]:
        P = R[None] + d[None] * ts[:, None] + n[None] * off
        prof = cv2.remap(g, np.float32(P[:, :1]), np.float32(P[:, 1:]), cv2.INTER_LINEAR)[:, 0]
        fg = float(np.median(prof[core]))
        edge = []
        for outward, tail in ((-1, prof[:12]), (1, prof[-12:])):
            bg = float(np.median(tail))
            thr = (bg + fg) / 2
            i = mid
            while 0 < i < len(ts) - 1 and not (prof[i] < thr and prof[i + outward] < thr):
                i += outward
            if fg - bg < 35 or not 0 < i < len(ts) - 1:
                edge.append(np.nan)
                continue
            a, b = prof[i - outward], prof[i]          # 문턱을 지나는 두 표본 사이를 보간
            edge.append(ts[i] - outward * (thr - b) / (a - b) if a > b else ts[i])
        rows.append((off, *edge))
    rows = np.asarray(rows)
    return length, rows


def clip_to_plate(rgb, right, left):
    """(오른쪽 끝, 왼쪽 끝, 정보) — 막대 끝을 바닥판 옆변 위치로 잘라 낸 선. 믿을 수 없으면 (None, None, 정보)."""
    length, rows = plate_edges(rgb, right, left)
    R, L = np.asarray(right, float), np.asarray(left, float)
    d = (L - R) / length
    t, spread, used = [], [], []
    for col in (1, 2):
        v = rows[:, col][np.isfinite(rows[:, col])]
        med = float(np.median(v)) if len(v) else np.nan
        t.append(med)
        spread.append(float(np.median(np.abs(v - med))) if len(v) else np.nan)
        used.append(int(len(v)))
    ratio = (t[1] - t[0]) / length
    info = {"bar_px": round(length, 1), "start_in_px": round(t[0], 1), "end_in_px": round(length - t[1], 1),
            "ratio": round(ratio, 3), "spread_px": [round(x, 2) for x in spread], "rows": used}
    ok = min(used) >= len(rows) // 2 and max(spread) <= 2.0 and 0.80 <= ratio <= 0.97 and t[0] >= 0 and t[1] <= length
    if not ok:
        return None, None, info
    return tuple(R + d * t[0]), tuple(R + d * t[1]), info


def line_points(right, left, n=N_KPT):
    r, l = np.asarray(right, float), np.asarray(left, float)
    return np.stack([r + (l - r) * k / (n - 1) for k in range(n)])


def occlusion_scores(rgb, ref, pts, half=(5, 4)):
    """키포인트별 첫 프레임 대비 차이(0..255). 전역 밝기 변화는 영상 전체 중앙값 차이로 뺀다."""
    a = cv2.cvtColor(rgb, cv2.COLOR_RGB2LAB).astype(np.float32)
    b = cv2.cvtColor(ref, cv2.COLOR_RGB2LAB).astype(np.float32)
    a[..., 0] -= np.median(a[..., 0]) - np.median(b[..., 0])
    out = []
    hx, hy = half
    for x, y in pts:
        x, y = int(round(x)), int(round(y))
        pa = a[max(0, y - hy):y + hy + 1, max(0, x - hx):x + hx + 1]
        pb = b[max(0, y - hy):y + hy + 1, max(0, x - hx):x + hx + 1]
        if pa.size == 0:
            out.append(255.0)
            continue
        d = np.abs(pa - pb)
        out.append(float(np.median(d[..., 0] + 0.5 * (d[..., 1] + d[..., 2]))))
    return np.asarray(out)


def yolo_line(pts, vis, size=(640, 480), pad=BOX_PAD, bar=None):
    """한 줄 라벨: 상자 + 키포인트 2N 개. 앞 N 개 = 선 위치(가려도 v=2, 위치 학습), 뒤 N 개 = 같은 위치, 가리면 v=0
    (그 점의 신뢰도가 '보임 확률'로 학습됨). bar = 막대 양 끝(2,2): 상자는 잘라 낸 선이 아니라 막대 끝 기준으로 잡는다."""
    w, h = size
    box = pts if bar is None else np.asarray(bar, float)
    x0, y0 = box[:, 0].min() - pad[0], box[:, 1].min() - pad[1]
    x1, y1 = box[:, 0].max() + pad[2], box[:, 1].max() + pad[3]
    x0, y0, x1, y1 = max(0, x0), max(0, y0), min(w - 1, x1), min(h - 1, y1)
    vals = [f"{v:.6f}" for v in ((x0 + x1) / 2 / w, (y0 + y1) / 2 / h, (x1 - x0) / w, (y1 - y0) / h)]
    for (x, y), v in list(zip(pts, [True] * len(pts))) + list(zip(pts, vis)):
        vals += [f"{x / w:.6f}", f"{y / h:.6f}", "2" if v else "0"]
    return "0 " + " ".join(vals)


def arm_cutout(rgb, ref, thr=35):
    """첫 프레임 대비 크게 달라진 가장 큰 덩어리(= 팔)를 RGBA 로 잘라낸다. 없으면 None.
    배경(회색 타공판)은 노출 변화로도 달라지므로 전역 밝기를 맞추고, 팔 색(보라·빨강 = 채도 높음, 서보 = 아주 어두움)만 씨앗으로 쓴다."""
    a = cv2.cvtColor(rgb, cv2.COLOR_RGB2LAB).astype(np.float32)
    b = cv2.cvtColor(ref, cv2.COLOR_RGB2LAB).astype(np.float32)
    a[..., 0] -= np.median(a[..., 0]) - np.median(b[..., 0])
    d = np.abs(a - b)
    changed = (d[..., 0] + 0.5 * (d[..., 1] + d[..., 2])) > thr
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    armish = (hsv[..., 1] > 70) | (hsv[..., 2] < 40)
    m = (changed & armish).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    m = cv2.dilate(m, np.ones((3, 3), np.uint8)) & changed.astype(np.uint8)  # 흰 케이블·서보 가장자리 조금 포함
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    x, y, w, h, area = st[k]
    if not 4000 <= area <= 70000:
        return None
    blob = (lab[y:y + h, x:x + w] == k).astype(np.uint8)
    cnts, _ = cv2.findContours(blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(blob, cnts, -1, 1, -1)  # 구멍 메우기
    alpha = blob.astype(np.float32)
    return np.dstack([rgb[y:y + h, x:x + w].astype(np.float32), alpha])


def hand_cutout(rng, size=1.0):
    """살색 손(손바닥 + 손가락 4~5개) + 가끔 어두운 소매. 실제 손 사진이 없어서 단순 도형."""
    s = rng.uniform(0.45, 0.95) * size
    W = H = int(260 * s)
    alpha = np.zeros((H, W), np.uint8)
    cx, cy = W // 2, int(H * 0.62)
    cv2.ellipse(alpha, (cx, cy), (int(42 * s), int(52 * s)), 0, 0, 360, 255, -1)
    for j in range(rng.integers(4, 6)):
        ang = np.radians(-110 + j * 20 + rng.normal(0, 4))
        ln = rng.uniform(55, 80) * s
        p0 = (int(cx + 30 * s * np.cos(ang)), int(cy + 40 * s * np.sin(ang)))
        p1 = (int(p0[0] + ln * np.cos(ang)), int(p0[1] + ln * np.sin(ang)))
        cv2.line(alpha, p0, p1, 255, int(rng.uniform(13, 18) * s))
    hsv = np.full((H, W, 3), (rng.uniform(5, 18), rng.uniform(70, 140), rng.uniform(120, 220)), np.float32)
    rgb = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2RGB).astype(np.float32)
    yy = np.linspace(-1, 1, H)[:, None]
    rgb *= (1 + 0.15 * yy)[..., None]
    rgb += rng.normal(0, 5, rgb.shape)
    if rng.random() < 0.6:  # 소매: 손목 아래쪽
        sleeve = np.zeros_like(alpha)
        cv2.rectangle(sleeve, (cx - int(40 * s), cy + int(40 * s)), (cx + int(40 * s), H), 255, -1)
        alpha = np.maximum(alpha, sleeve)
        rgb[sleeve > 0] = rng.uniform(20, 90)
    a = cv2.GaussianBlur(alpha, (5, 5), 0).astype(np.float32) / 255
    out = np.dstack([np.clip(rgb, 0, 255), a])
    M = cv2.getRotationMatrix2D((W / 2, H / 2), rng.uniform(-180, 180), 1.0)
    return cv2.warpAffine(out, M, (W, H))


def paste(img, cut, pts, rng):
    """cut(RGBA) 을 막대 위 임의 점에 겹치게 붙이고, 각 키포인트가 가려졌는지(알파 평균 > 0.5) 돌려준다."""
    h, w = img.shape[:2]
    c = cut.copy()
    sc = rng.uniform(0.7, 1.2)
    c = cv2.resize(c, None, fx=sc, fy=sc)
    M = cv2.getRotationMatrix2D((c.shape[1] / 2, c.shape[0] / 2), rng.uniform(-35, 35), 1.0)
    c = cv2.warpAffine(c, M, (c.shape[1], c.shape[0]))
    ys, xs = np.nonzero(c[..., 3] > 0.5)
    if len(xs) == 0:
        return img, np.zeros(len(pts), bool)
    j = rng.integers(len(xs))
    t = rng.uniform(-0.1, 1.1)
    target = pts[0] + (pts[-1] - pts[0]) * t + rng.normal(0, 4, 2)
    ox, oy = int(target[0] - xs[j]), int(target[1] - ys[j])
    layer = np.zeros((h, w, 4), np.float32)
    x0, y0 = max(0, ox), max(0, oy)
    x1, y1 = min(w, ox + c.shape[1]), min(h, oy + c.shape[0])
    if x1 <= x0 or y1 <= y0:
        return img, np.zeros(len(pts), bool)
    layer[y0:y1, x0:x1] = c[y0 - oy:y1 - oy, x0 - ox:x1 - ox]
    a = cv2.GaussianBlur(layer[..., 3], (3, 3), 0)[..., None]
    out = img.astype(np.float32) * (1 - a) + layer[..., :3] * a
    occ = []
    for x, y in pts:
        x, y = int(round(x)), int(round(y))
        occ.append(float(a[max(0, y - 2):y + 3, max(0, x - 4):x + 5].mean()) > 0.5)
    return np.clip(out, 0, 255).astype(np.uint8), np.asarray(occ)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--datasets", nargs="+", default=["datasets/real_tplate_v1", "datasets/real_tplate_v3"])
    ap.add_argument("--out", default="datasets/tplate_yolo/top")
    ap.add_argument("--every", type=int, default=6, help="프레임 간격(가림 프레임은 2배 자주)")
    ap.add_argument("--occ-thr", type=float, default=28.0)
    ap.add_argument("--synthetic", type=float, default=0.8, help="실물 1장당 합성 가림 장 수(평균)")
    ap.add_argument("--val-episodes", default="real_tplate_v1:26,27,28;real_tplate_v3:0,1")
    a = ap.parse_args()
    out = ROOT / a.out
    val = {}
    for part in a.val_episodes.split(";"):
        name, eps = part.split(":")
        val[name] = {int(e) for e in eps.split(",")}
    det = SeamDetector()
    meta = {"n_kpt": N_KPT, "occ_thr": a.occ_thr, "episodes": []}
    for split in ("train", "val"):
        (out / "images" / split).mkdir(parents=True, exist_ok=True)
        (out / "labels" / split).mkdir(parents=True, exist_ok=True)
    rng = random.Random(0)
    nrng = np.random.default_rng(0)
    cutouts = {"train": [], "val": []}
    clean = []  # (split, stem, pts, bar) 가림 없는 실물 프레임 → 합성 바탕
    for root in a.datasets:
        name = Path(root).name
        eps = episodes(root)
        for ep, row in eps.iterrows():
            split = "val" if ep in val.get(name, set()) else "train"
            ref, pts, kept, occ_frames = None, None, 0, 0
            for i, rgb in iter_frames(root, row):
                if ref is None:
                    d = det.detect(rgb)
                    if not d["ok"]:
                        print(f"{name} ep{ep}: 첫 프레임 검출 실패 score={d['score']:.2f} → 건너뜀", flush=True)
                        break
                    bar = refine_ends(rgb, d["right"], d["left"])
                    right, left, clip = clip_to_plate(rgb, *bar)
                    if right is None:
                        print(f"{name} ep{ep}: 바닥판 옆변을 못 찾음 {clip} → 건너뜀", flush=True)
                        break
                    ref, pts = rgb, line_points(right, left)
                    score0 = d["score"]
                if i % 45 == 20 and len(cutouts[split]) < 400:
                    cut = arm_cutout(rgb, ref)
                    if cut is not None:
                        cutouts[split].append(cut)
                s = occlusion_scores(rgb, ref, pts)
                vis = s < a.occ_thr
                busy = not vis.all()
                if i % (a.every // 2 if busy else a.every) and i != 0:
                    continue
                if not busy and rng.random() < 0.5:  # 안 가린 프레임은 비슷비슷 → 절반만
                    continue
                stem = f"{name}_ep{ep:03d}_{i:05d}"
                cv2.imwrite(str(out / "images" / split / f"{stem}.jpg"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                            [cv2.IMWRITE_JPEG_QUALITY, 92])
                (out / "labels" / split / f"{stem}.txt").write_text(yolo_line(pts, vis, bar=bar) + "\n")
                kept += 1
                occ_frames += busy
                if not busy:
                    clean.append((split, stem, pts, bar))
            if pts is not None:
                meta["episodes"].append({"dataset": name, "episode": int(ep), "split": split, "score0": score0,
                                         "right": pts[0].tolist(), "left": pts[-1].tolist(), "clip": clip,
                                         "frames": kept, "occluded_frames": occ_frames})
                print(f"{name} ep{ep} {split}: score0={score0:.2f} 저장 {kept}장(가림 {occ_frames})", flush=True)
    print(f"팔 조각 train {len(cutouts['train'])} val {len(cutouts['val'])}", flush=True)
    n_syn = {"train": 0, "val": 0}
    for split, stem, pts, bar in clean:
        k = int(a.synthetic) + (rng.random() < a.synthetic - int(a.synthetic))
        if not cutouts[split]:
            continue
        base = cv2.cvtColor(cv2.imread(str(out / "images" / split / f"{stem}.jpg")), cv2.COLOR_BGR2RGB)
        for j in range(k):
            img, occ = base, np.zeros(len(pts), bool)
            for _ in range(1 + (rng.random() < 0.3)):
                cut = hand_cutout(nrng) if rng.random() < 0.3 else cutouts[split][rng.randrange(len(cutouts[split]))]
                img, o = paste(img, cut, pts, nrng)
                occ |= o
            sstem = f"syn_{stem}_{j}"
            cv2.imwrite(str(out / "images" / split / f"{sstem}.jpg"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR),
                        [cv2.IMWRITE_JPEG_QUALITY, 92])
            (out / "labels" / split / f"{sstem}.txt").write_text(yolo_line(pts, ~occ, bar=bar) + "\n")
            n_syn[split] += 1
    meta["synthetic"] = n_syn
    print(f"합성 가림 {n_syn}", flush=True)
    flip = list(range(N_KPT))[::-1] + list(range(N_KPT, 2 * N_KPT))[::-1]
    (out / "data.yaml").write_text(
        f"path: {out}\ntrain: images/train\nval: images/val\nkpt_shape: [{2 * N_KPT}, 3]\n"
        f"flip_idx: {flip}\nnames:\n  0: tplate_seam\n")
    (out / "meta.json").write_text(json.dumps(meta, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
