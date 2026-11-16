"""카메라 영상을 학습 때 밝기·색과 맞추는 실행용 필터 (11-12). 녹화·학습 데이터는 건드리지 않는다.

학습 데이터셋 각 에피소드 첫 프레임의 중앙값(= 학습 때 시작 장면)을 기준으로, 실행 시작 때(팔이 시작 자세에
온 뒤) 들어온 첫 프레임과 비교해 배율을 구하고, 그 실행 동안 그 카메라의 모든 프레임에 곱한다.

- 상단(top): 위치별 밝기 배율 지도(조명이 한쪽만 어두운 것) × 색(R/G/B)별 배율 3개.
- 손목(wrist): 화면이 팔 자세에 따라 바뀌므로 위치별 지도 없이 색(R/G/B)별 전체 배율 3개만.
- 비교는 '배경'에서만 한다: 학습 에피소드끼리 거의 안 변하는 픽셀(판 위치·팔이 바뀌는 곳 제외),
  팔(분홍/보라)이 아닌 곳, 지금과 학습의 내용이 같은 곳(배율이 주변·전체와 크게 다르면 뺌).
- 위치별 배율은 20 px 칸마다 중앙값 → 빈 칸은 주변으로 채움 → 부드럽게(가우시안 σ 40 px) 펴서,
  조명 차만 고치고 물체 모양은 건드리지 않는다. 밝기 배율 0.7~1.5, 색 배율 0.85~1.15 로 제한.
- 배경이 너무 적으면(손목이 학습 때와 다른 곳을 보는 등) 그 카메라는 보정하지 않는다(배율 1).
- 실행 중에는 다시 맞추지 않는다(팔이 움직이면 비교가 틀어지므로 시작 프레임 한 번만).
- 기준 영상은 datasets/<원본>/meta/light_ref_<role>.npz 에 저장해 두고 다시 쓴다
  (_mark / _cut 데이터셋은 영상에 표시가 그려져 있으므로 원본 데이터셋으로 만든다).
- 11-12 오프라인 측정: T자 ACT 는 상단 밝기 ±20% 에 오차가 거의 안 변했다(0.96° → 0.97°). 이 필터는
  조명 차를 줄이는 안전장치이지 성능을 크게 올리는 장치는 아니다 — 판 위치를 학습 때와 맞추는 게 더 중요.

    .venv/bin/python -m weldbot.light_match real_tplate_v4 [--role wrist]   # 기준 만들기 + 지금 카메라와 비교
"""
from __future__ import annotations

from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BLOCK = 20          # px, 배율을 재는 칸 (11-12 비교: 20 px·σ 40 이 큰 차를 가장 줄임)
SIGMA = 40.0        # px, 배율 지도를 펴는 정도
GAIN_RANGE = (0.7, 1.5)
COLOR_RANGE = (0.85, 1.15)
STATIC_MAD = 6.0    # 학습 에피소드 사이 밝기 변동(중앙 절대 편차)이 이보다 작으면 배경
MIN_VALID = 0.05    # 비교에 쓸 수 있는 배경 픽셀이 화면의 이 비율보다 적으면 보정 안 함
SPATIAL = {"top": True, "wrist": False}


def raw_dataset(name: str) -> str:
    for suffix in ("_mark", "_cut"):
        base = name.removesuffix(suffix)
        if base != name and (ROOT / "datasets" / base / "meta/info.json").exists():
            return raw_dataset(base)
    return name


def luma(img):
    img = img.astype(np.float32)
    return 0.299 * img[..., 0] + 0.587 * img[..., 1] + 0.114 * img[..., 2]


def arm_mask(img):
    """분홍/보라 팔 부품 (HSV 채도 높고 색상이 자주~빨강)."""
    import cv2
    hsv = cv2.cvtColor(np.clip(img, 0, 255).astype(np.uint8), cv2.COLOR_RGB2HSV)
    h, s = hsv[..., 0], hsv[..., 1]
    return (s > 70) & ((h > 125) | (h < 8))


def build_reference(dataset: str, role: str = "top", force: bool = False):
    """학습 첫 프레임들의 중앙값과 배경 마스크. 캐시: datasets/<원본>/meta/light_ref_<role>.npz"""
    name = raw_dataset(dataset)
    cache = ROOT / "datasets" / name / "meta" / f"light_ref_{role}.npz"
    if cache.exists() and not force:
        z = np.load(cache)
        return {"ref": z["ref"], "static": z["static"], "dataset": name, "episodes": int(z["episodes"]), "role": role}
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    ds = LeRobotDataset(f"danny1002/{name}", root=ROOT / "datasets" / name, video_backend="pyav")
    starts = ds.meta.episodes["dataset_from_index"]
    stack = np.stack([(ds[int(i)][f"observation.images.{role}"].permute(1, 2, 0).numpy() * 255).astype(np.uint8)
                      for i in starts])
    ref = np.median(stack, 0).astype(np.uint8)
    y = np.stack([luma(f) for f in stack])
    mad = np.median(np.abs(y - np.median(y, 0)), 0)
    static = (mad < STATIC_MAD) & ~arm_mask(ref) & ~np.any([arm_mask(f) for f in stack], 0)
    np.savez_compressed(cache, ref=ref, static=static, episodes=len(stack))
    return {"ref": ref, "static": static, "dataset": name, "episodes": len(stack), "role": role}


def _valid(ref, static, cur):
    ry, cy = luma(ref), luma(cur)
    return static & ~arm_mask(cur) & (ry > 12) & (cy > 12) & (ry < 245) & (cy < 245)


def fit_gain(ref, static, cur):
    """위치별 밝기 배율 지도 (H, W) float32: cur 의 밝기를 ref 처럼."""
    import cv2
    ry, cy = luma(ref) + 1.0, luma(cur) + 1.0
    valid = _valid(ref, static, cur)
    ratio = ry / cy
    H, W = ry.shape
    gh, gw = H // BLOCK, W // BLOCK
    grid = np.full((gh, gw), np.nan, np.float32)
    for i in range(gh):
        for j in range(gw):
            sl = (slice(i * BLOCK, (i + 1) * BLOCK), slice(j * BLOCK, (j + 1) * BLOCK))
            v = valid[sl]
            if v.mean() > 0.3:
                r = ratio[sl][v]
                med = np.median(r)
                r = r[np.abs(np.log(r / med)) < 0.15]  # 내용이 바뀐 픽셀(새 물체 등) 제외
                if len(r) > 0.2 * v.size:
                    grid[i, j] = np.median(r)
    # 칸 단위 이상값(주변 중앙값과 20% 넘게 다름) 제거 → 빈 칸은 주변 평균으로 채움
    filled = np.where(np.isnan(grid), np.nanmedian(grid) if np.isfinite(grid).any() else 1.0, grid)
    local = cv2.medianBlur(filled.astype(np.float32), 3)
    grid[np.abs(np.log(np.where(np.isnan(grid), local, grid) / local)) > 0.2] = np.nan
    known = ~np.isnan(grid)
    if known.sum() < 4:
        return np.ones((H, W), np.float32), {"blocks": int(known.sum()), "ok": False}
    g = np.where(known, grid, 0).astype(np.float32)
    w = known.astype(np.float32)
    for _ in range(200):  # 정규화 컨볼루션으로 빈 칸 채우기
        if (w > 0).all():
            break
        gb, wb = cv2.blur(g, (3, 3)), cv2.blur(w, (3, 3))
        fill = (w == 0) & (wb > 0)
        g[fill], w[fill] = gb[fill] / wb[fill], 1.0
    gain = cv2.resize(g, (W, H), interpolation=cv2.INTER_CUBIC)
    gain = cv2.GaussianBlur(gain, (0, 0), SIGMA)
    gain = np.clip(gain, *GAIN_RANGE).astype(np.float32)
    return gain, {"blocks": int(known.sum()), "of": gh * gw, "ok": True,
                  "gain_median": round(float(np.median(gain)), 3),
                  "gain_min": round(float(gain.min()), 3), "gain_max": round(float(gain.max()), 3)}


def fit_color(ref, static, cur, rng=COLOR_RANGE):
    """색(R/G/B)별 전체 배율 3개: 배경에서 ref/cur 비의 중앙값(내용이 바뀐 픽셀은 뺌)."""
    valid = _valid(ref, static, cur)
    if valid.mean() < MIN_VALID:
        return np.ones(3, np.float32), {"ok": False, "valid": round(float(valid.mean()), 3)}
    r = (ref[valid].astype(np.float32) + 1.0) / (cur[valid].astype(np.float32) + 1.0)   # (N, 3)
    lum = np.median(r, 1)
    keep = np.abs(np.log(lum / np.median(lum))) < 0.15
    if keep.mean() < 0.3:  # 배경 픽셀 대부분이 서로 다른 배율 → 같은 장면이 아님
        return np.ones(3, np.float32), {"ok": False, "valid": round(float(valid.mean()), 3),
                                        "consistent": round(float(keep.mean()), 3)}
    c = np.clip(np.median(r[keep], 0), *rng).astype(np.float32)
    return c, {"ok": True, "valid": round(float(valid.mean()), 3), "rgb": [round(float(v), 3) for v in c]}


def fit(ref, static, cur, spatial=True):
    """카메라 하나의 보정 배율 (H, W, 3): 위치별 밝기 지도(spatial) × 색별 배율. 반환 (gain, info)."""
    H, W = cur.shape[:2]
    if spatial:
        lum, info = fit_gain(ref, static, cur)
        lit = np.clip(cur.astype(np.float32) * lum[..., None], 0, 255)
        color, cinfo = fit_color(ref, static, lit, COLOR_RANGE)
    else:
        lum, info = np.ones((H, W), np.float32), {"ok": True, "spatial": False}
        color, cinfo = fit_color(ref, static, cur, GAIN_RANGE)  # 손목: 밝기+색을 색별 배율 3개로
        info["ok"] = cinfo["ok"]
    info["color"] = cinfo
    return (lum[..., None] * color[None, None, :]).astype(np.float32), info


def apply(img, gain):
    g = gain if gain.ndim == 3 else gain[..., None]
    return np.clip(img.astype(np.float32) * g, 0, 255).astype(np.uint8)


def diff(ref, img, cell=None):
    """배경에서 지금-학습 차: 밝기 평균, 칸별 절대 차의 중앙값·최대, R/G/B 평균 차."""
    cell = cell or max(80, img.shape[1] // 8)
    ry, cy = luma(ref["ref"]), luma(img)
    m = ref["static"] & ~arm_mask(img)
    if m.mean() < MIN_VALID:
        return {"mean": None, "cells": 0}
    H, W = ry.shape
    cells = []
    for y in range(0, H, cell):
        for x in range(0, W, cell):
            mm = m[y:y + cell, x:x + cell]
            if mm.mean() > 0.3:
                cells.append(float(cy[y:y + cell, x:x + cell][mm].mean() - ry[y:y + cell, x:x + cell][mm].mean()))
    cells = np.array(cells) if cells else np.zeros(1)
    rgb = img[m].astype(np.float32).mean(0) - ref["ref"][m].astype(np.float32).mean(0)
    return {"mean": round(float((cy - ry)[m].mean()), 2), "abs_median": round(float(np.median(np.abs(cells))), 2),
            "abs_max": round(float(np.abs(cells).max()), 2), "cells": len(cells),
            "rgb": [round(float(v), 2) for v in rgb]}


_diff = diff  # 예전 이름


def install(dataset: str, roles=("top", "wrist"), log=print):
    """SO102Follower.get_observation 에 끼워 넣는다: 카메라마다 첫 관측으로 배율을 맞추고, 그 뒤 모든 프레임에 적용.
    용접선 표시(seam_endpoint.install)보다 먼저 설치하면 YOLO·표시도 보정된 영상을 본다. 반환: 보고 dict(실행 후 채워짐)."""
    from lerobot_robot_so102 import SO102Follower
    refs, report = {}, {}
    for role in roles:
        t0 = time.time()
        try:
            refs[role] = build_reference(dataset, role)
        except Exception as exc:  # 기준을 못 만들면 그 카메라는 보정 안 함(실행은 계속)
            log(f"밝기 맞춤({role}) 기준 실패 — 보정 안 함: {exc!r}")
            continue
        r = refs[role]
        report[role] = {"dataset": r["dataset"]}
        log(f"밝기 맞춤 기준({role}): {r['dataset']} 첫 프레임 {r['episodes']}장, 배경 {r['static'].mean() * 100:.0f}% "
            f"({time.time() - t0:.1f}초)")
    original_get = SO102Follower.get_observation
    gains = {}

    def get_observation(self):
        obs = original_get(self)
        out = None
        for role, ref in refs.items():
            img = obs.get(role)
            if img is None:
                continue
            if role not in gains:
                gain, info = fit(ref["ref"], ref["static"], img, SPATIAL.get(role, False))
                if not info.get("ok"):
                    gain = None
                after = diff(ref, apply(img, gain)) if gain is not None else None
                gains[role] = gain
                report[role].update(info, before=diff(ref, img), after=after)
                b = report[role]["before"]
                if gain is None:
                    log(f"밝기 맞춤({role}): 학습 때와 같은 배경을 충분히 못 찾음 — 보정 안 함 ({info.get('color')})")
                else:
                    a = after
                    log(f"밝기 맞춤({role}): 배율 {gain.min():.2f}~{gain.max():.2f}, 색 {info['color'].get('rgb')}, "
                        f"배경 밝기 차 {b['mean']:+.1f} → {a['mean']:+.1f}, RGB 차 {b['rgb']} → {a['rgb']}")
            if gains[role] is not None:
                out = out if out is not None else dict(obs)
                out[role] = apply(img, gains[role])
        return out if out is not None else obs

    SO102Follower.get_observation = get_observation
    return report


def main():
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset")
    ap.add_argument("--role", default="top", choices=["top", "wrist"])
    ap.add_argument("--force", action="store_true", help="기준 다시 만들기")
    ap.add_argument("--out", type=Path, help="비교 이미지(학습 | 지금 | 보정 후) 저장 경로")
    a = ap.parse_args()
    sys.path.insert(0, str(ROOT))
    ref = build_reference(a.dataset, a.role, a.force)
    from lerobot_camera_weldbot_zmq import WeldbotZMQCamera, WeldbotZMQCameraConfig
    w, h = ref["ref"].shape[1], ref["ref"].shape[0]
    cam = WeldbotZMQCamera(WeldbotZMQCameraConfig(role=a.role, width=w, height=h, fps=30))
    cam.connect()
    try:
        img = cam.async_read()
    finally:
        cam.disconnect()
    gain, info = fit(ref["ref"], ref["static"], img, SPATIAL[a.role])
    print(f"기준 {ref['dataset']} {a.role} ({ref['episodes']}장), 배경 {ref['static'].mean() * 100:.0f}%, {info}")
    print("보정 전:", diff(ref, img))
    print("보정 후:", diff(ref, apply(img, gain)) if info.get("ok") else "보정 안 함")
    if a.out:
        import cv2
        sheet = np.hstack([ref["ref"], img, apply(img, gain)])[..., ::-1]
        cv2.imwrite(str(a.out), sheet)
        print(a.out)


if __name__ == "__main__":
    main()
