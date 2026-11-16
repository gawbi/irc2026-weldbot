"""시연 데이터 점검 (11-13): 이상한 시연 찾기 + 판 위치 지도. 데이터는 건드리지 않는다(보고만).

    .venv/bin/python scripts/demo_report.py real_tplate_v4      # outputs/eval/demo_report_real_tplate_v4.json
    .venv/bin/python scripts/demo_report.py real_corner3_v4     #  + docs/figures/plate_map_<이름>.png

시연마다: 길이, 레이저 구간(리더 그리퍼 명령 17 % 미만 = 버튼 눌림, 1 s 미만 눌림 무시·0.5 s 미만 뗌은 같은 눌림),
레이저 켜기까지 시간, 켠 시간, 끈 뒤 남은 시간, 시작 자세가 중앙값에서 벗어난 정도(°), 가장 빠른 관절 속도(°/s),
판 자리(config/splits/<이름>.json 의 positions), 시작 직후 멈춰 있던 시간.
이상 표시: 레이저 횟수가 정해진 수(T판 1, corner3 2)와 다름, 또는 어떤 값이 중앙값에서 MAD 의 3.5배 넘게 벗어남.
판 위치 지도: 학습 첫 프레임 중앙값(weldbot/light_match 기준 영상) 위에 시연별 용접선(시작 ● → 끝 ○)을 자리별로 그림.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
CLOSED = 17.0


def presses(grip, fps, closed=CLOSED, min_press_s=1.0, merge_s=0.5):
    """[(start_s, end_s)] 레이저 버튼 구간, 짧은 눌림 [(start_s, length_s)]"""
    on = np.asarray(grip) < closed
    segs, start, last = [], None, None
    for i, v in enumerate(on):
        t = i / fps
        if v:
            start = t if start is None else start
            last = t
        elif start is not None and t - last >= merge_s:
            segs.append((start, last + 1 / fps))
            start = None
    if start is not None:
        segs.append((start, last + 1 / fps))
    keep = [(round(a, 2), round(b, 2)) for a, b in segs if b - a >= min_press_s]
    blips = [(round(a, 2), round(b - a, 2)) for a, b in segs if b - a < min_press_s]
    return keep, blips


def expected_presses(name):
    return 1 if "tplate" in name else 2 if "corner3" in name else None


def analyse(dataset):
    import glob
    import pandas as pd
    root = ROOT / "datasets" / dataset
    fps = json.loads((root / "meta/info.json").read_text())["fps"]
    files = sorted(glob.glob(str(root / "data/*/*.parquet")))
    data = pd.concat([pd.read_parquet(f, columns=["episode_index", "frame_index", "action", "observation.state"]) for f in files])
    split_path = ROOT / "config/splits" / f"{dataset}.json"
    pos_of = {}
    if split_path.exists():
        for i, p in enumerate(json.loads(split_path.read_text(encoding="utf-8"))["positions"]):
            for e in p["episodes"]:
                pos_of[e] = (i, p["start"])
    rows = []
    for ep, g in data.groupby("episode_index"):
        g = g.sort_values("frame_index")
        act, st = np.stack(g["action"].values), np.stack(g["observation.state"].values)
        segs, blips = presses(act[:, 6], fps)
        speed = np.abs(np.diff(act[:, :6], axis=0)) * fps
        moving = np.flatnonzero(speed.max(1) > 5.0)
        rows.append({"episode": int(ep), "seconds": round(len(act) / fps, 2), "presses": segs, "blips": blips,
                     "laser_on_s": segs[0][0] if segs else None, "laser_s": round(sum(b - a for a, b in segs), 2),
                     "tail_s": round(len(act) / fps - segs[-1][1], 2) if segs else None,
                     "idle_start_s": round(float(moving[0]) / fps, 2) if len(moving) else None,
                     "max_speed": round(float(np.percentile(speed.max(1), 99.5)), 1), "start_state": st[0, :6],
                     "position": pos_of.get(int(ep), (None, None))[0]})
    start_med = np.median([r["start_state"] for r in rows], 0)
    for r in rows:
        r["start_dev"] = round(float(np.abs(r.pop("start_state") - start_med).max()), 2)
    want = expected_presses(dataset)
    keys = ["seconds", "laser_on_s", "laser_s", "tail_s", "idle_start_s", "max_speed", "start_dev"]
    stats = {}
    for k in keys:
        v = np.array([r[k] for r in rows if r[k] is not None], float)
        med = float(np.median(v))
        stats[k] = {"median": round(med, 2), "mad": round(float(np.median(np.abs(v - med))), 3),
                    "min": round(float(v.min()), 2), "max": round(float(v.max()), 2)}
    for r in rows:
        flags = []
        if want is not None and len(r["presses"]) != want:
            flags.append(f"레이저 {len(r['presses'])}번(정해진 수 {want})")
        if r["blips"]:
            flags.append("짧은 눌림 " + ", ".join(f"{a:.1f}초에 {d:.1f}초" for a, d in r["blips"]))
        for k in keys:
            if r[k] is None:
                continue
            z = abs(r[k] - stats[k]["median"]) / (1.4826 * stats[k]["mad"] + 1e-6)
            floor = {"start_dev": 3.0, "max_speed": 30.0, "seconds": 3.0, "laser_on_s": 2.0, "laser_s": 3.0,
                     "tail_s": 2.0, "idle_start_s": 1.5}[k]  # 중앙값과 이만큼도 안 다르면 표시 안 함
            if z > 3.5 and abs(r[k] - stats[k]["median"]) > floor:
                flags.append(f"{k} {r[k]} (중앙 {stats[k]['median']})")
        r["flags"] = flags
    return rows, stats, fps


def plate_map(dataset, out):
    """자리별 용접선을 학습 첫 프레임 중앙값 위에 그림(상단 카메라 원본 방향, 640x480)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager as fm
    from weldbot.light_match import build_reference
    for f in fm.findSystemFonts():
        if "NotoSansCJK" in f:
            fm.fontManager.addfont(f)
    plt.rcParams["font.family"] = ["Noto Sans CJK KR"] if any(x.name == "Noto Sans CJK KR" for x in fm.fontManager.ttflist) else ["DejaVu Sans"]
    report = json.loads((ROOT / "datasets" / f"{dataset}_mark" / "meta/trim_report.json").read_text(encoding="utf-8"))
    of = report["source_episode_of"]
    seam = {int(of[int(k)]): v for k, v in report["seam"]["per_episode"].items()}
    split = json.loads((ROOT / "config/splits" / f"{dataset}.json").read_text(encoding="utf-8"))
    ref = build_reference(dataset, "top")["ref"]
    gray = np.repeat((0.299 * ref[..., 0] + 0.587 * ref[..., 1] + 0.114 * ref[..., 2])[..., None], 3, 2).astype(np.uint8)
    fig, ax = plt.subplots(figsize=(9.6, 7.2), facecolor="#fcfcfb")
    ax.imshow(gray, alpha=0.55)
    val = set(split["splits"]["pos1"]["val"])
    held = set(split["splits"]["lpo"]["val_unseen"])
    for i, p in enumerate(split["positions"]):
        R = np.array([seam[e]["right"] for e in p["episodes"]])
        Lp = np.array([seam[e]["left"] for e in p["episodes"]])
        c = "#eb6834" if set(p["episodes"]) == held else "#2a78d6"
        for r, l in zip(R, Lp):
            ax.plot([r[0], l[0]], [r[1], l[1]], color=c, lw=1.2, alpha=0.55)
        ax.plot(R[:, 0], R[:, 1], "o", ms=8, color=c, mec="#fcfcfb", mew=1.5)
        ax.plot(Lp[:, 0], Lp[:, 1], "o", ms=8, mfc="#fcfcfb", mec=c, mew=2)
        m = R.mean(0)
        ax.annotate(f"{len(p['episodes'])}개", (m[0], m[1]), xytext=(0, -14), textcoords="offset points", ha="center",
                    fontsize=9, color="#1f1f1d", bbox={"boxstyle": "round,pad=0.15", "fc": "#fcfcfb", "ec": "none", "alpha": 0.8})
    R = np.array([seam[e]["right"] for e in seam])
    ax.set_title(f"{dataset}: 판 자리 {len(split['positions'])}곳 — 시작점 x {R[:, 0].min():.0f}~{R[:, 0].max():.0f}, "
                 f"y {R[:, 1].min():.0f}~{R[:, 1].max():.0f} px", fontsize=12, color="#1f1f1d", loc="left")
    ax.plot([], [], "o", ms=8, color="#2a78d6", mec="#fcfcfb", label="시작점(레이저 켜는 끝)")
    ax.plot([], [], "o", ms=8, mfc="#fcfcfb", mec="#2a78d6", mew=2, label="끝점")
    ax.plot([], [], "-", color="#eb6834", lw=2, label="LPO 에서 통째로 뺀 자리")
    ax.legend(frameon=True, facecolor="#fcfcfb", edgecolor="#e6e5e0", fontsize=9, loc="lower right")
    ax.set_xlim(0, 640)
    ax.set_ylim(480, 0)
    ax.set_xlabel("상단 카메라 x (px, 원본 방향 — 웹 화면은 180° 돌려 보여 줌)", color="#5f5e5a")
    ax.set_ylabel("y (px)", color="#5f5e5a")
    ax.tick_params(colors="#5f5e5a")
    for s in ax.spines.values():
        s.set_color("#c9c8c2")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset")
    ap.add_argument("--no-map", action="store_true")
    a = ap.parse_args()
    rows, stats, fps = analyse(a.dataset)
    out = ROOT / "outputs/eval" / f"demo_report_{a.dataset}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"dataset": a.dataset, "fps": fps, "stats": stats, "episodes": rows}, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    print(f"{a.dataset}: {len(rows)}개 시연")
    names = {"seconds": "길이(s)", "laser_on_s": "레이저 켜기까지(s)", "laser_s": "레이저 켠 시간(s)", "tail_s": "끈 뒤(s)",
             "idle_start_s": "시작 후 정지(s)", "max_speed": "최고 속도(°/s)", "start_dev": "시작 자세 차(°)"}
    for k, s in stats.items():
        print(f"  {names[k]:18s} 중앙 {s['median']:7.2f}  범위 {s['min']:7.2f} ~ {s['max']:7.2f}")
    flagged = [r for r in rows if r["flags"]]
    print(f"  이상 표시 {len(flagged)}개" + (":" if flagged else ""))
    for r in flagged:
        print(f"    ep{r['episode']:2d} (자리 {r['position']}): " + "; ".join(r["flags"]))
    if not a.no_map and (ROOT / "config/splits" / f"{a.dataset}.json").exists():
        print(" ", plate_map(a.dataset, ROOT / "docs/figures" / f"plate_map_{a.dataset}.png").relative_to(ROOT))
    print(" ", out.relative_to(ROOT))


if __name__ == "__main__":
    main()
