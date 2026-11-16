"""실물 손목 카메라 분할 문턱 점검·추천(사람 작업: 실물 영상 문턱 조정).

1) 서버를 WELDBOT_DEBUG_DIR=<폴더> 로 띄우고 UI '손목 스캔'(또는 POST /api/scan?source=wrist) → <폴더>/wrist_<t>.png/.json
2) python scripts/wrist_seg_check.py <폴더>/wrist_<t>      (확장자 없이)
   → 색 차이(de)·밝기 하한(v_min) 격자마다 모델 정합 점수(+정답이 있으면 용접선 오차)를 표로, 가장 좋은 값의
     겹침 그림(<prefix>_seg.png)과 config/wrist_camera.json 에 넣을 "segmentation" 조각을 출력.
   --apply 를 주면 config/wrist_camera.json 에 바로 기록.
시험: python scripts/wrist_seg_check.py --selftest  (시뮬 영상으로 덤프를 만들어 같은 절차 실행)
"""
import argparse, json, os, sys
sys.path.insert(0, ".")
import weldbot  # noqa: F401  (EGL — mujoco 보다 먼저)
import cv2, mujoco, numpy as np
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.wristcam import CFG_PATH, robot_mask
from weldbot.wrist_locate import WristLocator

GRID_DE = (8.0, 11.0, 14.0, 18.0, 24.0)
GRID_V = (40.0, 60.0, 80.0)


def selftest_dump(prefix):
    from weldbot.render import CamRenderer
    from weldbot.weld_planner import WeldPlanner
    from weldbot.wristcam import hover_scan_pose
    true = {"kind": "lap", "x0": 0.276, "y0": -0.01, "yaw_deg": 5.0}
    m0 = build_model(make_workpiece("lap"), save=False, markers=True)
    q, _ = hover_scan_pose(WeldPlanner(m0, HOME_Q), make_workpiece("lap").seams[0])
    mt = build_model(make_workpiece(**true), save=False, markers=True)
    d = mujoco.MjData(mt); d.qpos[:6] = q; mujoco.mj_forward(mt, d)
    img = CamRenderer(mt, 640, 480).render(d, "wrist_cam_real")
    img = np.clip(img.astype(np.float32) * 0.8 + np.random.default_rng(0).normal(0, 6, img.shape), 0, 255).astype(np.uint8)  # 어둡게 + 잡음
    cv2.imwrite(prefix + ".png", img[:, :, ::-1])
    json.dump({"q_cam": np.round(q, 4).tolist(), "truth": true, "cad_kind": "lap", "center": [0.27, 0.0]}, open(prefix + ".json", "w"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("prefix", nargs="?")
    ap.add_argument("--kind", help="이음 종류(기본: 덤프의 cad_kind)")
    ap.add_argument("--apply", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        os.makedirs("experiments/wrist_seg_selftest", exist_ok=True)
        a.prefix = "experiments/wrist_seg_selftest/wrist_selftest"
        selftest_dump(a.prefix)
    if not a.prefix:
        ap.error("덤프 경로(prefix) 필요")
    img = cv2.cvtColor(cv2.imread(a.prefix + ".png"), cv2.COLOR_BGR2RGB)
    meta = json.load(open(a.prefix + ".json"))
    kind = a.kind or meta.get("cad_kind", "fillet")
    cx, cy = meta.get("center", [0.27, 0.0])
    m = build_model(make_workpiece(kind, cx, cy, 0.0), save=False, markers=True)    # 서버와 같은 보정(손-눈 보정 파일 포함)
    d = mujoco.MjData(m); d.qpos[:6] = meta["q_cam"]; mujoco.mj_forward(m, d)
    c = m.camera("wrist_cam_real").id
    rm = robot_mask(m, d, W=img.shape[1], H=img.shape[0])
    truth = meta.get("truth")
    rows = []
    for de in GRID_DE:
        for v in GRID_V:
            loc = WristLocator(kind, d.cam_xmat[c].reshape(3, 3), d.cam_xpos[c], float(m.cam_fovy[c]), center=(cx, cy))
            loc.seg_de, loc.seg_v = de, v
            try:
                r = loc.locate(img, rm)
            finally:
                loc.close()
            row = {"de": de, "v_min": v, "score": round(r["score"], 3), "x0": round(r["x0"], 4), "y0": round(r["y0"], 4),
                   "yaw": round(r["yaw_deg"], 2)}
            if truth and truth.get("kind"):
                from weldbot.vision import seam_error_mm
                tw = make_workpiece(truth["kind"], truth["x0"], truth["y0"], truth.get("yaw_deg", 0.0))
                row["seam_err_mm"] = round(seam_error_mm(r["seam"], tw.seams[0])["mean"], 2)
            rows.append(row)
            print(json.dumps(row, ensure_ascii=False), flush=True)
    best = max(rows, key=lambda r: r["score"])
    # 위치가 문턱에 따라 흔들리면(최고 점수 근처 해들의 퍼짐) 영상 조건이 나쁜 것 — 조명·노출부터 고칠 것
    near = [r for r in rows if r["score"] >= best["score"] - 0.02]
    spread = 1000 * max(np.hypot(r["x0"] - best["x0"], r["y0"] - best["y0"]) for r in near)
    loc = WristLocator(kind, d.cam_xmat[c].reshape(3, 3), d.cam_xpos[c], float(m.cam_fovy[c]), center=(cx, cy), fine=None)
    loc.seg_de, loc.seg_v = best["de"], best["v_min"]
    small = cv2.resize(img, (320, 240), interpolation=cv2.INTER_AREA)
    rms = cv2.resize(rm.astype(np.uint8), (320, 240), interpolation=cv2.INTER_NEAREST) > 0
    obs = loc.segment(small, ~rms) & ~rms
    seg = loc.render(best["x0"] - cx, best["y0"] - cy, best["yaw"]) >= 0
    loc.close()
    vis = small.copy()
    vis[obs] = (0.5 * vis[obs] + [0, 110, 0]).astype(np.uint8)                       # 초록 = 관측 공작물 마스크
    cnt, _ = cv2.findContours(seg.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cv2.drawContours(vis, cnt, -1, (255, 60, 60), 1)                                # 빨강 = 정합된 CAD 윤곽
    cv2.imwrite(a.prefix + "_seg.png", cv2.resize(vis, (640, 480), interpolation=cv2.INTER_NEAREST)[:, :, ::-1])
    snippet = {"segmentation": {"de": best["de"], "v_min": best["v_min"]}}
    print(f"\n최고: de={best['de']} v_min={best['v_min']} 점수 {best['score']}"
          + (f" 용접선 오차 {best['seam_err_mm']} mm" if "seam_err_mm" in best else "")
          + f" · 상위 해 위치 퍼짐 {spread:.1f} mm" + (" (2 mm 초과 — 조명·노출 먼저 점검)" if spread > 2 else ""))
    print(f"겹침 그림: {a.prefix}_seg.png (초록 = 관측 마스크, 빨강 = 정합 CAD 윤곽)")
    print("config/wrist_camera.json 에 넣을 값:", json.dumps(snippet, ensure_ascii=False))
    if a.apply:
        cfg = json.load(open(CFG_PATH, encoding="utf-8"))
        cfg.update(snippet)
        tmp = CFG_PATH + ".tmp"; json.dump(cfg, open(tmp, "w", encoding="utf-8"), ensure_ascii=False, indent=1); os.replace(tmp, CFG_PATH)
        print("기록 완료 → 서버 재시작 후 적용")
    json.dump({"rows": rows, "best": best, "spread_mm": round(spread, 2)}, open(a.prefix + "_segcheck.json", "w"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
