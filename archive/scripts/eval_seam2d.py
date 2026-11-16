"""영상만으로 2D 용접선(weldbot/seam2d.py) 정확도 — 시뮬 상단·손목 카메라, block_pac 무작위 배치.

정답은 평가에만 쓴다: 3D 용접선(CAD)을 그 카메라로 투영한 2D 선분. 오차 = 검출 선분 양 끝점의 정답 선분까지 거리(px)
평균·최대 + 각도 차. 입력 영상·정답은 서버 손목 스캔 자세로 렌더(scripts 실행 중 서버 필요 없음 — 자세는 --gt 에 기록).

  python scripts/eval_seam2d.py <dir>      # <dir>/NN_{top_cam,wrist_cam_real}.png + gt.json → <dir>/det_*.png, result.json
"""
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from weldbot.seam2d import detect_seam_2d, draw_seam  # noqa: E402


def seg_dist(p, a, b):
    a, b, p = map(lambda v: np.asarray(v, float), (a, b, p))
    t = np.clip((p - a) @ (b - a) / max((b - a) @ (b - a), 1e-9), 0, 1)
    return float(np.linalg.norm(a + t * (b - a) - p))


def score(det, gt):
    d = [seg_dist(p, *gt) for p in det] + [seg_dist(p, *det) for p in gt]
    v1, v2 = np.subtract(det[1], det[0]), np.subtract(gt[1], gt[0])
    ang = np.degrees(np.arccos(min(1.0, abs(v1 @ v2) / (np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-9))))
    return {"mean_px": round(float(np.mean(d)), 1), "max_px": round(float(np.max(d)), 1), "angle_deg": round(float(ang), 1)}


def main(root):
    meta = json.load(open(os.path.join(root, "gt.json")))
    rows = []
    for rec in meta:
        for cam in ("top_cam", "wrist_cam_real"):
            img = cv2.imread(os.path.join(root, f"{rec['i']:02d}_{cam}.png"))[:, :, ::-1]
            r = detect_seam_2d(img)
            gt = rec[cam][0]
            row = {"i": rec["i"], "cam": cam, "mode": r["mode"]}
            row.update(score(r["line"], gt) if r["line"] else {"mean_px": None})
            rows.append(row)
            vis = draw_seam(img, gt, (40, 220, 40), 3)
            vis = draw_seam(vis, r["line"], (255, 40, 40), 1)
            cv2.imwrite(os.path.join(root, f"det_{rec['i']:02d}_{cam}.png"), vis[:, :, ::-1])
            print(json.dumps(row))
    for cam in ("top_cam", "wrist_cam_real"):
        rs = [r for r in rows if r["cam"] == cam]
        ok = [r for r in rs if r["mean_px"] is not None and r["max_px"] <= 8 and r["angle_deg"] <= 5]
        print(f"{cam}: 성공(끝점 ≤8 px·각도 ≤5°) {len(ok)}/{len(rs)}, 평균 {np.mean([r['mean_px'] for r in rs if r['mean_px'] is not None]):.1f} px")
    json.dump(rows, open(os.path.join(root, "result.json"), "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1])
