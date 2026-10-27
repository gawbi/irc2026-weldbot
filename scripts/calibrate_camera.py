"""고정 상단 카메라 외부 캘리브레이션 → config/camera_calibration.json (서버 /api/scan?source=camera 가 사용).

테이블 위 알려진 위치에 ArUco 마커(DICT_4X4_50, ID 0~3) 4장을 붙인다(마커 중심 좌표, 로봇 베이스 원점, m):
  ID0 (0.15, -0.12)  ID1 (0.15, 0.12)  ID2 (0.40, -0.12)  ID3 (0.40, 0.12)   (config/aruco_layout.json 로 변경 가능)
내부 파라미터는 --fx 미지정 시 FOV 추정(--hfov, 기본 70°). 정밀하면 체커보드로 K 를 따로 구해 --K 로.

  python scripts/calibrate_camera.py --device /dev/video0 [--hfov 70] [--save-image]
  python scripts/calibrate_camera.py --image sample.jpg   # 파일로 테스트

출력 R, t 는 MuJoCo 카메라 규약(카메라 -z 전방, +y 위; R = 카메라→월드)으로 저장 → weldbot.render.pixel_to_plane 과 호환.
"""
import argparse
import json
import math
import os
import sys

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_LAYOUT = {"0": [0.15, -0.12], "1": [0.15, 0.12], "2": [0.40, -0.12], "3": [0.40, 0.12]}


def detect(img_bgr):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
    corners, ids, _ = det.detectMarkers(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY))
    out = {}
    if ids is not None:
        for c, i in zip(corners, ids.ravel()):
            out[str(int(i))] = c[0].mean(axis=0)
    return out


def solve(img_bgr, layout, K=None, hfov=70.0):
    h, w = img_bgr.shape[:2]
    if K is None:
        f = 0.5 * w / math.tan(math.radians(hfov) / 2)
        K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
    found = detect(img_bgr)
    common = [k for k in layout if k in found]
    if len(common) < 4:
        raise RuntimeError(f"마커 4개 필요, 검출 {sorted(found)}")
    obj = np.array([[*layout[k], 0.0] for k in common], np.float64)
    pix = np.array([found[k] for k in common], np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, pix, K, None, flags=cv2.SOLVEPNP_IPPE)
    R_wc, _ = cv2.Rodrigues(rvec)                 # 월드→카메라(OpenCV)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, None)
    err = float(np.linalg.norm(proj[:, 0] - pix, axis=1).mean())
    R_cw_cv = R_wc.T
    center = (-R_cw_cv @ tvec).ravel()
    R_mj = R_cw_cv @ np.diag([1.0, -1.0, -1.0])   # OpenCV(x오,y아래,z앞) → MuJoCo(x오,y위,z뒤)
    return {"K": K.tolist(), "R": R_mj.tolist(), "t": center.tolist(), "reproj_px": round(err, 3),
            "markers": common, "image_size": [w, h]}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="/dev/video0")
    ap.add_argument("--image")
    ap.add_argument("--hfov", type=float, default=70.0)
    ap.add_argument("--K", help="JSON 3x3")
    ap.add_argument("--save-image", action="store_true")
    a = ap.parse_args()
    lp = os.path.join(ROOT, "config", "aruco_layout.json")
    layout = json.load(open(lp)) if os.path.exists(lp) else DEFAULT_LAYOUT
    if a.image:
        img = cv2.imread(a.image)
    else:
        cap = cv2.VideoCapture(a.device)
        for _ in range(5):
            ok, img = cap.read()
        cap.release()
        if not ok:
            sys.exit("카메라 프레임 없음")
    # 모서리 16점 + IPPE + LM (weldbot.camcal.solve_extrinsics). 중심 4점(solve)은 좁은 화각에서 3° 오차(E49b)
    h, w = img.shape[:2]
    if a.K:
        K = np.array(json.loads(a.K), float)
    else:
        f = 0.5 * w / math.tan(math.radians(a.hfov) / 2)
        K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
    sys.path.insert(0, ROOT)
    from weldbot.camcal import solve_extrinsics
    R, t, inf = solve_extrinsics(img[:, :, ::-1], K)
    res = {"K": K.tolist(), "R": np.asarray(R).tolist(), "t": np.asarray(t).tolist(), "reproj_px": inf["reproj_px"],
           "markers": inf["markers"], "orientation_deg": inf["orientation_deg"], "image_size": [w, h]}
    os.makedirs(os.path.join(ROOT, "config"), exist_ok=True)
    json.dump(res, open(os.path.join(ROOT, "config", "camera_calibration.json"), "w"), indent=1)
    print("저장: config/camera_calibration.json, 재투영오차", res["reproj_px"], "px, 카메라 위치", np.round(res["t"], 3))
    if a.save_image:
        cv2.imwrite(os.path.join(ROOT, "experiments", "camera_calib_view.jpg"), img)
