"""손목 카메라 렌즈 내부 파라미터(K·왜곡) 보정 — 손-눈 보정(handeye_real.py) 전에 한 번.
권장 카메라 Innomaker U20CAM-1080P(M12 f2.8, 대각 130°)는 왜곡이 커서, 보정 없이 핀홀로 쓰면 화면 가장자리에서 수 px~수십 px 틀어진다.

  1) 보드 출력:   python scripts/wrist_intrinsics.py --make-board   → docs/figures/charuco_board.png (A4, 100 % 배율로 인쇄)
                 인쇄 후 한 칸 길이를 자로 재서 --square-mm 로 넘긴다(기본 25 mm).
  2) 촬영·보정:   python scripts/wrist_intrinsics.py --device /dev/videoN [--n 25] [--apply]
                 보드를 화면 곳곳(특히 가장자리·모서리)에, 기울여서 비춘다. 1.5 초마다 코너가 충분히 보이면 자동 저장.
     또는:        python scripts/wrist_intrinsics.py --images 폴더   (미리 찍은 사진)
  결과: config/wrist_camera_intrinsics.json {K, dist, size, rms_px, fovy_deg_effective}.
       --apply: config/wrist_camera.json 의 fovy_deg 를 실제 세로 화각으로 맞춤(트윈 손목 카메라도 같은 화각).
  시험: python scripts/wrist_intrinsics.py --selftest  (알려진 왜곡으로 합성한 보드 영상 → 보정 → 왜곡 회복 확인)
"""
import argparse, glob, json, math, os, sys, time
sys.path.insert(0, ".")
import numpy as np, cv2

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "config", "wrist_camera_intrinsics.json")
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)      # 테이블 마커(4X4_50)와 다른 사전 — 섞여도 오검출 없음
COLS, ROWS = 7, 5


def board(square_mm=25.0):
    return cv2.aruco.CharucoBoard((COLS, ROWS), square_mm / 1000, square_mm * 0.75 / 1000, DICT)


def detect(img, b):
    det = cv2.aruco.CharucoDetector(b)
    gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY) if img.ndim == 3 else img
    cc, ids, _, _ = det.detectBoard(gray)
    if ids is None or len(ids) < 8:
        return None
    obj, imgp = b.matchImagePoints(cc, ids)
    return obj, imgp


def calibrate(views, size):
    obj = [o.astype(np.float32) for o, _ in views]; imgp = [i.astype(np.float32) for _, i in views]
    flags = cv2.CALIB_RATIONAL_MODEL                     # 광각(대각 130°): k1~k6 유리 모델
    rms, K, dist, _, _ = cv2.calibrateCamera(obj, imgp, size, None, None, flags=flags)
    fy = K[1, 1]
    return {"K": np.round(K, 4).tolist(), "dist": np.round(dist.ravel(), 6).tolist(), "size": list(size), "rms_px": round(float(rms), 3),
            "views": len(views), "fovy_deg_effective": round(math.degrees(2 * math.atan(size[1] / 2 / fy)), 2), "model": "opencv_rational"}


def save(res, apply):
    json.dump(res, open(OUT, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("저장:", OUT, "| 재투영 RMS", res["rms_px"], "px | 세로 화각(중심 기준)", res["fovy_deg_effective"], "°")
    if apply:
        from weldbot.wristcam import CFG_PATH
        cfg = json.load(open(CFG_PATH, encoding="utf-8")); cfg["fovy_deg"] = res["fovy_deg_effective"]
        tmp = CFG_PATH + ".tmp"; json.dump(cfg, open(tmp, "w", encoding="utf-8"), ensure_ascii=False, indent=1); os.replace(tmp, CFG_PATH)
        print("config/wrist_camera.json fovy_deg →", res["fovy_deg_effective"], "(서버 재시작 후 트윈 반영)")


def selftest():
    """알려진 K·왜곡(광각 배럴)으로 보드 영상을 합성 → 보정 → 왜곡 보정 후 직선성·K 회복 확인."""
    rng = np.random.default_rng(0)
    W, H = 640, 480
    Kt = np.array([[340.0, 0, 322], [0, 340.0, 236], [0, 0, 1]])
    dt = np.array([-0.30, 0.10, 0.0005, -0.0003, -0.015])
    b = board(25.0)
    src = b.generateImage((COLS * 120, ROWS * 120), marginSize=0)      # 보드 평면 영상(1 px = 25/120 mm)
    s = 0.025 / 120
    views = []
    # 왜곡 영상 합성: 출력 화소 → 역왜곡(정규 좌표) → 보드 평면 교차 → 보드 영상 화소
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    pts = np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2)
    und = cv2.undistortPoints(pts, Kt, dt).reshape(-1, 2)              # 각 출력 화소의 이상(핀홀) 정규 좌표
    for k in range(40):
        rv = rng.normal(0, 0.35, 3); tv = np.array([rng.uniform(-0.06, 0.06), rng.uniform(-0.05, 0.05), rng.uniform(0.16, 0.30)])
        R = cv2.Rodrigues(rv)[0]
        c0 = np.array([COLS * 0.025 / 2, ROWS * 0.025 / 2, 0])
        # 보드 원점 기준 평면 z=0, 카메라 좌표 X = R (P - c0) + t
        n = R[:, 2]; d0 = R @ (-c0) + tv
        ray = np.c_[und, np.ones(len(und))]
        lam = (n @ d0) / (ray @ n)
        P = (ray * lam[:, None] - d0) @ R + 0                            # 보드 좌표(원점 = 보드 중심 −c0 보정 전)
        P = P + c0
        mx = (P[:, 0] / s).reshape(H, W).astype(np.float32); my = (P[:, 1] / s).reshape(H, W).astype(np.float32)
        img = cv2.remap(src, mx, my, cv2.INTER_LINEAR, borderValue=255)
        img[(lam.reshape(H, W) <= 0)] = 255
        img = np.clip(img.astype(np.float32) + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
        r = detect(img, b)
        if r is not None:
            views.append(r)
        if len(views) >= 25:
            break
    res = calibrate(views, (W, H))
    K = np.array(res["K"]); d = np.array(res["dist"])
    # 왜곡 회복 확인(정방향): 화면 격자 점을 참 모델로 이상(핀홀) 좌표화 → 추정 모델로 다시 왜곡 투영 → 원래 화소와 차
    g = np.stack(np.meshgrid(np.linspace(0, W, 33), np.linspace(0, H, 25)), -1).reshape(-1, 1, 2).astype(np.float32)
    crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 200, 1e-9)
    a = cv2.undistortPointsIter(g, Kt, dt, None, None, crit).reshape(-1, 2)
    proj, _ = cv2.projectPoints(np.c_[a, np.ones(len(a))], np.zeros(3), np.zeros(3), K, d)
    fe = np.linalg.norm(proj.reshape(-1, 2) - g.reshape(-1, 2), axis=1)
    r = np.linalg.norm(g.reshape(-1, 2) - Kt[:2, 2], axis=1)
    inner, outer = fe[r < 250], fe[r >= 320]
    print(f"selftest: 보드 {len(views)}장, RMS {res['rms_px']} px, f {K[0,0]:.1f}/{K[1,1]:.1f}(참 340), 중심 ({K[0,2]:.1f},{K[1,2]:.1f})(참 322,236)\n"
          f"  정방향 재투영 오차: 중심 250 px 안 평균 {inner.mean():.2f}·최대 {inner.max():.2f} px, 맨 모서리(320 px 밖) 평균 {outer.mean():.1f} px "
          f"— 보드를 화면 모서리까지 비춰야 모서리도 맞는다")
    err = inner
    return res, err


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--make-board", action="store_true")
    ap.add_argument("--square-mm", type=float, default=25.0)
    ap.add_argument("--device"); ap.add_argument("--images")
    ap.add_argument("--n", type=int, default=25)
    ap.add_argument("--width", type=int, default=640); ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--apply", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        res, err = selftest()
        sys.exit(0 if err.mean() < 1.0 and err.max() < 2.0 else 1)
    b = board(a.square_mm)
    if a.make_board:
        img = b.generateImage((2480, int(2480 * ROWS / COLS)), marginSize=80)   # A4 가로 300 dpi 근사
        p = os.path.join(ROOT, "docs", "figures", "charuco_board.png"); cv2.imwrite(p, img)
        print(p, "— 100 % 배율로 인쇄, 한 칸 길이를 재서 --square-mm 로"); return
    views, size = [], (a.width, a.height)
    if a.images:
        for f in sorted(glob.glob(os.path.join(a.images, "*"))):
            im = cv2.imread(f)
            if im is None:
                continue
            size = (im.shape[1], im.shape[0]); r = detect(cv2.cvtColor(im, cv2.COLOR_BGR2RGB), b)
            if r is not None:
                views.append(r)
    elif a.device:
        cap = cv2.VideoCapture(a.device)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
        os.makedirs("logs/wrist_intrinsics", exist_ok=True)
        last = 0
        print("보드를 화면 곳곳·가장자리에 기울여 비추세요. Ctrl+C 로 중단")
        while len(views) < a.n:
            ok, f = cap.read()
            if not ok or time.time() - last < 1.5:
                continue
            r = detect(cv2.cvtColor(f, cv2.COLOR_BGR2RGB), b)
            if r is not None and len(r[0]) >= 12:
                views.append(r); last = time.time(); size = (f.shape[1], f.shape[0])
                cv2.imwrite(f"logs/wrist_intrinsics/v{len(views):02d}.png", f)
                print(f"  {len(views)}/{a.n} (코너 {len(r[0])})")
        cap.release()
    else:
        ap.error("--device, --images, --make-board, --selftest 중 하나")
    if len(views) < 10:
        sys.exit(f"보드가 보인 영상 {len(views)}장 — 10장 이상 필요")
    save(calibrate(views, size), a.apply)


if __name__ == "__main__":
    main()
