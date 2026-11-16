"""합성 ArUco 이미지로 calibrate_camera.solve 검증: 카메라 위치·평면 역투영 오차."""
import math, os, sys
sys.path.insert(0, "."); sys.path.insert(0, "scripts")
import weldbot  # noqa
import cv2, numpy as np
from calibrate_camera import solve, DEFAULT_LAYOUT
from weldbot.render import pixel_to_plane


def synth(cam_t=(0.28, 0.02, 0.70), tilt_deg=4.0, w=1280, h=720, hfov=70.0):
    f = 0.5 * w / math.tan(math.radians(hfov) / 2)
    K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
    # OpenCV 카메라: 아래를 봄(z=-월드z), 약간 기울임
    a = math.radians(tilt_deg)
    R_cw = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]]) @ np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    R_wc = R_cw.T
    t_wc = -R_wc @ np.array(cam_t)
    img = np.full((h, w, 3), 150, np.uint8)
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    s = 0.05  # 마커 한 변 5 cm
    for k, (x, y) in DEFAULT_LAYOUT.items():
        mk = cv2.aruco.generateImageMarker(d, int(k), 200)
        mk = cv2.copyMakeBorder(mk, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
        n = mk.shape[0]; pad = s * (n / 200) / 2
        world = np.array([[x - pad, y + pad, 0], [x + pad, y + pad, 0], [x + pad, y - pad, 0], [x - pad, y - pad, 0]])  # 위에서 봤을 때 거울상이 되지 않게
        pix, _ = cv2.projectPoints(world, cv2.Rodrigues(R_wc)[0], t_wc, K, None)
        src = np.array([[0, 0], [n, 0], [n, n], [0, n]], np.float32)
        H = cv2.getPerspectiveTransform(src, pix[:, 0].astype(np.float32))
        warped = cv2.warpPerspective(cv2.cvtColor(mk, cv2.COLOR_GRAY2BGR), H, (w, h))
        m = cv2.warpPerspective(np.ones((n, n), np.uint8) * 255, H, (w, h)) > 0
        img[m] = warped[m]
    return img, K, np.array(cam_t), (R_wc, t_wc)


def test_solve():
    img, K, cam_t, (R_wc, t_wc) = synth()
    res = solve(img, DEFAULT_LAYOUT, K)
    err_t = np.linalg.norm(np.array(res["t"]) - cam_t) * 1000
    # 임의 테이블 점 투영 → 역투영 왕복
    P = np.array([0.27, -0.03, 0.004])
    pix, _ = cv2.projectPoints(P[None], cv2.Rodrigues(R_wc)[0], t_wc, K, None)
    Q = pixel_to_plane(*pix[0, 0], np.array(res["K"]), np.array(res["R"]), np.array(res["t"]), 0.004)
    err_p = np.linalg.norm(Q - P) * 1000
    print(f"reproj {res['reproj_px']} px, camera pos err {err_t:.2f} mm, plane point err {err_p:.2f} mm")
    # 공면 4점(마커 중심)은 광축 방향 깊이가 약간 모호 → 카메라 위치는 cm 급, 평면 측정은 sub-mm
    assert err_t < 20 and err_p < 1.0


if __name__ == "__main__":
    test_solve()
