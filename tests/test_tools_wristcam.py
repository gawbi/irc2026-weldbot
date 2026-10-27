"""E60~E65: 공구(용접봉) 프로파일·충돌 회피 이동·손목 카메라(손-눈 보정, 모델 정합) 회귀 시험."""
import json
import os

import weldbot  # noqa: F401  (GL 백엔드 EGL 지정 — mujoco 보다 먼저)
import mujoco
import numpy as np
from weldbot.scene import HOME_Q, build_model, make_workpiece, tool_mount
from weldbot.tools import get_tool, tool_names
from weldbot.weld_planner import WeldParams, WeldPlanner


def test_tool_profiles_drive_model_geometry():
    for n in tool_names():
        m = build_model(make_workpiece("fillet"), save=False, tool=n, wristcam=False)
        assert abs(m.site("torch_tip").pos[0] - get_tool(n)["length"]) < 1e-9


def test_per_tool_calibration_precedence(tmp_path, monkeypatch):
    import weldbot.scene as sc
    monkeypatch.setattr(sc, "ROOT", str(tmp_path))
    os.makedirs(tmp_path / "config")
    json.dump({"tool": "mock_torch", "pos": [0.001, 0, 0], "quat": [1, 0, 0, 0], "length": 0.14},
              open(tmp_path / "config" / "tool_calibration.json", "w"))
    assert tool_mount(name="mock_torch")["length"] == 0.14          # 같은 공구로 잰 공통 보정은 적용
    assert tool_mount(name="smaw_26")["length"] == get_tool("smaw_26")["length"]   # 다른 공구에는 적용 안 함
    json.dump({"tool": "smaw_26", "pos": [0, 0, 0], "quat": [1, 0, 0, 0], "length": 0.175},
              open(tmp_path / "config" / "tool_calibration_smaw_26.json", "w"))
    assert tool_mount(name="smaw_26")["length"] == 0.175


def test_planner_adapts_to_tool_without_retraining():
    wp = make_workpiece("fillet")
    for n in ("mock_torch", "smaw_26"):
        m = build_model(wp, save=False, tool=n, wristcam=False)
        pl = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(**get_tool(n)["defaults"]))
        assert pl.report["ok"], (n, pl.report["issues"])
        w = [i for i, p in enumerate(pl.phase) if p == "weld"]
        assert pl.pos_err[w].max() < 1.5e-3


def test_collision_free_moves_fix_near_base_fillet():
    """E60: 몸 쪽(x0 0.22) 필릿 — 홈↔접근 이동·후퇴가 충돌하던 배치가 충돌 회피 경로로 통과."""
    wp = make_workpiece("fillet", x0=0.22, y0=-0.08, yaw_deg=0)
    m = build_model(wp, save=False, wristcam=False)
    pl = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams())
    assert pl.report["ok"], pl.report["issues"]


def test_wrist_camera_mount_and_view():
    m = build_model(make_workpiece("fillet"), save=False)
    d = mujoco.MjData(m); d.qpos[:6] = HOME_Q[:6]; mujoco.mj_forward(m, d)
    assert m.camera("wrist_cam_real").id >= 0 and m.site("wrist_cam_view").id >= 0
    c = m.camera("wrist_cam_real").id
    # 카메라는 토치 끝 쪽을 본다(시선과 '카메라→토치 끝' 방향이 30° 이내)
    look = -d.cam_xmat[c].reshape(3, 3)[:, 2]
    to_tip = d.site("torch_tip").xpos - d.cam_xpos[c]; to_tip /= np.linalg.norm(to_tip)
    assert np.degrees(np.arccos(look @ to_tip)) < 30


def test_model_based_locate_recovers_pose():
    from weldbot.render import CamRenderer
    from weldbot.wrist_locate import WristLocator
    from weldbot.wristcam import hover_scan_pose, robot_mask
    from weldbot.vision import seam_error_mm
    true = make_workpiece("lap", x0=0.276, y0=-0.01, yaw_deg=5)
    mt = build_model(true, save=False, markers=True)
    m0 = build_model(make_workpiece("lap"), save=False, markers=True)
    q, vis = hover_scan_pose(WeldPlanner(m0, HOME_Q), make_workpiece("lap").seams[0])
    assert q is not None and vis > 0.8
    d = mujoco.MjData(mt); d.qpos[:6] = q; mujoco.mj_forward(mt, d)
    img = CamRenderer(mt, 640, 480).render(d, "wrist_cam_real")
    c = mt.camera("wrist_cam_real").id
    loc = WristLocator("lap", d.cam_xmat[c].reshape(3, 3), d.cam_xpos[c], float(mt.cam_fovy[c]))
    r = loc.locate(img, robot_mask(mt, d)); loc.close()
    assert seam_error_mm(r["seam"], true.seams[0])["mean"] < 1.0


def test_reverse_fallback_recovers_far_placement():
    """E60d: 먼 쪽 필릿(x0 0.34, y0 0.04, −15°)은 원래 방향으로 도달 불가 → 방향 반전 재시도로 계획 성공."""
    from weldbot.weld_planner import plan_with_fallback
    wp = make_workpiece("fillet", x0=0.34, y0=0.04, yaw_deg=-15)
    m = build_model(wp, save=False)
    pl = plan_with_fallback(WeldPlanner(m, HOME_Q), wp.seams, WeldParams())
    assert pl.report["ok"] and pl.report.get("auto_reversed")


def test_add_custom_rod(tmp_path, monkeypatch):
    """실측 용접봉 등록: 종류·지름으로 기본 공정 조건 자동, 범위 검사, 모델에 바로 반영."""
    import shutil
    import weldbot.tools as T
    p = tmp_path / "tools.json"; shutil.copy(T.TOOLS_PATH, p)
    monkeypatch.setattr(T, "TOOLS_PATH", str(p))
    t = T.add_tool("smaw_32_short", "피복봉 Ø3.2 짧게", "smaw", 165, 3.2)
    assert t["defaults"]["technique"] == "drag" and abs(t["defaults"]["standoff_mm"] - 3.5) < 0.1
    assert "권장" in t["length_note"]
    assert T.get_tool("smaw_32_short")["length"] == 0.165
    import pytest
    with pytest.raises(ValueError):
        T.add_tool("bad name!", "", "smaw", 165, 3.2)
    with pytest.raises(ValueError):
        T.add_tool("too_long", "", "smaw", 400, 3.2)
    with pytest.raises(ValueError):                     # 같은 이름 덮어쓰기 금지(리뷰)
        T.add_tool("smaw_32_short", "", "smaw", 170, 3.2)
    assert T.add_tool("smaw_32_short", "", "smaw", 170, 3.2, overwrite=True)["length"] == 0.17
    with pytest.raises(ValueError):                     # 질량 범위(0 g·음수 거부)
        T.add_tool("zero_mass", "", "smaw", 165, 3.2, mass_g=0)
    with pytest.raises(KeyError):                       # 빈 이름은 활성 공구로 대체하지 않음
        T.get_tool("")
    assert not os.path.exists(str(p) + ".tmp")          # 원자적 저장 후 임시 파일 없음


def test_set_tool_failure_keeps_previous(monkeypatch):
    """리뷰: 모델 재생성 실패 시 이전 공구 유지, tools.json 의 active 도 바꾸지 않음."""
    import threading
    from types import SimpleNamespace
    import pytest
    import weldbot.tools as T
    from weldbot.server import Core
    saved = []
    monkeypatch.setattr(T, "set_active", lambda n: saved.append(n))
    old = get_tool("mock_torch")

    def boom(**kw):
        raise RuntimeError("model build failed")
    fake = SimpleNamespace(lock=threading.RLock(), exec=None, tool=old, wp_args={}, set_workpiece=boom, log=lambda *a: None)
    with pytest.raises(RuntimeError):
        Core.set_tool(fake, "smaw_26")
    assert fake.tool is old and saved == []


def test_wrist_scan_does_not_clobber_started_exec(monkeypatch):
    """리뷰 H1: 스캔 자세 탐색(잠금 밖) 동안 시작된 실행을 스캔 이동이 덮어쓰지 않음 → 409."""
    import threading
    from types import SimpleNamespace
    import pytest
    from fastapi import HTTPException
    import weldbot.wristcam as WC
    from weldbot.server import Core
    wp = make_workpiece("fillet")
    running = {"plan": "weld", "k": 5, "target": "sim"}
    fake = SimpleNamespace(lock=threading.RLock(), exec=None, real=None, wp=wp, m=build_model(wp, save=False),
                           sim=SimpleNamespace(q=np.r_[HOME_Q, 0.0]), log=lambda *a: None)

    def slow_pose(planner, seam, *a, **k):
        fake.exec = running                 # 그 사이 다른 요청이 용접 실행을 시작
        return np.array(HOME_Q), 1.0
    monkeypatch.setattr(WC, "hover_scan_pose", slow_pose)
    fake._move_plan = lambda *a, **k: (_ for _ in ()).throw(AssertionError("이동 계획을 만들면 안 됨"))
    fake._start_move = lambda *a: Core._start_move(fake, *a)
    with pytest.raises(HTTPException) as e:
        Core.wrist_scan(fake, use_vlm=False)
    assert e.value.status_code == 409 and fake.exec is running


def test_real_wrist_scan_requires_handeye_calibration(monkeypatch, tmp_path):
    """E72: 보정 없이 설계 장착값으로 실물 손목 스캔 → 평균 8 mm 오차(점수로 구별 불가) → 보정 파일 없으면 409."""
    import threading
    from types import SimpleNamespace
    import pytest
    from fastapi import HTTPException
    import weldbot.wristcam as WC
    from weldbot.server import Core
    monkeypatch.setattr(WC, "CAL_PATH", str(tmp_path / "none.json"))
    monkeypatch.setenv("WELDBOT_WRIST_CAMERA", "/dev/video9")
    monkeypatch.delenv("WELDBOT_ALLOW_UNCALIBRATED_WRIST", raising=False)
    fake = SimpleNamespace(lock=threading.RLock(), exec=None, real=SimpleNamespace(connected=True, estop=False))
    with pytest.raises(HTTPException) as e:
        Core.wrist_scan(fake, use_vlm=False)
    assert e.value.status_code == 409 and "손-눈" in e.value.detail


def test_wrist_undistort_recovers_twin_pinhole():
    """광각 렌즈(U20CAM, 대각 130°) 왜곡: 트윈 핀홀 렌더를 알려진 K·왜곡으로 '실물처럼' 왜곡 → undistort → 원래 렌더와 일치."""
    import cv2
    from weldbot.render import CamRenderer
    from weldbot.wristcam import model_K, undistort
    m = build_model(make_workpiece("fillet"), save=False, markers=True)
    d = mujoco.MjData(m); d.qpos[:6] = HOME_Q[:6]; mujoco.mj_forward(m, d)
    ref = CamRenderer(m, 640, 480).render(d, "wrist_cam_real")
    Km, (W, H) = model_K()
    Kt = np.array([[300.0, 0, 318], [0, 300.0, 242], [0, 0, 1]]); dt = np.array([-0.30, 0.10, 0.0005, -0.0003, -0.015])
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-9)
    n = cv2.undistortPointsIter(np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2), Kt, dt, None, None, crit).reshape(-1, 2)
    mx = (n[:, 0] * Km[0, 0] + Km[0, 2]).reshape(H, W).astype(np.float32)
    my = (n[:, 1] * Km[1, 1] + Km[1, 2]).reshape(H, W).astype(np.float32)
    raw = cv2.remap(ref, mx, my, cv2.INTER_LINEAR)                       # '실물' 왜곡 영상
    out = undistort(raw, {"K": Kt.tolist(), "dist": dt.tolist(), "size": [W, H]})
    c = (slice(80, 400), slice(100, 540))                                # 가장자리(왜곡 영상 밖으로 나간 영역) 제외
    err = np.abs(out[c].astype(float) - ref[c].astype(float)).mean()
    assert err < 6.0, err                                                # 보간 두 번 → 평균 몇 계조
    assert np.abs(raw[c].astype(float) - ref[c].astype(float)).mean() > 2 * err   # 보정 안 한 영상은 훨씬 다름
