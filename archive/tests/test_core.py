"""핵심 모듈 회귀 테스트 (pytest -q tests/). 실험에서 확인한 성질이 깨지지 않는지 지킨다."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401
import mujoco
import numpy as np
import pytest

from weldbot.kinematics import Kinematics
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.weld_planner import WeldParams, WeldPlanner


@pytest.fixture(scope="module")
def fillet():
    wp = make_workpiece("fillet")
    return wp, build_model(wp, save=False)


def test_scene_compiles_with_tool_and_cameras(fillet):
    _, m = fillet
    assert m.nu == 7 and m.site("torch_tip").id >= 0
    for cam in ("top_cam", "oblique_cam", "demo_cam", "wrist_cam"):
        assert m.camera(cam).id >= 0


def test_no_spurious_self_collision_at_home(fillet):
    _, m = fillet
    pl = WeldPlanner(m, HOME_Q)
    assert pl.collisions(np.array(HOME_Q[:6])) == []


def test_ik_reaches_fillet_pose_and_reports_tilt_limit():
    m = build_model(None, save=False)
    k = Kinematics(m)
    r = k.ik_multi([0.27, 0.0, 0.014], [0.7071, 0, -0.7071])          # 45° 토치: 정확히 도달
    assert r.pos_err < 5e-4 and np.rad2deg(r.ang_err) < 2
    r = k.ik_multi([0.22, 0.0, 0.014], [0, 0, -1])                    # 수직 토치: 위치는 지키고 각도 편차 보고
    assert r.pos_err < 1e-3 and 20 < np.rad2deg(r.ang_err) < 40


@pytest.mark.parametrize("kind", ["fillet", "lap", "circle", "butt"])
def test_planner_passes_all_joint_types(kind):
    wp = make_workpiece(kind)
    m = build_model(wp, save=False)
    plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(weave="zigzag"))
    rep = plan.report
    assert rep["ok"], rep["issues"]
    assert rep["seams"][0]["max_pos_err_mm"] < 0.1
    assert max(rep["joint_vel_max_rad_s"]) < 1.6


def test_params_clamped_to_process_window():
    p = WeldParams(travel_angle_deg=40, weave_amp_mm=20, weave="spiral")
    notes = p.clamp()
    assert p.travel_angle_deg == 25 and p.weave_amp_mm == 6 and p.weave == "none" and len(notes) == 3


def test_vision_detects_fillet_within_2mm():
    from weldbot.render import CamRenderer, camera_matrices
    from weldbot.vision import detect_seams, seam_error_mm
    wp = make_workpiece("fillet", y0=0.01, yaw_deg=6)
    m = build_model(wp, save=False)
    d = mujoco.MjData(m)
    d.qpos[:7] = [1.5, 0, 0.8, -1.0, 0, 0, 0]
    mujoco.mj_forward(m, d)
    r = CamRenderer(m, 640, 480)
    img = r.render(d, "top_cam")
    seams, info, _ = detect_seams(img, *camera_matrices(m, d, "top_cam", 640, 480))
    e = seam_error_mm(seams[0], wp.seams[0])
    assert info["joint_type"] == "fillet" and e["mean"] < 2.0


def test_fusion_rule():
    from weldbot.vision import fuse_joint_type
    assert fuse_joint_type("lap", {"joint_type": "butt", "confidence": 0.95}) == ("butt", "vlm")
    assert fuse_joint_type("lap", {"joint_type": "butt", "confidence": 0.3}) == ("lap", "cv")
    assert fuse_joint_type("fillet", None) == ("fillet", "cv")
