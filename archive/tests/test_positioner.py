"""E58: 포지셔너 시제품 — 기본 장면 불변, 계획이 375° 회전·팔 고정·충돌 없음."""
import numpy as np

from weldbot.positioner import plan_positioner
from weldbot.scene import build_model, make_workpiece
from weldbot.weld_planner import WeldParams


def test_default_scene_unchanged():
    m = build_model(make_workpiece("circle"), save=False)
    assert m.nq == 7 and m.nu == 7


def test_positioner_plan_full_turn_with_static_arm():
    c = (0.27, 0.0)
    m = build_model(make_workpiece("circle", *c), save=False, positioner=c)
    assert m.nq == 8 and m.actuator("act_positioner").id == 7
    pl = plan_positioner(m, c, WeldParams())
    assert pl.report["ok"] and pl.report["collisions"] == 0
    assert np.degrees(pl.theta.max()) > 360
    assert max(pl.report["arm_joint_range_weld_deg"]) < 0.01
    assert pl.report["torch_axis_err_deg"] < 1.0
