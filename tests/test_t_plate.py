"""T plate dimensions, separated collision shapes, and provisional booth constraints."""
import numpy as np
import mujoco
import pytest
from weldbot.scene import make_workpiece, build_model, HOME_Q
from weldbot.weld_planner import WeldPlanner, WeldParams


def test_t_plate_visual_and_collision_share_placement():
    wp = make_workpiece('t_plate_pac', x0=.27, y0=.01, yaw_deg=90)
    m = build_model(wp, save=False)
    payload = wp.to_json()
    assert payload['booth']['measured'] is False
    assert {b['name'] for b in payload['environment']} >= {'booth_back','booth_left','booth_right','booth_ceiling','ceiling_led_left','ceiling_led_right'}
    assert payload['lights'][0]['measured'] is False
    assert len(payload['meshes']) == 1
    seam = np.asarray(wp.seams[0].points)
    assert np.linalg.norm(seam[1]-seam[0]) == pytest.approx(.0806)
    assert seam[:,2] == pytest.approx([.0193,.0193])
    # The T cavity remains empty: physics uses two boxes rather than a filled convex hull.
    for name in ('t_plate_base', 't_plate_wall'):
        gid = m.geom(name).id
        assert m.geom_contype[gid] == 1
        assert m.geom_rgba[gid,3] == 0
    assert m.geom_contype[m.geom('workpiece_mesh_0').id] == 0
    for name in ('booth_back','booth_left','booth_right','booth_ceiling'):
        assert m.geom_contype[m.geom(name).id] == 1


def test_t_plate_front_seam_plan_has_no_collisions():
    wp = make_workpiece('t_plate_pac')
    m = build_model(wp, save=False)
    planner = WeldPlanner(m, HOME_Q)
    plan = planner.plan(wp.seams, WeldParams())
    assert plan.report['ok'], plan.report
    assert plan.report['collisions'] == []
    assert plan.report['seams'][0]['length_mm'] == pytest.approx(80.6)
