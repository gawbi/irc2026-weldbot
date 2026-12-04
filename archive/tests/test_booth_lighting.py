import copy
import numpy as np
from weldbot.t_plate import booth,light_boxes
from weldbot.booth_lighting import led_positions,geometry
from weldbot.scene import make_workpiece,build_model


def test_two_staggered_led_bars_inside_booth():
    c=booth();lights=c['lights']
    assert len(lights)==2 and {l['type'] for l in lights}=={'led_strip'}
    assert lights[0]['position_m'][1]<0<lights[1]['position_m'][1]
    for light in lights:
        p=np.array(led_positions(light));lo=np.array(light['position_m'])-np.array(light['size_m'])/2;hi=lo+light['size_m']
        assert len(p)==light['led_rows']*light['led_columns']
        assert len(np.unique(p[:,1]))==3
        assert np.all(p[:,:2]>=lo[:2]) and np.all(p[:,:2]<=hi[:2])
        assert np.all(p[:,2]<lo[2])
        assert p[1,0]>p[0,0]  # centre column is half a pitch forward


def test_off_diodes_are_not_emissive_and_do_not_add_physics_colliders():
    lights=copy.deepcopy(booth()['lights'])
    for l in lights:l['enabled']=False
    parts=geometry(lights)
    leds=[b for b in parts if not getattr(b,'collision',True)]
    assert len(leds)==sum(l['led_rows']*l['led_columns'] for l in lights)
    assert all(b.pbr['emissive']==[0,0,0] for b in leds)
    assert all(b.rgba[0]>b.rgba[2] for b in leds)


def test_scene_has_two_board_colliders_but_no_diode_collision():
    m=build_model(make_workpiece('corner3_pac'),save=False)
    for name in ('ceiling_led_left','ceiling_led_right'):
        assert m.geom_contype[m.geom(name).id]==1
        assert m.geom_contype[m.geom(name+'_led_000').id]==0
