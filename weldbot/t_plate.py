"""User supplied T plate: STL units inferred as mm; exact visual, split collision boxes."""
import math
from pathlib import Path
import json

ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / 'assets/workpieces/t_plate_black.stl'


def booth():
    config = json.loads((ROOT / 'config/booth.json').read_text())
    bounds = config['bounds_m']
    for axis in ('x', 'y', 'z'):
        lo, hi = bounds[axis]
        if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
            raise ValueError(f'Invalid booth {axis} bounds')
    t = float(config['wall_thickness_m'])
    if not math.isfinite(t) or t <= 0:
        raise ValueError('Invalid booth wall thickness')
    return config


def make_t_plate(x0, y0, yaw_deg):
    from .scene import Box, Workpiece, Seam, _rotate_workpiece
    from .pac_board import BOARD_T
    z = BOARD_T / 1000
    black = [0.035, 0.035, 0.04, 1]
    wp = Workpiece('t_plate_pac', '검은 T형 판 · 포토부스', [
        Box('t_plate_base', [x0, y0, z + .0025], [.0374, .0453, .0025], black),
        Box('t_plate_wall', [x0, y0, z + .025], [.003, .0453, .020], black),
    ], [], [Seam('S1', 'fillet', [[x0-.003, y0-.0403, z+.005], [x0-.003, y0+.0403, z+.005]],
                 [0, 0, 1], [-1, 0, 0], note='첨부 STL 로봇 쪽 T-필릿; 끝단 5 mm 여유, 길이 80.6 mm')])
    if yaw_deg:
        wp = _rotate_workpiece(wp, x0, y0, math.radians(yaw_deg))
    wp.meshes = [{'file': str(ASSET), 'pos': [x0, y0, z],
                  'yaw': math.radians(90 + yaw_deg), 'scale': [.001]*3, 'rgba': black}]
    return wp


def booth_boxes():
    from .scene import Box
    c = booth(); b = c['bounds_m']; t = c['wall_thickness_m']
    (xl,xh),(yl,yh),(zl,zh) = (b[k] for k in ('x','y','z'))
    boxes = [Box('booth_back', [xh+t/2,(yl+yh)/2,(zl+zh)/2], [t/2,(yh-yl)/2,(zh-zl)/2]),
            Box('booth_left', [(xl+xh)/2,yl-t/2,(zl+zh)/2], [(xh-xl)/2,t/2,(zh-zl)/2]),
            Box('booth_right', [(xl+xh)/2,yh+t/2,(zl+zh)/2], [(xh-xl)/2,t/2,(zh-zl)/2]),
            Box('booth_ceiling', [(xl+xh)/2,(yl+yh)/2,zh+t/2], [(xh-xl)/2,(yh-yl)/2,t/2])]
    for box in boxes:
        kind='side' if box.name in ('booth_left','booth_right') else box.name.removeprefix('booth_')
        finish=c.get('finishes',{}).get(kind,{'rgba':[.30,.24,.18,1],'metallic':0,'roughness':.8})
        box.rgba=finish['rgba'];box.pbr={k:finish[k] for k in ('metallic','roughness')}
    return boxes


def enrich_json(payload, wp):
    """World mesh payload shared by scene API, layout refresh, and Isaac import."""
    import base64
    from dataclasses import asdict
    import numpy as np
    import trimesh
    payload['meshes'] = []
    for item in wp.meshes:
        mesh = trimesh.load(item['file'], force='mesh')
        a = item['yaw']
        payload['meshes'].append({'type': 'mesh', 'name': item.get('name', 't_plate_black'), 'pos': item['pos'],
            'quat': [math.cos(a/2), 0, 0, math.sin(a/2)], 'rgba': item['rgba'],
            'v': base64.b64encode((mesh.vertices * item['scale']).astype(np.float32).tobytes()).decode(),
            'f': base64.b64encode(mesh.faces.astype(np.uint32).tobytes()).decode(),
            **({'pbr': item['pbr']} if 'pbr' in item else {})})
    payload['environment'] = [{**asdict(b), **({'pbr':b.pbr} if hasattr(b,'pbr') else {})} for b in booth_boxes() + light_boxes()]
    payload['booth'] = booth()
    from .booth_lighting import payload as lighting_payload
    payload["lights"] = lighting_payload(booth().get("lights", []))
    return payload


def light_boxes():
    from .booth_lighting import geometry
    return geometry(booth().get('lights', []))
