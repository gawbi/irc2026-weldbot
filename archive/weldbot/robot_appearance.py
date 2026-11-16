"""Robot-only render colors. Never applies to workpiece or calibration."""
import json
from pathlib import Path
CONFIG=Path(__file__).resolve().parents[1]/'config/robot_appearance.json'


def render_rgba(geom):
    if geom.get('name') in ('torch_body','torch_nozzle'):
        laser=json.loads((CONFIG.parent/'laser_pointer.json').read_text())
        return laser['body_rgba'] if geom['name']=='torch_body' else laser['nozzle_rgba']
    if geom.get('type')!='mesh':return geom['rgba']
    config=json.loads(CONFIG.read_text())
    if geom.get('name') in config.get('end_effector_geoms',[]):
        return config['end_effector_rgba']
    mesh=geom.get('mesh','').lower()
    return config['motor_rgba'] if any(x in mesh for x in ('sts3215','camera_module','usb_camera','cable')) else config['printed_rgba']
