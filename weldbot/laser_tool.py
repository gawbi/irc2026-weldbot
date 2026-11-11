"""Shared nominal A-prime end effector for MuJoCo, USD and the web mesh feed."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[1]
CONFIG=ROOT/'config/laser_tool_assembly.json'

def assembly():
    cfg=json.loads(CONFIG.read_text()) if CONFIG.exists() else {}
    return cfg if cfg.get('enabled') else None

def assembly_id():
    import hashlib
    cfg=assembly()
    return hashlib.sha256(json.dumps(cfg,sort_keys=True).encode()).hexdigest() if cfg else None


def validate_plan_tool(spec):
    current=assembly_id()
    if spec.get('tool_assembly_id') != current:
        raise ValueError('Demonstration tool geometry differs from the current end effector; replan first')


def preview_plan():
    config=ROOT/'config/isaac_demo.json'
    if config.exists():
        path=(ROOT/json.loads(config.read_text())['plan']).resolve()
    elif not assembly():
        path=ROOT/'outputs/sim_web_demo_20261102/episode_000.json'
    else:return None
    if not path.is_file():return None
    spec=json.loads(path.read_text())
    from .corner3 import validate_plan_workpiece
    try:
        validate_plan_tool(spec)
        validate_plan_workpiece(spec)
    except ValueError:return None
    if not spec.get('segment_report',{}).get('ok') or not spec.get('segment_report',{}).get('full_xyz_completed'):
        raise ValueError('Full validated XYZ demonstration required')
    return path


def urdf_text(source):
    cfg=assembly()
    if not cfg:return Path(source).read_text()
    root=ET.parse(source).getroot()
    for name,files in [('gripper_link',['base','holder','motor']),('jaw_link',['lever'])]:
        body=root.find(f"link[@name='{name}']")
        for tag in ('visual','collision'):
            for old in list(body.findall(tag)):body.remove(old)
            for part in files:
                item=ET.SubElement(body,tag,name='laser_tool_'+part+'_'+tag)
                geometry=ET.SubElement(item,'geometry')
                ET.SubElement(geometry,'mesh',filename=str(ROOT/'hardware/laser_tool'/cfg['files'][part]))
    joint=root.find("joint[@name='gripper']")
    joint.find('origin').set('xyz',' '.join(map(str,cfg['jaw_pos'])))
    joint.find('origin').set('rpy',' '.join(map(str,cfg['jaw_rpy'])))
    # Preserve the calibrated input convention: increasing q opens the lever.
    joint.find('axis').set('xyz','0 0 -1')
    return ET.tostring(root,encoding='unicode')

def patch_usd(stage,model):
    """Replace old collision shapes and relocate the lever joint before reset.

    PhysX convex hull approximation is deliberately conservative; this nominal
    assembly is not a measured contact model of the elastic switch mechanism.
    """
    cfg=assembly()
    if not cfg:return
    import numpy as np
    from pxr import UsdGeom,UsdPhysics,Gf
    import base64
    def quat(q):return Gf.Quatf(float(q[0]),Gf.Vec3f(*map(float,q[1:])))
    def frame(joint,pos,q):
        joint.CreateLocalPos0Attr(Gf.Vec3f(*map(float,pos)))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0))
        joint.CreateLocalRot0Attr(quat(q));joint.CreateLocalRot1Attr(Gf.Quatf(1))
    j=UsdPhysics.RevoluteJoint.Get(stage,'/soarm101_7dof/joints/gripper')
    # Local joint +Z is mapped to the URDF negative-Z axis on both sides.
    from scipy.spatial.transform import Rotation as R
    q0=R.from_quat(np.roll(cfg['jaw_quat'],-1))*R.from_euler('x',np.pi)
    q=q0.as_quat();frame(j,cfg['jaw_pos'],[q[3],*q[:3]])
    j.CreateLocalRot1Attr(Gf.Quatf(0,Gf.Vec3f(1,0,0)))
    fixed=UsdPhysics.FixedJoint.Get(stage,'/soarm101_7dof/joints/isaac_torch_fixed')
    frame(fixed,cfg['tool_pos'],cfg['tool_quat'])
    for body in model['bodies']:
        if body['name'] not in ('gripper_link','jaw_link','torch'):continue
        root='/soarm101_7dof/'+body['name']
        old=stage.GetPrimAtPath(root+'/collisions')
        if old:old.SetActive(False)
        # Exported stages use /collisions referencing /colliders, inspect both.
        old=stage.GetPrimAtPath(root+'/colliders')
        if old:old.SetActive(False)
        for i,g in enumerate(body['geoms']):
            if g.get('name','').startswith('wrist_cam'):continue
            path=root+'/LaserToolCollision'+str(i)
            if g['type']=='mesh':
                shape=UsdGeom.Mesh.Define(stage,path)
                v=np.frombuffer(base64.b64decode(g['v']),np.float32).reshape(-1,3)
                f=np.frombuffer(base64.b64decode(g['f']),np.uint32).reshape(-1,3)
                shape.CreatePointsAttr(v.tolist());shape.CreateFaceVertexCountsAttr([3]*len(f));shape.CreateFaceVertexIndicesAttr(f.ravel().tolist())
                UsdPhysics.MeshCollisionAPI.Apply(shape.GetPrim()).CreateApproximationAttr('convexHull')
            elif g['type']=='cylinder':
                shape=UsdGeom.Cylinder.Define(stage,path);shape.CreateRadiusAttr(g['size'][0]);shape.CreateHeightAttr(2*g['size'][1])
            else:continue
            shape.AddTranslateOp().Set(Gf.Vec3d(*map(float,g['pos'])))
            shape.AddOrientOp().Set(quat(g['quat']))
            shape.CreateVisibilityAttr('invisible')
            UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
    stage.GetRootLayer().customLayerData={**stage.GetRootLayer().customLayerData,'laser_tool_revision':cfg['revision']}
