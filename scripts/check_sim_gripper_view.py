"""Check canonical gripper/jaw triangles against the configured wrist frustum.

Does not hide geometry, access hardware, or claim measured camera calibration.
"""
import argparse,base64,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation
from weldbot.scene import make_workpiece,build_model
from weldbot.sim_data import JOINTS,rad_from_native


def check():
    path=ROOT/'outputs/isaacsim/model.json'
    if not path.is_file():raise SystemExit('Run scripts/run_isaacsim.sh first to export outputs/isaacsim/model.json')
    model=json.loads(path.read_text())
    cfg=json.loads((ROOT/'config/sim_cameras.json').read_text())['wrist']
    cal=json.loads((ROOT/'config/arm_calibration.json').read_text())
    m=build_model(make_workpiece('corner3_pac',x0=.27,y0=0,yaw_deg=0),save=False);d=mujoco.MjData(m)
    f=np.array(cfg['direction_in_gripper']);f/=np.linalg.norm(f)
    right=np.cross(f,cfg['up_in_gripper']);right/=np.linalg.norm(right)
    basis=np.array([right,np.cross(right,f),f]);eye=np.array(cfg['position_in_gripper_m'])
    th=np.tan(np.deg2rad(cfg['horizontal_fov_deg'])/2);tv=th*480/640;report=[]
    for pct in np.linspace(2,30,15):
        q=rad_from_native([0]*6+[pct],cal)
        for name,value in zip(JOINTS,q):d.qpos[m.jnt_qposadr[m.joint(name).id]]=value
        mujoco.mj_forward(m,d);gb=m.body('gripper_link').id;gr=d.xmat[gb].reshape(3,3);gp=d.xpos[gb]
        for body in model['bodies']:
            if body['name'] not in ('gripper_link','jaw_link'):continue
            bi=m.body(body['name']).id;br=d.xmat[bi].reshape(3,3);bp=d.xpos[bi]
            for geom in body['geoms']:
                if geom['type']!='mesh':continue
                v=np.frombuffer(base64.b64decode(geom['v']),np.float32).reshape(-1,3)
                faces=np.frombuffer(base64.b64decode(geom['f']),np.uint32).reshape(-1,3)
                w,x,y,z=geom['quat'];rot=Rotation.from_quat([x,y,z,w]).as_matrix()
                v=((v@rot.T+geom['pos'])@br.T+bp-gp)@gr
                xx,yy,zz=((v-eye)@basis.T).T
                planes=np.stack([zz-.005,zz*th+xx,zz*th-xx,zz*tv+yy,zz*tv-yy],axis=1)
                # Conservative triangle/frustum plane test: zero candidates
                # proves no gripper triangles can enter the camera image.
                candidates=int(np.all(np.any(planes[faces]>=0,axis=1),axis=1).sum())
                report.append({'gripper_percent':float(pct),'body':body['name'],
                    'geometry':geom.get('name') or geom.get('mesh'),'possible_visible_triangles':candidates})
    expected=cfg.get('gripper_visible',False)
    per_angle=[sum(x['possible_visible_triangles'] for x in report if x['gripper_percent']==pct)>0 for pct in np.linspace(2,30,15)]
    return {'passed':all(per_angle) if expected else not any(per_angle),'expected_gripper_visible':expected,'camera':cfg,'checks':report}


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    report=check();a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print('Wrist camera matches configured gripper visibility:',report['passed'])
    if not report['passed']:raise SystemExit(1)
