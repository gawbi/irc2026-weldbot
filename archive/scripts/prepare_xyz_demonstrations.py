"""Prepare whole X->Y->Z episodes, with parallel fixed workpiece placement.

Never trims an unreachable segment. All welds and safe transfers must pass.
Offline expert timing respects the existing native 10 deg/s command rate.
"""
import argparse,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import numpy as np
from weldbot.scene import make_workpiece,build_model,HOME_Q,ARM_JOINTS
from weldbot.weld_planner import WeldPlanner,WeldParams
from weldbot.sim_data import native_from_rad,laser_gripper_trajectory,collisions_with_gripper


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output',type=Path,required=True);ap.add_argument('--episodes',type=int,default=50)
    a=ap.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    if not 1<=a.episodes<=100:ap.error('episodes must be 1..100')
    cal=json.loads((ROOT/'config/arm_calibration.json').read_text())
    pose={'x0':.27,'y0':0.,'yaw_deg':0.};wp=make_workpiece('corner3_pac',**pose);model=build_model(wp,save=False)
    for name,c in zip(ARM_JOINTS,cal['joints']):
        if c['max_tick']-c['min_tick']>=4095:continue
        lo,hi=sorted([(tick-c['zero_tick'])/c['sign']*c.get('scale',1)*2*np.pi/4096 for tick in (c['min_tick'],c['max_tick'])])
        jid=model.joint(name).id;model.jnt_range[jid]=[max(model.jnt_range[jid][0],lo),min(model.jnt_range[jid][1],hi)]
    planner=WeldPlanner(model,HOME_Q)
    pars={name:WeldParams(work_angle_deg=60,travel_angle_deg=0 if name=='Y' else 25,
             reverse=name=='Z',travel_speed_mm_s=12,standoff_mm=25) for name in ('X','Y','Z')}
    plan=planner.plan(wp.seams,WeldParams(standoff_mm=25,travel_speed_mm_s=12),q_start=HOME_Q[:6],seam_params=pars)
    if not plan.report['ok']:raise SystemExit(json.dumps(plan.report,ensure_ascii=False))
    laser=json.loads((ROOT/'config/laser_pointer.json').read_text())
    target,phases,seam_index,arc,grid=laser_gripper_trajectory(plan,cal,laser)
    for row in target:
        native_from_rad(row,cal)
        if collisions_with_gripper(planner,row):raise SystemExit('Collision in full XYZ/gripper 20 Hz trajectory')
    report={'ok':True,'full_xyz_completed':True,'full_seam_completed':True,'sequence':['X','Y','Z'],
        'collisions':0,'duration_s':float(grid[-1]),'command_speed_deg_s':10,
        'laser_gripper_sequence':True,'gripper_speed_percent_s':laser['gripper_speed_percent_s'],
        'seam_lengths_mm':{s.id:float(np.linalg.norm(np.diff(np.array(s.points),axis=0),axis=1).sum()*1000) for s in wp.seams}}
    if set(seam_index[phases=='weld'].tolist())!={0,1,2}:raise SystemExit('Missing whole XYZ phase')
    rng=np.random.default_rng(110)
    episodes=[]
    for i in range(a.episodes):
        name=f'episode_{i:03d}'
        # Geometry and roll stay fixed. Vary only unmeasured room/ceiling light
        # strengths, so the coupon stays square to its fixture in every episode.
        spec={'episode':name,'scenario_group':f'full_xyz_lighting_{i:03d}','pose':pose,'seed':110+i,
            'frames':len(target)-1,'fps':20,'seam':'XYZ','task':'Trace the complete X, Y and Z corner seams with the laser on by closing the gripper; open the gripper to turn the laser off during safe transfers.',
            'expert_source':'Full CAD IK X/Y/Z trajectory with calibrated limits and collision checks',
            'segment_report':report,'full_path_report':plan.report,'params':{'standoff_mm':25,'seam_parameters':{k:v.__dict__ for k,v in pars.items()}},
            'mesh':wp.to_json()['meshes'][0],
            'boxes':[{'name':b.name,'center':b.center,'yaw':getattr(b,'yaw',0)} for b in wp.boxes],
            'room_light_multiplier':float(rng.uniform(.7,1.3)),'ceiling_light_multiplier':float(rng.uniform(.85,1.15)),
            'diversity_note':'50 repetitions of the same complete trajectory at one fixed fixture placement; illumination varies. Does not establish unseen-placement generalization.'}
        np.savez(a.output/(name+'.npz'),target_q_rad=target,phase=phases,seam_index=seam_index,arc=arc)
        (a.output/(name+'.json')).write_text(json.dumps(spec,ensure_ascii=False,indent=2));episodes.append(name)
        print('PREPARED FULL XYZ',i+1,'/',a.episodes,flush=True)
    (a.output/'plans.json').write_text(json.dumps({'requested':a.episodes,'prepared':len(episodes),'episodes':episodes,'full_xyz_required':True,'report':report},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
