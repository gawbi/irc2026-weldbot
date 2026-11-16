"""Prepare collision-checked CAD expert trajectories for Isaac RGB demonstrations.

This planner never commands the real arm. Expert labels use CAD during synthetic
data generation; the learned ACT/SmolVLA policy receives only RGB and joint state.
"""
import argparse,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import numpy as np
from weldbot.scene import make_workpiece,build_model,HOME_Q,ARM_JOINTS
from weldbot.weld_planner import WeldPlanner,WeldParams
from weldbot.sim_data import native_from_rad


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--episodes',type=int,default=50)
    ap.add_argument('--seed',type=int,default=107)
    ap.add_argument('--seam',choices=['X','Y'],default='X')
    ap.add_argument('--yaw-deg',type=float,default=0)
    a=ap.parse_args()
    if not 1<=a.episodes<=100:ap.error('episodes must be 1..100')
    a.output.mkdir(parents=True,exist_ok=False)
    rng=np.random.default_rng(a.seed);cal=json.loads((ROOT/'config/arm_calibration.json').read_text())
    accepted=[];rejects=[]
    for attempt in range(a.episodes*6):
        pose={'x0':.27,'y0':0.,'yaw_deg':a.yaw_deg} if attempt==0 else {
            'x0':float(rng.uniform(.264,.276)),'y0':float(rng.uniform(-.008,.008)),
            'yaw_deg':a.yaw_deg}
        wp=make_workpiece('corner3_pac',**pose);model=build_model(wp,save=False)
        # Only constrain the offline planning model; never change physical calibration.
        for name,c in zip(ARM_JOINTS,cal['joints']):
            if c['max_tick']-c['min_tick']>=4095:continue
            lo,hi=sorted([(tick-c['zero_tick'])/c['sign']*c.get('scale',1)*2*np.pi/4096 for tick in (c['min_tick'],c['max_tick'])])
            jid=model.joint(name).id;model.jnt_range[jid]=[max(model.jnt_range[jid][0],lo),min(model.jnt_range[jid][1],hi)]
        planner=WeldPlanner(model,HOME_Q)
        params=WeldParams(work_angle_deg=45,travel_angle_deg=25,travel_speed_mm_s=float(rng.uniform(7,10)),standoff_mm=12)
        seam=next(s for s in wp.seams if s.id==a.seam)
        plan=planner.plan([seam],params,q_start=HOME_Q[:6])
        best=[];run=[]
        for i,row in enumerate(plan.q):
            good=plan.phase[i]=='weld' and plan.pos_err[i]<.0015 and plan.ang_err[i]<np.deg2rad(20)
            if good:
                try:native_from_rad([*row,0],cal);good=not planner.collisions(row)
                except ValueError:good=False
            if good:run.append(i)
            else:
                if len(run)>len(best):best=run
                run=[]
        if len(run)>len(best):best=run
        if len(best)<150:
            rejects.append({'attempt':attempt,'pose':pose,'issues':['No collision-free reachable weld section of at least 3 seconds']});continue
        t=plan.t[best];q=plan.q[best]
        # Only record this reachable weld section, never failed approach/home paths.
        grid=np.arange(t[0],t[-1]-.05,.05)
        target=np.stack([np.interp(grid,t,q[:,j]) for j in range(6)],axis=1)
        target=np.c_[target,np.zeros(len(target))]
        try:
            for row in target:native_from_rad(row,cal)
            for row in target:
                if planner.collisions(row[:6]):raise ValueError('Collision at a 20 Hz expert sample')
        except ValueError as exc:
            rejects.append({'attempt':attempt,'pose':pose,'issues':[str(exc)]});continue
        index=len(accepted);name=f'episode_{index:03d}'
        spec={'episode':name,'scenario_group':f'placement_{index:03d}','pose':pose,
              'seed':a.seed+index,'frames':len(target)-1,'fps':20,'seam':a.seam,
              'task':f'Trace a short reachable section of the bottom-to-{"right" if a.seam=="X" else "back"} fillet seam of a three-face corner joint with a mock welding torch.',
              'expert_source':'CAD IK trajectory, MuJoCo collision check; observations will be Isaac RTX/PhysX',
              'params':params.__dict__,'full_path_report':plan.report,
              'segment_report':{'ok':True,'collisions':0,'max_position_error_mm':float(plan.pos_err[best].max()*1000),'max_axis_error_deg':float(np.rad2deg(plan.ang_err[best].max())),'full_seam_completed':False},
              'mesh':wp.to_json()['meshes'][0],
              'boxes':[{'name':b.name,'center':b.center,'yaw':getattr(b,'yaw',0)} for b in wp.boxes],
              'room_light_multiplier':float(rng.uniform(.7,1.3)),
              'ceiling_light_multiplier':float(rng.uniform(.85,1.15))}
        np.savez(a.output/(name+'.npz'),target_q_rad=target)
        (a.output/(name+'.json')).write_text(json.dumps(spec,ensure_ascii=False,indent=2))
        accepted.append(spec);print('PREPARED',len(accepted),'/',a.episodes,pose,flush=True)
        if len(accepted)==a.episodes:break
    summary={'requested':a.episodes,'prepared':len(accepted),'episodes':[s['episode'] for s in accepted],
             'rejected_candidates':rejects,'camera_data_collected':False,'physical_geometry_match_confirmed':False}
    (a.output/'plans.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
    if len(accepted)!=a.episodes:raise SystemExit('Not enough valid trajectories; do not fabricate missing episodes')


if __name__=='__main__':main()
