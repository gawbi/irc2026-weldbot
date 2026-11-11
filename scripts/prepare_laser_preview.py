"""Prepare a complete, collision-checked A-prime laser pointing demonstration.

CAD expert preview only. Does not command hardware or claim a learned policy.
The pointer can illuminate from 60mm; this is not a welding process distance.
"""
import argparse,json,sys,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import numpy as np
from weldbot.scene import make_workpiece,build_model,HOME_Q,ARM_JOINTS
from weldbot.weld_planner import WeldPlanner,WeldParams,DT
from weldbot.sim_data import native_from_rad,laser_gripper_trajectory,collisions_with_gripper
from weldbot.laser_tool import assembly,assembly_id
from weldbot.corner3 import workpiece_id,DIMS

class LaserParams(WeldParams):
    def clamp(self):
        distance=self.standoff_mm
        if not 25<=distance<=100:raise ValueError('Pointer distance must be 25..100mm')
        self.standoff_mm=25
        notes=super().clamp();self.standoff_mm=distance
        return notes

class LaserPreviewPlanner(WeldPlanner):
    def _retime(self,Q,TIP,AX,ARC,PH,PE,AE,SI=None,vlim=None):
        # Pointer display has no thermal travel speed to preserve. Slow every
        # phase, including seam tracing, rather than exceeding a joint limit.
        SI=SI if SI is not None else [-1]*len(Q)
        out=[[Q[0]],[TIP[0]],[AX[0]],[ARC[0]],[PH[0]],[PE[0]],[AE[0]],[SI[0]]]
        for i in range(1,len(Q)):
            dq=Q[i]-Q[i-1];n=max(1,int(math.ceil(np.max(np.abs(dq))/(np.deg2rad(9.5)*DT))))
            for k in range(1,n):
                q=Q[i-1]+dq*k/n;tip,axis,_=self.kin.fk(q)
                for dest,value in zip(out,(q,tip,axis,bool(ARC[i-1] and ARC[i]),PH[i],max(PE[i-1],PE[i]),max(AE[i-1],AE[i]),SI[i])):dest.append(value)
            for dest,value in zip(out,(Q[i],TIP[i],AX[i],ARC[i],PH[i],PE[i],AE[i],SI[i])):dest.append(value)
        return out


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--output',type=Path,required=True);ap.add_argument('--distance-mm',type=float,default=60);ap.add_argument('--direct-travel',action='store_true');ap.add_argument('--seam-seeds',type=Path,help='Collision-checked coarse seam branch candidates')
    a=ap.parse_args()
    if not assembly():ap.error('Requires the A-prime tool assembly')
    a.output.mkdir(parents=True,exist_ok=False)
    pose={'x0':.27,'y0':0.,'yaw_deg':0.};wp=make_workpiece('corner3_pac',**pose);model=build_model(wp,save=False)
    cal=json.loads((ROOT/'config/arm_calibration.json').read_text())
    for name,c in zip(ARM_JOINTS,cal['joints']):
        if c['max_tick']-c['min_tick']>=4095:continue
        lo,hi=sorted([(tick-c['zero_tick'])/c['sign']*c.get('scale',1)*2*np.pi/4096 for tick in(c['min_tick'],c['max_tick'])]);j=model.joint(name).id
        model.jnt_range[j]=[max(model.jnt_range[j][0],lo),min(model.jnt_range[j][1],hi)]
    planner=LaserPreviewPlanner(model,HOME_Q);rng=np.random.default_rng(114)
    preferred=json.loads(a.seam_seeds.read_text()) if a.seam_seeds else None
    branch_index=0
    original_solve=planner.kin.solve
    def pointer_solve(pos,axis,q0,**kwargs):
        # The generic welding smoother trades away axis accuracy. On a tall
        # coupon this can sweep the side-mounted motor into a wall. Timing is
        # handled separately; track the geometric branch with a light smoother.
        kwargs['w_smooth']=.01 if kwargs.get('q_prev') is not None else 0.
        kwargs['w_rest']=0.
        return original_solve(pos,axis,q0,**kwargs)
    planner.kin.solve=pointer_solve
    def collision_free_multi(pos,axis,seeds=None,**kwargs):
        nonlocal branch_index
        if preferred:
            candidate=preferred[branch_index]['candidates'][0];branch_index+=1
            planner.kin.q_rest=np.asarray(candidate['q_start'])
            result=planner.kin.solve(pos,axis,planner.kin.q_rest,w_rest=0,**kwargs)
            if result.pos_err>=.001 or planner.collisions(result.q):raise RuntimeError('Selected seam branch is invalid')
            return result
        candidates=[np.asarray(HOME_Q[:6]),*planner.kin.seeds_for(pos,axis)]
        candidates.extend(rng.uniform(planner.kin.slo,planner.kin.shi) for _ in range(25))
        good=[]
        for seed in candidates:
            result=planner.kin.solve(pos,axis,seed,w_rest=0,**kwargs)
            if result.pos_err<.001 and not planner.collisions(result.q):
                good.append(result)
                if result.ang_err<np.deg2rad(3):break
        if not good:raise RuntimeError('No collision-free IK branch')
        return min(good,key=lambda r:r.pos_err*1000+r.ang_err)
    planner.kin.ik_multi=collision_free_multi
    pars={name:LaserParams(work_angle_deg=preferred[j]['candidates'][0]['angle'] if preferred else 45,travel_angle_deg=preferred[j]['candidates'][0]['travel'] if preferred else 25,reverse=name=='Z',travel_speed_mm_s=12,standoff_mm=a.distance_mm) for j,name in enumerate(['X','Y','Z'])}
    print('Planning full X/Y/Z with new TCP',flush=True)
    if a.direct_travel:
        if not preferred:ap.error('--direct-travel requires --seam-seeds')
        from weldbot.laser_path import direct_pointer_plan
        plan=direct_pointer_plan(planner,wp,pars,preferred,a.distance_mm/1000)
    else:
        plan=planner.plan(wp.seams,LaserParams(standoff_mm=a.distance_mm,travel_speed_mm_s=12),q_start=HOME_Q[:6],seam_params=pars)
    if not plan.report['ok']:raise RuntimeError(json.dumps(plan.report,ensure_ascii=False))
    # Solve the actual illuminated point, including arc-start dwell. A nozzle
    # position-only approach can arrive with a soft axis error and miss the edge.
    from scipy.optimize import least_squares
    from weldbot.kinematics import Kinematics
    kin=planner.kin
    for i in np.where(plan.arc)[0]:
        j=int(plan.seam_idx[i]);seam=wp.seams[j];ends=np.array(seam.points)[[0,-1]]
        edge=ends[1]-ends[0];length=np.linalg.norm(edge);unit=edge/length
        if plan.phase[i]=='arc_start':point=ends[1] if pars[seam.id].reverse else ends[0]
        elif plan.phase[i]=='crater':point=ends[0] if pars[seam.id].reverse else ends[1]
        else:
            requested=plan.tip[i]+plan.axis[i]*(a.distance_mm/1000)
            point=ends[0]+np.clip((requested-ends[0])@unit,0,length)*unit
        previous=plan.q[i].copy();axis_target=plan.axis[i].copy()
        def residual(q):
            tip,axis,_=kin.fk(q)
            return np.r_[1000*(tip+axis*(a.distance_mm/1000)-point),.5*(axis-axis_target),.02*(q-previous)]
        result=least_squares(residual,previous,bounds=(kin.slo,kin.shi),max_nfev=60,ftol=1e-9,xtol=1e-9,gtol=1e-9)
        plan.q[i]=result.x;tip,axis,_=kin.fk(result.x);plan.tip[i]=tip;plan.axis[i]=axis
        plan.pos_err[i]=np.linalg.norm(tip+axis*(a.distance_mm/1000)-point)
        if plan.pos_err[i]>.001:raise RuntimeError('Illuminated point IK failed')
    values=planner._retime(plan.q,plan.tip,plan.axis,plan.arc,plan.phase,plan.pos_err,plan.ang_err,plan.seam_idx)
    plan.q,plan.tip,plan.axis,plan.arc,plan.phase,plan.pos_err,plan.ang_err,plan.seam_idx=values
    plan.q=np.asarray(plan.q);plan.arc=np.asarray(plan.arc);plan.seam_idx=np.asarray(plan.seam_idx);plan.pos_err=np.asarray(plan.pos_err);plan.ang_err=np.asarray(plan.ang_err);plan.t=np.arange(len(plan.q))*DT
    plan.report=planner.validate(plan,plan.report['seams'],plan.report['warnings'])
    if not plan.report['ok']:raise RuntimeError(json.dumps(plan.report,ensure_ascii=False))
    laser=json.loads((ROOT/'config/laser_pointer.json').read_text());target,phases,si,arc,grid=laser_gripper_trajectory(plan,cal,laser)
    native=np.array([native_from_rad(row,cal) for row in target]);speed=np.max(np.abs(np.diff(native[:,:6],axis=0))/.05)
    if speed>10.001:raise RuntimeError(f'Command speed {speed} exceeds limit')
    for i,row in enumerate(target):
        hits=collisions_with_gripper(planner,row)
        if hits:raise RuntimeError(f'Frame {i}: {hits}')
    np.savez(a.output/'candidate.npz',target_q_rad=target,phase=phases,seam_index=si,arc=arc,grid=grid)
    (a.output/'planner_report.json').write_text(json.dumps(plan.report,ensure_ascii=False,indent=2))
    coverage={}
    for j,seam in enumerate(wp.seams):
        points=np.array(seam.points);delta=points[-1]-points[0];length=np.linalg.norm(delta);direction=delta/length
        errors=[];projected=[];distances=[]
        for row in target[(si==j)&arc]:
            tip,axis,_=planner.kin.fk(row[:6]);normal=axis-direction*(axis@direction)
            along=-(tip-points[0])@normal/(normal@normal)
            projected_point=tip+along*axis;distance=(projected_point-points[0])@direction
            errors.append(np.linalg.norm(projected_point-(points[0]+np.clip(distance,0,length)*direction)));projected.append(distance);distances.append(along)
        if not errors or max(errors)>.002 or min(distances)<=0 or min(projected)>.002 or max(projected)<length-.002:
            raise RuntimeError(f'{seam.id} incomplete ray coverage: maxerr={max(errors,default=1)} start={min(projected,default=1)} end={max(projected,default=0)} length={length}')
        coverage[seam.id]={'max_ray_error_mm':max(errors)*1000,'start_gap_mm':max(0,min(projected))*1000,'end_gap_mm':max(0,length-max(projected))*1000,'min_ray_distance_mm':min(distances)*1000}
    report={'ok':True,'full_xyz_completed':True,'full_seam_completed':True,'sequence':['X','Y','Z'],'collisions':0,'duration_s':float(grid[-1]),'command_speed_deg_s':float(speed),'laser_gripper_sequence':True,'ray_coverage':coverage,'validation':'Nominal conservative MuJoCo collision and ray-line coverage; native replay checked separately'}
    spec={'episode':'episode_000','scenario_group':'aprime_full_xyz_preview','pose':pose,'frames':len(target)-1,'fps':20,'seam':'XYZ','task':'Point the green laser along complete X/Y/Z seams; open the switch lever during transfers.','expert_source':'CAD IK demonstration, not ACT inference','tool_assembly_id':assembly_id(),'workpiece_id':workpiece_id(),'workpiece_dimensions_mm':DIMS,'segment_report':report,'full_path_report':plan.report,'params':{'pointer_distance_mm':a.distance_mm},'mesh':wp.to_json()['meshes'][0],'boxes':[{'name':b.name,'center':b.center,'yaw':getattr(b,'yaw',0)} for b in wp.boxes],'room_light_multiplier':1.,'ceiling_light_multiplier':1.}
    np.savez(a.output/'episode_000.npz',target_q_rad=target,phase=phases,seam_index=si,arc=arc)
    (a.output/'episode_000.json').write_text(json.dumps(spec,ensure_ascii=False,indent=2));print(json.dumps(report,ensure_ascii=False),flush=True)
if __name__=='__main__':main()
