"""Whole-seam pointer tracking with joint-space transfers around tall coupons."""
import uuid
import numpy as np
from scipy.optimize import least_squares
from .weld_planner import Plan,DT,actual_angles


def direct_pointer_plan(planner,wp,pars,preferred,distance):
    kin=planner.kin;current=planner.home_q.copy();rows=[];reports=[]
    def push(q,phase,seam=-1,arc=False,error=0.):
        tip,axis,_=kin.fk(q);rows.append((np.asarray(q).copy(),tip,axis,arc,phase,error,0.,seam))
    push(current,'move')
    def move(goal,phase):
        nonlocal current
        route=None
        # Change wrist orientation while the arm is high, then descend toward
        # the seam. This avoids sweeping the long holder through the board.
        mids=[]
        for wrist in (goal,current):
            mid=planner.home_q.copy();mid[4:]=wrist[4:];mids.append(mid)
            mid=planner.home_q.copy();mid[3:]=wrist[3:];mids.append(mid)
            mid=planner.home_q.copy();mid[0]=goal[0];mid[3:]=wrist[3:];mids.append(mid)
        for mid in mids:
            if not planner.collisions(mid) and planner._seg_free(current,mid,step=.02) and planner._seg_free(mid,goal,step=.02):route=[current,mid,goal];break
        for seed in range(3 if route is None else 0):
            candidate=planner.safe_joint_path(current,goal,iters=12000,seed=seed)
            if all(planner._seg_free(a,b,step=.02) for a,b in zip(candidate[:-1],candidate[1:])):route=candidate;break
        if route is None:raise RuntimeError('No collision-free transfer between complete seams')
        for a,b in zip(route[:-1],route[1:]):
            for q in planner._joint_move(a,b)[1:]:push(q,phase)
        current=goal.copy()
    def aim(point,axis,seed,axis_weight=.5):
        def residual(q):
            tip,actual,_=kin.fk(q)
            return np.r_[1000*(tip+distance*actual-point),axis_weight*(actual-axis),.025*(q-seed)]
        result=least_squares(residual,np.clip(seed,kin.slo+1e-8,kin.shi-1e-8),bounds=(kin.slo,kin.shi),max_nfev=80,ftol=1e-9,xtol=1e-9,gtol=1e-9)
        tip,actual,_=kin.fk(result.x);error=np.linalg.norm(tip+distance*actual-point)
        return result.x,error
    for j,seam in enumerate(wp.seams):
        params=pars[seam.id];targets,length=planner.seam_targets(seam,params)
        seed=np.asarray(preferred[j]['candidates'][0]['q_start']);coarse=[];indexes=np.linspace(0,len(targets)-1,9).astype(int)
        for k in indexes:
            tg=targets[k];result=kin.solve(tg['tip'],tg['axis'],seed,w_rest=0,w_smooth=.01,q_prev=seed,maxiter=160);seed=result.q
            coarse.append(seed.copy())
        track=[];angles=[]
        for k,tg in enumerate(targets):
            seed=np.array([np.interp(k,indexes,np.array(coarse)[:,a]) for a in range(6)])
            if track:seed=track[-1][0].copy()
            q,error=aim(tg['seam_pt'],tg['axis'],seed)
            if error>.001 or planner.collisions(q) or (track and not planner._seg_free(track[-1][0],q,step=.01)):
                candidates=[]
                for dr in [-.3,.3,-.7,.7,-1.,1.]:
                    trial=seed.copy();trial[5]+=dr;trial=np.clip(trial,kin.slo+1e-7,kin.shi-1e-7)
                    candidate,e=aim(tg['seam_pt'],tg['axis'],trial)
                    if e<.001 and not planner.collisions(candidate) and (not track or planner._seg_free(track[-1][0],candidate,step=.01)):candidates.append((np.linalg.norm(candidate-seed),candidate,e))
                if not candidates:
                    near=track[-1][0] if track else seed
                    rng=np.random.default_rng(7000+j*1000+k)
                    trials=[near]+[np.clip(near+rng.normal(size=6)*[.15,.15,.2,.3,.35,.5],kin.slo+1e-7,kin.shi-1e-7) for _ in range(70)]
                    for trial in trials:
                        candidate,e=aim(tg['seam_pt'],tg['axis'],trial,axis_weight=.025)
                        if e<.001 and not planner.collisions(candidate) and (not track or planner._seg_free(near,candidate,step=.01)):
                            candidates.append((np.linalg.norm(candidate-near),candidate,e))
                            if np.linalg.norm(candidate-near)<.15:break
                if not candidates:raise RuntimeError(f'{seam.id} blocked at {k}/{len(targets)}: {planner.collisions(q)}')
                _,q,error=min(candidates,key=lambda x:x[0])
            track.append((q,error));_,axis,_=kin.fk(q);angles.append(actual_angles(axis,tg['u'],tg['t'],tg['na'],tg['s_a']))
        print('TRACKED WHOLE',seam.id,'transferring',flush=True)
        move(track[0][0],'move')
        for _ in range(20):push(current,'preflow',j)
        for _ in range(15):push(current,'arc_start',j,True,track[0][1])
        for q,error in track:push(q,'weld',j,True,error)
        current=track[-1][0].copy()
        for _ in range(25):push(current,'crater',j,True,track[-1][1])
        for _ in range(15):push(current,'preflow',j)
        angles=np.asarray(angles)
        reports.append({'seam_id':seam.id,'joint_type':seam.joint_type,'length_mm':length*1000,'max_pos_err_mm':max(e for _,e in track)*1000,
                        'work_angle_deg':{'target':params.work_angle_deg,'mean':float(angles[:,0].mean())},'travel_angle_deg':{'target':params.travel_angle_deg,'mean':float(angles[:,1].mean())}})
    move(planner.home_q,'home')
    q,tip,axis,arc,phase,pe,ae,si=zip(*rows)
    values=planner._retime(list(q),list(tip),list(axis),list(arc),list(phase),list(pe),list(ae),list(si))
    q,tip,axis,arc,phase,pe,ae,si=values
    plan=Plan(id=uuid.uuid4().hex[:8],t=np.arange(len(q))*DT,q=np.asarray(q),tip=np.asarray(tip),axis=np.asarray(axis),arc=np.asarray(arc),phase=phase,pos_err=np.asarray(pe),ang_err=np.asarray(ae),params=params,seams=wp.seams,seam_idx=np.asarray(si))
    plan.report=planner.validate(plan,reports,[])
    return plan
