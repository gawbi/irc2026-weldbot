"""Simulation demonstration units and image/state/action validation.

No device imports: shared by Python 3.11 Isaac and Python 3.12 learning tools.
"""
import math
import numpy as np

JOINTS=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_yaw','wrist_roll','gripper']


def collisions_with_gripper(planner,q):
    """Use the same robot/environment contact gate with the observed jaw angle."""
    import mujoco
    q=np.asarray(q,float);m=planner.m;d=planner._dcol
    if q.shape!=(7,):raise ValueError('Seven measured joints required for collision audit')
    d.qpos[:]=0
    for name,value in zip(JOINTS,q):d.qpos[m.jnt_qposadr[m.joint(name).id]]=value
    mujoco.mj_forward(m,d)
    hits=[]
    for i in range(d.ncon):
        c=d.contact[i]
        if c.dist>=-.001:continue
        if any(m.geom_bodyid[g] in planner._robot_bodies for g in (c.geom1,c.geom2)):
            hits.append(f'{m.geom(c.geom1).name}<->{m.geom(c.geom2).name}')
    return hits


def laser_gripper_trajectory(plan,cal,laser):
    """Hold each seam endpoint while switching the gripper; travel with it open.

    Return a causal 20 Hz trajectory, including the stationary switch frames.
    Actual measured gripper position controls the rendered laser separately.
    """
    opened=laser['gripper_open_percent'];closed=laser['gripper_closed_percent']
    q=[];phases=[];seams=[];arcs=[];times=[];elapsed=0.
    previous_arc=False;previous_native=None
    def append(arm,pct,phase,seam,arc,min_dt=.02):
        nonlocal elapsed,previous_native
        arm7=np.r_[arm,0.];native=native_from_rad(arm7,cal);native[-1]=pct
        value=np.asarray(rad_from_native(native,cal))
        if previous_native is not None:
            elapsed+=max(min_dt,np.max(np.abs(np.array(native[:6])-previous_native[:6]))/10,
                         abs(pct-previous_native[-1])/laser['gripper_speed_percent_s'])
        q.append(value);times.append(elapsed);phases.append(phase);seams.append(seam);arcs.append(arc)
        previous_native=np.array(native)
    for i,(arm,phase,seam,arc) in enumerate(zip(plan.q,plan.phase,plan.seam_idx,plan.arc)):
        arc=bool(arc)
        if arc!=previous_arc:
            hold=arm if arc else plan.q[i-1]
            a,b=(opened,closed) if arc else (closed,opened)
            duration=abs(b-a)/laser['gripper_speed_percent_s']
            switch_phase='laser_close' if arc else 'laser_open'
            for pct in np.linspace(a,b,max(2,int(np.ceil(duration/.02))+1)):
                append(hold,float(pct),switch_phase,int(seam) if arc else int(plan.seam_idx[i-1]),False)
            append(hold,b,switch_phase,int(seam) if arc else int(plan.seam_idx[i-1]),False,laser['settle_s'])
        append(arm,closed if arc else opened,phase,int(seam),arc)
        previous_arc=arc
    if previous_arc:raise ValueError('Plan must finish with a non-welding return')
    grid=np.arange(0,times[-1]+.05,.05)
    target=np.stack([np.interp(grid,times,np.array(q)[:,j]) for j in range(7)],axis=1)
    index=np.clip(np.searchsorted(times,grid,side='right')-1,0,len(q)-1)
    return target,np.asarray(phases)[index],np.asarray(seams)[index],np.asarray(arcs)[index],grid


def rad_from_native(values,calibration):
    values=np.asarray(values,float)
    if values.shape!=(7,) or not np.isfinite(values).all():raise ValueError('Expected seven native values')
    result=[]
    for name,value,c in zip(JOINTS,values,calibration['joints']):
        if c['name']!=name:raise ValueError('Calibration joint order mismatch')
        tick=c['min_tick']+value/100*(c['max_tick']-c['min_tick']) if name=='gripper' else (c['min_tick']+c['max_tick'])/2+value*4095/360
        q=c['sign']*c.get('scale',1)*(tick-c['zero_tick'])*2*math.pi/4096
        if c['max_tick']-c['min_tick']>=4095:q=(q+math.pi)%(2*math.pi)-math.pi
        result.append(q)
    return result


def native_from_rad(q,calibration):
    q=np.asarray(q,float)
    if q.shape!=(7,) or not np.isfinite(q).all():raise ValueError('Expected finite seven-joint radians')
    out=[]
    for name,value,c in zip(JOINTS,q,calibration['joints']):
        if c['name']!=name:raise ValueError('Calibration joint order mismatch')
        tick=c['zero_tick']+c['sign']*value/c.get('scale',1)*4096/(2*math.pi)
        if c['max_tick']-c['min_tick']>=4095:tick%=4096
        if tick<c['min_tick']-1e-3 or tick>c['max_tick']+1e-3:
            raise ValueError(f'{name}: simulated target exceeds calibrated physical range')
        out.append((tick-c['min_tick'])/(c['max_tick']-c['min_tick'])*100 if name=='gripper'
                   else (tick-(c['min_tick']+c['max_tick'])/2)*360/4095)
    return out


def validate_capture(state,action,images,sim_time,camera_times,previous_time=None,*,resolution=(640,480)):
    if len(state)!=7 or len(action)!=7 or not np.isfinite([*state,*action]).all():
        raise ValueError('Invalid state/action')
    if set(images)!= {'top','wrist'} or set(camera_times)!=set(images):raise ValueError('Two cameras required')
    if not np.isfinite(sim_time) or (previous_time is not None and sim_time<=previous_time):
        raise ValueError('Simulation time is not increasing')
    for role,array in images.items():
        if array.shape!=(resolution[1],resolution[0],3) or array.dtype!=np.uint8:raise ValueError(f'{role}: invalid RGB image')
        if abs(camera_times[role]-sim_time)>1e-6:raise ValueError('Camera/state simulation time mismatch')
        if float(array.std())<2:raise ValueError(f'{role}: image is empty or nearly uniform')
