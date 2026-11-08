"""Audit Isaac RGB/PhysX episodes before enabling simulation-only training export.

Checks actual joints and TCP against the expert, physical-range unit conversion,
render-pose synchronization, images, time alignment and collision geometry.
This is an automated simulation check, not human/real-welding success approval.
"""
import argparse,json,sys,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import cv2
import numpy as np
from weldbot.scene import make_workpiece,build_model,HOME_Q
from weldbot.weld_planner import WeldPlanner
from weldbot.sim_data import native_from_rad,collisions_with_gripper


def audit_episode(path,cal):
    manifest=json.loads((path/'manifest.json').read_text())
    if manifest.get('source')!='isaac_simulation' or not manifest.get('completed'):
        raise ValueError('Not a completed Isaac simulation episode')
    if not manifest['specification'].get('segment_report',{}).get('full_xyz_completed'):
        raise ValueError('Partial sections are not complete X/Y/Z demonstrations')
    laser_config=json.loads((ROOT/'config/laser_pointer.json').read_text())
    if manifest.get('laser_configuration')!=laser_config:
        raise ValueError('Laser appearance/control configuration does not match the current task')
    if manifest.get('camera_configuration')!=json.loads((ROOT/'config/sim_cameras.json').read_text()):
        raise ValueError('Camera configuration does not match the current task')
    if manifest.get('booth_lighting_configuration')!=json.loads((ROOT/'config/booth.json').read_text()):
        raise ValueError('Booth lighting configuration does not match the current task')
    if manifest.get('calibration_sha256')!=hashlib.sha256((ROOT/'config/arm_calibration.json').read_bytes()).hexdigest():
        raise ValueError('Calibration contract changed')
    rows=[json.loads(line) for line in (path/'frames.jsonl').read_text().splitlines()]
    if len(rows)<40 or len(rows)!=manifest['frames']:raise ValueError('Incomplete/too short episode')
    if len(rows)!=manifest['specification']['frames']:raise ValueError('Full trajectory was truncated')
    if manifest['robot_appearance']!=json.loads((ROOT/'config/robot_appearance.json').read_text()):
        raise ValueError('Robot appearance does not match current purple setup')
    pose=manifest['specification']['pose']
    if abs(pose['yaw_deg'])>1e-7:raise ValueError('Workpiece is not square with the fixture at yaw=0')
    workpiece=make_workpiece('corner3_pac',**pose)
    planner=WeldPlanner(build_model(workpiece,save=False),HOME_Q)
    previous=-.05;max_joint=0;max_tip=0;max_fk=0;max_render=0;brightness={'top':[],'wrist':[]};weld_order=[];previous_action=None
    contact_points={i:[] for i in range(3)}
    for i,row in enumerate(rows):
        t=row['sim_time_s']
        if row['index']!=i or abs(t-previous-.05)>1e-7:raise ValueError('Broken 20 Hz simulation-time sequence')
        previous=t
        if any(abs(v-t)>1e-7 for v in row['camera_sim_times_s'].values()):raise ValueError('Image/state time mismatch')
        actual=np.asarray(row['actual_q_rad']);desired=np.asarray(row['observation_target_q_rad'])
        if row.get('phase')=='weld' and (not weld_order or weld_order[-1]!=row['seam_index']):weld_order.append(row['seam_index'])
        if previous_action is not None and np.max(np.abs(np.array(row['action'])[:6]-previous_action[:6]))>.5001:
            raise ValueError('Expert action speed exceeds 10 deg/s at 20 Hz')
        if previous_action is not None and abs(row['action'][-1]-previous_action[-1])>laser_config['gripper_speed_percent_s']/20+.001:
            raise ValueError('Expert gripper speed exceeds the configured rate')
        previous_action=np.array(row['action'])
        for q,key in ((actual,'state'),(row['target_q_rad'],'action')):
            if not np.allclose(native_from_rad(q,cal),row[key],atol=1e-5):raise ValueError('Native unit label mismatch')
        if collisions_with_gripper(planner,actual):raise ValueError('Collision in measured PhysX arm/jaw trajectory')
        laser=row['laser'];welding=bool(row['arc'])
        expected_on=welding and row['state'][-1]<=laser_config['on_threshold_percent']
        if laser['on']!=expected_on:raise ValueError('Laser must be gated by welding phase and measured closed gripper')
        if laser.get('beam_visible',False)!=laser['on']:raise ValueError('Visible beam ON/OFF mismatch')
        if welding and not laser['on']:raise ValueError('Gripper is not closed during welding')
        if laser['on'] and (not laser['hit'] or laser.get('collision_path') not in
                           {f'/World/Workpiece/Collider{i}' for i in (11,12,13)}):
            raise ValueError('Laser missed the workpiece during welding')
        if row.get('phase') not in ('laser_close','laser_open') and not welding:
            if abs(row['state'][-1]-laser_config['gripper_open_percent'])>1:
                raise ValueError('Non-welding travel must keep the gripper open')
        tip,axis,_=planner.kin.fk(actual[:6]);target_tip,_,_=planner.kin.fk(desired[:6])
        if row.get('seam_index') in contact_points and laser['on']:
            contact_points[row['seam_index']].append(np.asarray(laser['hit_position_m']))
        max_tip=max(max_tip,float(np.linalg.norm(tip-target_tip)))
        max_fk=max(max_fk,float(np.linalg.norm(tip-row['actual_tcp_m'])))
        max_joint=max(max_joint,float(np.max(np.abs(actual-desired))))
        max_render=max(max_render,row['usd_physx_gripper_error_m'])
        if 'canonical local meshes' not in row['robot_visual_source']:raise ValueError('Robot render geometry unverified')
        for role in ('top','wrist'):
            image_path=(path/row['images'][role]).resolve()
            if path.resolve() not in image_path.parents:raise ValueError('Image path escapes episode')
            image=cv2.imread(str(image_path))
            if image is None or image.shape!=(480,640,3) or image.std()<2 or image.mean()<10:
                raise ValueError(f'{role}: missing/empty/dark image')
            brightness[role].append(float(image.mean()))
    if weld_order!=[0,1,2]:raise ValueError('The complete X -> Y -> Z sequence is missing or reordered')
    coverage={}
    for i,seam in enumerate(workpiece.seams):
        points=np.asarray(contact_points[i])
        if not len(points):raise ValueError('Missing seam endpoint measurements')
        errors=[float(np.linalg.norm(points-np.array(endpoint),axis=1).min()) for endpoint in (seam.points[0],seam.points[-1])]
        if max(errors)>.0015:raise ValueError(f'{seam.id}: full seam start/end not reached')
        coverage[seam.id]={'start_error_mm':errors[0]*1000,'end_error_mm':errors[1]*1000}
    if max_joint>np.deg2rad(1) or max_tip>.001 or max_fk>.0001 or max_render>.0001:
        raise ValueError('Tracking, forward kinematics, or render-pose error exceeds budget')
    report={'episode':path.name,'passed':True,'frames':len(rows),'fps_simulation_time':20,
        'collisions':0,'max_tracking_deg':float(np.rad2deg(max_joint)),'max_tcp_tracking_mm':max_tip*1000,
        'max_mujoco_physx_fk_difference_mm':max_fk*1000,'max_usd_physx_pose_difference_mm':max_render*1000,
        'image_mean_min':{r:min(v) for r,v in brightness.items()},
        'full_seam_completed':True,'full_xyz_completed':True,'weld_sequence':['X','Y','Z'],'endpoint_coverage':coverage,'real_robot_success_validated':False}
    report['laser_gripper_control_verified']=True
    return manifest,report


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--raw',type=Path,required=True);ap.add_argument('--expected-episodes',type=int,default=50)
    ap.add_argument('--approve-for-sim-training',action='store_true')
    a=ap.parse_args();cal=json.loads((ROOT/'config/arm_calibration.json').read_text())
    from check_sim_gripper_view import check
    camera_check=check()
    if not camera_check['passed']:raise SystemExit('Wrist camera does not match the configured gripper visibility')
    results=[];failed=[];paths=sorted(a.raw.glob('episode_*'))
    if (a.raw/'superseded.json').exists():raise SystemExit('Superseded test batch must not be used for training')
    for path in paths:
        if not path.is_dir():continue
        try:
            manifest,report=audit_episode(path,cal);results.append(report)
            if a.approve_for_sim_training:
                manifest.update(training_approved=True,simulation_quality_check=report,
                    approval_source='automated_simulation_checks',success_review=None)
                tmp=path/'manifest.json.tmp';tmp.write_text(json.dumps(manifest,ensure_ascii=False,indent=2));tmp.replace(path/'manifest.json')
        except (ValueError,KeyError,OSError) as exc:failed.append({'episode':path.name,'error':str(exc)})
    report={'source':'Isaac RTX/PhysX simulated demonstrations','expected_episodes':a.expected_episodes,
            'passed':len(results),'failed':failed,'frames':sum(r['frames'] for r in results),'episodes':results,
            'physical_geometry_match_confirmed':False,'real_task_success_validated':False}
    (a.raw/'quality_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='episodes'},ensure_ascii=False,indent=2))
    return 0 if len(results)==a.expected_episodes and not failed else 2


if __name__=='__main__':raise SystemExit(main())
