"""Read-only browser view of the separately running Isaac Sim process."""
import json
import os
import time
from pathlib import Path

from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = Path(os.environ.get("WELDBOT_ISAAC_OUTPUT", ROOT / "outputs" / "isaacsim"))
router = APIRouter()
SIM_COLLECTION = ROOT/'outputs/sim_collection'
RECORDINGS = ROOT/'outputs/sim_recordings'


@router.post('/api/policy/stop')
def policy_stop():
    from .policy_runtime import request_policy_stop
    request_policy_stop()
    return {'ok':True,'action':'policy_stop'}


def simulation_tool_block():
    path=ROOT/'config/laser_tool_assembly.json'
    if path.exists() and json.loads(path.read_text()).get('enabled'):
        return '엔드이펙터 변경: 새 TCP 기준 경로·ACT 모델 검증 필요'
    return None


@router.get('/api/policy/status')
def policy_status():
    try:
        state=json.loads((ROOT/'outputs/policy_runtime_status.json').read_text())
        age=time.time()-state['time']
        state['active']=state.get('phase') in ('initializing','ready','running') and 0<=age<(120 if state.get('phase')=='initializing' else 5)
        state['simulation_start_blocked']=simulation_tool_block()
        return state
    except (OSError,ValueError,KeyError):return {'active':False,'simulation_start_blocked':simulation_tool_block()}


@router.post('/api/policy/simulation/start')
def start_simulation_policy():
    import subprocess
    if simulation_tool_block():raise HTTPException(409,simulation_tool_block())
    if policy_status().get('active') or sim_collection_status().get('teleop_active'):
        raise HTTPException(409,'다른 동작이 실행 중입니다')
    job=ROOT/'outputs/act_xyz30_job.json'
    try:
        run=Path(json.loads(job.read_text())['run']).resolve()
        if (ROOT/'outputs').resolve() not in run.parents:raise ValueError('Invalid run path')
        if not (run/'training/checkpoints/last/pretrained_model/model.safetensors').is_file() or not (run/'deployment_contract.json').is_file():raise ValueError('Missing checkpoint')
    except (OSError,ValueError,KeyError):raise HTTPException(503,'ACT 모델을 준비해야 합니다')
    command=['systemd-run','--user','--collect','--unit=wang-act-launch',
        '--property=WorkingDirectory='+str(ROOT),'--property=MemoryMax=256M',
        '/usr/bin/python3',str(ROOT/'scripts/start_act_simulation.py')]
    try:result=subprocess.run(command,capture_output=True,text=True,timeout=10)
    except (OSError,subprocess.TimeoutExpired):raise HTTPException(503,'가상 추론 실행기를 시작하지 못했습니다')
    if result.returncode:raise HTTPException(409,'가상 추론 실행기가 이미 시작 중이거나 사용할 수 없습니다')
    return {'ok':True,'scope':'isaac_simulation_only'}


@router.post('/api/sim-demo/{action}')
def sim_demo_action(action: str):
    import uuid
    if action not in ('start','stop'):raise HTTPException(404,'Unknown simulation action')
    state=sim_collection_status()
    if policy_status().get('active') or state.get('policy_active') or state.get('teleop_active') or not state.get('demo_available') or state.get('phase')!='preview' or state.get('preview_age_s',999)>=5:
        raise HTTPException(409,'시뮬레이션 시연 준비 중입니다')
    request={'id':uuid.uuid4().hex,'action':action,'dataset':state['dataset'],'time':time.time()}
    path=SIM_COLLECTION/'demo_request.json'
    # Concurrent web requests each get an independent temporary name.
    tmp=path.with_name(request['id']+'.tmp')
    tmp.write_text(json.dumps(request));tmp.replace(path)
    return {'ok':True,'action':action,'scope':'isaac_simulation_only'}


@router.get('/api/sim-yolo/latest')
def sim_yolo_latest():
    from fastapi.responses import JSONResponse
    from weldbot.sim_yolo import current_packet
    try:
        packet=json.loads((SIM_COLLECTION/'yolo_packet.json').read_text())
        if not packet.get('ready') or not current_packet(packet,sim_collection_status()):
            return JSONResponse({'ready':False,'reason':packet.get('reason','stale_result')},headers={'Cache-Control':'no-store'})
        packet['age_s']=round(time.time()-packet['capture_time'],3)
        return JSONResponse(packet,headers={'Cache-Control':'no-store'})
    except (OSError,ValueError,KeyError):
        return JSONResponse({'ready':False,'reason':'not_started'},headers={'Cache-Control':'no-store'})


@router.get('/api/sim-recording/latest')
def latest_sim_recording():
    try:
        meta=json.loads((RECORDINGS/'latest.json').read_text())
        path=(RECORDINGS/meta['filename']).resolve()
        if RECORDINGS.resolve() not in path.parents or not path.is_file():raise ValueError('Missing video')
        return {**meta,'available':True,'url':'/api/sim-recording/video.mp4'}
    except (OSError,ValueError,KeyError):return {'available':False}


@router.get('/api/sim-recording/video.mp4')
def sim_recording_video(download: bool=False):
    meta=latest_sim_recording()
    if not meta['available']:raise HTTPException(503,'녹화 영상을 준비 중입니다')
    return FileResponse(RECORDINGS/meta['filename'],media_type='video/mp4',filename=meta['filename'],
        content_disposition_type='attachment' if download else 'inline',headers={'Cache-Control':'no-store'})


@router.get('/api/sim-collection/status')
def sim_collection_status():
    try:
        state=json.loads((SIM_COLLECTION/'status.json').read_text())
        age=max(0,time.time()-state['time'])
        if state.get('last_capture_time'):
            state['preview_age_s']=round(max(0,time.time()-state['last_capture_time']),2)
        if state.get('phase')=='capturing' and state.get('dataset') and state.get('current_episode'):
            try:
                episode=Path(state['dataset'])/state['current_episode']
                with (episode/'frames.jsonl').open('rb') as f:
                    f.seek(0,2);f.seek(max(0,f.tell()-8192));row=json.loads(f.read().splitlines()[-1])
                state.update(current_motion_phase=row.get('phase'),current_seam_index=row.get('seam_index'),
                             episode_sim_time_s=row.get('sim_time_s'))
                first=episode/'images/top_00000.jpg';last=episode/row['images']['top']
                wall=last.stat().st_mtime-first.stat().st_mtime
                if wall>0 and row['index']>0:
                    state['render_and_save_fps']=round(row['index']/wall,2)
                    state['simulation_realtime_factor']=round(row['sim_time_s']/wall,3)
            except (OSError,ValueError,KeyError,IndexError):pass
        return {**state,'update_age_s':round(age,1),'responding':age<30}
    except (OSError,ValueError,KeyError):
        return {'phase':'not_started','requested_episodes':0,'completed_episodes':0,'saved_frames':0,'responding':False}


@router.get('/api/sim-collection/frame/{role}.jpg')
def sim_collection_frame(role: str):
    if role not in ('top','wrist','side','front'):raise HTTPException(404,'Unknown simulated camera')
    state=sim_collection_status();path=SIM_COLLECTION/(role+'.jpg')
    if role not in state.get('preview_roles',['top','wrist']):raise HTTPException(503,'Camera not active in this recording')
    if not path.is_file() or not state.get('last_capture_time'):
        raise HTTPException(503,'Isaac RTX 데이터 수집 프레임 준비 중')
    return FileResponse(path,media_type='image/jpeg',headers={'Cache-Control':'no-store',
        'X-Sim-Frame-Id':str(state.get('preview_frame',0)),
        'X-Sim-Capture-Age-S':str(round(time.time()-state['last_capture_time'],2))})


@router.get('/api/sim-collection/model')
def sim_collection_model():
    path=SIM_COLLECTION/'model.json'
    if not path.is_file():raise HTTPException(503,'수집 장면 준비 중')
    return FileResponse(path,media_type='application/json',headers={'Cache-Control':'no-store'})


def isaac_status():
    preview=sim_collection_status()
    if preview.get('purpose')=='live_preview' and preview.get('phase')=='preview':
        age=time.time()-float(preview.get('last_capture_time',0))
        if 0<=age<5:
            return {**preview,'running':True,'frames':preview.get('preview_frame',0),
                    'scene_version':preview['dataset'],'source':'실시간 RTX 가상 카메라','age_s':round(age,2)}
    try:
        state = json.loads((OUTPUT / "status.json").read_text())
    except (OSError, ValueError):
        return {"running": False, "detail": "Isaac Sim 프로세스를 시작하세요: bash scripts/run_isaacsim.sh"}
    try:
        age = time.time() - float(state.get("time", 0))
    except (TypeError, ValueError):
        return {"running": False, "detail": "Isaac Sim 상태 파일의 시각이 올바르지 않습니다."}
    return {**state, "running": 0 <= age < 5, "age_s": round(age, 2)}


@router.get("/api/isaac/status")
def status():
    return isaac_status()


@router.get("/api/isaac/frame.jpg")
def frame():
    state = isaac_status()
    if not state["running"] or state.get("visualization") == "browser_3d" or not (OUTPUT / "frame.jpg").is_file():
        raise HTTPException(503, "Isaac Sim 영상 준비 중 또는 연결 끊김")
    return FileResponse(OUTPUT / "frame.jpg", media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@router.get("/isaac")
def view():
    return FileResponse(ROOT / "web" / "isaac.html")


@router.get('/cameras')
def real_cameras_view():
    return FileResponse(ROOT/'web/cameras.html')


@router.get("/api/workpieces/corner3.stl")
def corner3_stl():
    from .corner3 import ACTIVE_ASSET
    return FileResponse(ACTIVE_ASSET, media_type="model/stl", filename="corner3_xyz.stl")
