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
    if role not in ('top','wrist','side'):raise HTTPException(404,'Unknown simulated camera')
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
    from .corner3 import ASSET
    return FileResponse(ASSET, media_type="model/stl", filename="corner_3face_xyz.stl")
