"""Read-only, age-bounded YOLO results for each real camera."""
import base64
import json
import math
from pathlib import Path
import time
from fastapi import APIRouter,HTTPException
from fastapi.responses import Response
from . import live_cameras

ROOT=Path(__file__).resolve().parents[1]
OUTPUT=ROOT/'outputs/real_yolo'
router=APIRouter()


def fresh_result(result,stream_id,now_ns=None,max_age_ms=500):
    now_ns=time.monotonic_ns() if now_ns is None else now_ns
    try:
        age=(now_ns-int(result['capture_mono_ns']))/1e6
        return (result.get('ready') is True and result.get('timestamp_verified') is True and
                result['stream_id']==stream_id and math.isfinite(age) and 0<=age<=max_age_ms)
    except (KeyError,ValueError,TypeError):return False


def latest(role):
    if role not in ('top','wrist'):raise HTTPException(404,'Unknown camera')
    try:
        source=live_cameras.capture(role).latest()
    except live_cameras.FrameUnavailable:
        return {'ready':False,'reason':'camera_unavailable'}
    try:
        result=json.loads((OUTPUT/(role+'.json')).read_text())
    except (OSError,ValueError):return {'ready':False,'reason':'not_started'}
    if not fresh_result(result,source.stream_id):
        return {'ready':False,'reason':result.get('reason','stale_result')}
    result['age_ms']=(time.monotonic_ns()-result['capture_mono_ns'])/1e6
    return result


@router.get('/api/cameras/yolo/status')
def status():
    cameras={}
    for role in ('top','wrist'):
        result=latest(role)
        cameras[role]={k:v for k,v in result.items() if k!='jpeg_b64'}
    return Response(json.dumps({'cameras':cameras}),media_type='application/json',headers={'Cache-Control':'no-store'})


@router.get('/api/cameras/yolo/{role}.jpg')
def frame(role: str):
    result=latest(role)
    if not result['ready']:raise HTTPException(503,result['reason'])
    detected=result['detections']['drawn_segments']>0
    return Response(base64.b64decode(result['jpeg_b64']),media_type='image/jpeg',headers={
        'Cache-Control':'no-store','X-Frame-Id':str(result['frame_id']),
        'X-Stream-Id':result['stream_id'],'X-Frame-Age-Ms':str(result['age_ms']),
        'X-Capture-Mono-Ns':str(result['capture_mono_ns']),'X-Timestamp-Verified':'true',
        'X-Inference-State':'detected' if detected else 'not_detected',
        'X-Inference-Ms':str(result['inference_ms']['inference'])})
