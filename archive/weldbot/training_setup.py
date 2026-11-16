"""Physical camera confirmation and dataset preparation; never opens a motor port."""
import hashlib
import json
import os
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT/'config/imitation_setup.json'


def load_profile():
    return json.loads(PROFILE.read_text())


def status():
    p=load_profile()
    return {'stage1':json.loads((ROOT/p['stage1_report']).read_text()),'profile':p,
            'serial_access':{device:os.access(device,os.R_OK|os.W_OK) for device in ('/dev/ttyACM0','/dev/ttyACM1')},
            'stages':{'1':'complete','2':'complete' if p.get('physical_mount_and_focus_confirmed') else 'waiting_physical_check',
                      '3':'not_measured','4':'waiting_demonstrations'},'learning':learning_status()}


def learning_status():
    import importlib.metadata
    packages={}
    for name in ('lerobot','torch','transformers','accelerate'):
        try:packages[name]=importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:packages[name]=None
    manifests=[]
    for path in sorted((ROOT/'datasets/teleop_raw').glob('*/manifest.json')):
        try:
            m=json.loads(path.read_text())
            if m.get('source')=='physical_teleoperation':
                manifests.append({'episode':path.parent.name,'frames':m.get('frames',0),
                    'success_review':m.get('success_review'),'training_approved':m.get('training_approved',False)})
        except (OSError,ValueError):continue
    return {'packages':packages,'episodes':manifests,
            'reviewed_successes':sum(m['success_review'] is True and m['training_approved'] for m in manifests),
            'export_min_successful_episodes':5,'live_inference_mode':'shadow_no_motor_commands',
            'smolvla_weights_cached':any((Path.home()/'.cache/huggingface/hub/models--lerobot--smolvla_base/snapshots').glob('*/model.safetensors'))}


def confirm_cameras(camera_status, images, mount_fixed, focus_checked):
    if not mount_fixed or not focus_checked:
        raise ValueError('실제 장착 고정과 작업 거리에서의 초점 확인이 모두 필요합니다.')
    p=load_profile();live={c['role']:c for c in camera_status['cameras']}
    for role in ('top','wrist'):
        c=live[role]
        if not c['connected'] or c['error'] or c.get('age_ms',1e9)>200:
            raise ValueError(f'{role}: 영상 수신 상태를 먼저 확인하세요.')
        expected = p['cameras'][role].get('resolution', p['raw_resolution'])
        if c['size']!=expected or c['device']!=p['cameras'][role]['device']:
            raise ValueError(f'{role}: 카메라 장치/해상도가 준비 프로필과 다릅니다.')
        minimum_fps=p.get('minimum_capture_fps',25)
        if not c.get('timestamp_verified') or c.get('capture_fps',0)<minimum_fps:
            raise ValueError(f"{role}: 촬영 타임스탬프와 최소 {minimum_fps} fps가 필요합니다. 현재 {c.get('capture_fps',0):.1f} fps")
    out=ROOT/'outputs/camera_setup'/time.strftime('%Y%m%d_%H%M%S')
    out.mkdir(parents=True,exist_ok=False)
    for role in ('top','wrist'):
        data=images[role]
        if not data.startswith(b'\xff\xd8'):
            raise ValueError('JPEG 영상이 필요합니다.')
        path=out/(role+'.jpg');path.write_bytes(data)
        p['cameras'][role].update(reference_image=str(path.relative_to(ROOT)),reference_sha256=hashlib.sha256(data).hexdigest(),
                                 mount_verified=True,focus_verified=True)
    p['physical_mount_and_focus_confirmed']=True
    p['physical_confirmation_time']=time.time()
    p['camera_config_sha256']=hashlib.sha256((ROOT/'config/camera_sources.json').read_bytes()).hexdigest()
    tmp=PROFILE.with_suffix('.json.tmp');tmp.write_text(json.dumps(p,ensure_ascii=False,indent=2)+'\n');tmp.replace(PROFILE)
    return p


def require_collection_profile():
    p=load_profile()
    if not p.get('physical_mount_and_focus_confirmed'):
        raise ValueError('먼저 /setup 에서 카메라 장착/작업 거리 초점을 확인하세요.')
    digest=hashlib.sha256((ROOT/'config/camera_sources.json').read_bytes()).hexdigest()
    if p.get('camera_config_sha256')!=digest:
        raise ValueError('카메라 설정이 확인 이후 변경됐습니다. /setup 에서 다시 확인하세요.')
    return p
