"""Interactive real demonstration session; --check is read-only.

Only --start --operator-ready may start the existing bounded teleop bridge.
No calibration changes. Child cleanup holds the follower's last pose.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import httpx
from weldbot.hardware import _ports_by_usb_serial
from weldbot.training_setup import require_collection_profile


def preflight(server):
    problems=[];ports=_ports_by_usb_serial()
    for role in ('leader','follower'):
        path=ports.get(role)
        if not path or not os.access(path,os.R_OK|os.W_OK):
            problems.append(f'{role}: serial port missing or permission required ({path})')
    try:require_collection_profile()
    except (ValueError,OSError) as exc:problems.append(str(exc))
    try:
        with httpx.Client(base_url=server,timeout=3,trust_env=False) as c:
            r=c.get('/api/status');r.raise_for_status();s=r.json()
            if s.get('exec') is not None or s.get('real',{}).get('connected') or s.get('real',{}).get('teleop'):
                problems.append('Backend execution/real connection is active; stop and disconnect before this session')
            r=c.get('/api/cameras/live/status');r.raise_for_status()
            cameras={v['role']:v for v in r.json()['cameras']}
            for role in ('top','wrist'):
                v=cameras[role]
                if not v['connected'] or v['error'] or v.get('age_ms',1e9)>200 or not v.get('timestamp_verified'):
                    problems.append(f'{role}: camera is not fresh and verified')
                profile=require_collection_profile()
                expected=profile['cameras'][role].get('resolution',profile['raw_resolution'])
                if v['size']!=expected or v.get('capture_fps',0)<profile.get('minimum_capture_fps',25):
                    problems.append(f'{role}: expected {expected}, minimum capture fps {profile.get("minimum_capture_fps",25)}')
    except (httpx.HTTPError,KeyError,ValueError) as exc:problems.append(str(exc))
    with socket.socket() as s:
        s.settimeout(.2)
        if s.connect_ex(('127.0.0.1',5557))==0:problems.append('Teleop publisher port 5557 is already owned')
    return {'ready':not problems,'ports':ports,'blockers':problems}


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    mode=ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--check',action='store_true');mode.add_argument('--start',action='store_true')
    ap.add_argument('--operator-ready',action='store_true',help='Operator is present and the arms/workspace are prepared')
    ap.add_argument('--server',default='http://127.0.0.1:5000')
    ap.add_argument('--episodes',type=int,default=5)
    ap.add_argument('--seconds',type=float,default=30)
    ap.add_argument('--task',help='Instruction describing the actual physical demonstration')
    ap.add_argument('--workpiece',choices=['corner3_pac','t_plate_pac'])
    a=ap.parse_args()
    if not 1<=a.seconds<=600 or not 1<=a.episodes<=100:ap.error('seconds 1..600, episodes 1..100 required')
    if a.start and (not a.operator_ready or not a.task or not a.workpiece):
        ap.error('--start requires --operator-ready, --task and --workpiece')
    report=preflight(a.server);print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
    if not report['ready']:return 2
    if a.check:return 0
    bridge=None;record=None
    try:
        input('두 팔 자세를 맞추고 작업 공간을 비웠다면 Enter. Ctrl+C로 취소: ')
        bridge=subprocess.Popen(['bash','scripts/run_teleop.sh'],cwd=ROOT)
        time.sleep(4)
        if bridge.poll() is not None:raise RuntimeError('Teleop bridge did not start')
        audit=subprocess.run([sys.executable,'scripts/check_observation_sync.py','--server',a.server,
                              '--seconds','10','--report','outputs/collection_sync.json'],cwd=ROOT)
        if audit.returncode:raise RuntimeError('Time alignment audit failed; no demonstration was recorded')
        for i in range(a.episodes):
            input(f'시연 {i+1}/{a.episodes}: 시작 자세로 준비하고 Enter. Ctrl+C로 종료: ')
            if bridge.poll() is not None:raise RuntimeError('Teleop bridge stopped')
            record=subprocess.Popen([sys.executable,'scripts/record_teleop_episode.py','--server',a.server,
                '--seconds',str(a.seconds),'--task',a.task,'--workpiece',a.workpiece],cwd=ROOT)
            while record.poll() is None:
                if bridge.poll() is not None:raise RuntimeError('Teleop bridge stopped during recording')
                time.sleep(.1)
            if record.returncode:raise RuntimeError('Recorder failed; inspect its rejection counts')
            record=None
        print('수집 종료. 각 시연을 영상으로 검토하고 성공/실패를 표시한 뒤 학습용으로 변환하세요.')
    except (KeyboardInterrupt,EOFError):
        print('수집 세션 종료 요청')
        return 130
    finally:
        for child in (record,bridge):
            if child is not None and child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:child.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    child.terminate();child.wait(timeout=15)
    return 0


if __name__=='__main__':raise SystemExit(main())
