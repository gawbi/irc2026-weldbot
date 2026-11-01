"""Record physical teleop + two raw cameras. This process never commands motors.

Run alongside scripts/run_teleop.sh; requires explicit camera setup confirmation.
Examples: .venv/bin/python scripts/record_teleop_episode.py --seconds 30
A recorded episode still needs human success review before training export.
"""
import argparse
from datetime import datetime
import json
from pathlib import Path
import signal
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import httpx
import zmq
from weldbot.raw_demonstrations import RawEpisode
from weldbot.training_setup import require_collection_profile


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--server',default='http://127.0.0.1:8765')
    ap.add_argument('--seconds',type=float,default=30)
    ap.add_argument('--output',type=Path)
    ap.add_argument('--workpiece',choices=['corner3_pac','t_plate_pac'],help='Operator-declared physical workpiece; never infer it from the sim scene')
    ap.add_argument('--task',default='Trace the X, Y and Z fillet seams on a three-face corner joint with a mock welding torch.')
    args=ap.parse_args()
    if not 1<=args.seconds<=600:ap.error('--seconds must be 1..600')
    try:profile=require_collection_profile()
    except ValueError as exc:raise SystemExit(str(exc))
    if args.workpiece:
        profile['workpiece']={'kind':args.workpiece,'source':'operator_declaration'}
    path=args.output or Path('datasets/teleop_raw')/datetime.now().strftime('episode_%Y%m%d_%H%M%S_%f')
    episode=RawEpisode(path,profile,args.task)
    sub=zmq.Context.instance().socket(zmq.SUB);sub.setsockopt(zmq.CONFLATE,1)
    sub.setsockopt_string(zmq.SUBSCRIBE,'');sub.connect('tcp://127.0.0.1:5557')
    def stop(*_):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop)
    started=time.monotonic()
    try:
        with httpx.Client(base_url=args.server,timeout=1,trust_env=False) as client:
            while time.monotonic()-started<args.seconds:
                if not sub.poll(100):continue
                trace=sub.recv_json()
                if trace.get('mode')!='teleop':
                    episode.rejected['not_physical_teleop']+=1;continue
                try:
                    r=client.post('/api/cameras/observation/sample',json={});r.raise_for_status()
                    episode.append(trace,r.json())
                except (ValueError,httpx.HTTPError) as exc:episode.rejected[type(exc).__name__]+=1
    except KeyboardInterrupt:pass
    finally:
        sub.close(linger=0);episode.close()
    print(json.dumps({'path':str(path),'frames':episode.count,'rejected':dict(episode.rejected),
                      'success_review_required':True},ensure_ascii=False,indent=2))
    return 0 if episode.count>0 else 1

if __name__=='__main__':raise SystemExit(main())
