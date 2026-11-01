"""Read-only timestamp audit. Run alongside teleop_bridge.py --read-only or teleop.
No servo port access and no motor commands; reports action timing only if present.
"""
import argparse
import json
import statistics
import sys
import time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import httpx
import zmq
from weldbot.observation_sync import alignment


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--server',default='http://127.0.0.1:8765')
    ap.add_argument('--seconds',type=float,default=15)
    ap.add_argument('--report',type=Path,default=Path('outputs/observation_sync.json'))
    args=ap.parse_args()
    sub=zmq.Context.instance().socket(zmq.SUB);sub.setsockopt(zmq.CONFLATE,1)
    sub.setsockopt_string(zmq.SUBSCRIBE,'');sub.connect('tcp://127.0.0.1:5557')
    start=time.monotonic();rows=[];rejected=[];last_trace=None;last_state=None
    try:
        with httpx.Client(base_url=args.server,trust_env=False,timeout=1) as client:
            while time.monotonic()-start<args.seconds:
                if sub.poll(50):last_trace=sub.recv_json()
                if last_trace is None:
                    continue
                state_key=(last_trace.get('session_id'),tuple(last_trace.get('state_read_ns',[])))
                if state_key==last_state:
                    continue
                last_state=state_key
                try:
                    r=client.post('/api/cameras/model/sample',json={})
                    r.raise_for_status();obs=r.json()
                    metrics=alignment(obs['frames'],last_trace['state_read_ns'],last_trace.get('command_ns'),now_ns=time.monotonic_ns())
                    rows.append({'mode':last_trace.get('mode'),**metrics})
                except (KeyError,ValueError,httpx.HTTPError) as exc:
                    rejected.append(str(exc))
                time.sleep(.02)
    finally:sub.close(linger=0)
    summary={'duration_s':time.monotonic()-start,'accepted':len(rows),'rejected':len(rejected),
             'serial_received':last_trace is not None,'action_timing_measured':any(r['action_after_state'] for r in rows),
             'read_only_audit':True,'hardware_clock_sync_certified':False,
             'image_state_skew_ms_max':max((r['image_state_max_skew_ms'] for r in rows),default=None),
             'joint_read_uncertainty_ms_max':max((r['joint_read_uncertainty_ms'] for r in rows),default=None),
             'rejection_examples':rejected[:5]}
    args.report.parent.mkdir(parents=True,exist_ok=True)
    args.report.write_text(json.dumps(summary,ensure_ascii=False,indent=2));print(json.dumps(summary,ensure_ascii=False,indent=2))
    return 0 if len(rows)>20 and len(rows)/max(1,len(rows)+len(rejected))>.95 else 1

if __name__=='__main__':raise SystemExit(main())
