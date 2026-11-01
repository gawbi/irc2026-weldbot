"""Read-only diagnosis of the current Isaac image-collection prerequisites.

Does not create episodes, render fallback screenshots, or command a robot.
Exit 2 means not ready. A successful camera probe alone does not certify a
complete demonstration recorder or successful welding trajectories.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

import httpx

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--server', default='http://127.0.0.1:5000')
    ap.add_argument('--report', type=Path, required=True)
    args = ap.parse_args()
    protocol = json.loads((ROOT/'config/act_smoke.json').read_text())
    blockers = []
    report = {'checked_at': datetime.now(timezone.utc).isoformat(),
              'collection_started': False, 'accepted_training_frames': 0,
              'protocol': 'config/act_smoke.json', 'blockers': blockers}
    try:
        with httpx.Client(base_url=args.server, timeout=5, trust_env=False) as c:
            response = c.get('/api/isaac/status'); response.raise_for_status()
            state = response.json()
            report['isaac'] = {k: state.get(k) for k in (
                'running', 'engine', 'visualization', 'workpiece_name', 'source')}
            if not state.get('running'):
                blockers.append('Isaac process is not publishing fresh state.')
            if state.get('visualization') != 'rtx':
                blockers.append('RTX sensor images unavailable; browser_3d is not an Isaac camera recording.')
            frame = c.get('/api/isaac/frame.jpg')
            report['overview_image_http_status'] = frame.status_code
            if frame.status_code != 200:
                blockers.append('Isaac overview image endpoint is unavailable.')
            # The current twin exports one optional overview image, not a
            # timestamped top/wrist observation packet. Never invent that pair.
            if not {'top', 'wrist'}.issubset(set(state.get('sensor_camera_roles') or [])):
                blockers.append('Verified top/wrist Isaac sensor pair and synchronized recorder are not available.')
            model_response = c.get('/api/model'); model_response.raise_for_status()
            wp = model_response.json()['workpiece']
            report['simulation_workpiece'] = {'name': wp['name'],
                                            'seam_ids': [s['id'] for s in wp.get('seams', [])]}
    except (httpx.HTTPError, ValueError, KeyError) as exc:
        blockers.append(f'Backend probe failed: {type(exc).__name__}: {exc}')
    if not protocol['common']['matching_geometry_confirmed']:
        blockers.append('Physical workpiece identity and matching simulation geometry are not confirmed.')
    report['camera_prerequisites_ready'] = not blockers
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 2 if blockers else 0


if __name__ == '__main__':
    sys.exit(main())
