"""Record an operator's success review; never infers task success automatically."""
import argparse
import json
from pathlib import Path
import time
ap=argparse.ArgumentParser(description=__doc__)
ap.add_argument('episode',type=Path)
group=ap.add_mutually_exclusive_group(required=True)
group.add_argument('--success',action='store_true');group.add_argument('--failure',action='store_true')
ap.add_argument('--note',required=True,help='What was checked in the real recorded demonstration')
a=ap.parse_args();path=a.episode/'manifest.json';m=json.loads(path.read_text())
if m.get('source')!='physical_teleoperation' or m.get('frames',0)<20:
    raise SystemExit('검토할 실제 시연 프레임이 부족합니다.')
m.update(success_review=bool(a.success),training_approved=bool(a.success),review_note=a.note,reviewed_at=time.time())
tmp=path.with_suffix('.json.tmp');tmp.write_text(json.dumps(m,ensure_ascii=False,indent=2));tmp.replace(path)
print('학습 승인' if a.success else '실패 시연 — 학습 제외',a.episode)
