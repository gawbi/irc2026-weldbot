"""Create a portable contact sheet of exact recorded frames for human review.

This never approves an episode or changes its manifest. Output embeds sampled
images so it can be opened locally; it is not a reconstruction of the motion.
"""
import argparse
import base64
import html
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts.export_teleop_lerobot import resample


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('episode',type=Path)
    ap.add_argument('--output',type=Path,required=True)
    a=ap.parse_args()
    if a.output.exists():ap.error('Output already exists')
    root=a.episode.resolve();manifest=json.loads((root/'manifest.json').read_text())
    rows=[json.loads(s) for s in (root/'frames.jsonl').read_text().splitlines() if s]
    if not rows:raise SystemExit('No recorded frames')
    try:
        indices,lag=resample(rows);quality=f'20 Hz export timing check passed; {len(indices)} samples, max resample lag {max(lag):.1f} ms'
    except ValueError as exc:quality='Timing check FAILED: '+str(exc)
    panels=[]
    for index in sorted(set(round(i*(len(rows)-1)/max(1,min(11,len(rows)-1))) for i in range(min(12,len(rows))))):
        row=rows[index];images=[]
        for role in ('top','wrist'):
            path=(root/row['images'][role]).resolve()
            if root not in path.parents:raise ValueError('Image path escapes episode')
            encoded=base64.b64encode(path.read_bytes()).decode()
            images.append(f'<figure><figcaption>{role}</figcaption><img src="data:image/jpeg;base64,{encoded}"></figure>')
        panels.append('<section><h2>Frame '+str(index)+'</h2><div class="pair">'+''.join(images)+'</div><pre>'+html.escape(json.dumps({'state':row['state'],'sent_action':row['action']},ensure_ascii=False,indent=2))+'</pre></section>')
    page='<!doctype html><meta charset="utf-8"><title>Recorded episode review</title><style>body{font:16px system-ui;max-width:1100px;margin:24px auto;background:#12171e;color:#eee}section{background:#202a38;padding:16px;margin:20px 0}.pair{display:flex}figure{width:50%;margin:8px}img{width:100%}pre{white-space:pre-wrap}</style><h1>Recorded episode review</h1><p>Sampled contact sheet only; verify the full physical demonstration before approving success.</p><p>'+html.escape(quality)+'</p><pre>'+html.escape(json.dumps(manifest,ensure_ascii=False,indent=2))+'</pre>'+''.join(panels)
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(page)
    print(a.output)


if __name__=='__main__':main()
