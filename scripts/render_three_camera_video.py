"""Compose a continuous, synchronized 3-camera Isaac recording into H.264 MP4."""
import argparse,json,sys
from fractions import Fraction
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import av
import numpy as np
from PIL import Image,ImageDraw,ImageFont


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--episode',required=True,type=Path);ap.add_argument('--output',required=True,type=Path)
    a=ap.parse_args();m=json.loads((a.episode/'manifest.json').read_text())
    quality=json.loads((a.episode.parent/'quality_report.json').read_text())
    if not m['completed'] or not any(x['episode']==a.episode.name and x['passed'] for x in quality['episodes']):
        raise SystemExit('Completed and audited full-XYZ episode required')
    rows=[json.loads(x) for x in (a.episode/'frames.jsonl').read_text().splitlines()]
    fps=m['fps'];roles=('top','wrist','side')
    if len(rows)!=m['frames']:raise SystemExit('Incomplete frame sequence')
    order=[]
    for row in rows:
        if row['phase']=='weld' and (not order or row['seam_index']!=order[-1]):order.append(row['seam_index'])
    if order!=[0,1,2]:raise SystemExit('Missing uninterrupted complete X/Y/Z episode')
    if a.output.exists():raise SystemExit('Output already exists')
    a.output.parent.mkdir(parents=True,exist_ok=True)
    tmp=a.output.with_suffix('.partial.mp4')
    font_path='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font=ImageFont.truetype(font_path,25);small=ImageFont.truetype(font_path,20)
    titles=['상단 카메라','손목 카메라','고정 대각 카메라 · 제안 위치']
    phase_names={'laser_close':'용접 준비 · 집게 닫기','laser_open':'용접 종료 · 집게 열기',
        'weld':'용접 구간','arc_start':'용접 시작','crater':'용접 끝점',
        'preflow':'용접 준비','move':'연결 이동','approach':'접근','retract':'후퇴','return':'복귀','home':'복귀'}
    with av.open(str(tmp),'w') as container:
        stream=container.add_stream('libx264',rate=fps)
        stream.width=1920;stream.height=600;stream.pix_fmt='yuv420p'
        stream.options={'crf':'20','preset':'fast'}
        container.metadata['title']='Isaac Sim synchronized top/wrist/fixed-side X-Y-Z demonstration'
        for i,row in enumerate(rows):
            if row['index']!=i or abs(row['sim_time_s']-i/fps)>1e-7:raise ValueError('Non-continuous source timeline')
            if any(abs(t-row['sim_time_s'])>1e-7 for t in row['camera_sim_times_s'].values()):raise ValueError('Camera/state desynchronization')
            laser=row['laser'];on=laser['on'];pct=row['state'][-1]
            if on!=(bool(row['arc']) and pct<=m['laser_configuration']['on_threshold_percent']):raise ValueError('Invalid laser gate')
            canvas=Image.new('RGB',(1920,600),'#101923');draw=ImageDraw.Draw(canvas)
            seam={0:'X',1:'Y',2:'Z'}.get(row['seam_index'],'—')
            phase=phase_names.get(row['phase'],row['phase'])
            draw.text((18,8),f'Isaac Sim 5.1   |   X → Y → Z 연속 시연   |   현재 {seam} · {phase}',font=font,fill='#e8f1f8')
            color='#ff625b' if on else '#9cdbbd'
            draw.text((1270,8),f'레이저 {"ON" if on else "OFF"}   |   집게 {pct:.1f}%',font=font,fill=color)
            for j,role in enumerate(roles):
                relative=row['observer_images']['side'] if role=='side' else row['images'][role]
                path=(a.episode/relative).resolve()
                if a.episode.resolve() not in path.parents:raise ValueError('Image path escapes episode')
                with Image.open(path) as source:
                    image=source.convert('RGB')
                    if image.size!=(640,480) or np.asarray(image).std()<2 or np.asarray(image).mean()<10:raise ValueError(f'{role}: empty or dark frame {i}')
                    canvas.paste(image,(j*640,80))
                draw.text((j*640+18,47),titles[j],font=small,fill='#b7d4e8')
            draw.text((18,568),f'시뮬 시각 {row["sim_time_s"]:05.2f} / {len(rows)/fps:.2f}초   ·   20fps 시뮬 시각 기준 재생   ·   세 시점 동기화',font=small,fill='#b7c6d4')
            draw.rectangle((0,596,int(1920*(i+1)/len(rows)),599),fill='#58bce8')
            if i==next((j for j,x in enumerate(rows) if x['phase']=='weld'),-1):canvas.save(a.output.with_suffix('.jpg'),quality=93)
            frame=av.VideoFrame.from_ndarray(np.asarray(canvas),format='rgb24');frame.pts=i;frame.time_base=Fraction(1,fps)
            for packet in stream.encode(frame):container.mux(packet)
            if i%200==0:print('COMPOSED',i,'/',len(rows),flush=True)
        for packet in stream.encode():container.mux(packet)
    tmp.replace(a.output)
    with av.open(str(a.output)) as container:
        decoded=sum(1 for _ in container.decode(video=0))
    if decoded!=len(rows):raise ValueError('Encoded video frame count mismatch')
    report={'source_episode':str(a.episode.resolve()),'video':str(a.output.resolve()),'camera_roles':roles,
        'frames':decoded,'fps':fps,'duration_s':decoded/fps,'resolution':[1920,600],
        'sequence':['X','Y','Z'],'continuous_no_cuts':True,'laser_gate_verified':True,
        'playback_time_basis':'simulation time, not wall-clock capture speed',
        'side_camera_policy_input':False}
    a.output.with_suffix('.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
