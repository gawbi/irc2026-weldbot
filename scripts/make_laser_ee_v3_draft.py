"""V3 visual/mechanical draft. Export assembly-coordinate STL, not print-ready parts."""
from pathlib import Path
import json
import math
import numpy as np
import trimesh
import mujoco
from shapely.geometry import LineString, Polygon, box
from PIL import Image, ImageDraw, ImageFont
import make_laser_ee_v2 as C

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'hardware/laser_ee_v3_draft'


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    body = C.body()
    laser, clip, button = C.laser_model()
    # Replace the large lower windowed plate with a narrow curved spine.
    path = [(43,-23), (50,-18), (60,-10), tuple(C.lp(28,-9))]
    spine = C.extrude(LineString(path).buffer(4.0), -6, 6)
    tongue = C.extrude(box(38.9,-33.1,47.6,8), -C.TONGUE, C.TONGUE)
    bracket = tongue + spine
    for t0,t1 in [(24,36)]:
        bracket += C.lcyl(t0,t1,C.RO)
        bracket += C.lbox(C.RO-1.5,C.RO+C.EAR_H,-C.EAR_W/2,C.EAR_W/2,t0,t1)
        # Slim support from rear clamp to the mounting tongue.
        support = LineString([(44,-7), tuple(C.lp((t0+t1)/2,-8))]).buffer(3.5)
        bracket += C.extrude(support,-6,6)
        bracket -= C.ring_cuts(t0,t1)
    bracket -= C.lcyl(-40,110,C.RING_ID/2)
    bracket -= C.bolt_holes()
    # Slot for the existing pointer clip, with 0.5 mm nominal clearance.
    bracket -= C.lbox(-4,4,-11,-6,42,90)
    # Keep original horn region; replace wide upper arms with two 5 mm ribs.
    j = C.stock('moving_jaw_so101.stl', trimesh.transformations.translation_matrix((C.P2[0],-C.P2[1],18.6999937)) @ C.mat((0,0,-18.9),(math.pi,0,-math.pi/2)))
    jaw = C.to_m(j) ^ C.box3(-100,39.5,-100,100,-100,100)
    jaw -= C.box3(35.9,41,-100,100,-C.RAIL_IN+.05,C.RAIL_IN-.05)
    h = C.LASER_D/2+C.BUTTON_H
    pad = C.lp(C.BUTTON_T,h+3)
    rail = LineString([(37.5,20),tuple(pad)]).buffer(2.5)
    for lo,hi in [(16.5,20),(-20,-16.5)]:
        jaw += C.extrude(rail,lo,hi)
    jaw += C.lbox(h+1.5,h+5,-20,20,40.5,45.5)
    jaw += C.lbox(h,h+1.6,-8,8,40.5,45.5)
    # Straight hollow optical extension: no bent beam or optical components assumed.
    neck = (C.lcyl(-23,4,5)-C.lcyl(-24,5,3))
    collar = C.lcyl(0,5,8.5)-C.lcyl(-1,6,7.2)
    neck += collar
    neck += C.lcyl(-2,1,8.5)-C.lcyl(-3,2,3)
    nozzle = C.lcyl(-31,-21,7)-C.lcyl(-32,-20,3)
    parts = {'body':body,'slim_bracket':bracket,'slim_lever':jaw,'optical_neck':neck,'mock_nozzle':nozzle}
    colors = {'body':'.36 .4 .46','slim_bracket':'.38 .42 .48','slim_lever':'.45 .49 .55','optical_neck':'.22 .24 .28','mock_nozzle':'.8 .4 .16','laser':'.12 .13 .15','clip':'.3 .32 .35','button':'.15 .15 .15','motor':'.12 .13 .15','camera':'.15 .17 .2','camera_mount':'.42 .46 .52'}
    meshes = {k:C.to_t(v) for k,v in parts.items()}
    meshes.update({k:C.to_t(v) for k,v in [('laser',laser),('clip',clip),('button',button)]})
    meshes['motor'] = C.stock('0_sts3215.stl',C.mat((23.3749986,-7.70000096,0),(0,0,-math.pi/2)))
    cfg = json.loads((ROOT/'config/wrist_camera.json').read_text(encoding='utf-8'))['mount']
    for key,filename,tf,scale in [('camera_mount','wrist_cam_mount_p28(main).stl','T_link_mount',1),('camera','wrist_camera_so101_v1.stl','T_link_cam',1000)]:
        mesh = trimesh.load(ROOT/'hardware/wrist_cam_mount'/filename)
        mesh.apply_scale(scale)
        T = np.array(cfg[tf]); T[:3,3] *= 1000
        mesh.apply_transform(C.RX@T); meshes[key]=mesh
    report = {'status':'DRAFT: no print approval; attachment details and dynamics unverified','new_front_extension_mm':31,'clear_optical_bore_mm':6,'parts':{},'sampled_jaw_overlap_mm3':{}}
    assets=[]; geoms=[]
    for name,mesh in meshes.items():
        mesh.apply_transform(C.RX)
        mesh.export(OUT/f'{name}_assembly_mm.stl')
        assets.append(f'<mesh name="{name}" file="{name}_assembly_mm.stl" scale=".001 .001 .001"/>')
        geoms.append(f'<geom type="mesh" mesh="{name}" rgba="{colors[name]} 1" contype="0" conaffinity="0"/>')
        if name in parts:
            report['parts'][name]={'watertight':bool(mesh.is_watertight),'components':len(parts[name].decompose()),'volume_cm3':round(abs(mesh.volume)/1000,2),'solid_PLA_g':round(abs(mesh.volume)*.00124,2)}
    for angle in [-3,-2,-1,0,5,10,20,40]:
        moved=C.xf(jaw,C.jaw_pose(angle))
        report['sampled_jaw_overlap_mm3'][str(angle)]={k:round((moved ^ obj).volume(),3) for k,obj in [('body',body),('bracket',bracket),('laser',laser),('button',button)]}
    report['fixed_overlap_mm3']={k:round((bracket ^ obj).volume(),3) for k,obj in [('body',body),('laser',laser),('clip',clip)]}
    (OUT/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    trimesh.util.concatenate(list(meshes.values())).export(OUT/'90_preview_DO_NOT_PRINT.stl')
    cameras=[]
    views=[('top',[0,0,1],[0,1,0]),('front',[1,0,0],[0,0,1]),('right',[0,-1,0],[0,0,1]),('left',[0,1,0],[0,0,1]),('bottom',[0,0,-1],[0,-1,0]),('perspective',[1,-1,1],[0,0,1])]
    for name,direction,up in views:
        z=np.array(direction,dtype=float); z/=np.linalg.norm(z)
        x=np.cross(up,z); x/=np.linalg.norm(x); y=np.cross(z,x)
        fmt=lambda a:' '.join(map(str,a))
        cameras.append(f'<camera name="{name}" pos="{fmt(np.array([.05,-.01,.02])+.4*z)}" xyaxes="{fmt(x)} {fmt(y)}" projection="orthographic" fovy=".20"/>')
    xml='<mujoco><visual><global offwidth="1100" offheight="1000"/><headlight ambient=".4 .4 .4" diffuse=".6 .6 .6"/></visual><asset><texture type="skybox" builtin="flat" rgb1=".94 .95 .97" rgb2=".94 .95 .97" width="32" height="192"/>'+''.join(assets)+'</asset><worldbody>'+''.join(geoms+cameras)+'</worldbody></mujoco>'
    (OUT/'scene.xml').write_text(xml,encoding='utf-8')
    m=mujoco.MjModel.from_xml_path(str(OUT/'scene.xml')); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
    with mujoco.Renderer(m,height=1000,width=1100) as renderer:
        for name,_,_ in views:
            renderer.update_scene(d,camera=name)
            Image.fromarray(renderer.render()).save(OUT/f'{name}.png')
    board=Image.new('RGB',(1650,1110),'#f0f2f6'); draw=ImageDraw.Draw(board)
    font=ImageFont.truetype('C:/Windows/Fonts/malgun.ttf',24)
    draw.text((22,12),'v3 초안 | 가는 직선 목 + 모의 노즐 + 슬림 브래킷',font=font,fill='#202830')
    for i,(name,label) in enumerate([('perspective','전체'),('top','상단'),('front','정면'),('right','우측'),('left','좌측'),('bottom','하단')]):
        x=(i%3)*550; y=55+(i//3)*520
        board.paste(Image.open(OUT/f'{name}.png').resize((550,500)),(x,y))
        draw.text((x+16,y+8),label,font=font,fill='#202830')
    board.save(OUT/'overview.png')
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    main()


