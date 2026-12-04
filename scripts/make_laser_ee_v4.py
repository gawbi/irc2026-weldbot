"""V4 laser-spec-based draft. Export assembly-coordinate STL, not print-ready parts."""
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
OUT = ROOT / 'hardware/laser_ee_v4'


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    body = C.body()
    laser, clip, button = C.laser_model()
    # Retain v2 clamp/stop interfaces; intersect its support plate with slim ribs.
    keep = C.box3(38,50,-60,60,-30,30)
    for t0,t1 in C.RINGS:
        keep += C.lcyl(t0,t1,C.RO+1)
        keep += C.lbox(C.RO-2,C.RO+C.EAR_H+1,-C.EAR_W/2-1,C.EAR_W/2+1,t0,t1)
    keep += C.lbox(-13,3,-11.5,-5,40,43)
    for points,width in [([(44,-23),(55,-15),tuple(C.lp(16.5,-9))],4),
                         ([(44,2.5),(55,2.5),tuple(C.lp(36,-9))],3.5),
                         ([tuple(C.lp(43,-9)),tuple(C.lp(16,-9))],3.5)]:
        keep += C.extrude(LineString(points).buffer(width),-6,6)
    # Connect clip stop to the spine at its original lateral position.
    keep += C.lbox(-12,-7,-10.5,0,32,43)
    bracket = C.bracket() ^ keep
    # Keep original horn region; replace wide upper arms with two 5 mm ribs.
    j = C.stock('moving_jaw_so101.stl', trimesh.transformations.translation_matrix((C.P2[0],-C.P2[1],18.6999937)) @ C.mat((0,0,-18.9),(math.pi,0,-math.pi/2)))
    jaw = C.to_m(j) ^ C.box3(-100,39.5,-100,100,-100,100)
    jaw -= C.box3(35.9,41,-100,100,-C.RAIL_IN+.05,C.RAIL_IN-.05)
    h = C.LASER_D/2+C.BUTTON_H
    pad = C.lp(C.BUTTON_T,h+3)
    rail = LineString([(37.5,20),tuple(pad)]).buffer(2.5)
    for lo,hi in [(16.5,20),(-20,-16.5)]:
        jaw += C.extrude(rail,lo,hi)
    jaw += C.lbox(h+1.5,h+5,-20,20,36.5,49.5)
    jaw += C.lbox(h,h+1.6,-8,8,36.5,49.5)
    parts = {'body':body,'slim_bracket':bracket,'slim_lever':jaw}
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
    report = {'status':'DRAFT: no print approval; attachment details and dynamics unverified','new_front_extension_mm':0,'laser_front_exposure_mm':12,'ring_ranges_mm':C.RINGS,'clip_stop_front_t_mm':42.7,'parts':{},'sampled_jaw_overlap_mm3':{}}
    assets=[]; geoms=[]
    for name,mesh in meshes.items():
        mesh.apply_transform(C.RX)
        mesh.export(OUT/f'{name}_assembly_mm.stl')
        assets.append(f'<mesh name="{name}" file="{name}_assembly_mm.stl" scale=".001 .001 .001"/>')
        geom = f'<geom name="{name}" type="mesh" mesh="{name}" rgba="{colors[name]} 1" contype="0" conaffinity="0"/>'
        if name == 'slim_lever':
            geom = '<body name="jaw" pos=".0233749924 -.0202 0"><joint name="jaw_hinge" axis="0 0 -1" range="-2 110"/>' + geom.replace('type="mesh"', 'pos="-.0233749924 .0202 0" type="mesh"') + '</body>'
        geoms.append(geom)
        if name in parts:
            report['parts'][name]={'watertight':bool(mesh.is_watertight),'components':len(parts[name].decompose()),'volume_cm3':round(abs(mesh.volume)/1000,2),'solid_PLA_g':round(abs(mesh.volume)*.00124,2)}
    for angle in [-3,-2.5,-2,-1]+list(range(0,111)):
        moved=C.xf(jaw,C.jaw_pose(angle))
        report['sampled_jaw_overlap_mm3'][str(angle)]={k:round((moved ^ obj).volume(),3) for k,obj in [('body',body),('bracket',bracket),('laser',laser),('button',button),('clip',clip),('mount',C.to_m(meshes['camera_mount'].copy().apply_transform(C.RX))),('camera',C.to_m(meshes['camera'].copy().apply_transform(C.RX)))]}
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
    Tcam = np.array(cfg['T_link_cam'])
    cam_pos = Tcam[:3,3] + Tcam[:3,2]*cfg.get('lens_front_m',.027)
    cameras.append(f'<camera name="wrist" pos="{fmt(cam_pos)}" xyaxes="{fmt(Tcam[:3,0])} {fmt(-Tcam[:3,1])}" fovy="70"/>')
    xml='<mujoco><option gravity="0 0 0"/><visual><global offwidth="1100" offheight="1000"/><headlight ambient=".4 .4 .4" diffuse=".6 .6 .6"/></visual><asset><texture type="skybox" builtin="flat" rgb1=".94 .95 .97" rgb2=".94 .95 .97" width="32" height="192"/>'+''.join(assets)+'</asset><worldbody>'+''.join(geoms+cameras)+'</worldbody></mujoco>'
    (OUT/'scene.xml').write_text(xml,encoding='utf-8')
    m=mujoco.MjModel.from_xml_path(str(OUT/'scene.xml')); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
    with mujoco.Renderer(m,height=1000,width=1100) as renderer:
        for name,_,_ in views:
            renderer.update_scene(d,camera=name)
            Image.fromarray(renderer.render()).save(OUT/f'{name}.png')
        d.qpos[0] = math.radians(20)
        mujoco.mj_forward(m,d)
        renderer.update_scene(d,camera='perspective')
        Image.fromarray(renderer.render()).save(OUT/'jaw_open_20deg.png')
    with mujoco.Renderer(m,height=480,width=640) as renderer:
        for angle in [0,20]:
            d.qpos[0] = math.radians(angle)
            mujoco.mj_forward(m,d)
            renderer.update_scene(d,camera='wrist')
            Image.fromarray(renderer.render()).save(OUT/f'wrist_{angle}deg.png')
    # Separate optical front and target reference from physical geometry.
    front = np.array([.0975,-.0015,0])
    axis = np.array([math.cos(math.radians(36)),math.sin(math.radians(36)),0])
    report['camera_projection_640x480_fovy70'] = {}
    for name,point in [('laser_front',front),('reference_point_20mm',front+.020*axis)]:
        local = Tcam[:3,:3].T @ (point-cam_pos)
        f = 240/math.tan(math.radians(35))
        px = np.array([320,240])+f*local[:2]/local[2]
        report['camera_projection_640x480_fovy70'][name] = {'pixel':px.tolist(),'inside_frame':bool(local[2]>0 and 0<=px[0]<640 and 0<=px[1]<480),'occlusion_checked':False}
    report['mujoco']={'version':mujoco.__version__,'hinge_dof':int(m.nv),'finite_positions':bool(np.isfinite(d.geom_xpos).all()),'collision_response':False,'scope':'kinematic mesh rendering, not force/dynamics validation'}
    (OUT/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    board=Image.new('RGB',(1650,1110),'#f0f2f6'); draw=ImageDraw.Draw(board)
    font=ImageFont.truetype('C:/Windows/Fonts/malgun.ttf',24)
    draw.text((22,12),'v4 | 실측 레이저 · 두 링 · 클립 멈춤턱 · 슬림 구조',font=font,fill='#202830')
    for i,(name,label) in enumerate([('perspective','전체'),('top','상단'),('front','정면'),('right','우측'),('left','좌측'),('bottom','하단')]):
        x=(i%3)*550; y=55+(i//3)*520
        board.paste(Image.open(OUT/f'{name}.png').resize((550,500)),(x,y))
        draw.text((x+16,y+8),label,font=font,fill='#202830')
    board.save(OUT/'overview.png')
    print(json.dumps({'parts':report['parts'],'fixed_overlap_mm3':report['fixed_overlap_mm3'],'sweep_hits':{k:v for k,v in report['sampled_jaw_overlap_mm3'].items() if any(x>0.01 for x in v.values())}},indent=2))


if __name__=='__main__':
    main()


