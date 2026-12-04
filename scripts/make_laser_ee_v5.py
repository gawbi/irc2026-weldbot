"""V5 reinforced laser mount. Export assembly-coordinate STL, not print-ready parts."""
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
OUT = ROOT / 'hardware/laser_ee_v5'


def stitch_collinear_boundary(mesh):
    """Split a long edge at an existing boundary vertex; do not fill real holes."""
    edges, counts = np.unique(mesh.edges_sorted,axis=0,return_counts=True)
    boundary = edges[counts==1]
    verts = np.unique(boundary)
    if len(boundary)!=3 or len(verts)!=3:
        return
    pairs = [(np.linalg.norm(mesh.vertices[a]-mesh.vertices[b]),a,b) for a,b in boundary]
    _,a,b = max(pairs)
    mid = next(int(v) for v in verts if v not in (a,b))
    va,vb,vm = mesh.vertices[[a,b,mid]]
    if np.linalg.norm(np.cross(vb-va,vm-va))/np.linalg.norm(vb-va)>1e-5:
        return
    for i,face in enumerate(mesh.faces):
        if a in face and b in face:
            for k in range(3):
                x,y,z = face[k],face[(k+1)%3],face[(k+2)%3]
                if {int(x),int(y)}=={int(a),int(b)}:
                    faces=mesh.faces.copy(); faces[i]=[x,mid,z]
                    mesh.faces=np.vstack([faces,[mid,y,z]])
                    return


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    body = C.body()
    laser, clip, button = C.laser_model()
    # Restore v2 full ribbed bracket and lever, then reinforce both sides.
    bracket = C.bracket()
    outer, _, _ = C.bracket_profile()
    plate_profile = C.rnd(outer.buffer(-0.4).intersection(box(46.5,-80,120,80)),1.5)
    # Continuous cheek plates carry loads from both rings into the root.
    for lo,hi in [(-10.7,10.7)]:
        bracket += C.extrude(plate_profile,lo,hi)
    # Continuous saddle beneath both rings, including the gap between them.
    bracket += C.lbox(-12.0,-7.0,-8.5,8.5,12,39)
    bracket -= C.lcyl(-5,C.LASER_L+30,C.RING_ID/2)
    bracket = bracket.simplify(0.005)
    jaw = C.jaw()
    parts = {'body':body,'reinforced_bracket':bracket,'reinforced_lever':jaw}
    colors = {'body':'.36 .4 .46','reinforced_bracket':'.38 .42 .48','reinforced_lever':'.45 .49 .55','optical_neck':'.22 .24 .28','mock_nozzle':'.8 .4 .16','laser':'.12 .13 .15','clip':'.3 .32 .35','button':'.15 .15 .15','motor':'.12 .13 .15','camera':'.15 .17 .2','camera_mount':'.42 .46 .52'}
    meshes = {k:C.to_t(v) for k,v in parts.items()}
    meshes.update({k:C.to_t(v) for k,v in [('laser',laser),('clip',clip),('button',button)]})
    meshes['motor'] = C.stock('0_sts3215.stl',C.mat((23.3749986,-7.70000096,0),(0,0,-math.pi/2)))
    cfg = json.loads((ROOT/'config/wrist_camera.json').read_text(encoding='utf-8'))['mount']
    for key,filename,tf,scale in [('camera_mount','wrist_cam_mount_p28(main).stl','T_link_mount',1),('camera','wrist_camera_so101_v1.stl','T_link_cam',1000)]:
        mesh = trimesh.load(ROOT/'hardware/wrist_cam_mount'/filename)
        mesh.apply_scale(scale)
        T = np.array(cfg[tf]); T[:3,3] *= 1000
        mesh.apply_transform(C.RX@T); meshes[key]=mesh
    report = {'status':'Prototype STL export: geometry checked; physical strength and tolerances untested','new_front_extension_mm':0,'laser_front_exposure_mm':12,'ring_ranges_mm':C.RINGS,'clip_stop_front_t_mm':42.7,'parts':{},'sampled_jaw_overlap_mm3':{}}
    print_transforms = {
        'body': np.linalg.inv(C.mat((-.949706453,0,-.218220737),(-math.pi/2,0,-math.pi/2))) @ np.linalg.inv(C.RX),
        'reinforced_lever': trimesh.transformations.rotation_matrix(math.pi/2,(1,0,0)) @ np.linalg.inv(C.RX),
        'reinforced_bracket': np.linalg.inv(C.L),
    }
    print_names = {'body':'01_body_print.stl','reinforced_lever':'02_lever_print.stl','reinforced_bracket':'03_reinforced_bracket_print.stl'}
    print_info = {}
    for name, transform in print_transforms.items():
        printable = meshes[name].copy()
        printable.apply_transform(transform)
        printable.apply_translation((0,0,-printable.bounds[0,2]))
        printable.merge_vertices(digits_vertex=5)
        printable.update_faces(printable.nondegenerate_faces())
        printable.update_faces(printable.unique_faces())
        printable.remove_unreferenced_vertices()
        stitch_collinear_boundary(printable)
        printable.export(OUT/print_names[name],file_type='stl_ascii')
        reloaded = trimesh.load(OUT/print_names[name])
        print_info[name] = {'file':print_names[name],'extent_mm':reloaded.extents.tolist(),'min_z_mm':float(reloaded.bounds[0,2]),'watertight_after_reload':bool(reloaded.is_watertight),'winding_consistent':bool(reloaded.is_winding_consistent),'positive_volume':bool(reloaded.volume>0)}
        assert reloaded.is_watertight and reloaded.is_winding_consistent and reloaded.volume>0
    report['print_files'] = print_info
    assets=[]; geoms=[]
    for name,mesh in meshes.items():
        mesh.apply_transform(C.RX)
        mesh.export(OUT/f'{name}_assembly_mm.stl')
        assets.append(f'<mesh name="{name}" file="{name}_assembly_mm.stl" scale=".001 .001 .001"/>')
        geom = f'<geom name="{name}" type="mesh" mesh="{name}" rgba="{colors[name]} 1" contype="0" conaffinity="0"/>'
        if name == 'reinforced_lever':
            geom = '<body name="jaw" pos=".0233749924 -.0202 0"><joint name="jaw_hinge" axis="0 0 -1" range="-2 110"/>' + geom.replace('type="mesh"', 'pos="-.0233749924 .0202 0" type="mesh"') + '</body>'
        geoms.append(geom)
        if name in parts:
            report['parts'][name]={'watertight':bool(mesh.is_watertight),'components':len(parts[name].decompose()),'volume_cm3':round(abs(mesh.volume)/1000,2),'solid_PLA_g':round(abs(mesh.volume)*.00124,2)}
    for angle in [-3,-2.5,-2,-1]+list(range(0,111)):
        moved=C.xf(jaw,C.jaw_pose(angle))
        report['sampled_jaw_overlap_mm3'][str(angle)]={k:round((moved ^ obj).volume(),3) for k,obj in [('body',body),('bracket',bracket),('laser',laser),('button',button),('clip',clip),('mount',C.to_m(meshes['camera_mount'].copy().apply_transform(C.RX))),('camera',C.to_m(meshes['camera'].copy().apply_transform(C.RX)))]}
    report['fixed_overlap_mm3']={k:round((bracket ^ obj).volume(),3) for k,obj in [('body',body),('laser',laser),('clip',clip),('button',button),('motor',C.to_m(meshes['motor'].copy().apply_transform(C.RX))),('mount',C.to_m(meshes['camera_mount'].copy().apply_transform(C.RX))),('camera',C.to_m(meshes['camera'].copy().apply_transform(C.RX)))]}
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
    draw.text((22,12),'v5 | 두 링 연속 받침 + 양쪽 보강판 + 두꺼운 레버',font=font,fill='#202830')
    for i,(name,label) in enumerate([('perspective','전체'),('top','상단'),('front','정면'),('right','우측'),('left','좌측'),('bottom','하단')]):
        x=(i%3)*550; y=55+(i//3)*520
        board.paste(Image.open(OUT/f'{name}.png').resize((550,500)),(x,y))
        draw.text((x+16,y+8),label,font=font,fill='#202830')
    board.save(OUT/'overview.png')
    print(json.dumps({'parts':report['parts'],'fixed_overlap_mm3':report['fixed_overlap_mm3'],'sweep_hits':{k:v for k,v in report['sampled_jaw_overlap_mm3'].items() if any(x>0.01 for x in v.values())}},indent=2))


if __name__=='__main__':
    main()




