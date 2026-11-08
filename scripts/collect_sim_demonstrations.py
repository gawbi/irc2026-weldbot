"""Record real Isaac RTX/PhysX demonstrations; never opens a robot or USB camera.

Run with .venv-isaacsim after prepare_sim_demonstrations.py. Physics is sampled at
20 Hz; images and measured state precede each applied expert target. This is
idealized mock-welding section tracing, not thermal/contact welding simulation.
"""
import argparse,json,os,sys,time,shutil,hashlib,math
import base64
import copy
import urllib.request
import itertools
import signal
from contextlib import nullcontext
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))


def atomic(path,data):
    tmp=path.with_suffix(path.suffix+'.tmp');tmp.write_bytes(data);tmp.replace(path)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--plans',type=Path)
    ap.add_argument('--preview-only',action='store_true',help='Live top/wrist RTX view following backend observations, with no dataset recording')
    ap.add_argument('--simulation-only',action='store_true',help='Use local scene/plan state; do not read physical teleoperation or require a backend')
    ap.add_argument('--demo-autostart',action='store_true',help='Start the supplied simulation demonstration immediately')
    ap.add_argument('--demo-plan',type=Path,help='Validated full XYZ plan for simulation-only web playback')
    ap.add_argument('--policy-session',type=Path,help='Simulation-only ACT observation/action IPC folder')
    ap.add_argument('--preview-fps',type=float,default=5,help='Live preview rate cap; recording stays at 20 Hz')
    ap.add_argument('--preview-resolution',nargs=2,type=int,metavar=('WIDTH','HEIGHT'),help='Optional low-resolution preview; never changes recording resolution')
    ap.add_argument('--preview-seconds',type=float,default=0,help='Stop preview after this duration; 0 runs until stopped')
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--episodes',type=int,default=50)
    ap.add_argument('--allow-section-probe',action='store_true',help='Explicit software diagnostic only; not the requested full-XYZ dataset')
    ap.add_argument('--observer-camera',type=Path,help='Optional third RTX camera for observation/recording; never a policy input')
    ap.add_argument('--stage',type=Path,default=ROOT/'outputs/isaacsim/weldbot_scene.usda')
    ap.add_argument('--experience',type=Path,help='Optional app-owned Kit experience (for an isolated runtime migration)')
    ap.add_argument('--model',type=Path,default=ROOT/'outputs/isaacsim/model.json')
    a=ap.parse_args()
    from importlib.metadata import version
    runtime_version=version('isaacsim')
    if a.demo_autostart and (not a.preview_only or not a.demo_plan or a.policy_session):ap.error('--demo-autostart requires an expert preview plan')
    if a.policy_session:
        if not a.preview_only:ap.error('--policy-session requires --preview-only')
        a.demo_plan=None
        a.policy_session=a.policy_session.resolve();a.policy_session.mkdir(exist_ok=True,parents=True)
    if not 1 <= a.preview_fps <= 20:ap.error('--preview-fps must be between 1 and 20')
    if a.preview_seconds < 0:ap.error('--preview-seconds must be nonnegative')
    width,height=((320,240) if runtime_version.startswith('6.') else (480,360)) if a.preview_only and not a.policy_session else (640,480)
    if a.preview_resolution:
        if not a.preview_only or a.policy_session or any(v<120 or v>1280 for v in a.preview_resolution):
            ap.error('--preview-resolution is only for non-policy previews, 120..1280 pixels')
        width,height=a.preview_resolution
    from weldbot.laser_tool import assembly,validate_plan_tool
    tool_assembly=assembly()
    if tool_assembly and a.policy_session:
        ap.error('A-prime tool assembly changed: old demonstration paths/policies are incompatible. Replan and validate the new TCP first.')
    demo_spec=None;demo_trajectory=None
    if a.demo_plan:
        import numpy as np
        if not a.preview_only:ap.error('--demo-plan requires --preview-only')
        demo_spec=json.loads(a.demo_plan.read_text())
        from weldbot.corner3 import validate_plan_workpiece
        try:
            validate_plan_tool(demo_spec)
            validate_plan_workpiece(demo_spec)
        except ValueError as exc:ap.error(str(exc))
        if not demo_spec.get('segment_report',{}).get('full_xyz_completed'):ap.error('Demo requires validated complete XYZ plan')
        with np.load(a.demo_plan.with_suffix('.npz')) as data:
            demo_trajectory={key:data[key] for key in data.files}
    if not a.model.is_file() or not a.stage.is_file():
        ap.error('Run scripts/run_isaacsim.sh first to export outputs/isaacsim/model.json and weldbot_scene.usda')
    if not a.preview_only and a.plans is None:ap.error('--plans is required for recording')
    specs=[None] if a.preview_only else sorted(a.plans.glob('episode_*.json'))[:a.episodes]
    if not a.preview_only and len(specs)!=a.episodes:ap.error('Not enough validated expert plans')
    if not a.preview_only:
        for path in specs:
            from weldbot.corner3 import validate_plan_workpiece
            try:
                specification=json.loads(path.read_text())
                validate_plan_tool(specification)
                validate_plan_workpiece(specification)
            except ValueError as exc:ap.error(str(exc))
    if not a.preview_only and not a.allow_section_probe and any(not json.loads(p.read_text()).get('segment_report',{}).get('full_xyz_completed') for p in specs):
        ap.error('Full X/Y/Z episodes are required; partial section plans are not production data')
    a.output=a.output.resolve();a.output.mkdir(parents=True,exist_ok=False)
    monitor=ROOT/'outputs/sim_collection';monitor.mkdir(parents=True,exist_ok=True)
    job={'phase':'starting','requested_episodes':0 if a.preview_only else a.episodes,'completed_episodes':0,'saved_frames':0,
         'prepared_plans':0 if a.preview_only else len(specs),'preview_frame':0,'dataset':str(a.output),
         'purpose':'live_preview' if a.preview_only else 'demonstration_recording',
         'detail':'Isaac RTX 가상 카메라를 준비하고 있습니다. 실물 팔은 사용하지 않습니다.'}
    def publish(**fields):
        job.update(fields,time=time.time());atomic(monitor/'status.json',json.dumps(job,ensure_ascii=False).encode())
    publish()
    def terminate(*_):raise KeyboardInterrupt('Isaac viewer stopped')
    signal.signal(signal.SIGTERM,terminate)
    shutil.copy2(a.stage,a.output/'source_scene.usda')
    cal=json.loads((ROOT/'config/arm_calibration.json').read_text())
    booth=json.loads((ROOT/'config/booth.json').read_text());model_payload=json.loads(a.model.read_text());base_model=model_payload['workpiece']
    camera_config=json.loads((ROOT/'config/sim_cameras.json').read_text())
    laser_config=json.loads((ROOT/'config/laser_pointer.json').read_text())
    observer=json.loads(a.observer_camera.read_text()) if a.observer_camera and not a.preview_only else None
    preview_roles=['top','wrist']+(['front'] if a.preview_only and camera_config.get('front',{}).get('enabled') else [])+(['side'] if observer and observer.get('enabled') else [])
    publish(preview_roles=preview_roles,resource_profile='low_memory' if a.preview_only else 'recording',
            camera_resolution=[width,height],fps_limit=a.preview_fps if a.preview_only else None,
            demo_available=demo_spec is not None,demo_state='idle',demo_source='CAD expert trajectory; YOLO observation only',
            policy_active=a.policy_session is not None,policy_state='starting' if a.policy_session else None,
            policy_session=str(a.policy_session) if a.policy_session else None,
            demo_duration_s=demo_spec['segment_report']['duration_s'] if demo_spec else None)
    base_position=model_payload.get('robot_base_world_m')
    if base_position is None:
        with urllib.request.urlopen('http://127.0.0.1:8765/api/frames',timeout=3) as response:
            base_position=json.load(response)['base_link']['xyz']
    if len(base_position)!=3 or not all(math.isfinite(v) for v in base_position):
        raise ValueError('Invalid robot base world position in exported scene metadata')
    from isaacsim import SimulationApp
    render_settings={'limit_cpu_threads':4,'extra_args':[
        '--/persistent/physics/numThreads=2',
        '--/rtx-transient/resourcemanager/texturestreaming/enabled=true',
        '--/rtx-transient/resourcemanager/texturestreaming/memoryBudget=0.2',
        '--/exts/isaacsim.core.throttling/enable_async=false',
    ]}
    if a.experience:
        from importlib.util import find_spec
        isaac_root=Path(find_spec('isaacsim').origin).parent
        render_settings['extra_args']+=['--ext-folder',str(isaac_root/'extsDeprecated')]
    app=SimulationApp({'headless':True,'width':width,'height':height,'multi_gpu':False,'active_gpu':0,
        'renderer':'RayTracedLighting','anti_aliasing':0,'disable_viewport_updates':True,
        'open_usd':str(a.output/'source_scene.usda'),'create_new_stage':False,**render_settings},
        experience=str(a.experience.resolve()) if a.experience else '')
    import numpy as np
    import omni.usd
    import omni.physx
    import omni.replicator.core as rep
    from pxr import UsdGeom,UsdLux,Gf,UsdPhysics,UsdShade,Sdf
    from isaacsim.core.api import World
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    import carb
    renderer_settings=carb.settings.get_settings()
    bloom=laser_config.get('bloom',{})
    renderer_settings.set('/rtx/post/lensFlares/enabled',bloom.get('enabled',False))
    renderer_settings.set('/rtx/post/lensFlares/flareScale',bloom.get('scale',.06))
    renderer_settings.set('/rtx/post/lensFlares/cutoffPoint',[bloom.get('cutoff',2.)]*3)
    renderer_settings.set('/rtx/post/lensFlares/energyConstrainingBlend',bloom.get('energy_conserving',True))
    from PIL import Image
    from io import BytesIO
    from weldbot.sim_data import native_from_rad,rad_from_native,validate_capture,JOINTS
    from weldbot.robot_appearance import render_rgba
    stage=omni.usd.get_context().get_stage()
    from weldbot.sim_surfaces import apply_usd_surfaces
    apply_usd_surfaces(stage,model_payload)
    from weldbot.isaac_workpiece import apply_usd_workpiece
    apply_usd_workpiece(stage,model_payload)
    from weldbot.laser_tool import patch_usd
    patch_usd(stage,model_payload)
    world=World(stage_units_in_meters=1.0,physics_dt=1/60,rendering_dt=1/20)
    SimulationManager.enable_fabric(False)
    world.get_physics_context().set_physx_update_transformations_settings(update_to_usd=True)
    world.get_physics_context().set_gravity(0)
    robot=world.scene.add(SingleArticulation(prim_path='/soarm101_7dof',name='weldbot_collection'))
    world.reset();robot.set_world_pose(position=np.asarray(base_position,float))
    indices=np.array([robot.get_dof_index(n) for n in JOINTS])
    rep.orchestrator.set_capture_on_play(False)
    # Explicit render meshes avoid the URDF importer's prototype/instance path
    # problems after headless USD export. The physics articulation stays intact.
    # These are the same canonical local robot meshes as /api/model, driven only
    # by measured PhysX link poses, with no collision or policy-input overlays.
    display_ops={}
    for body in model_payload['bodies']:
        name=body['name'];source_visual=stage.GetPrimAtPath('/soarm101_7dof/'+name+'/visuals')
        if source_visual:UsdGeom.Imageable(source_visual).CreateVisibilityAttr('invisible')
        group=UsdGeom.Xform.Define(stage,'/World/RobotDisplay/'+name)
        display_ops[name]=(group.AddTranslateOp(),group.AddOrientOp())
        for j,geom in enumerate(body['geoms']):
            path=str(group.GetPath())+f'/Geometry{j}'
            if geom['type']=='mesh':
                visual=UsdGeom.Mesh.Define(stage,path)
                vertices=np.frombuffer(base64.b64decode(geom['v']),np.float32).reshape(-1,3)
                faces=np.frombuffer(base64.b64decode(geom['f']),np.uint32).reshape(-1,3)
                visual.CreatePointsAttr(vertices.tolist());visual.CreateFaceVertexCountsAttr([3]*len(faces))
                visual.CreateFaceVertexIndicesAttr(faces.flatten().tolist());visual.CreateSubdivisionSchemeAttr('none')
                visual.CreateDoubleSidedAttr(True)
            elif geom['type']=='cylinder':
                visual=UsdGeom.Cylinder.Define(stage,path);visual.CreateRadiusAttr(geom['size'][0]);visual.CreateHeightAttr(2*geom['size'][1])
            elif geom['type']=='capsule':
                visual=UsdGeom.Capsule.Define(stage,path);visual.CreateRadiusAttr(geom['size'][0]);visual.CreateHeightAttr(2*geom['size'][1])
            elif geom['type']=='box':
                visual=UsdGeom.Cube.Define(stage,path);visual.CreateSizeAttr(1)
                visual.AddScaleOp().Set(Gf.Vec3f(*(2*np.array(geom['size']))))
            else:continue
            visual.AddTranslateOp().Set(Gf.Vec3d(*geom['pos']))
            quat=geom['quat'];visual.AddOrientOp().Set(Gf.Quatf(quat[0],Gf.Vec3f(*quat[1:])))
            visual.CreateDisplayColorAttr([Gf.Vec3f(*render_rgba(geom)[:3])])

    def set_look(op,position,target,up=(0,0,1)):
        matrix=Gf.Matrix4d().SetLookAt(Gf.Vec3d(*position),Gf.Vec3d(*target),Gf.Vec3d(*up)).GetInverse()
        op.Set(matrix)

    cameras={};annotators={};products=[]
    for role in preview_roles:
        camera=UsdGeom.Camera.Define(stage,'/World/CollectionCameras/'+role)
        aperture=20.955
        config=observer if role=='side' else camera_config[role]
        camera.CreateFocalLengthAttr(aperture/(2*np.tan(np.deg2rad(config['horizontal_fov_deg'])/2)));camera.CreateHorizontalApertureAttr(aperture)
        camera.CreateVerticalApertureAttr(20.955*height/width);camera.CreateClippingRangeAttr(Gf.Vec2f(.005,10))
        cameras[role]=camera.AddTransformOp()
        product=rep.create.render_product(str(camera.GetPath()),(width,height));products.append(product)
        annotators[role]=rep.AnnotatorRegistry.get_annotator('rgb');annotators[role].attach([product])
    top=camera_config['top'];set_look(cameras['top'],top['position_m'],top['target_m'],top['up'])
    if 'side' in cameras:set_look(cameras['side'],observer['position_m'],observer['target_m'],observer['up'])
    if 'front' in cameras:
        front=camera_config['front'];set_look(cameras['front'],front['position_m'],front['target_m'],front['up'])
    wrist=camera_config['wrist']
    # Put the modeled overhead camera housing behind its own optical center.
    # A higher, unrelated render camera otherwise photographs that housing as
    # a large black rectangle and completely occludes the coupon below it.
    top_housing=next((i for i,g in enumerate(base_model.get('jig',[])) if g.get('name')=='pac_topcam_body'),None)
    if top_housing is not None:
        housing_position=(np.asarray(top['position_m'])+np.array([0,0,.027])).tolist()
        housing=base_model['jig'][top_housing]
        xf=UsdGeom.Xformable(stage.GetPrimAtPath(f'/World/Workpiece/Jig{top_housing}'))
        for op in xf.GetOrderedXformOps():
            if op.GetOpType()==UsdGeom.XformOp.TypeTranslate:op.Set(Gf.Vec3d(*housing_position))
        housing['pos']=housing_position
    room=booth['ambient_lighting'];opening=UsdLux.RectLight.Define(stage,'/World/Workpiece/RoomOpeningLight')
    opening.CreateWidthAttr(room['size_m'][0]);opening.CreateHeightAttr(room['size_m'][1]);opening.CreateNormalizeAttr(False)
    opening.CreateEnableColorTemperatureAttr(True);opening.CreateColorTemperatureAttr(room['color_temperature_k'])
    UsdGeom.Xformable(opening).ClearXformOpOrder()
    set_look(opening.AddTransformOp(),room['position_m'],(.25,0,.30))
    dome=UsdLux.DomeLight(stage.GetPrimAtPath('/World/Light'));dome.GetIntensityAttr().Set(room['dome_intensity_usd'])
    # The exported stage may predate the current lighting configuration. Apply
    # config values here rather than inheriting stale intensities from that USD.
    led_intensities=[]
    for light_index,light_config in enumerate(booth['lights']):
        prefix=f'/World/Workpiece/Light{light_index}/'
        value=light_config['intensity_usd'] if light_config.get('enabled',True) else 0
        for prim in stage.Traverse():
            if prim.IsA(UsdLux.RectLight) and str(prim.GetPath()).startswith(prefix):
                led_intensities.append((UsdLux.RectLight(prim).GetIntensityAttr(),value))

    # User-requested visible beam and enlarged spot are scene geometry, so
    # camera previews and saved RTX RGB have the same laser appearance.
    spot=UsdGeom.Cylinder.Define(stage,'/World/LaserSurfaceSpot')
    spot.CreateRadiusAttr(laser_config['spot_radius_m']);spot.CreateHeightAttr(.0001)
    spot_position=spot.AddTranslateOp();spot_orientation=spot.AddOrientOp()
    spot.CreateDisplayColorAttr([Gf.Vec3f(*laser_config['color_rgb'])])
    material=UsdShade.Material.Define(stage,'/World/LaserMaterial')
    shader=UsdShade.Shader.Define(stage,'/World/LaserMaterial/Surface');shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*laser_config['color_rgb']))
    shader.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*[v*laser_config.get('spot_emission',12) for v in laser_config['color_rgb']]))
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
    UsdShade.MaterialBindingAPI.Apply(spot.GetPrim()).Bind(material)
    beam=UsdGeom.Cylinder.Define(stage,'/World/LaserVisibleBeam')
    beam.CreateRadiusAttr(laser_config['beam_radius_m'])
    beam_height=beam.CreateHeightAttr(.001)
    beam_position=beam.AddTranslateOp();beam_orientation=beam.AddOrientOp()
    beam_material=UsdShade.Material.Define(stage,'/World/LaserBeamMaterial')
    beam_shader=UsdShade.Shader.Define(stage,'/World/LaserBeamMaterial/Surface')
    beam_shader.CreateIdAttr('UsdPreviewSurface')
    beam_shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*laser_config['color_rgb']))
    beam_shader.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*[v*laser_config['beam_emission'] for v in laser_config['color_rgb']]))
    beam_shader.CreateInput('opacity',Sdf.ValueTypeNames.Float).Set(laser_config['beam_opacity'])
    beam_material.CreateSurfaceOutput().ConnectToSource(beam_shader.ConnectableAPI(),'surface')
    UsdShade.MaterialBindingAPI.Apply(beam.GetPrim()).Bind(beam_material)
    halo=UsdGeom.Mesh.Define(stage,'/World/LaserSurfaceHalo')
    halo.CreateFaceVertexCountsAttr([3,3]);halo.CreateFaceVertexIndicesAttr([0,1,2,0,2,3]);halo.CreateSubdivisionSchemeAttr('none');halo.CreateDoubleSidedAttr(True)
    halo_uv=UsdGeom.PrimvarsAPI(halo).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.vertex)
    hm=UsdShade.Material.Define(stage,'/World/LaserHaloMaterial');hs=UsdShade.Shader.Define(stage,'/World/LaserHaloMaterial/Surface');hs.CreateIdAttr('UsdPreviewSurface')
    reader=UsdShade.Shader.Define(stage,'/World/LaserHaloMaterial/UV');reader.CreateIdAttr('UsdPrimvarReader_float2');reader.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st')
    texture=UsdShade.Shader.Define(stage,'/World/LaserHaloMaterial/Texture');texture.CreateIdAttr('UsdUVTexture')
    texture.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(str(ROOT/laser_config['surface_halo']['texture']))
    texture.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('raw')
    texture.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(),'result')
    e=laser_config['surface_halo']['emission'];texture.CreateInput('scale',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(e,e,e,1))
    hs.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(texture.ConnectableAPI(),'rgb')
    hs.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0))
    hs.CreateInput('opacity',Sdf.ValueTypeNames.Float).ConnectToSource(texture.ConnectableAPI(),'a')
    hm.CreateSurfaceOutput().ConnectToSource(hs.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(halo.GetPrim()).Bind(hm)
    query=omni.physx.get_physx_scene_query_interface()

    def update_laser(actual,p,r,welding,emitter=None):
        native=native_from_rad(actual,cal)
        on=bool(laser_config['enabled'] and welding and native[-1]<=laser_config['on_threshold_percent'])
        origin=p+r@np.array(tool_assembly["laser_front_link_m"] if tool_assembly else [.135,0,0]);direction=r@np.array(tool_assembly["laser_direction_link"] if tool_assembly else [1,0,0])
        if tool_assembly and emitter is not None:
            origin=emitter[:3]+rotation(emitter)@np.array([tool_assembly['laser_length_m'],0,0]);direction=rotation(emitter)[:,0]
        result={'on':on,'welding_requested':bool(welding),'gripper_percent':native[-1],'origin_m':origin.tolist(),
                'direction':direction.tolist(),'hit':False,'hit_position_m':None}
        spot.CreateVisibilityAttr().Set('invisible')
        beam.CreateVisibilityAttr().Set('invisible')
        halo.CreateVisibilityAttr().Set('invisible')
        if on:
            # Convex collision meshes can contain the emitting surface, and
            # fixed-joint solver tolerances can put a grip-derived origin inside
            # its own cylinder. Use the measured emitter frame and filter only
            # that source body, retaining occlusion by the arm and environment.
            hits=[]
            def laser_hit(candidate):
                collision=str(candidate.collision)
                if not collision.startswith('/soarm101_7dof/torch/'):
                    hits.append({'collision':collision,'distance':float(candidate.distance),
                                 'position':tuple(candidate.position),'normal':tuple(candidate.normal)})
                return True
            query.raycast_all(tuple(float(v) for v in origin+direction*.0001),
                tuple(float(v) for v in direction),laser_config['max_ray_distance_m'],laser_hit)
            hit=min(hits,key=lambda value:value['distance']) if hits else {'hit':False}
            if hits:hit['hit']=True
            if hit['hit']:
                position=np.array(hit['position'],float);normal=np.array(hit['normal'],float)
                result.update(hit=True,hit_position_m=position.tolist(),normal=normal.tolist(),
                    collision_path=str(hit.get('collision',hit.get('rigidBody',''))),distance_m=float(hit['distance']))
                spot_position.Set(Gf.Vec3d(*map(float,position+normal*.00015)))
                spot_rotation=Gf.Rotation(Gf.Vec3d(0,0,1),Gf.Vec3d(*map(float,normal))).GetQuat()
                spot_orientation.Set(Gf.Quatf(spot_rotation));spot.CreateVisibilityAttr().Set('inherited')
                if laser_config.get('surface_halo',{}).get('enabled') and result['collision_path'].startswith('/World/Workpiece/Collider'):
                    from weldbot.laser_halo import surface_halo
                    index=int(result['collision_path'].rsplit('Collider',1)[1])
                    decal=surface_halo(position,normal,model_payload['workpiece']['colliders'][index],laser_config['surface_halo']['radius_m'])
                    if decal:
                        halo.CreatePointsAttr(decal['vertices_m']);halo_uv.Set([Gf.Vec2f(*map(float,uv)) for uv in decal['uv']]);halo.CreateVisibilityAttr().Set('inherited');result['surface_halo']=decal

            if laser_config.get('beam_enabled'):
                length=min(result.get('distance_m',laser_config['max_ray_distance_m']),laser_config['max_visible_beam_length_m'])
                beam_height.Set(float(length))
                beam_position.Set(Gf.Vec3d(*map(float,origin+direction*length/2)))
                beam_orientation.Set(Gf.Quatf(Gf.Rotation(Gf.Vec3d(0,0,1),Gf.Vec3d(*map(float,direction))).GetQuat()))
                beam.CreateVisibilityAttr().Set('inherited')
                result.update(beam_visible=True,beam_end_m=(origin+direction*length).tolist(),
                              beam_radius_m=laser_config['beam_radius_m'],spot_radius_m=laser_config['spot_radius_m'])
        return result

    def change_transform(prim,pos,quat):
        ops=UsdGeom.Xformable(prim).GetOrderedXformOps()
        for op in ops:
            if op.GetOpType()==UsdGeom.XformOp.TypeTranslate:op.Set(Gf.Vec3d(*pos))
            elif op.GetOpType()==UsdGeom.XformOp.TypeOrient:op.Set(Gf.Quatf(quat[0],Gf.Vec3f(*quat[1:])))
    def rotation(t):
        x,y,z,w=t[3:7]
        return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                         [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                         [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
    results=[]
    try:
        for spec_path in specs:
            if a.preview_only:
                if a.simulation_only or demo_spec or a.policy_session:
                    initial=np.asarray(model_payload['home'],float)
                    if tool_assembly and a.simulation_only:
                        held=native_from_rad(initial,cal);held[-1]=laser_config['gripper_open_percent']
                        initial=np.asarray(rad_from_native(held,cal))
                else:
                    with urllib.request.urlopen('http://127.0.0.1:8765/api/status',timeout=3) as response:source=json.load(response)
                    initial=np.asarray(source['q'],float)
                if a.policy_session:
                    initial=np.asarray(rad_from_native(json.loads((a.policy_session/'initial_state.json').read_text()),cal))
                spec={'episode':'live_preview','pose':{'x0':base_model['boxes'][0]['center'][0],'y0':base_model['boxes'][0]['center'][1],'yaw_deg':0},
                    'mesh':base_model['meshes'][0],'boxes':base_model['boxes'],'room_light_multiplier':1.,'ceiling_light_multiplier':1.,
                    'scenario_group':'live_preview','task':'Live observation only, not a demonstration'}
                if demo_spec:
                    spec={**demo_spec,'episode':'live_preview','room_light_multiplier':1.,'ceiling_light_multiplier':1.}
                    initial=demo_trajectory['target_q_rad'][0]
                targets=np.stack([initial,initial]);trajectory={};last_target=initial
            else:
                spec=json.loads(spec_path.read_text());trajectory=np.load(spec_path.with_suffix('.npz'));targets=trajectory['target_q_rad']
            collection_model=copy.deepcopy(model_payload)
            collection_model['workpiece']['booth']=booth
            from weldbot.booth_lighting import payload
            collection_model['workpiece']['lights']=payload(booth['lights'])
            collection_model['workpiece']['meshes'][0]=spec['mesh']
            for body in collection_model['bodies']:
                for geom in body['geoms']:geom['rgba']=render_rgba(geom)
            for box in collection_model['workpiece']['boxes']:
                updated=next(b for b in spec['boxes'] if b['name']==box['name'])
                box.update(center=updated['center'],yaw=updated.get('yaw',0))
            atomic(monitor/'model.json',json.dumps(collection_model).encode())
            mesh=spec['mesh'];change_transform(stage.GetPrimAtPath('/World/Workpiece/Jig'+str(len(base_model.get('jig',[])))),mesh['pos'],mesh['quat'])
            for b in spec['boxes']:
                i=next(i for i,x in enumerate(base_model['colliders']) if x['name']==b['name'])
                yaw=b.get('yaw',0);change_transform(stage.GetPrimAtPath('/World/Workpiece/Collider'+str(i)),b['center'],[np.cos(yaw/2),0,0,np.sin(yaw/2)])
            opening.GetIntensityAttr().Set(room['intensity_usd']*spec['room_light_multiplier'])
            for attr,value in led_intensities:attr.Set(value*spec['ceiling_light_multiplier'])
            robot.set_joint_positions(targets[0],joint_indices=indices)
            robot.set_joint_velocities(np.zeros(7),joint_indices=indices)
            command=ArticulationAction(joint_positions=targets[0],joint_indices=indices)
            for _ in range(12):robot.apply_action(command);world.step(render=False)
            episode=a.output/spec['episode']
            if not a.preview_only:episode.mkdir();(episode/'images').mkdir()
            manifest={'schema':1,'source':'isaac_simulation','renderer':f'Isaac Sim {runtime_version} RTX',
                'physics':'PhysX, zero gravity, position drives, statically fixed coupon','fps':20,'frames':0,'completed':False,
                'training_approved':False,'joints':JOINTS,'units':['deg']*6+['percent'],
                'raw_resolution':[640,480],'training_resize':[320,240],'task':spec['task'],
                'robot_base_world_m':base_position,
                'scenario_group':spec['scenario_group'],'specification':spec,
                'camera_mounts_measured':False,'room_light_measured':False,'physical_geometry_match_confirmed':False,
                'booth_lighting_configuration':booth,
                'camera_configuration':camera_config,
                'observer_camera_configuration':observer,
                'laser_configuration':laser_config,
                'robot_appearance':json.loads((ROOT/'config/robot_appearance.json').read_text()),
                'calibration_sha256':hashlib.sha256((ROOT/'config/arm_calibration.json').read_bytes()).hexdigest(),
                'state_semantics':'measured joints before applying the next action',
                'action_semantics':'next applied expert position target after camera/state observation'}
            if not a.preview_only:atomic(episode/'manifest.json',json.dumps(manifest,ensure_ascii=False,indent=2).encode())
            previous_time=None
            context=nullcontext(None) if a.preview_only else (episode/'frames.jsonl').open('x',buffering=1)
            with context as file:
                preview_started=time.monotonic()
                demo_running=bool(a.demo_autostart);demo_tick=0;demo_request=None;demo_index=0;demo_state='running' if demo_running else 'idle'
                for i in itertools.count() if a.preview_only else range(len(targets)-1):
                    frame_started=time.monotonic()
                    if a.preview_only and a.preview_seconds and frame_started-preview_started>=a.preview_seconds:
                        publish(phase='paused',detail='Bounded preview finished')
                        return
                    input_connected=True
                    teleop_active=False;source=None
                    if a.preview_only and not a.policy_session and not a.simulation_only:
                        try:
                            with urllib.request.urlopen('http://127.0.0.1:8765/api/status',timeout=1) as response:source=json.load(response)
                            if source.get('real',{}).get('teleop'):
                                candidate=np.asarray(source['q'],float)
                                native_from_rad(candidate,cal);last_target=candidate
                                teleop_active=True;demo_running=False;demo_state='teleop'
                            elif demo_state=='teleop':demo_state='stopped'
                        except (OSError,ValueError,KeyError):input_connected=False
                    if a.preview_only and demo_spec and not teleop_active:
                        try:
                            request=json.loads((monitor/'demo_request.json').read_text())
                            if request.get('dataset')==str(a.output) and request.get('id')!=demo_request:
                                demo_request=request['id']
                                if request['action']=='start':
                                    demo_tick=0;demo_index=0;demo_running=True;demo_state='running'
                                    last_target=demo_trajectory['target_q_rad'][0]
                                    robot.set_joint_positions(last_target,joint_indices=indices)
                                    robot.set_joint_velocities(np.zeros(7),joint_indices=indices)
                                    robot.apply_action(ArticulationAction(joint_positions=last_target,joint_indices=indices))
                                    # Resetting PhysX joints teleports bodies immediately;
                                    # flush the same pose into USD before the next RGB read.
                                    world.step(render=False)
                                else:
                                    demo_running=False;demo_state='stopped'
                                    from weldbot.sim_data import rad_from_native
                                    held=native_from_rad(last_target,cal);held[-1]=laser_config['gripper_open_percent']
                                    last_target=np.asarray(rad_from_native(held,cal))
                        except (OSError,ValueError,KeyError):pass
                    elif a.preview_only and not demo_spec and not teleop_active and source is not None:
                        try:
                            candidate=np.asarray(source['q'],float)
                            native_from_rad(candidate,cal);last_target=candidate
                        except (ValueError,KeyError):input_connected=False
                    target_now=last_target if a.preview_only else targets[i]
                    next_target=last_target if a.preview_only else targets[i+1]
                    actual=robot.get_joint_positions(joint_indices=indices)
                    view=robot._articulation_view;transforms=view._physics_view.get_link_transforms()[0]
                    g=transforms[view.body_names.index('gripper_link')];r=rotation(g);p=g[:3]
                    for name,(translate,orient) in display_ops.items():
                        if name not in view.body_names:continue
                        transform=transforms[view.body_names.index(name)]
                        translate.Set(Gf.Vec3d(*[float(x) for x in transform[:3]]))
                        orient.Set(Gf.Quatf(float(transform[6]),Gf.Vec3f(*[float(x) for x in transform[3:6]])))
                    eye=p+r@np.array(wrist['position_in_gripper_m']);look=eye+r@np.array(wrist['direction_in_gripper']);up=r@np.array(wrist['up_in_gripper'])
                    set_look(cameras['wrist'],eye,look,up)
                    welding=(bool(demo_trajectory['arc'][demo_index]) and demo_running) if demo_spec else (bool(trajectory['arc'][i]) if 'arc' in trajectory else False)
                    if teleop_active:welding=native_from_rad(actual,cal)[-1]<=laser_config['on_threshold_percent']
                    if a.policy_session:welding=native_from_rad(actual,cal)[-1]<=laser_config['on_threshold_percent']
                    emitter=transforms[view.body_names.index('torch')] if tool_assembly else None
                    laser=update_laser(actual,p,r,welding,emitter)
                    before=actual.copy()
                    # Push PhysX transforms into Fabric before the RTX sensor read.
                    # Replicator alone renders without this World synchronization.
                    # USD is updated by PhysX and render meshes explicitly carry
                    # the measured transforms; no extra viewport frame is needed.
                    usd_position=UsdGeom.Xformable(stage.GetPrimAtPath('/soarm101_7dof/gripper_link')).ComputeLocalToWorldTransform(0).ExtractTranslation()
                    usd_error=float(np.linalg.norm(np.asarray(usd_position)-p))
                    if usd_error>1e-4:raise ValueError(f'Rendered USD/PhysX pose mismatch: {usd_error*1000:.3f} mm')
                    rep.orchestrator.step(rt_subframes=1 if i else 4,delta_time=0.0,pause_timeline=False)
                    actual=robot.get_joint_positions(joint_indices=indices)
                    if np.max(np.abs(actual-before))>1e-4:raise ValueError('Physics advanced during synchronized capture')
                    all_images={role:np.array(ann.get_data()[:,:,:3],dtype=np.uint8) for role,ann in annotators.items()}
                    images={role:all_images[role] for role in ('top','wrist')}
                    sim_time=i*(round(60/a.preview_fps)/60 if a.preview_only else 1/20);native=native_from_rad(actual,cal);action=native_from_rad(next_target,cal)
                    validate_capture(native,action,images,sim_time,{'top':sim_time,'wrist':sim_time},previous_time,resolution=(width,height))
                    previous_time=sim_time;paths={};observer_paths={}
                    capture_time=time.time()
                    camera_packet={'schema':1,'dataset':str(a.output),'frame_id':job['preview_frame']+1,
                        'capture_time':capture_time,'sim_time_s':sim_time,'native_state':native,
                        'q_rad':actual.tolist(),'laser':laser,'images':{}}
                    for role,image in all_images.items():
                        if role=='side' and (image.shape!=(480,640,3) or float(image.std())<2):
                            raise ValueError('Side observer camera returned an empty frame')
                        if not a.preview_only:
                            path=episode/'images'/f'{role}_{i:05d}.jpg';Image.fromarray(image).save(path,quality=95)
                            (observer_paths if role=='side' else paths)[role]=str(path.relative_to(episode))
                        buf=BytesIO();Image.fromarray(image).save(buf,format='JPEG',quality=85);atomic(monitor/(role+'.jpg'),buf.getvalue())
                        camera_packet['images'][role]=base64.b64encode(buf.getvalue()).decode('ascii')
                    atomic(monitor/'camera_packet.json',json.dumps(camera_packet).encode())
                    row={'index':i,'sim_time_s':sim_time,'camera_sim_times_s':{'top':sim_time,'wrist':sim_time},
                         'state':native,'action':action,'actual_q_rad':actual.tolist(),'target_q_rad':next_target.tolist(),
                         'observation_target_q_rad':target_now.tolist(),'render_transforms_synchronized':True,
                         'usd_physx_gripper_error_m':usd_error,
                         'laser':laser,
                         'robot_visual_source':'canonical local meshes with measured PhysX link transforms',
                         'images':paths,'observer_images':observer_paths,'actual_tcp_m':laser['origin_m']}
                    if 'phase' in trajectory:
                        row.update(phase=str(trajectory['phase'][i]),seam_index=int(trajectory['seam_index'][i]),arc=bool(trajectory['arc'][i]))
                    if file is not None:file.write(json.dumps(row)+'\n');manifest['frames']+=1
                    publish(phase='preview' if a.preview_only else 'capturing',current_episode=spec['episode'],preview_frame=job['preview_frame']+1,
                            last_capture_time=capture_time,saved_frames=job['saved_frames']+(0 if a.preview_only else 1),
                            poses={name:{'pos':transform[:3].tolist(),'quat':[float(transform[6]),*transform[3:6].tolist()]} for name,transform in zip(view.body_names,transforms)},
                            q=actual.tolist(),scene_pose=spec['pose'],
                            engine=f'Isaac Sim {runtime_version} PhysX / RTX',joint_names=JOINTS,visualization='browser_3d',input_connected=input_connected,
                            workpiece_name=base_model['name'],lighting={'bars':len(booth['lights']),'enabled':any(x.get('enabled',True) for x in booth['lights'])},
                            laser=laser,
                            demo_state=demo_state if demo_spec else None,
                            teleop_active=teleop_active,
                            control_source='expert_recording' if not a.preview_only else 'act_policy' if a.policy_session else 'teleop' if teleop_active else 'expert_demo' if demo_running else 'hold',
                            demo_elapsed_s=round(demo_tick/60,2) if demo_spec else None,
                            demo_phase=str(demo_trajectory['phase'][demo_index]) if demo_spec else None,
                            demo_seam_index=int(demo_trajectory['seam_index'][demo_index]) if demo_spec else None,
                            max_joint_error_deg=float(np.rad2deg(np.max(np.abs(actual-target_now)))),
                            detail='Isaac Sim 상단·손목 RTX 라이브 영상입니다. 학습 데이터는 저장하지 않습니다.' if a.preview_only else f'실제 RTX {len(preview_roles)}개 영상과 관절/명령을 저장 중입니다. 용접 구간만 집게 닫힘·레이저 ON, 이동·복귀는 집게 열림·레이저 OFF입니다.')
                    if a.policy_session:
                        from weldbot.policy_runtime import command_for_frame
                        deadline=time.monotonic()+5
                        while True:
                            if (a.policy_session/'stop').exists():
                                publish(policy_active=False,policy_state='stopped');return
                            try:
                                message=json.loads((a.policy_session/'action.json').read_text())
                                next_target=np.asarray(command_for_frame(message,camera_packet,max_age_s=5),float)
                                new_native=np.asarray(native_from_rad(next_target,cal))
                                old_native=np.asarray(native_from_rad(last_target,cal))
                                dt=round(60/a.preview_fps)/60
                                if np.max(np.abs(new_native[:6]-old_native[:6]))>10*dt+.001 or abs(new_native[-1]-old_native[-1])>40*dt+.001:
                                    raise ValueError('ACT command exceeds the native speed limit')
                                last_target=next_target.copy()
                                publish(policy_state='running',policy_checkpoint=message.get('checkpoint'))
                                break
                            except (OSError,ValueError,KeyError):
                                if time.monotonic()>deadline:raise ValueError('ACT observation/action handshake timed out')
                                time.sleep(.005)
                    robot.apply_action(ArticulationAction(joint_positions=next_target,joint_indices=indices))
                    for _ in range(round(60/a.preview_fps) if a.preview_only else 3):
                        if demo_spec and demo_running:
                            demo_tick+=1
                            demo_index=min(demo_tick//3,len(demo_trajectory['target_q_rad'])-1)
                            last_target=demo_trajectory['target_q_rad'][demo_index]
                            robot.apply_action(ArticulationAction(joint_positions=last_target,joint_indices=indices))
                            if demo_index==len(demo_trajectory['target_q_rad'])-1:
                                demo_running=False;demo_state='complete'
                        world.step(render=False)
                    if a.policy_session:publish(policy_last_applied_frame_id=camera_packet['frame_id'])
                    if a.preview_only:
                        time.sleep(max(0,1/a.preview_fps-(time.monotonic()-frame_started)))
            manifest['completed']=True
            atomic(episode/'manifest.json',json.dumps(manifest,ensure_ascii=False,indent=2).encode())
            results.append({'episode':spec['episode'],'frames':manifest['frames']})
            publish(completed_episodes=len(results));print('RECORDED',len(results),'/',a.episodes,flush=True)
        atomic(a.output/'collection_report.json',json.dumps({'source':'isaac_simulation','episodes':results,
            'frames':sum(r['frames'] for r in results),'quality_validation_pending':True},indent=2).encode())
        publish(phase='complete',detail='수집 저장 완료. 학습 투입 전 추종 오차·충돌·데이터 규격을 검사합니다.')
    except BaseException as exc:
        publish(phase='paused' if a.preview_only and isinstance(exc,KeyboardInterrupt) else 'failed',detail=f'{type(exc).__name__}: {exc}')
        raise
    finally:app.close()


if __name__=='__main__':main()
