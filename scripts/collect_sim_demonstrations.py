"""Record real Isaac RTX/PhysX demonstrations; never opens a robot or USB camera.

Run with .venv-isaacsim after prepare_sim_demonstrations.py. Physics is sampled at
20 Hz; images and measured state precede each applied expert target. This is
idealized mock-welding section tracing, not thermal/contact welding simulation.
"""
import argparse,json,os,sys,time,shutil,hashlib,math
import base64
import copy
import urllib.request
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))


def atomic(path,data):
    tmp=path.with_suffix(path.suffix+'.tmp');tmp.write_bytes(data);tmp.replace(path)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--plans',type=Path,required=True)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--episodes',type=int,default=50)
    ap.add_argument('--allow-section-probe',action='store_true',help='Explicit software diagnostic only; not the requested full-XYZ dataset')
    ap.add_argument('--observer-camera',type=Path,help='Optional third RTX camera for observation/recording; never a policy input')
    ap.add_argument('--stage',type=Path,default=ROOT/'outputs/isaacsim/weldbot_scene.usda')
    ap.add_argument('--model',type=Path,default=ROOT/'outputs/isaacsim/model.json')
    a=ap.parse_args()
    if not a.model.is_file() or not a.stage.is_file():
        ap.error('Run scripts/run_isaacsim.sh first to export outputs/isaacsim/model.json and weldbot_scene.usda')
    specs=sorted(a.plans.glob('episode_*.json'))[:a.episodes]
    if len(specs)!=a.episodes:ap.error('Not enough validated expert plans')
    if not a.allow_section_probe and any(not json.loads(p.read_text()).get('segment_report',{}).get('full_xyz_completed') for p in specs):
        ap.error('Full X/Y/Z episodes are required; partial section plans are not production data')
    a.output=a.output.resolve();a.output.mkdir(parents=True,exist_ok=False)
    monitor=ROOT/'outputs/sim_collection';monitor.mkdir(parents=True,exist_ok=True)
    job={'phase':'starting','requested_episodes':a.episodes,'completed_episodes':0,'saved_frames':0,
         'prepared_plans':len(specs),'preview_frame':0,'dataset':str(a.output),
         'detail':'실제 Isaac RTX 상단·손목 카메라를 준비하고 있습니다. 실물 팔은 사용하지 않습니다.'}
    def publish(**fields):
        job.update(fields,time=time.time());atomic(monitor/'status.json',json.dumps(job,ensure_ascii=False).encode())
    publish()
    shutil.copy2(a.stage,a.output/'source_scene.usda')
    cal=json.loads((ROOT/'config/arm_calibration.json').read_text())
    booth=json.loads((ROOT/'config/booth.json').read_text());model_payload=json.loads(a.model.read_text());base_model=model_payload['workpiece']
    camera_config=json.loads((ROOT/'config/sim_cameras.json').read_text())
    laser_config=json.loads((ROOT/'config/laser_pointer.json').read_text())
    observer=json.loads(a.observer_camera.read_text()) if a.observer_camera else None
    preview_roles=['top','wrist']+(['side'] if observer and observer.get('enabled') else [])
    publish(preview_roles=preview_roles)
    base_position=model_payload.get('robot_base_world_m')
    if base_position is None:
        with urllib.request.urlopen('http://127.0.0.1:8765/api/frames',timeout=3) as response:
            base_position=json.load(response)['base_link']['xyz']
    if len(base_position)!=3 or not all(math.isfinite(v) for v in base_position):
        raise ValueError('Invalid robot base world position in exported scene metadata')
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':True,'width':640,'height':480,'multi_gpu':False,'active_gpu':0,
        'renderer':'RayTracedLighting','anti_aliasing':0,'disable_viewport_updates':True,
        'open_usd':str(a.output/'source_scene.usda'),'create_new_stage':False})
    import numpy as np
    import omni.usd
    import omni.physx
    import omni.replicator.core as rep
    from pxr import UsdGeom,UsdLux,Gf,UsdPhysics,UsdShade,Sdf
    from isaacsim.core.api import World
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from PIL import Image
    from io import BytesIO
    from weldbot.sim_data import native_from_rad,validate_capture,JOINTS
    from weldbot.robot_appearance import render_rgba
    stage=omni.usd.get_context().get_stage()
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
        camera.CreateVerticalApertureAttr(20.955*480/640);camera.CreateClippingRangeAttr(Gf.Vec2f(.005,10))
        cameras[role]=camera.AddTransformOp()
        product=rep.create.render_product(str(camera.GetPath()),(640,480));products.append(product)
        annotators[role]=rep.AnnotatorRegistry.get_annotator('rgb');annotators[role].attach([product])
    top=camera_config['top'];set_look(cameras['top'],top['position_m'],top['target_m'],top['up'])
    if 'side' in cameras:set_look(cameras['side'],observer['position_m'],observer['target_m'],observer['up'])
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
    shader.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*[v*12 for v in laser_config['color_rgb']]))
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
    query=omni.physx.get_physx_scene_query_interface()

    def update_laser(actual,p,r,welding):
        native=native_from_rad(actual,cal)
        on=bool(laser_config['enabled'] and welding and native[-1]<=laser_config['on_threshold_percent'])
        origin=p+r@np.array([.135,0,0]);direction=r[:,0]
        result={'on':on,'welding_requested':bool(welding),'gripper_percent':native[-1],'origin_m':origin.tolist(),
                'direction':direction.tolist(),'hit':False,'hit_position_m':None}
        spot.CreateVisibilityAttr().Set('invisible')
        beam.CreateVisibilityAttr().Set('invisible')
        if on:
            hit=query.raycast_closest(tuple(float(v) for v in origin+direction*.00001),
                tuple(float(v) for v in direction),laser_config['max_ray_distance_m'])
            if hit['hit']:
                position=np.array(hit['position'],float);normal=np.array(hit['normal'],float)
                result.update(hit=True,hit_position_m=position.tolist(),normal=normal.tolist(),
                    collision_path=str(hit.get('collision',hit.get('rigidBody',''))),distance_m=float(hit['distance']))
                spot_position.Set(Gf.Vec3d(*(position+normal*.00015)))
                rotation=Gf.Rotation(Gf.Vec3d(0,0,1),Gf.Vec3d(*normal)).GetQuat()
                spot_orientation.Set(Gf.Quatf(rotation));spot.CreateVisibilityAttr().Set('inherited')
            if laser_config.get('beam_enabled'):
                length=min(result.get('distance_m',laser_config['max_ray_distance_m']),laser_config['max_visible_beam_length_m'])
                beam_height.Set(float(length))
                beam_position.Set(Gf.Vec3d(*(origin+direction*length/2)))
                beam_orientation.Set(Gf.Quatf(Gf.Rotation(Gf.Vec3d(0,0,1),Gf.Vec3d(*direction)).GetQuat()))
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
                box.update(center=updated['center'],yaw=updated['yaw'])
            atomic(monitor/'model.json',json.dumps(collection_model).encode())
            mesh=spec['mesh'];change_transform(stage.GetPrimAtPath('/World/Workpiece/Jig'+str(len(base_model.get('jig',[])))),mesh['pos'],mesh['quat'])
            for b in spec['boxes']:
                i=next(i for i,x in enumerate(base_model['colliders']) if x['name']==b['name'])
                yaw=b['yaw'];change_transform(stage.GetPrimAtPath('/World/Workpiece/Collider'+str(i)),b['center'],[np.cos(yaw/2),0,0,np.sin(yaw/2)])
            opening.GetIntensityAttr().Set(room['intensity_usd']*spec['room_light_multiplier'])
            for attr,value in led_intensities:attr.Set(value*spec['ceiling_light_multiplier'])
            robot.set_joint_positions(targets[0],joint_indices=indices)
            robot.set_joint_velocities(np.zeros(7),joint_indices=indices)
            command=ArticulationAction(joint_positions=targets[0],joint_indices=indices)
            for _ in range(12):robot.apply_action(command);world.step(render=False)
            episode=a.output/spec['episode'];episode.mkdir();(episode/'images').mkdir()
            manifest={'schema':1,'source':'isaac_simulation','renderer':'Isaac Sim 5.1 RTX',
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
            atomic(episode/'manifest.json',json.dumps(manifest,ensure_ascii=False,indent=2).encode())
            previous_time=None
            with (episode/'frames.jsonl').open('x',buffering=1) as file:
                for i in range(len(targets)-1):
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
                    welding=bool(trajectory['arc'][i]) if 'arc' in trajectory.files else False
                    laser=update_laser(actual,p,r,welding)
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
                    sim_time=i/20;native=native_from_rad(actual,cal);action=native_from_rad(targets[i+1],cal)
                    validate_capture(native,action,images,sim_time,{'top':sim_time,'wrist':sim_time},previous_time)
                    previous_time=sim_time;paths={};observer_paths={}
                    for role,image in all_images.items():
                        if role=='side' and (image.shape!=(480,640,3) or float(image.std())<2):
                            raise ValueError('Side observer camera returned an empty frame')
                        path=episode/'images'/f'{role}_{i:05d}.jpg';Image.fromarray(image).save(path,quality=95)
                        (observer_paths if role=='side' else paths)[role]=str(path.relative_to(episode))
                        buf=BytesIO();Image.fromarray(image).save(buf,format='JPEG',quality=85);atomic(monitor/(role+'.jpg'),buf.getvalue())
                    row={'index':i,'sim_time_s':sim_time,'camera_sim_times_s':{'top':sim_time,'wrist':sim_time},
                         'state':native,'action':action,'actual_q_rad':actual.tolist(),'target_q_rad':targets[i+1].tolist(),
                         'observation_target_q_rad':targets[i].tolist(),'render_transforms_synchronized':True,
                         'usd_physx_gripper_error_m':usd_error,
                         'laser':laser,
                         'robot_visual_source':'canonical local meshes with measured PhysX link transforms',
                         'images':paths,'observer_images':observer_paths,'actual_tcp_m':(p+r@np.array([.135,0,0])).tolist()}
                    if 'phase' in trajectory.files:
                        row.update(phase=str(trajectory['phase'][i]),seam_index=int(trajectory['seam_index'][i]),arc=bool(trajectory['arc'][i]))
                    file.write(json.dumps(row)+'\n');manifest['frames']+=1
                    publish(phase='capturing',current_episode=spec['episode'],preview_frame=job['preview_frame']+1,
                            last_capture_time=time.time(),saved_frames=job['saved_frames']+1,
                            poses={name:{'pos':transform[:3].tolist(),'quat':[float(transform[6]),*transform[3:6].tolist()]} for name,transform in zip(view.body_names,transforms)},
                            q=actual.tolist(),scene_pose=spec['pose'],
                            laser=laser,
                            max_joint_error_deg=float(np.rad2deg(np.max(np.abs(actual-targets[i])))),
                            detail=f'실제 RTX {len(preview_roles)}개 영상과 관절/명령을 저장 중입니다. 용접 구간만 집게 닫힘·레이저 ON, 이동·복귀는 집게 열림·레이저 OFF입니다.')
                    robot.apply_action(ArticulationAction(joint_positions=targets[i+1],joint_indices=indices))
                    for _ in range(3):world.step(render=False)
            manifest['completed']=True
            atomic(episode/'manifest.json',json.dumps(manifest,ensure_ascii=False,indent=2).encode())
            results.append({'episode':spec['episode'],'frames':manifest['frames']})
            publish(completed_episodes=len(results));print('RECORDED',len(results),'/',a.episodes,flush=True)
        atomic(a.output/'collection_report.json',json.dumps({'source':'isaac_simulation','episodes':results,
            'frames':sum(r['frames'] for r in results),'quality_validation_pending':True},indent=2).encode())
        publish(phase='complete',detail='수집 저장 완료. 학습 투입 전 추종 오차·충돌·데이터 규격을 검사합니다.')
    except BaseException as exc:
        publish(phase='failed',detail=f'{type(exc).__name__}: {exc}')
        raise
    finally:app.close()


if __name__=='__main__':main()
