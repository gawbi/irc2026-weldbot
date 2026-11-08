import * as THREE from 'three';
import { OrbitControls } from '/static/vendor/OrbitControls.js';
const $ = s => document.querySelector(s);
const host=$('#viewport'), renderer=new THREE.WebGLRenderer({antialias:true});
renderer.setPixelRatio(1);host.appendChild(renderer.domElement);
THREE.Object3D.DEFAULT_UP.set(0,0,1);
const scene=new THREE.Scene();scene.background=new THREE.Color(0x19212b);
const camera=new THREE.PerspectiveCamera(45,1,.005,10);camera.up.set(0,0,1);
const orbit=new OrbitControls(camera,renderer.domElement);orbit.enableDamping=true;
const views={ceiling:[[.25,0,.18],[.25,0,.69]],booth:[[-.6,-.95,.75],[.23,0,.3]],iso:[[-.14,-.40,.39],[.19,0,.12]],top:[[.22,0,.8],[.22,0,0]],close:[[.15,-.16,.13],[.267,0,.025]]};
function view(name){camera.fov=name==='ceiling'?80:45;camera.up.set(...(name==='ceiling'?[1,0,0]:[0,0,1]));camera.updateProjectionMatrix();const [p,t]=views[name];camera.position.set(...p);orbit.target.set(...t);orbit.update();}
view('iso');document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>view(b.dataset.view));
scene.add(new THREE.HemisphereLight(0xffffff,0x435263,.25));
const light=new THREE.DirectionalLight(0xffffff,.25);light.position.set(-.3,-.5,1);scene.add(light);
// Reflection layout follows the two ceiling bars; background room light remains when off.
let reflectionTexture=null;
function updateReflections(wp){
 const reflected=new THREE.Scene();reflected.background=new THREE.Color(0x4b535d);
 const origin=new THREE.Vector3(.27,0,.03);
 for(const fixture of wp.lights||[]){const card=new THREE.Mesh(new THREE.BoxGeometry(...fixture.size_m),new THREE.MeshBasicMaterial({color:fixture.enabled===false?0x636a72:0xffffff}));card.position.set(...fixture.position_m).sub(origin);reflected.add(card);}
 for(const y of [-.45,.45]){const side=new THREE.Mesh(new THREE.BoxGeometry(.8,.01,.7),new THREE.MeshBasicMaterial({color:0x737e88}));side.position.set(-.02,y,.32);reflected.add(side);}
 const pmrem=new THREE.PMREMGenerator(renderer);const next=pmrem.fromScene(reflected,.04,.05,5).texture;pmrem.dispose();
 scene.environment=next;if(reflectionTexture)reflectionTexture.dispose();reflectionTexture=next;
 reflected.traverse(o=>{o.geometry?.dispose();o.material?.dispose();});
}
const bodies=new Map();let work=new THREE.Group(),walls=new THREE.Group(),version=null,ready=false;
scene.add(work,walls);
const laserBeam=new THREE.Mesh(new THREE.CylinderGeometry(1,1,1,12),new THREE.MeshBasicMaterial({color:0x03ff0d,transparent:true,opacity:.4,depthWrite:false}));
const laserSpot=new THREE.Mesh(new THREE.SphereGeometry(1,16,12),new THREE.MeshBasicMaterial({color:0x03ff0d}));
const haloGeometry=new THREE.BufferGeometry();haloGeometry.setAttribute('position',new THREE.Float32BufferAttribute(new Float32Array(12),3));haloGeometry.setAttribute('uv',new THREE.Float32BufferAttribute(new Float32Array(8),2));haloGeometry.setIndex([0,1,2,0,2,3]);
const haloTexture=new THREE.TextureLoader().load('/static/laser_surface_halo.png');
const laserHalo=new THREE.Mesh(haloGeometry,new THREE.MeshBasicMaterial({map:haloTexture,transparent:true,depthWrite:false,side:THREE.DoubleSide,toneMapped:false}));laserHalo.frustumCulled=false;
scene.add(laserBeam,laserSpot,laserHalo);laserBeam.visible=false;laserSpot.visible=false;laserHalo.visible=false;
function updateLaser(laser){
 laserBeam.visible=!!(laser?.on&&laser?.beam_visible&&laser?.beam_end_m);
 laserSpot.visible=!!(laser?.on&&laser?.hit&&laser?.hit_position_m);
 laserHalo.visible=!!(laserSpot.visible&&laser.surface_halo);
 if(laserHalo.visible){haloGeometry.attributes.position.array.set(laser.surface_halo.vertices_m.flat());haloGeometry.attributes.uv.array.set(laser.surface_halo.uv.flat());haloGeometry.attributes.position.needsUpdate=true;haloGeometry.attributes.uv.needsUpdate=true;}
 if(laserBeam.visible){const start=new THREE.Vector3(...laser.origin_m),end=new THREE.Vector3(...laser.beam_end_m),delta=end.clone().sub(start);laserBeam.position.copy(start.add(end).multiplyScalar(.5));laserBeam.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),delta.clone().normalize());laserBeam.scale.set(laser.beam_radius_m||.00035,delta.length(),laser.beam_radius_m||.00035);}
 if(laserSpot.visible){laserSpot.position.set(...laser.hit_position_m);laserSpot.scale.setScalar(laser.spot_radius_m||.002);}
}
$('#walls').onchange=()=>walls.visible=$('#walls').checked;
new ResizeObserver(()=>{const w=host.clientWidth,h=host.clientHeight;renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix();}).observe(host);
const quat=q=>new THREE.Quaternion(q[1],q[2],q[3],q[0]);
function decode(s,Type){const v=Uint8Array.from(atob(s),c=>c.charCodeAt(0));return new Type(v.buffer);}
function material(rgba){return new THREE.MeshStandardMaterial({color:new THREE.Color(...rgba.slice(0,3)),roughness:.7,metalness:.08,side:THREE.DoubleSide});}
function mesh(g){let geometry;
 if(g.type==='mesh'){geometry=new THREE.BufferGeometry();geometry.setAttribute('position',new THREE.BufferAttribute(decode(g.v,Float32Array),3));geometry.setIndex(new THREE.BufferAttribute(decode(g.f,Uint32Array),1));geometry.computeVertexNormals();}
 else if(g.type==='box')geometry=new THREE.BoxGeometry(...g.size.map(x=>x*2));
 else if(g.type==='capsule'){geometry=new THREE.CapsuleGeometry(g.size[0],g.size[1]*2,6,12);geometry.rotateX(Math.PI/2);}
 else if(g.type==='cylinder'){geometry=new THREE.CylinderGeometry(g.size[0],g.size[0],g.size[1]*2,20);geometry.rotateX(Math.PI/2);}
 else return null;
 const mt=material(g.rgba);
 if(g.pbr){mt.metalness=g.pbr.metallic;mt.roughness=g.pbr.roughness;mt.flatShading=g.mesh!=='wrinkled_cloth';mt.envMapIntensity=.65;}const m=new THREE.Mesh(geometry,mt);m.position.set(...g.pos);m.quaternion.copy(quat(g.quat));return m;
}
function clear(group){group.traverse(o=>{o.geometry?.dispose();o.material?.map?.dispose();o.material?.dispose();});group.clear();}
function box(b){const mt=material(b.rgba);if(b.pbr){mt.metalness=b.pbr.metallic;mt.roughness=b.pbr.roughness;if(b.pbr.emissive)mt.emissive.setRGB(...b.pbr.emissive);}const m=new THREE.Mesh(new THREE.BoxGeometry(...b.half.map(x=>x*2)),mt);m.position.set(...b.center);m.rotation.z=b.yaw||0;return m;}
async function load(modelUrl='/api/model'){
 const r=await fetch(modelUrl,{cache:'no-store'});if(!r.ok)throw Error('장면 불러오기 실패');const model=await r.json();
 for(const group of bodies.values()){clear(group);scene.remove(group);}bodies.clear();clear(work);clear(walls);
 for(const b of model.bodies){const group=new THREE.Group();for(const g of b.geoms){const m=mesh(g);if(m)group.add(m);}group.visible=false;scene.add(group);bodies.set(b.name,group);}
 const wp=model.workpiece;updateReflections(wp);
 const ambient=wp.booth?.ambient_lighting;
 if(ambient?.enabled){const room=new THREE.SpotLight(0xfff1d8,.8*(ambient.web_intensity_scale??1),2,Math.PI/2.4,.8,2);room.position.set(...ambient.position_m);room.target.position.set(.25,0,.25);work.add(room,room.target);}
 for(const g of [...(wp.jig||[]),...(wp.meshes||[])]){const m=mesh(g);if(m)work.add(m);}
 if(!wp.meshes?.length)for(const b of wp.boxes)work.add(box(b));
 for(const b of wp.environment||[]){if(/_led_\d+$/.test(b.name))continue;const m=box(b);if(b.name.startsWith('booth_')){m.material.transparent=true;m.material.opacity=.22;m.material.depthWrite=false;walls.add(m);}else work.add(m);}
 for(const fixture of wp.lights||[]){
  const chips=(wp.environment||[]).filter(b=>b.name.startsWith(fixture.name+'_led_'));
  if(chips.length){const geometry=new THREE.BoxGeometry(...fixture.chip_size_m),mt=material(chips[0].rgba);mt.emissive.setRGB(...chips[0].pbr.emissive);mt.toneMapped=false;const leds=new THREE.InstancedMesh(geometry,mt,chips.length),matrix=new THREE.Matrix4();chips.forEach((b,i)=>{matrix.makeTranslation(...b.center);leds.setMatrixAt(i,matrix);});work.add(leds);}
  if(fixture.enabled===false)continue;
  // Three.js preview uses six broad samples; USD has one area emitter per LED.
  for(const fraction of [-.33,0,.33]){const lamp=new THREE.SpotLight(0xfffbef,(fixture.web_intensity||1.2)/3,2,Math.PI/2.5,.85,2);const p=[...fixture.position_m];p[0]+=fixture.size_m[0]*fraction;lamp.position.set(...p);lamp.target.position.set(p[0],p[1],0);work.add(lamp,lamp.target);}
 }
 work.add(box({center:[.275,0,-.018],half:[.375,.9,.018],rgba:wp.surfaces?.table?.rgba||[.001,.001,.0012,1]}));
 ready=true;
}
let connectionFailures=0;
async function poll(){let s,collectionView=false,collectionFrozen=false;
 try{
  const response=await fetch('/api/isaac/status',{cache:'no-store',signal:AbortSignal.timeout(3000)});if(!response.ok)throw Error(`HTTP ${response.status}`);s=await response.json();connectionFailures=0;
 }catch(e){
  updateLaser(null);
  connectionFailures++;
  if(connectionFailures>=3){$('#status').textContent='연결 끊김';for(const group of bodies.values())group.visible=false;}
  else $('#status').textContent='재연결 중';
  setTimeout(poll,1000);return;
 }
 try{
 try{
  const r=await fetch('/api/sim-collection/status',{cache:'no-store',signal:AbortSignal.timeout(1500)});
  if(r.ok){const c=await r.json();if(c.poses&&(c.policy_state==='stopped'||(((c.phase==='preview'&&c.preview_age_s<5)||(c.phase==='capturing'&&c.responding)))||['complete','validating','exporting','ready'].includes(c.phase))){
   collectionView=true;collectionFrozen=c.policy_state==='stopped'||!['capturing','preview'].includes(c.phase);s={...s,running:true,poses:c.poses,q:c.q,laser:c.laser,engine:c.engine||s.engine,scene_version:c.dataset+'/'+c.current_episode,
    joint_names:['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_yaw','wrist_roll','gripper'],
    source:c.phase==='preview'?'실시간 RTX 가상 카메라':c.phase==='capturing'?'시뮬레이션 시연 수집':'마지막 수집 자세 · 정지 화면',visualization:'browser_3d',input_connected:true,frames:c.preview_frame,max_joint_error_deg:c.max_joint_error_deg};
  }}
 }catch(e){/* Native observer remains available if the collection monitor is offline. */}
 const runtimeVersion=s.engine?.match(/Isaac Sim\s+(\d+\.\d+)/)?.[1];if(runtimeVersion)document.querySelector('h1').textContent='Isaac Sim '+runtimeVersion;
 if(s.running){if(!ready||version!==s.scene_version){await load(collectionView?'/api/sim-collection/model':'/api/model');version=s.scene_version;}
  updateLaser(s.laser);
  for(const [name,group] of bodies){const pose=s.poses?.[name];group.visible=!!pose;if(pose){group.position.set(...pose.pos);group.quaternion.copy(quat(pose.quat));}}
  $('#frame').hidden=s.visualization!=='rtx';if(s.visualization==='rtx')$('#frame').src='/api/isaac/frame.jpg?t='+Date.now();
  $('#status').textContent=collectionFrozen?'정지 화면':'연결됨';
 }else{updateLaser(null);$('#status').textContent='연결 끊김';for(const group of bodies.values())group.visible=false;}
 }catch(e){$('#status').textContent='화면 오류';console.error(e);setTimeout(poll,1500);return;}
 setTimeout(poll,300);
}
let lastRender=0;
renderer.setAnimationLoop((now)=>{if(document.hidden||now-lastRender<100)return;lastRender=now;orbit.update();renderer.render(scene,camera);});poll();
