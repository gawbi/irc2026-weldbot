"""Build the supplied A-prime tool in SI link coordinates (CPU only)."""
from pathlib import Path
import json, hashlib, sys, shutil
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation as R
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))

def main():
    src=ROOT/'raser_stl'; out=ROOT/'hardware/laser_tool';out.mkdir(exist_ok=True)
    d=np.array([1.,0,1])/np.sqrt(2);u=np.array([-1.,0,1])/np.sqrt(2)
    # Same CAD frame as the original wrist_roll_follower_so101 mesh.
    cad=R.from_euler('xyz',[-np.pi/2,0,-np.pi/2]).as_matrix()
    offset=np.array([-.000949706453,-9.6880126e-10,-.000218220737])
    lift=np.array([0,0,38.050293])
    def link(p):return cad@(np.asarray(p)+lift)*.001+offset
    motor_R=cad@np.column_stack([-u,[0,1,0],d])
    motor_center=u*59.815+np.array([0,42.68,0])+d*53.93
    motor_p=link(motor_center)
    pivot=motor_p+motor_R@np.array([.0125,0,.0187])
    # Nominal 25 degree pressing lever at q=0. Higher/open gripper values
    # rotate away from the button, retaining the original negative joint axis.
    jaw_R=motor_R@R.from_euler('z',25,degrees=True).as_matrix()
    parts=[('02','base_link.stl',cad,offset,1e-3),
           ('03','holder_link.stl',cad,cad@lift*.001+offset,1e-3),
           ('06','lever_joint.stl',np.eye(3),np.array([-.0125,0,0]),1e-3)]
    shutil.copyfile(next(src.glob('04*.stl')),out/'camera_mount.stl')
    provenance=[]
    for prefix,dest,rot,pos,scale in parts:
        path=next(src.glob(prefix+'*.stl'));mesh=trimesh.load_mesh(path)
        original_faces=len(mesh.faces)
        if prefix=='03':mesh=mesh.simplify_quadric_decimation(face_count=50000,aggression=3)
        mesh.vertices=(mesh.vertices*scale)@rot.T+pos
        mesh.export(out/dest)
        provenance.append(dict(source=path.name,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),source_faces=original_faces,render_faces=len(mesh.faces),output=dest))
    motor=trimesh.load_mesh(ROOT/'soarm101_7dof_description/meshes/0_sts3215.stl')
    motor.vertices=motor.vertices@motor_R.T+motor_p;motor.export(out/'sts3215_relocated.stl')
    # Bore axis follows the 45 degree torch. Front lip is at axial s=123.46mm;
    # 90mm laser slides in from the front. Bore center fitted from STL rings.
    front=link(u*34.81+np.array([0,15.78,0])+d*123.46085)
    direction=cad@d;rear=front-direction*.09
    tool_R=np.column_stack([direction,cad@np.array([0,1,0]) ,cad@u])
    cfg=dict(enabled=True,revision='A-prime',measured=False,
      note='Nominal CAD assembly from supplied JPGs; laser 90x13mm and servo/lever fit require physical measurement. Collision meshes use conservative convex hulls. Old plans/checkpoints require replanning/retraining.',
      base_to_holder_mm=38.050293,laser_diameter_m=.013,laser_length_m=.09,
      laser_front_link_m=front.tolist(),laser_direction_link=direction.tolist(),
      tool_pos=rear.tolist(),tool_quat=R.from_matrix(tool_R).as_quat(scalar_first=True).tolist(),
      jaw_pos=pivot.tolist(),jaw_quat=R.from_matrix(jaw_R).as_quat(scalar_first=True).tolist(),
      jaw_rpy=R.from_matrix(jaw_R).as_euler('xyz').tolist(),
      fit_coupon_excluded=True,source_parts=provenance,
      camera_mount_source=next(src.glob('04*.stl')).name,
      files={'base':'base_link.stl','holder':'holder_link.stl','motor':'sts3215_relocated.stl','lever':'lever_joint.stl'})
    (ROOT/'config/laser_tool_assembly.json').write_text(json.dumps(cfg,indent=2,ensure_ascii=False)+'\n')
    # CPU proof sheet in CAD frame; no GPU/Isaac startup required.
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig=plt.figure(figsize=(12,8));ax=fig.add_subplot(projection='3d')
    for file,color in [('base_link.stl','#8238c9'),('holder_link.stl','#8238c9'),('sts3215_relocated.stl','#222222'),('lever_joint.stl','#b567eb')]:
        mesh=trimesh.load_mesh(out/file)
        if file=='lever_joint.stl':mesh.vertices=mesh.vertices@jaw_R.T+pivot
        mesh.vertices=(mesh.vertices-offset)@cad*1000
        ax.add_collection3d(Poly3DCollection(mesh.triangles,facecolor=color,edgecolor='none',alpha=1.))
    cyl=trimesh.creation.cylinder(radius=.0065,height=.09,sections=40)
    cr=R.align_vectors([direction],[[0,0,1]])[0].as_matrix()
    cyl.vertices=cyl.vertices@cr.T+(front+rear)/2
    cyl.vertices=(cyl.vertices-offset)@cad*1000
    ax.add_collection3d(Poly3DCollection(cyl.triangles,facecolor='#222222',edgecolor='none'))
    ax.set(xlim=(-70,100),ylim=(-65,80),zlim=(-5,175),xlabel='CAD X mm',ylabel='CAD Y mm',zlabel='CAD Z mm',title='A-prime tool: nominal assembly (camera omitted in this proof)')
    ax.set_box_aspect((170,145,180));ax.view_init(22,-55)
    folder=ROOT/'build/laser_tool';folder.mkdir(exist_ok=True,parents=True);fig.savefig(folder/'assembly.png',dpi=160)
    print(json.dumps({k:cfg[k] for k in ['laser_front_link_m','laser_direction_link','jaw_pos']},indent=2))
if __name__=='__main__':main()
