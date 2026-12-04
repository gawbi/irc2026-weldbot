"""Three orthogonal plates: photo's bottom, back, and right faces.

STL units are mm. Outer minimum is (0,0,0); +X depth, +Y width, +Z height.
The front (X=0), left (Y=0), and top are open. The active print includes
two 3 mm locating pins below the base; the original generator remains available.
"""
from pathlib import Path
import math
import json

ROOT=Path(__file__).resolve().parents[1]
ASSET=ROOT/'assets/workpieces/corner_3face_xyz.stl'
ACTIVE_ASSET=ROOT/'hardware/corner3/corner3_xyz.stl'
DIMS={'width_mm':160.0,'depth_mm':140.0,'height_mm':140.0,'base_mm':1.0,'wall_mm':1.0}


def corner_mesh(width_mm=160,depth_mm=140,height_mm=140,base_mm=1,wall_mm=1):
    """Exact union boundary on an aligned grid; no overlapping internal faces."""
    import trimesh
    w,d,h,b,t=map(float,(width_mm,depth_mm,height_mm,base_mm,wall_mm))
    if not all(math.isfinite(v) and v>0 for v in (w,d,h,b,t)) or not (t<min(w,d) and b<h):
        raise ValueError('Invalid three-plate dimensions')
    axes=([0,d-t,d],[0,w-t,w],[0,b,h])
    occupied={(i,j,k) for i in range(2) for j in range(2) for k in range(2) if k==0 or i==1 or j==1}
    directions=[((-1,0,0),[(0,0,0),(0,0,1),(0,1,1),(0,1,0)]),
                ((1,0,0),[(1,0,0),(1,1,0),(1,1,1),(1,0,1)]),
                ((0,-1,0),[(0,0,0),(1,0,0),(1,0,1),(0,0,1)]),
                ((0,1,0),[(0,1,0),(0,1,1),(1,1,1),(1,1,0)]),
                ((0,0,-1),[(0,0,0),(0,1,0),(1,1,0),(1,0,0)]),
                ((0,0,1),[(0,0,1),(1,0,1),(1,1,1),(0,1,1)])]
    vertices=[];faces=[];ids={}
    for cell in sorted(occupied):
        for delta,quad in directions:
            neighbor=tuple(a+b for a,b in zip(cell,delta))
            if neighbor in occupied:continue
            corners=[]
            for offset in quad:
                key=tuple(a+b for a,b in zip(cell,offset))
                if key not in ids:
                    ids[key]=len(vertices);vertices.append([axes[a][key[a]] for a in range(3)])
                corners.append(ids[key])
            faces.extend([[corners[0],corners[1],corners[2]],[corners[0],corners[2],corners[3]]])
    mesh=trimesh.Trimesh(vertices=vertices,faces=faces,process=False)
    if not mesh.is_watertight or not mesh.is_winding_consistent or len(mesh.split())!=1:
        raise RuntimeError('Generated STL is not a single watertight solid')
    return mesh


def workpiece_id():
    import hashlib
    spec=json.loads(ASSET.with_suffix('.json').read_text())['dimensions']
    return hashlib.sha256(json.dumps(spec,sort_keys=True).encode()+ACTIVE_ASSET.read_bytes()).hexdigest()


def validate_plan_workpiece(spec):
    if spec.get('workpiece_id') != workpiece_id():
        raise ValueError('Workpiece dimensions changed; replan and validate the demonstration first')


def make_corner(x0=.27,y0=0,yaw_deg=0):
    from .scene import Box,Workpiece,Seam,_rotate_workpiece
    from .pac_board import BOARD_T
    dimensions=json.loads(ASSET.with_suffix('.json').read_text())['dimensions']
    w,d,h,b,t=[dimensions[k]/1000 for k in ('width_mm','depth_mm','height_mm','base_mm','wall_mm')]
    z=BOARD_T/1000;ox=x0-d/2;oy=y0-w/2;cx=ox+d-t;cy=oy+w-t;margin=.005
    color=[.48,.51,.56,1]
    boxes=[Box('corner3_bottom',[x0,y0,z+b/2],[d/2,w/2,b/2],color),
           Box('corner3_back',[ox+d-t/2,y0,z+b+(h-b)/2],[t/2,w/2,(h-b)/2],color),
           Box('corner3_right',[ox+(d-t)/2,oy+w-t/2,z+b+(h-b)/2],[(d-t)/2,t/2,(h-b)/2],color)]
    seams=[Seam('X','fillet',[[ox+margin,cy,z+b],[cx-margin,cy,z+b]],[0,0,1],[0,-1,0],note='X 방향 · 바닥–오른쪽 면'),
           Seam('Y','fillet',[[cx,oy+margin,z+b],[cx,cy-margin,z+b]],[0,0,1],[-1,0,0],note='Y 방향 · 바닥–뒷면'),
           Seam('Z','fillet',[[cx,cy,z+b+margin],[cx,cy,z+h-margin]],[-1,0,0],[0,-1,0],note='Z 방향 · 뒷면–오른쪽 면')]
    wp=Workpiece('corner3_pac','3면 코너 이음 · X/Y/Z',boxes,[],seams)
    a=math.radians(yaw_deg)
    if a:wp=_rotate_workpiece(wp,x0,y0,a)
    pos=[x0+math.cos(a)*(ox-x0)-math.sin(a)*(oy-y0),y0+math.sin(a)*(ox-x0)+math.cos(a)*(oy-y0),z]
    wp.meshes=[{'name':'corner_3face_xyz','file':str(ACTIVE_ASSET),'pos':pos,'yaw':a,'scale':[.001]*3,'rgba':color,'pbr':{'name':'satin_steel','metallic':1.0,'roughness':.40}}]
    return wp
