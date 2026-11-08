"""Static shallow wrinkles for the reflective black photo-booth floor cloth."""
import base64
import numpy as np


def cloth_mesh(model,finish):
    table=model.get('table',{'x':[-.1,.65],'y':[-.9,.9]})
    cfg=finish.get('cloth',{})
    x=np.linspace(*table['x'],cfg.get('columns',101));y=np.linspace(*table['y'],cfg.get('rows',141))
    xx,yy=np.meshgrid(x,y)
    rng=np.random.default_rng(cfg.get('seed',702))
    z=np.zeros_like(xx)
    for _ in range(cfg.get('fold_count',110)):
        cx=rng.uniform(x.min(),x.max());cy=rng.uniform(y.min(),y.max());angle=rng.uniform(0,2*np.pi)
        u=(xx-cx)*np.cos(angle)+(yy-cy)*np.sin(angle)
        v=-(xx-cx)*np.sin(angle)+(yy-cy)*np.cos(angle)
        length=rng.uniform(.035,.19);width=rng.uniform(.006,.022)
        bend=rng.uniform(.004,.018)*np.sin(u/length*rng.uniform(2,5)+rng.uniform(0,6.28))
        z+=rng.uniform(-.001,.001)*np.exp(-.5*((v+bend)/width)**2-.5*(u/length)**2)
    from scipy.ndimage import gaussian_filter
    grain=gaussian_filter(rng.normal(size=xx.shape),sigma=1.8)
    z+=grain/max(float(grain.std()),1e-9)*.00022
    # Fixed seed keeps folds stable across camera frames; heights remain below the board.
    z-=z.min();z=.00015+z/max(float(z.max()),1e-9)*cfg.get('height_m',.006)
    z*=cfg.get('wrinkle_scale',1.)
    v=np.stack([xx,yy,z],axis=-1).reshape(-1,3).astype(np.float32)
    ids=np.arange(len(v)).reshape(xx.shape);a=ids[:-1,:-1].ravel();b=ids[:-1,1:].ravel();c=ids[1:,1:].ravel();d=ids[1:,:-1].ravel()
    faces=np.vstack([np.c_[a,b,c],np.c_[a,c,d]]).astype(np.uint32)
    return {'name':'photo_booth_black_cloth','type':'mesh','mesh':'wrinkled_cloth','pos':[0,0,0],'quat':[1,0,0,0],
            'v':base64.b64encode(v.tobytes()).decode(),'f':base64.b64encode(faces.tobytes()).decode(),
            'rgba':finish['rgba'],'pbr':finish['pbr']}


def apply_usd_cloth(stage,model,material):
    from pxr import UsdGeom,Gf,UsdShade
    g=model['workpiece']['surfaces']['table'].get('cloth_mesh')
    if not g:return
    v=np.frombuffer(base64.b64decode(g['v']),np.float32).reshape(-1,3)
    f=np.frombuffer(base64.b64decode(g['f']),np.uint32).reshape(-1,3)
    shape=UsdGeom.Mesh.Define(stage,'/World/BoothFloorCloth');shape.CreatePointsAttr(v.tolist());shape.CreateFaceVertexCountsAttr([3]*len(f));shape.CreateFaceVertexIndicesAttr(f.ravel().tolist())
    normals=np.zeros_like(v);tri=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]])
    for j in range(3):np.add.at(normals,f[:,j],tri)
    normals/=np.maximum(np.linalg.norm(normals,axis=1,keepdims=True),1e-12)
    shape.CreateNormalsAttr(normals.tolist());shape.SetNormalsInterpolation('vertex');shape.CreateSubdivisionSchemeAttr('none');shape.CreateDoubleSidedAttr(True)
    shape.CreateDisplayColorAttr([Gf.Vec3f(*g['rgba'][:3])]);UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(material)
