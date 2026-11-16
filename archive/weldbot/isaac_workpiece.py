"""Refresh exported USD workpiece meshes and static colliders from the model."""
import base64
import numpy as np


def apply_usd_workpiece(stage,model):
    from pxr import UsdGeom,UsdPhysics,Gf
    wp=model['workpiece']
    def transform(shape,pos,q,scale=None):
        shape.ClearXformOpOrder()
        shape.AddTranslateOp().Set(Gf.Vec3d(*map(float,pos)))
        shape.AddOrientOp().Set(Gf.Quatf(float(q[0]),Gf.Vec3f(*map(float,q[1:]))))
        if scale is not None:shape.AddScaleOp().Set(Gf.Vec3f(*map(float,scale)))
    offset=len(wp.get('jig',[]))
    for i,g in enumerate(wp.get('meshes',[])):
        shape=UsdGeom.Mesh.Define(stage,f'/World/Workpiece/Jig{offset+i}')
        v=np.frombuffer(base64.b64decode(g['v']),np.float32).reshape(-1,3)
        f=np.frombuffer(base64.b64decode(g['f']),np.uint32).reshape(-1,3)
        shape.CreatePointsAttr(v.tolist());shape.CreateFaceVertexCountsAttr([3]*len(f));shape.CreateFaceVertexIndicesAttr(f.ravel().tolist())
        shape.CreateSubdivisionSchemeAttr('none')
        normal=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]])
        normal/=np.maximum(np.linalg.norm(normal,axis=1,keepdims=True),1e-12)
        shape.CreateNormalsAttr(np.repeat(normal,3,axis=0).tolist());shape.SetNormalsInterpolation('faceVarying')
        shape.CreateExtentAttr([Gf.Vec3f(*map(float,v.min(0))),Gf.Vec3f(*map(float,v.max(0)))])
        transform(shape,g['pos'],g['quat'])
    for i,g in enumerate(wp.get('colliders',[])):
        shape=UsdGeom.Cube.Define(stage,f'/World/Workpiece/Collider{i}');shape.CreateSizeAttr(1.)
        transform(shape,g['pos'],g['quat'],2*np.asarray(g['half']))
        shape.CreateVisibilityAttr('invisible');UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
