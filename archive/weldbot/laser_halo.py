"""Circular green surface-scatter approximation, shared by RTX and the web."""
import numpy as np


def surface_halo(position,normal,collider,radius):
    # The coupon boxes are fixed and axis-aligned in the current fixture. Clip
    # the decal to the hit face so a spot at a seam cannot hover over empty air.
    p=np.asarray(position,float);n=np.asarray(normal,float);axis=int(np.argmax(abs(n)))
    axes=[i for i in range(3) if i!=axis];center=np.asarray(collider['pos']);half=np.asarray(collider['half'])
    lo=np.maximum(p[axes]-radius,(center-half)[axes]);hi=np.minimum(p[axes]+radius,(center+half)[axes])
    if np.any(hi<=lo):return None
    vertices=[];uv=[]
    for a,b in [(0,0),(1,0),(1,1),(0,1)]:
        q=p+n*.00022;q[axes]=[hi[0] if a else lo[0],hi[1] if b else lo[1]]
        vertices.append(q.tolist());uv.append(np.clip((q[axes]-p[axes]+radius)/(2*radius),0,1).tolist())
    return {'vertices_m':vertices,'uv':uv,'radius_m':radius}
