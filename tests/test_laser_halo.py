import numpy as np
import pytest
from weldbot.laser_halo import surface_halo


@pytest.mark.parametrize('axis',[0,1,2])
def test_halo_stays_on_metal_at_a_plate_edge(axis):
    c={'pos':[.1,.2,.3],'half':[.04,.05,.06]};center=np.array(c['pos']);half=np.array(c['half']);normal=np.eye(3)[axis]
    p=center.copy();p[axis]+=half[axis];edge=(axis+1)%3;p[edge]+=half[edge]
    halo=surface_halo(p,normal,c,.009);v=np.array(halo['vertices_m']);uv=np.array(halo['uv']);other=[j for j in range(3) if j!=axis]
    assert np.all(v[:,other]<=center[other]+half[other]+1e-10)
    assert np.all(v[:,other]>=center[other]-half[other]-1e-10)
    assert np.allclose(v[:,axis],p[axis]+.00022)
    assert np.all((uv>=0)&(uv<=1))
    # Clipping crops the texture at the edge instead of squeezing the full disc.
    assert np.any(np.isclose(uv,.5))
