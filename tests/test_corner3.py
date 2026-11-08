import base64
import numpy as np
import pytest
import trimesh
from weldbot.corner3 import ASSET,ACTIVE_ASSET,corner_mesh,make_corner
from weldbot.scene import build_model
from weldbot.pac_board import is_pac


def test_stl_is_one_closed_solid_with_empty_top_and_left():
    m=trimesh.load(ASSET,force='mesh')
    assert m.is_watertight and m.is_winding_consistent and len(m.split())==1
    assert m.extents==pytest.approx([140,160,140])
    assert m.volume==pytest.approx(140*160*140-(140-1)*(160-1)*(140-1),rel=1e-6)
    # No material spans the left opening or the ceiling over the cavity.
    centers=m.triangles_center
    assert not np.any((abs(centers[:,1])<1e-6)&(centers[:,0]<139)&(centers[:,2]>1))
    assert not np.any((abs(centers[:,2]-140)<1e-6)&(centers[:,0]<139)&(centers[:,1]<159))


def test_xyz_seams_and_collision_decomposition():
    wp=make_corner();m=build_model(wp,save=False)
    assert is_pac(wp) and len(wp.boxes)==3
    for seam,axis in zip(wp.seams,np.eye(3)):
        direction=np.diff(seam.points,axis=0)[0]
        assert direction/np.linalg.norm(direction)==pytest.approx(axis)
    for name in ('corner3_bottom','corner3_back','corner3_right'):
        assert m.geom_contype[m.geom(name).id]==1
    j=wp.to_json();mesh=j['meshes'][0]
    verts=np.frombuffer(base64.b64decode(mesh['v']),np.float32).reshape(-1,3)
    assert np.ptp(verts,axis=0)==pytest.approx([.140,.160,.143])
    assert wp.meshes[0]['file']==str(ACTIVE_ASSET)
    assert len(j['lights'])==2
    assert len(j['environment'])>6


def test_invalid_dimensions_rejected():
    with pytest.raises(ValueError):corner_mesh(wall_mm=150)


def test_active_print_includes_the_revised_three_mm_pins():
    m=trimesh.load(ACTIVE_ASSET,force='mesh')
    assert m.is_watertight and m.is_winding_consistent
    assert m.bounds[0]==pytest.approx([0,0,-3])
    assert m.bounds[1]==pytest.approx([140,160,140])
