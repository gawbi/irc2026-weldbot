"""Shared measured-appearance approximation; does not change coupon material."""
import json
from pathlib import Path


def surfaces():
    return json.loads((Path(__file__).resolve().parents[1]/'config/sim_surfaces.json').read_text())


def apply_model_surfaces(model):
    finishes=surfaces()
    if finishes['table'].get('cloth',{}).get('enabled'):
        from .booth_cloth import cloth_mesh
        finishes['table']['cloth_mesh']=cloth_mesh(model,finishes['table'])
    model['workpiece']['surfaces']=finishes
    for geom in model['workpiece'].get('jig',[]):
        if geom.get('name')=='pac_pegboard':
            geom.update(finishes['pegboard'])


def apply_usd_surfaces(stage,model):
    from pxr import UsdShade,UsdGeom,Sdf,Gf
    apply_model_surfaces(model)
    finishes=surfaces()
    targets=[('/World/Table','table')]
    targets.extend((f'/World/Workpiece/Jig{i}','pegboard') for i,g in enumerate(model['workpiece'].get('jig',[])) if g.get('name')=='pac_pegboard')
    for path,name in targets:
        prim=stage.GetPrimAtPath(path)
        if not prim:continue
        finish=finishes[name]
        material=UsdShade.Material.Define(stage,'/World/SurfaceMaterials/'+name)
        shader=UsdShade.Shader.Define(stage,str(material.GetPath())+'/Shader')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*finish['rgba'][:3]))
        for key,value in finish['pbr'].items():shader.CreateInput(key,Sdf.ValueTypeNames.Float).Set(value)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
        UsdGeom.Gprim(prim).CreateDisplayColorAttr([Gf.Vec3f(*finish['rgba'][:3])])

    if finishes['table'].get('cloth',{}).get('enabled'):
        from .booth_cloth import apply_usd_cloth
        apply_usd_cloth(stage,model,UsdShade.Material.Get(stage,'/World/SurfaceMaterials/table'))
