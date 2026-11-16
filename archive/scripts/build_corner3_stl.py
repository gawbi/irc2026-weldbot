"""Build the three-face welding coupon using current dimensions."""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from weldbot.corner3 import corner_mesh,DIMS,ASSET
ap=argparse.ArgumentParser(description=__doc__)
for key,default in DIMS.items():ap.add_argument('--'+key.replace('_','-'),type=float,default=default)
ap.add_argument('--output',type=Path,default=ASSET)
a=ap.parse_args();dims={key:getattr(a,key) for key in DIMS};m=corner_mesh(**dims)
a.output.parent.mkdir(parents=True,exist_ok=True);m.export(str(a.output))
report={'units':'mm','dimensions':dims,'bounds_mm':m.bounds.tolist(),'volume_mm3':m.volume,
        'watertight':bool(m.is_watertight),'connected_solids':len(m.split()),'triangles':len(m.faces),
        'removed_faces':['top','left'],'remaining_faces':['bottom','back','right'],
        'reference':'Current three-face plate dimensions; this generator omits locating pins'}
a.output.with_suffix('.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));print(a.output);print(json.dumps(report,ensure_ascii=False,indent=2))
