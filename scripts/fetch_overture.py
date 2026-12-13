import pyarrow.dataset as ds, pyarrow.fs as fs, pyarrow.compute as pc, json, sys
from shapely import wkb
from shapely.geometry import mapping
s3=fs.S3FileSystem(anonymous=True, region='us-west-2')
base="overturemaps-us-west-2/release/2026-11-18.0/theme="
f=(pc.field('bbox','xmin')>-61.10)&(pc.field('bbox','xmax')<-60.85)&(pc.field('bbox','ymin')>13.68)&(pc.field('bbox','ymax')<14.13)
def get(path, cols, extra, out, props):
    d=ds.dataset(base+path, filesystem=s3, format='parquet')
    t=d.to_table(columns=cols, filter=f if extra is None else f&extra).to_pylist()
    feats=[{"type":"Feature","geometry":mapping(wkb.loads(r['geometry'])),"properties":props(r)} for r in t]
    json.dump({"type":"FeatureCollection","features":feats}, open(out,'w')); print(out,len(feats),flush=True)
def nm(r): return (r.get('names') or {}).get('primary')
get("transportation/type=segment",['id','class','subclass','names','road_surface','geometry','subtype'],pc.field('subtype')=='road','roads.geojson',
    lambda r:{"id":r['id'],"class":r['class'],"subclass":r['subclass'],"name":nm(r),"surface":(r['road_surface'] or [{}])[0].get('value')})
get("base/type=land",['id','class','subtype','geometry'],(pc.field('subtype')=='land'),'coast.geojson',lambda r:{"class":r['class']})
get("buildings/type=building",['id','height','num_floors','geometry'],None,'buildings.geojson',lambda r:{"height":r['height'],"floors":r['num_floors']})
