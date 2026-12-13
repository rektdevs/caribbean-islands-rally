"""Roads -> local metre coords (origin = SW corner of heightmap), 3D-draped, plus road mask + road-carved heightmap."""
import json, numpy as np, rasterio
from pyproj import Transformer
from scipy.ndimage import map_coordinates, distance_transform_edt, gaussian_filter1d
from PIL import Image, ImageDraw
R="/home/user/saint_lucia_rally/raw/"; O="/home/user/saint_lucia_rally/out/"
x0,y0,x1,y1,RES=np.load(R+"grid.npy"); H=int((y1-y0)/RES); W=int((x1-x0)/RES)
h=rasterio.open(O+"heightmap_10m_float32.tif").read(1)
tr=Transformer.from_crs("EPSG:4326","EPSG:32620",always_xy=True)
WIDTH={"motorway":12,"trunk":9,"primary":8,"secondary":7,"tertiary":6,"residential":5,"unclassified":5,"living_street":4,"service":4,"track":3.5,"path":1.5,"footway":1.5,"steps":1.5,"cycleway":2,"pedestrian":3,"bridleway":2}
DRIVABLE={"motorway","trunk","primary","secondary","tertiary","residential","unclassified","living_street","service","track"}
def densify(xy,step=5.0):
    out=[xy[0]]
    for a,b in zip(xy[:-1],xy[1:]):
        n=max(1,int(np.hypot(*(b-a))//step))
        out+= [a+(b-a)*t for t in np.arange(1,n+1)/n]
    return np.array(out)
roads=[]; mask=Image.new("L",(W,H),0); dm=ImageDraw.Draw(mask)
lvl=Image.new("F",(W,H),0); dl=ImageDraw.Draw(lvl)
for f in json.load(open(R+"roads.geojson"))["features"]:
    p=f["properties"]; g=f["geometry"]; cls=p["class"] or "unknown"
    lines=[g["coordinates"]] if g["type"]=="LineString" else g["coordinates"]
    for ln in lines:
        X,Y=tr.transform(*np.array(ln).T); xy=densify(np.c_[X-x0,Y-y0])
        r=(H-1)-xy[:,1]/RES; c=xy[:,0]/RES
        z=map_coordinates(h,[r,c],order=1,mode='nearest')
        if len(z)>4: z=gaussian_filter1d(z,2,mode='nearest')   # smooth road grade
        wd=WIDTH.get(cls,4)
        roads.append({"id":p["id"],"class":cls,"subclass":p["subclass"],"name":p["name"],"surface":p["surface"],
                      "width_m":wd,"drivable":cls in DRIVABLE,"length_m":round(float(np.hypot(*np.diff(xy,axis=0).T).sum()),1),
                      "points_xyz_m":np.round(np.c_[xy,z],2).tolist()})
        if cls in DRIVABLE:
            pts=list(zip(c,r)); dm.line(pts,fill=255,width=max(1,int(round(wd/RES))+1))
json.dump({"coordinate_system":"local metres; x=east, y=north, z=elevation above sea level; origin = SW corner of heightmap",
           "origin_utm32620":[x0,y0],"roads":roads},open(O+"roads_local_3d.json","w"))
m=np.array(mask)>0; mask.save(O+"mask_roads.png")
# carve: within road footprint use smoothed along-road heights; blend 20 m shoulders
from scipy.ndimage import gaussian_filter
hs=gaussian_filter(h,1.5)
d,(ri,ci)=distance_transform_edt(~m,return_indices=True)
t=np.clip(d/2.0,0,1)                        # 0 on road -> 1 at 20 m away
carved=(hs[ri,ci]*(1-t)+h*t).astype('float32')
prof=rasterio.open(O+"heightmap_10m_float32.tif").profile
with rasterio.open(O+"heightmap_10m_roadcarved_float32.tif","w",**prof) as dst: dst.write(carved,1)
hmax=json.load(open(O+"metadata.json"))["height_png_max_m"]
Image.fromarray((np.clip(carved,0,hmax)/hmax*65535).round().astype('uint16')).save(O+"heightmap_10m_roadcarved_16bit.png")
from collections import Counter
km=Counter(); [km.update({r["class"]:r["length_m"]/1000}) for r in roads]
print({k:round(v,1) for k,v in km.most_common()}); print("drivable km",round(sum(v for k,v in km.items() if k in DRIVABLE),1))
