import json, numpy as np, rasterio
from pyproj import Transformer
from scipy.ndimage import map_coordinates
from PIL import Image, ImageDraw
R="/home/user/saint_lucia_rally/raw/"; O="/home/user/saint_lucia_rally/out/"
x0,y0,x1,y1,RES=np.load(R+"grid.npy"); H=int((y1-y0)/RES)
h=rasterio.open(O+"heightmap_10m_roadcarved_float32.tif").read(1)
tr=Transformer.from_crs("EPSG:4326","EPSG:32620",always_xy=True)
out=[]
for f in json.load(open(R+"buildings.geojson"))["features"]:
    g=f["geometry"]; ring=g["coordinates"][0] if g["type"]=="Polygon" else g["coordinates"][0][0]
    X,Y=tr.transform(*np.array(ring).T); X-=x0; Y-=y0
    base=float(map_coordinates(h,[[(H-1)-Y.mean()/RES],[X.mean()/RES]],order=1)[0])
    p=f["properties"]; ht=p["height"] or (p["floors"]*3.2 if p["floors"] else None)
    out.append({"footprint_xy_m":np.round(np.c_[X,Y],2).tolist(),"base_z_m":round(base,2),"height_m":ht})
json.dump({"coordinate_system":"same as roads_local_3d.json","note":"height_m null = unknown; suggest 3-7 m","buildings":out},open(O+"buildings_local.json","w"))
print("buildings",len(out))
# preview: hillshade x landcover + roads
lc=np.array(Image.open(O+"landcover_10m_preview.png")).astype(float)
gy,gx=np.gradient(h,RES); sl=np.arctan(np.hypot(gx,gy)); asp=np.arctan2(-gx,gy)
az,alt=np.radians(315),np.radians(45)
hs=np.clip(np.sin(alt)*np.cos(sl)+np.cos(alt)*np.sin(sl)*np.cos(az-asp),0,1)
img=Image.fromarray((lc*(0.35+0.65*hs[...,None])).astype('uint8'))
d=ImageDraw.Draw(img); col={"primary":(255,255,255),"secondary":(255,230,120),"tertiary":(255,210,90),"track":(140,70,20)}
for r in json.load(open(O+"roads_local_3d.json"))["roads"]:
    if not r["drivable"]: continue
    p=np.array(r["points_xyz_m"]); pts=list(zip(p[:,0]/RES,(H-1)-p[:,1]/RES))
    d.line(pts,fill=col.get(r["class"],(60,60,60)),width=5 if r["class"] in("primary","secondary") else 2)
img.save(O+"preview_full.png"); img.resize((img.width//4,img.height//4),Image.LANCZOS).save(O+"preview_small.png")
