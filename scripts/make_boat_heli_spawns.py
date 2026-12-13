"""Boat launch points (open water near each town, facing out to sea) and helicopter spawns at both airports.
Writes game/assets/boats.txt and helipads.txt: x n heading name (local metres)."""
import json, numpy as np
from pyproj import Transformer
from scipy.ndimage import distance_transform_edt
from PIL import Image
B="/home/user/saint_lucia_rally/"; A=B+"game/assets/"
m=json.load(open(B+"out/metadata.json")); RES=m["meters_per_pixel"]; H=m["height_px"]; x0,y0=m["origin_utm_southwest"]
s=np.array(Image.open(A+"surface.png")); sea=(s==0)
dist=distance_transform_edt(sea)*RES               # metres to nearest land
tr=Transformer.from_crs("EPSG:4326","EPSG:32620",always_xy=True)
def local(lat,lon): X,Y=tr.transform(lon,lat); return X-x0, Y-y0
towns={"Castries_harbour":(14.0095,-60.9950),"Rodney_Bay":(14.0790,-60.9560),"Marigot_Bay":(13.9660,-61.0260),"Soufriere_bay":(13.8560,-61.0620),"Vieux_Fort":(13.7230,-60.9560)}
gy,gx=np.gradient(dist)
with open(A+"boats.txt","w") as f:
    for name,(la,lo) in towns.items():
        x,n=local(la,lo); c,r=x/RES,(H-1)-n/RES
        cand=np.argwhere(dist>=60); d=np.hypot(cand[:,0]-r,cand[:,1]-c); rr,cc=cand[d.argmin()]
        hd=np.arctan2(gx[rr,cc], -gy[rr,cc])    # heading toward open water (x east, north = -row)
        f.write(f"{cc*RES:.1f} {(H-1-rr)*RES:.1f} {hd:.3f} {name}\n")
        print(name, f"{d.min()*RES:.0f} m from town point, {dist[rr,cc]:.0f} m off shore")
airports={"Hewanorra_Airport":(13.7332,-60.9526,1.62),"George_F_L_Charles_Airport":(14.0202,-60.9929,1.57)}
with open(A+"helipads.txt","w") as f:
    for name,(la,lo,hd) in airports.items():
        x,n=local(la,lo); f.write(f"{x:.1f} {n:.1f} {hd:.3f} {name}\n"); print(name, round(x), round(n), "land" if not sea[int((H-1)-n/RES), int(x/RES)] else "SEA!")
img=Image.open(B+"out/preview_full.png").convert("RGB"); img.save(B+"game/web/minimap_hi.jpg",quality=82,optimize=True)
import os; print("minimap_hi.jpg", os.path.getsize(B+"game/web/minimap_hi.jpg")//1024, "KB")
