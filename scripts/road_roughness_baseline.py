"""Baseline: roughness of the OLD physics road surface (bicubic 10 m heightmap + 0.15 m road-mask lift)."""
import json, numpy as np
from PIL import Image
from scipy.ndimage import map_coordinates, spline_filter
A="game/assets/"; m=json.load(open(A+"meta.json")); H=m["h"]; RES=m["res"]
h=np.array(Image.open(A+"height.png")).astype(np.float64)/65535*m["hmax"]
s=np.array(Image.open(A+"surface.png"))
road=(s>=10).astype(float); h[(s==0)&(h<0.6)]=-4
hf=spline_filter(h,order=3)
roads=[r for r in json.load(open("out/roads_local_3d.json"))["roads"] if r["drivable"]]
d2=[]; grades=[]; mism=0; tot=0
for r in roads:
    p=np.array(r["points_xyz_m"])[:,:2]
    seg=np.hypot(*np.diff(p,axis=0).T); L=np.r_[0,np.cumsum(seg)]
    if L[-1]<20: continue
    t=np.arange(0,L[-1],1.0); x=np.interp(t,L,p[:,0]); n=np.interp(t,L,p[:,1])
    c=x/RES; rr=(H-1)-n/RES
    g=map_coordinates(hf,[rr,c],order=3,mode='nearest',prefilter=False)+0.15*map_coordinates(road,[rr,c],order=1)
    d2.append(np.diff(g,2)); grades.append(np.abs(np.diff(g)))
    on=s[np.clip(np.round(rr).astype(int),0,H-1),np.clip(np.round(c).astype(int),0,s.shape[1]-1)]
    mism+=(on<10).sum(); tot+=len(on)
d2=np.concatenate(d2); gr=np.concatenate(grades)
print(f"OLD  curvature RMS {np.sqrt((d2**2).mean())*1000:.1f} mm/m^2 | p99 |d2| {np.percentile(np.abs(d2),99)*1000:.0f} | grade p99 {np.percentile(gr,99)*100:.1f}% max {gr.max()*100:.0f}% | centreline not on road-grip {100*mism/tot:.1f}%")
