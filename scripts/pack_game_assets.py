"""Pack out/ data into compact files the C++ game loads.
height.png : 16-bit, metres = v/65535*HMAX (road-carved)
surface.png: 8-bit: 0 sea,1 forest,2 grass/shrub/crop,3 urban,4 bare,5 wetland/mangrove,10 asphalt road,11 gravel road
roads.bin  : u32 n; per road: u8 type(0 asphalt,1 gravel) u8 major f32 width u32 npts, npts*(f32 x,y,z)
"""
import json, struct, shutil, numpy as np, rasterio
from PIL import Image, ImageDraw
B="/home/user/saint_lucia_rally/"; O=B+"out/"; A=B+"game/assets/"
meta=json.load(open(O+"metadata.json")); RES=meta["meters_per_pixel"]; H=meta["height_px"]; W=meta["width_px"]
shutil.copy(O+"heightmap_10m_roadcarved_16bit.png",A+"height.png")
lc=rasterio.open(O+"landcover_10m.tif").read(1)
s=np.zeros_like(lc); s[lc==10]=1; s[np.isin(lc,[20,30,40])]=2; s[lc==50]=3; s[lc==60]=4; s[np.isin(lc,[90,95])]=5
img=Image.fromarray(s); d=ImageDraw.Draw(img)
GRAV={"dirt","unpaved","gravel","ground","sand"}
roads=json.load(open(O+"roads_local_3d.json"))["roads"]; out=[]
for r in roads:
    if not r["drivable"]: continue
    gravel = r["surface"] in GRAV or (r["class"]=="track" and r["surface"]!="paved")
    p=np.array(r["points_xyz_m"]); p=p[::2] if len(p)>3 else p
    if not np.allclose(p[-1],r["points_xyz_m"][-1]): p=np.vstack([p,r["points_xyz_m"][-1]])
    out.append((1 if gravel else 0, 1 if r["class"] in("primary","secondary","trunk") else 0, r["width_m"], p))
# draw asphalt last so it wins at junctions
for t in (1,0):
    for g,maj,w,p in out:
        if g==t: d.line(list(zip(p[:,0]/RES,(H-1)-p[:,1]/RES)),fill=11 if g else 10,width=max(1,int(round(w/RES))+1))
img.save(A+"surface.png")
with open(A+"roads.bin","wb") as f:
    f.write(struct.pack("<I",len(out)))
    for g,maj,w,p in out:
        f.write(struct.pack("<BBfI",g,maj,w,len(p))); f.write(p.astype("<f4").tobytes())
json.dump({"hmax":meta["height_png_max_m"],"res":RES,"w":W,"h":H},open(A+"meta.json","w"))
print(len(out),"roads; gravel",sum(o[0] for o in out))

# buildings.bin: u32 n; per: f32 height(-1 unknown) u32 npts, npts*(f32 x, f32 n)
bl=json.load(open(O+"buildings_local.json"))["buildings"]
with open(A+"buildings.bin","wb") as f:
    f.write(struct.pack("<I",len(bl)))
    for b in bl:
        p=np.array(b["footprint_xy_m"],dtype="<f4")
        if len(p)>3 and np.allclose(p[0],p[-1]): p=p[:-1]
        f.write(struct.pack("<fI",b["height_m"] or -1.0,len(p))); f.write(p.tobytes())
print("buildings",len(bl))

# Web hosts that only serve common file types: wrap each .bin losslessly in a grayscale PNG
# (first 4 bytes = little-endian payload length). The game unpacks these with stb_image.
for name in ("roads", "buildings"):
    data = open(A + name + ".bin", "rb").read(); blob = struct.pack("<I", len(data)) + data
    Wd = 2048; Hd = -(-len(blob) // Wd); arr = np.zeros(Wd * Hd, np.uint8); arr[:len(blob)] = np.frombuffer(blob, np.uint8)
    Image.fromarray(arr.reshape(Hd, Wd), "L").save(A + name + "_bin.png", optimize=True)
    print(name, "wrapped", len(data), "bytes")
