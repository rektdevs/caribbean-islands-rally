"""Reproject Copernicus DEM + ESA WorldCover to a 1:1 metric grid (UTM 20N)."""
import numpy as np, rasterio, json, glob, sys
from rasterio.merge import merge
from rasterio.warp import reproject, Resampling, transform_bounds
from rasterio.transform import from_origin
from PIL import Image
R="/home/user/saint_lucia_rally/raw/"; O="/home/user/saint_lucia_rally/out/"
RES=10.0; CRS="EPSG:32620"
x0,y0,x1,y1=transform_bounds("EPSG:4326",CRS,-61.09,13.70,-60.86,14.12)
x0,y0=np.floor(x0/100)*100,np.floor(y0/100)*100; x1,y1=np.ceil(x1/100)*100,np.ceil(y1/100)*100
W,H=int((x1-x0)/RES),int((y1-y0)/RES); T=from_origin(x0,y1,RES,RES)
def warp(src_arr,src_t,src_crs,dtype,rs,nod):
    dst=np.full((H,W),nod,dtype); reproject(src_arr,dst,src_transform=src_t,src_crs=src_crs,dst_transform=T,dst_crs=CRS,resampling=rs,dst_nodata=nod); return dst
srcs=[rasterio.open(p) for p in glob.glob(R+"Copernicus*.tif")]
dem,dt=merge(srcs); h=warp(dem[0].astype('float32'),dt,srcs[0].crs,'float32',Resampling.cubic,-9999)
with rasterio.open(R+"wc.tif") as w:
    win=rasterio.windows.from_bounds(-61.1,13.68,-60.84,14.14,w.transform); a=w.read(1,window=win)
    lc=warp(a,w.window_transform(win),w.crs,'uint8',Resampling.mode,0)
h[h<-100]=0; sea=(lc==80)|(lc==0); h[sea & (h<1)]=0; h=np.maximum(h,0)
prof=dict(driver='GTiff',width=W,height=H,count=1,crs=CRS,transform=T,compress='deflate')
with rasterio.open(O+"heightmap_10m_float32.tif","w",dtype='float32',**prof) as d: d.write(h,1)
with rasterio.open(O+"landcover_10m.tif","w",dtype='uint8',**prof) as d: d.write(lc,1)
hmax=float(np.ceil(h.max()))
Image.fromarray((h/hmax*65535).round().astype('uint16')).save(O+"heightmap_10m_16bit.png")
np.save("/home/user/saint_lucia_rally/raw/grid.npy",np.array([x0,y0,x1,y1,RES]))
# foliage masks (0-255 density) from WorldCover classes
masks={"trees":lc==10,"shrubs":lc==20,"grass":lc==30,"cropland":lc==40,"urban":lc==50,"bare":lc==60,"wetland_mangrove":(lc==90)|(lc==95),"water":lc==80}
for k,m in masks.items(): Image.fromarray((m*255).astype('uint8')).save(O+f"mask_{k}.png")
pal={10:(0,100,0),20:(255,187,34),30:(255,255,76),40:(240,150,255),50:(250,0,0),60:(180,180,180),80:(0,100,200),90:(0,150,160),95:(0,207,117),0:(0,60,140)}
rgb=np.zeros((H,W,3),'uint8')
for k,c in pal.items(): rgb[lc==k]=c
Image.fromarray(rgb).save(O+"landcover_10m_preview.png")
meta=dict(crs=CRS,meters_per_pixel=RES,width_px=W,height_px=H,width_m=W*RES,height_m=H*RES,
  origin_utm_southwest=[x0,y0],height_png_max_m=hmax,height_png_formula="metres = pixel/65535*height_png_max_m",
  peak_m=float(h.max()),landcover_classes={10:"tree cover",20:"shrubland",30:"grassland",40:"cropland",50:"built-up",60:"bare/sparse",80:"water",90:"herbaceous wetland",95:"mangroves"},
  stats_pct={k:round(float(m.mean()*100),2) for k,m in masks.items()})
json.dump(meta,open(O+"metadata.json","w"),indent=1); print(json.dumps(meta,indent=1))
