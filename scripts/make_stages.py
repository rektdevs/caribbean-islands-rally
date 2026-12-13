"""Auto-generate rally stages (mostly gravel routes on the real road graph) + spawn points.
Writes game/assets/stages.txt and spawns.txt (local metres: x east, n north)."""
import json, heapq, numpy as np, random
from pyproj import Transformer
B="/home/user/saint_lucia_rally/"; A=B+"game/assets/"
roads=[r for r in json.load(open(B+"out/roads_local_3d.json"))["roads"] if r["drivable"]]
x0,y0=json.load(open(B+"out/metadata.json"))["origin_utm_southwest"]
GRAV={"dirt","unpaved","gravel","ground","sand"}
key=lambda p:(round(p[0]),round(p[1]))
adj={}
for i,r in enumerate(roads):
    p=r["points_xyz_m"]; g=r["surface"] in GRAV or (r["class"]=="track" and r["surface"]!="paved")
    if r["class"] in("service",) and not g: continue      # skip driveways/car parks
    cost=r["length_m"]*(0.35 if g else (1.0 if r["class"] in("tertiary","unclassified") else 2.5))
    a,b=key(p[0]),key(p[-1])
    adj.setdefault(a,[]).append((b,cost,i,False)); adj.setdefault(b,[]).append((a,cost,i,True))
def dijkstra(src):
    dist={src:0}; prev={}; pq=[(0,src)]
    while pq:
        d,u=heapq.heappop(pq)
        if d>dist[u] or d>9000: continue
        for v,c,i,rev in adj.get(u,[]):
            nd=d+c
            if nd<dist.get(v,1e18): dist[v]=nd; prev[v]=(u,i,rev); heapq.heappush(pq,(nd,v))
    return dist,prev
def route(prev,src,dst):
    pts=[]; segs=[]; v=dst
    while v!=src: u,i,rev=prev[v]; segs.append((i,rev)); v=u
    for i,rev in reversed(segs):
        p=roads[i]["points_xyz_m"]; p=p[::-1] if not rev else p   # edge u->v: forward if not rev
        pts+= p if not pts else p[1:]
    return pts,segs
def is_gravel(i): r=roads[i]; return r["surface"] in GRAV or (r["class"]=="track" and r["surface"]!="paved")
random.seed(7); nodes=[k for k,v in adj.items() if any(is_gravel(e[2]) for e in v)]
cands=[]
for src in random.sample(nodes,min(400,len(nodes))):
    dist,prev=dijkstra(src)
    for dst in random.sample(list(dist),min(60,len(dist))):
        if dst==src: continue
        pts,segs=route(prev,src,dst); P=np.array(pts)[:,:2]
        L=float(np.hypot(*np.diff(P,axis=0).T).sum())
        if not 5000<L<12000: continue
        gl=sum(roads[i]["length_m"] for i,_ in segs if is_gravel(i))
        straight=np.hypot(*(P[-1]-P[0]))
        if straight<1500: continue
        if len({i for i,_ in segs})!=len(segs): continue
        cands.append((gl/L,L,pts,P.mean(0)))
cands.sort(key=lambda c:-c[0]); stages=[]
for c in cands:
    if all(np.hypot(*(c[3]-s[3]))>5000 for s in stages): stages.append(c)
    if len(stages)==4: break
tr=Transformer.from_crs("EPSG:32620","EPSG:4326",always_xy=True)
with open(A+"stages.txt","w") as f:
    for k,(gr,L,pts,c) in enumerate(stages):
        P=np.array(pts); d=np.r_[0,np.cumsum(np.hypot(*np.diff(P[:,:2],axis=0).T))]
        cps=[P[np.searchsorted(d,s)] for s in np.arange(0,d[-1],200)]+[P[-1]]
        lon,lat=tr.transform(c[0]+x0,c[1]+y0)
        q3=P[min(3,len(P)-1)]; hd0=np.arctan2(q3[0]-P[0,0],q3[1]-P[0,1])
        f.write(f"stage {k+1} {L:.0f} {gr*100:.0f} {lat:.4f} {lon:.4f} {len(cps)} {hd0:.4f}\n")
        for q in cps: f.write(f"{q[0]:.1f} {q[1]:.1f}\n")
        print(f"stage {k+1}: {L/1000:.1f} km, {gr*100:.0f}% gravel, centre {lat:.4f},{lon:.4f}")
# spawns near towns: nearest primary/secondary/tertiary road point
towns={"Castries":(14.0101,-60.9875),"Soufriere (Pitons)":(13.8566,-61.0564),"Vieux Fort":(13.7246,-60.9490),"Dennery":(13.9136,-60.8916),"Gros Islet":(14.0722,-60.9530)}
fw=Transformer.from_crs("EPSG:4326","EPSG:32620",always_xy=True)
main=[r for r in roads if r["class"] in("primary","secondary","tertiary")]
with open(A+"spawns.txt","w") as f:
    for name,(la,lo) in towns.items():
        X,Y=fw.transform(lo,la); X-=x0; Y-=y0; best=None
        for r in main:
            p=np.array(r["points_xyz_m"]); dd=np.hypot(p[:,0]-X,p[:,1]-Y); j=int(dd.argmin())
            if best is None or dd[j]<best[0]: best=(dd[j],p,j)
        _,p,j=best; j=min(j,len(p)-2); hd=np.arctan2(p[j+1,0]-p[j,0],p[j+1,1]-p[j,1])
        f.write(f"{p[j,0]:.1f} {p[j,1]:.1f} {hd:.4f} {name.replace(' ','_')}\n")
print(open(A+"spawns.txt").read())
