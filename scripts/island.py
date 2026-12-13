"""Build the game data for one island, end to end.

    python3 scripts/island.py <saint-vincent|martinique|barbados>

Steps: download Copernicus DEM + ESA WorldCover tiles, fetch Overture roads and buildings, reproject to a 10 m metric
grid, carve roads into the heightmap, pack game assets (height/surface PNGs, roads/buildings binaries wrapped in PNG),
generate rally stages on the road graph, start towns, boat launch points and helipads, and render the minimap.
Output: out/<id>/ (full-resolution data) and game/assets/<id>/ (what the game downloads).
"""
import sys, os, json, struct, heapq, random, urllib.request
import numpy as np, rasterio
from rasterio.merge import merge
from rasterio.warp import reproject, Resampling, transform_bounds
from rasterio.transform import from_origin
from pyproj import Transformer
from scipy.ndimage import map_coordinates, distance_transform_edt, gaussian_filter, gaussian_filter1d
from PIL import Image, ImageDraw

ISLANDS = {
  "saint-vincent": dict(name="Saint Vincent", bbox=(-61.30, 13.11, -61.10, 13.40), crs="EPSG:32620",
    towns={"Kingstown": (13.1580, -61.2250), "Georgetown": (13.2810, -61.1180), "Chateaubelair": (13.2870, -61.2450),
           "Layou": (13.2000, -61.2690), "Calliaqua": (13.1310, -61.1910)},
    harbours={"Kingstown_harbour": (13.1520, -61.2310), "Calliaqua_bay": (13.1270, -61.1950), "Wallilabou_bay": (13.2480, -61.2770),
              "Chateaubelair_bay": (13.2900, -61.2520), "Georgetown": (13.2800, -61.1100)},
    airports={"Argyle_International_Airport": (13.1567, -61.1499, 1.13), "E_T_Joshua_Airport": (13.1443, -61.2109, 1.22)}),
  "martinique": dict(name="Martinique", bbox=(-61.24, 14.38, -60.80, 14.89), crs="EPSG:32620",
    towns={"Fort-de-France": (14.6040, -61.0700), "Le_Lamentin": (14.6140, -61.0000), "Saint-Pierre": (14.7430, -61.1760),
           "La_Trinite": (14.7380, -60.9640), "Le_Marin": (14.4690, -60.8700), "Le_Diamant": (14.4770, -61.0280)},
    harbours={"Fort-de-France_bay": (14.5960, -61.0750), "Saint-Pierre_bay": (14.7400, -61.1800), "Le_Marin_bay": (14.4620, -60.8750),
              "La_Trinite": (14.7400, -60.9600), "Les_Anses-d_Arlet": (14.4880, -61.0850), "Le_Robert_bay": (14.6800, -60.9300)},
    airports={"Martinique_Aime_Cesaire_Airport": (14.5910, -61.0032, 1.57)}),
  "barbados": dict(name="Barbados", bbox=(-59.66, 13.03, -59.41, 13.35), crs="EPSG:32621",
    towns={"Bridgetown": (13.0970, -59.6150), "Holetown": (13.1870, -59.6370), "Speightstown": (13.2500, -59.6430),
           "Oistins": (13.0660, -59.5420), "Bathsheba": (13.2120, -59.5230)},
    harbours={"Carlisle_Bay": (13.0900, -59.6200), "Holetown": (13.1870, -59.6400), "Speightstown": (13.2520, -59.6470),
              "Oistins_bay": (13.0620, -59.5420), "Bathsheba": (13.2120, -59.5180)},
    airports={"Grantley_Adams_International_Airport": (13.0746, -59.4925, 1.57)}),
  "grenada": dict(name="Grenada", bbox=(-61.81, 11.98, -61.57, 12.25), crs="EPSG:32620",
    towns={"St_George_s": (12.0560, -61.7480), "Grand_Anse": (12.0300, -61.7570), "Gouyave": (12.1650, -61.7300),
           "Victoria": (12.1900, -61.7060), "Sauteurs": (12.2200, -61.6390), "Grenville": (12.1220, -61.6240)},
    harbours={"St_George_s_harbour": (12.0480, -61.7550), "Grand_Anse_bay": (12.0330, -61.7650), "Gouyave": (12.1650, -61.7360),
              "Sauteurs": (12.2250, -61.6400), "Grenville_bay": (12.1180, -61.6150)},
    airports={"Maurice_Bishop_International_Airport": (12.0042, -61.7862, 1.75), "Pearls_Airport": (12.1440, -61.6130, 1.40)}),
  "dominica": dict(name="Dominica", bbox=(-61.50, 15.19, -61.23, 15.65), crs="EPSG:32620",
    towns={"Roseau": (15.3010, -61.3880), "Portsmouth": (15.5800, -61.4560), "Marigot": (15.5370, -61.2830),
           "Castle_Bruce": (15.4400, -61.2580), "Grand_Bay": (15.2410, -61.3170), "Saint_Joseph": (15.4000, -61.4280)},
    harbours={"Roseau": (15.2950, -61.3920), "Prince_Rupert_Bay": (15.5700, -61.4700), "Soufriere_Bay": (15.2350, -61.3600),
              "Saint_Joseph": (15.4000, -61.4350), "Marigot": (15.5400, -61.2750)},
    airports={"Douglas-Charles_Airport": (15.5470, -61.3000, 1.57), "Canefield_Airport": (15.3367, -61.3922, 2.97)}),
}
RES = 10.0
WIDTH = {"motorway": 12, "trunk": 9, "primary": 8, "secondary": 7, "tertiary": 6, "residential": 5, "unclassified": 5, "living_street": 4,
         "service": 4, "track": 3.5, "path": 1.5, "footway": 1.5, "steps": 1.5, "cycleway": 2, "pedestrian": 3, "bridleway": 2}
DRIVABLE = {"motorway", "trunk", "primary", "secondary", "tertiary", "residential", "unclassified", "living_street", "service", "track"}
GRAV = {"dirt", "unpaved", "gravel", "ground", "sand"}
OVERTURE = "overturemaps-us-west-2/release/2026-11-18.0/theme="

def log(*a): print(*a, flush=True)

def main(iid):
    C = ISLANDS[iid]; B = "/home/user/saint_lucia_rally/"
    RAW, OUT, A = B + f"raw/{iid}/", B + f"out/{iid}/", B + f"game/assets/{iid}/"
    for d in (RAW, OUT, A): os.makedirs(d, exist_ok=True)
    lo0, la0, lo1, la1 = C["bbox"]; CRS = C["crs"]

    # ---- 1. elevation and land-cover tiles
    dems = []
    for lat in range(int(np.floor(la0)), int(np.floor(la1)) + 1):
        for lon in range(int(np.floor(lo0)), int(np.floor(lo1)) + 1):
            n = f"Copernicus_DSM_COG_10_N{lat:02d}_00_W{-lon:03d}_00_DEM"; f = B + f"raw/{n}.tif"
            if not os.path.exists(f): urllib.request.urlretrieve(f"https://copernicus-dem-30m.s3.amazonaws.com/{n}/{n}.tif", f)
            dems.append(f)
    wcs = []  # every 3-degree WorldCover tile the bounding box touches
    for wlat in sorted({int(np.floor(v / 3) * 3) for v in (la0 - 0.02, la1 + 0.02)}):
        for wlon in sorted({int(np.floor(v / 3) * 3) for v in (lo0 - 0.02, lo1 + 0.02)}):
            wc = B + f"raw/wc_N{wlat:02d}W{-wlon:03d}.tif"
            if not os.path.exists(wc):
                urllib.request.urlretrieve(f"https://esa-worldcover.s3.eu-central-1.amazonaws.com/v200/2021/map/ESA_WorldCover_10m_2021_v200_N{wlat:02d}W{-wlon:03d}_Map.tif", wc)
            wcs.append(wc)
    log("tiles:", [os.path.basename(d) for d in dems], [os.path.basename(w) for w in wcs])

    # ---- 2. reproject to a 10 m grid
    x0, y0, x1, y1 = transform_bounds("EPSG:4326", CRS, lo0, la0, lo1, la1)
    x0, y0 = np.floor(x0 / 100) * 100, np.floor(y0 / 100) * 100; x1, y1 = np.ceil(x1 / 100) * 100, np.ceil(y1 / 100) * 100
    W, H = int((x1 - x0) / RES), int((y1 - y0) / RES); T = from_origin(x0, y1, RES, RES)
    def warp(arr, t, crs, dtype, rs, nod):
        dst = np.full((H, W), nod, dtype); reproject(arr, dst, src_transform=t, src_crs=crs, dst_transform=T, dst_crs=CRS, resampling=rs, dst_nodata=nod); return dst
    srcs = [rasterio.open(p) for p in dems]; dem, dt = merge(srcs)
    h = warp(dem[0].astype("float32"), dt, srcs[0].crs, "float32", Resampling.cubic, -9999)
    wsrc = [rasterio.open(w) for w in wcs]
    wm, wt = merge(wsrc, bounds=(lo0 - 0.02, la0 - 0.02, lo1 + 0.02, la1 + 0.02))
    lc = warp(wm[0], wt, wsrc[0].crs, "uint8", Resampling.mode, 0)
    h[h < -100] = 0; sea = (lc == 80) | (lc == 0); h[sea & (h < 1)] = 0; h = np.maximum(h, 0)
    hmax = float(np.ceil(h.max())); log(f"grid {W}x{H} ({W*RES/1000:.1f} x {H*RES/1000:.1f} km), peak {h.max():.0f} m")
    tr = Transformer.from_crs("EPSG:4326", CRS, always_xy=True); inv = Transformer.from_crs(CRS, "EPSG:4326", always_xy=True)
    def local(lat, lon): X, Y = tr.transform(lon, lat); return X - x0, Y - y0

    # ---- 3. Overture roads and buildings
    import pyarrow.dataset as ds, pyarrow.fs as fs, pyarrow.compute as pc
    from shapely import wkb
    s3 = fs.S3FileSystem(anonymous=True, region="us-west-2")
    flt = (pc.field("bbox", "xmin") > lo0) & (pc.field("bbox", "xmax") < lo1) & (pc.field("bbox", "ymin") > la0) & (pc.field("bbox", "ymax") < la1)
    def fetch(path, cols, extra, cache):
        if os.path.exists(cache): return json.load(open(cache))
        t = ds.dataset(OVERTURE + path, filesystem=s3, format="parquet").to_table(columns=cols, filter=flt if extra is None else flt & extra).to_pylist()
        for r in t: r["geometry"] = wkb.loads(r["geometry"]).__geo_interface__
        json.dump(t, open(cache, "w")); return t
    rd = fetch("transportation/type=segment", ["id", "class", "subclass", "road_surface", "geometry", "subtype"], pc.field("subtype") == "road", RAW + "roads.json")
    bl = fetch("buildings/type=building", ["id", "height", "num_floors", "geometry"], None, RAW + "buildings.json")
    log(f"overture: {len(rd)} road segments, {len(bl)} buildings")

    # ---- 4. roads in local metres, draped and smoothed; carve them into the heightmap
    roads = []; mask = Image.new("L", (W, H), 0); dm = ImageDraw.Draw(mask)
    for r in rd:
        cls = r["class"] or "unknown"; g = r["geometry"]
        if cls not in DRIVABLE: continue
        surf = (r["road_surface"] or [{}])[0].get("value") if r["road_surface"] else None
        for ln in ([g["coordinates"]] if g["type"] == "LineString" else g["coordinates"]):
            X, Y = tr.transform(*np.array(ln).T); xy = np.c_[X - x0, Y - y0]
            seg = np.hypot(*np.diff(xy, axis=0).T); L = np.r_[0, np.cumsum(seg)]
            if L[-1] < 1: continue
            t = np.r_[np.arange(0, L[-1], 5.0), L[-1]]; xy = np.c_[np.interp(t, L, xy[:, 0]), np.interp(t, L, xy[:, 1])]
            z = map_coordinates(h, [(H - 1) - xy[:, 1] / RES, xy[:, 0] / RES], order=1, mode="nearest")
            if len(z) > 4: z = gaussian_filter1d(z, 2, mode="nearest")
            roads.append(dict(cls=cls, surface=surf, width=WIDTH.get(cls, 4), pts=np.c_[xy, z]))
            dm.line(list(zip(xy[:, 0] / RES, (H - 1) - xy[:, 1] / RES)), fill=255, width=max(1, int(round(WIDTH.get(cls, 4) / RES)) + 1))
    m = np.array(mask) > 0; hs = gaussian_filter(h, 1.5)
    dd, (ri, ci) = distance_transform_edt(~m, return_indices=True)
    tt = np.clip(dd / 2.0, 0, 1); carved = (hs[ri, ci] * (1 - tt) + h * tt).astype("float32")
    km = sum(np.hypot(*np.diff(r["pts"][:, :2], axis=0).T).sum() for r in roads) / 1000
    log(f"drivable roads: {len(roads)} segments, {km:.0f} km")

    # ---- 5. pack: height + surface PNGs, roads + buildings binaries (wrapped in PNG)
    Image.fromarray((np.clip(carved, 0, hmax) / hmax * 65535).round().astype("uint16")).save(A + "height.png")
    s = np.zeros_like(lc); s[lc == 10] = 1; s[np.isin(lc, [20, 30, 40])] = 2; s[lc == 50] = 3; s[lc == 60] = 4; s[np.isin(lc, [90, 95])] = 5
    img = Image.fromarray(s); d = ImageDraw.Draw(img); packed = []
    for r in roads:
        gr = r["surface"] in GRAV or (r["cls"] == "track" and r["surface"] != "paved")
        p = r["pts"]; p = np.vstack([p[::2], p[-1:]]) if len(p) > 3 else p
        packed.append((1 if gr else 0, 1 if r["cls"] in ("primary", "secondary", "trunk", "motorway") else 0, r["width"], p, r))
    for want in (1, 0):
        for gr, maj, w, p, _ in packed:
            if gr == want: d.line(list(zip(p[:, 0] / RES, (H - 1) - p[:, 1] / RES)), fill=11 if gr else 10, width=max(1, int(round(w / RES)) + 1))
    img.save(A + "surface.png")
    def wrap(name, data):
        blob = struct.pack("<I", len(data)) + data; Wd = 2048; Hd = -(-len(blob) // Wd)
        arr = np.zeros(Wd * Hd, np.uint8); arr[:len(blob)] = np.frombuffer(blob, np.uint8)
        Image.fromarray(arr.reshape(Hd, Wd), "L").save(A + name + "_bin.png", optimize=True)
    out = bytearray(struct.pack("<I", len(packed)))
    for gr, maj, w, p, _ in packed: out += struct.pack("<BBfI", gr, maj, w, len(p)) + p.astype("<f4").tobytes()
    wrap("roads", bytes(out))
    out = bytearray(); nb = 0
    for b in bl:
        g = b["geometry"]; ring = g["coordinates"][0] if g["type"] == "Polygon" else g["coordinates"][0][0]
        X, Y = tr.transform(*np.array(ring)[:, :2].T); p = np.c_[X - x0, Y - y0].astype("<f4")
        if len(p) > 3 and np.allclose(p[0], p[-1]): p = p[:-1]
        if len(p) < 3: continue
        ht = b["height"] or (b["num_floors"] * 3.2 if b["num_floors"] else -1.0)
        out += struct.pack("<fI", ht, len(p)) + p.tobytes(); nb += 1
    wrap("buildings", struct.pack("<I", nb) + bytes(out))
    json.dump({"hmax": hmax, "res": RES, "w": W, "h": H, "name": C["name"]}, open(A + "meta.json", "w"))
    json.dump({"crs": CRS, "origin": [x0, y0], "w": W, "h": H, "res": RES}, open(OUT + "grid.json", "w"))
    log(f"packed: {nb} buildings")

    # ---- 6. rally stages on the road graph (mostly gravel routes, 5-12 km) and start towns
    key = lambda q: (round(q[0]), round(q[1])); adj = {}
    for i, (gr, maj, w, p, r) in enumerate(packed):
        if r["cls"] == "service" and not gr: continue
        L = float(np.hypot(*np.diff(r["pts"][:, :2], axis=0).T).sum())
        cost = L * (0.35 if gr else (1.0 if r["cls"] in ("tertiary", "unclassified") else 2.5))
        a, b2 = key(r["pts"][0]), key(r["pts"][-1])
        adj.setdefault(a, []).append((b2, cost, i)); adj.setdefault(b2, []).append((a, cost, i))
    def route(src, dst, prev):
        segs = []; v = dst
        while v != src: u, i = prev[v]; segs.append((i, u, v)); v = u
        pts = []
        for i, u, v in reversed(segs):
            q = packed[i][4]["pts"]; q = q if key(q[0]) == u else q[::-1]
            pts += list(q) if not pts else list(q[1:])
        return np.array(pts), [s[0] for s in segs]
    random.seed(7); nodes = [k for k, v in adj.items() if any(packed[e[2]][0] for e in v)] or list(adj)
    cands = []
    for src in random.sample(nodes, min(400, len(nodes))):
        dist, prev, pq = {src: 0}, {}, [(0, src)]
        while pq:
            dd_, u = heapq.heappop(pq)
            if dd_ > dist[u] or dd_ > 9000: continue
            for v, c, i in adj.get(u, []):
                if dd_ + c < dist.get(v, 1e18): dist[v] = dd_ + c; prev[v] = (u, i); heapq.heappush(pq, (dd_ + c, v))
        for dst in random.sample(list(dist), min(60, len(dist))):
            if dst == src: continue
            P, segs = route(src, dst, prev)
            if len(set(segs)) != len(segs) or len(P) < 3: continue
            L = float(np.hypot(*np.diff(P[:, :2], axis=0).T).sum())
            if not 5000 < L < 12000 or np.hypot(*(P[-1, :2] - P[0, :2])) < 1500: continue
            gl = sum(np.hypot(*np.diff(packed[i][4]["pts"][:, :2], axis=0).T).sum() for i in segs if packed[i][0])
            cands.append((gl / L, L, P))
    cands.sort(key=lambda c: -c[0]); stages = []
    for c in cands:
        if all(np.hypot(*(c[2][:, :2].mean(0) - s[2][:, :2].mean(0))) > 5000 for s in stages): stages.append(c)
        if len(stages) == 4: break
    with open(A + "stages.txt", "w") as f:
        for k, (gr, L, P) in enumerate(stages):
            dcum = np.r_[0, np.cumsum(np.hypot(*np.diff(P[:, :2], axis=0).T))]
            cps = [P[np.searchsorted(dcum, s_)] for s_ in np.arange(0, dcum[-1], 200)] + [P[-1]]
            lon, lat = inv.transform(*(P[:, :2].mean(0) + [x0, y0])); q3 = P[min(3, len(P) - 1)]
            f.write(f"stage {k+1} {L:.0f} {gr*100:.0f} {lat:.4f} {lon:.4f} {len(cps)} {np.arctan2(q3[0]-P[0,0], q3[1]-P[0,1]):.4f}\n")
            for q in cps: f.write(f"{q[0]:.1f} {q[1]:.1f}\n")
            log(f"stage {k+1}: {L/1000:.1f} km, {gr*100:.0f}% gravel")
    main_roads = [r for _, _, _, _, r in packed if r["cls"] in ("primary", "secondary", "tertiary", "trunk", "residential")]
    with open(A + "spawns.txt", "w") as f:
        for name, (la, lo) in C["towns"].items():
            X, Y = local(la, lo); best = None
            for r in main_roads:
                p = r["pts"]; dd_ = np.hypot(p[:, 0] - X, p[:, 1] - Y); j = int(dd_.argmin())
                if len(p) > 1 and (best is None or dd_[j] < best[0]): best = (dd_[j], p, min(j, len(p) - 2))
            _, p, j = best
            f.write(f"{p[j,0]:.1f} {p[j,1]:.1f} {np.arctan2(p[j+1,0]-p[j,0], p[j+1,1]-p[j,1]):.4f} {name}\n")
            log(f"start {name}: road {best[0]:.0f} m from town centre")

    # ---- 7. boat launch points (>= 60 m off shore, facing open water) and helipads
    seaM = s == 0; dist = distance_transform_edt(seaM) * RES; gy, gx = np.gradient(dist)
    with open(A + "boats.txt", "w") as f:
        for name, (la, lo) in C["harbours"].items():
            X, Y = local(la, lo); c, r = X / RES, (H - 1) - Y / RES
            cand = np.argwhere(dist >= 60); k = np.hypot(cand[:, 0] - r, cand[:, 1] - c).argmin(); rr, cc = cand[k]
            f.write(f"{cc*RES:.1f} {(H-1-rr)*RES:.1f} {np.arctan2(gx[rr,cc], -gy[rr,cc]):.3f} {name}\n")
            log(f"harbour {name}: {np.hypot(rr-r, cc-c)*RES:.0f} m from given point, {dist[rr,cc]:.0f} m off shore")
    with open(A + "helipads.txt", "w") as f:
        for name, (la, lo, hd) in C["airports"].items():
            X, Y = local(la, lo); on_land = not seaM[int((H - 1) - Y / RES), int(X / RES)]
            f.write(f"{X:.1f} {Y:.1f} {hd:.3f} {name}\n"); log(f"helipad {name}: {'on land' if on_land else 'IN THE SEA - check coordinates'}")

    # ---- 8. minimap (hillshade x land cover + roads), 10 m per pixel
    pal = {10: (0, 100, 0), 20: (255, 187, 34), 30: (255, 255, 76), 40: (240, 150, 255), 50: (250, 0, 0), 60: (180, 180, 180), 80: (0, 100, 200), 90: (0, 150, 160), 95: (0, 207, 117), 0: (0, 60, 140)}
    rgb = np.zeros((H, W, 3), "uint8")
    for k_, c_ in pal.items(): rgb[lc == k_] = c_
    gy2, gx2 = np.gradient(carved, RES); sl = np.arctan(np.hypot(gx2, gy2)); asp = np.arctan2(-gx2, gy2)
    shade = np.clip(np.sin(np.radians(45)) * np.cos(sl) + np.cos(np.radians(45)) * np.sin(sl) * np.cos(np.radians(315) - asp), 0, 1)
    im = Image.fromarray((rgb * (0.35 + 0.65 * shade[..., None])).astype("uint8")); d = ImageDraw.Draw(im)
    col = {"primary": (255, 255, 255), "trunk": (255, 255, 255), "secondary": (255, 230, 120), "tertiary": (255, 210, 90), "track": (140, 70, 20)}
    for r in roads:
        p = r["pts"]; d.line(list(zip(p[:, 0] / RES, (H - 1) - p[:, 1] / RES)), fill=col.get(r["cls"], (60, 60, 60)), width=5 if r["cls"] in ("primary", "secondary", "trunk") else 2)
    im.save(A + "minimap_hi.jpg", quality=82, optimize=True)
    log("done:", iid, {f: os.path.getsize(A + f) // 1024 for f in sorted(os.listdir(A))}, "KB")

if __name__ == "__main__":
    for iid in sys.argv[1:]: main(iid)
