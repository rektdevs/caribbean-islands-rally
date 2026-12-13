// World: map data, terrain streaming (LOD chunks), roads, road graph, trees, buildings.
#include "game.h"
#include "stb_image.h"
#include <unordered_map>

Settings S;
int MW, MH; float RES = 10.f, HMAX = 906.f;
std::vector<float> hgt; std::vector<uint8_t> surf;
int NCX, NCZ; std::vector<Chunk> chunks;
std::vector<float> bPts, bBox, bHt; std::vector<int> bStart, bCnt;
std::vector<Road> roads; std::vector<std::vector<int>> nodeRoads;
std::vector<Spawn> spawns, boatSpawns, heliSpawns; std::vector<Stage> stages; std::vector<float> bTop;
Mesh treeMesh[T_NUM], treeFar[T_NUM];
float lodScale = 1.f;
std::vector<FarTile> farTiles;

// ------------------------------------------------------------ sampling
static inline float cr(float p0, float p1, float p2, float p3, float t) {
  return p1 + 0.5f * t * (p2 - p0 + t * (2 * p0 - 5 * p1 + 4 * p2 - p3 + t * (3 * (p1 - p2) + p3 - p0)));
}
float heightAt(float x, float z) {
  float fc = colOf(x), fr = rowOf(z); int c = (int)floorf(fc), r = (int)floorf(fr); float tx = fc - c, ty = fr - r;
  float row[4];
  for (int j = -1; j <= 2; j++) row[j + 1] = cr(Hc(c - 1, r + j), Hc(c, r + j), Hc(c + 1, r + j), Hc(c + 2, r + j), tx);
  return cr(row[0], row[1], row[2], row[3], ty);
}
// Smooth value noise in [-1, 1] at about 1.3 m scale: physical surface roughness (not drawn).
static float bumpN(float x, float z) {
  float fx = x / 1.3f, fz = z / 1.3f; int ix = (int)floorf(fx), iz = (int)floorf(fz); float tx = fx - ix, tz = fz - iz;
  tx = tx * tx * (3 - 2 * tx); tz = tz * tz * (3 - 2 * tz);
  auto H = [](int a, int b) { return frand(hash2(a * 7 + 3, b * 13 + 5)) * 2.f - 1.f; };
  return lerpf(lerpf(H(ix, iz), H(ix + 1, iz), tx), lerpf(H(ix, iz + 1), H(ix + 1, iz + 1), tx), tz);
}
static float roughness(uint8_t s) {
  switch (s) { case 1: return 0.06f; case 2: return 0.035f; case 3: return 0.01f; case 4: return 0.04f; case 5: return 0.05f; case 0: return 0.03f; default: return 0.035f; }
}
const float VERGE = 2.5f;  // soft shoulder width beyond the road edge
float groundAt(float x, float z) {
  float t = heightAt(x, z); RoadHit r = roadQuery(x, z);
  if (r.road >= 0 && r.e < VERGE) {
    float rh = r.h + 0.05f; bool g = roads[r.road].gravel;
    if (r.e <= 0) return rh + bumpN(x, z) * (g ? 0.022f : 0.003f);
    float k = r.e / VERGE; k = k * k * (3 - 2 * k);
    return lerpf(rh, t + 0.03f, k) + bumpN(x, z) * 0.025f * k;
  }
  return t + bumpN(x, z) * roughness(Sc((int)lroundf(colOf(x)), (int)lroundf(rowOf(z))));
}
vec3 groundNormal(float x, float z) {
  const float e = 0.5f;
  float dx = (groundAt(x + e, z) - groundAt(x - e, z)) / (2 * e), dz = (groundAt(x, z + e) - groundAt(x, z - e)) / (2 * e);
  return normalize({-dx, 1, -dz});
}
vec3 normalAt(float x, float z) {
  const float e = 1.0f;
  float dx = (heightAt(x + e, z) - heightAt(x - e, z)) / (2 * e), dz = (heightAt(x, z + e) - heightAt(x, z - e)) / (2 * e);
  return normalize({-dx, 1, -dz});
}
uint8_t surfAt(float x, float z) {  // grip class: from road geometry first, land cover otherwise
  RoadHit r = roadQuery(x, z);
  if (r.road >= 0) { if (r.e <= 0) return roads[r.road].gravel ? 11 : 10; if (r.e < 1.2f) return 12; }
  uint8_t s = Sc((int)lroundf(colOf(x)), (int)lroundf(rowOf(z)));
  return s >= 10 ? 2 : s;
}

// ------------------------------------------------------------ road spatial index (24 m buckets, CSR layout)
static const float GCELL = 24.f; static int GX = 0, GZ = 0;
static std::vector<int> gOff; static std::vector<std::pair<int, int>> gSeg;
RoadHit roadQuery(float x, float z) {
  RoadHit best; if (gOff.empty()) return best;
  int gx = (int)floorf(x / GCELL), gz = (int)floorf(-z / GCELL);
  if (gx < 0 || gz < 0 || gx >= GX || gz >= GZ) return best;
  int c = gz * GX + gx;
  for (int k = gOff[c]; k < gOff[c + 1]; k++) {
    const Road& r = roads[gSeg[k].first]; int i = gSeg[k].second;
    const vec3 &a = r.p[i], &b = r.p[i + 1]; float ex = b.x - a.x, ez = b.z - a.z, L2 = ex * ex + ez * ez;
    float t = L2 > 1e-6f ? clampf(((x - a.x) * ex + (z - a.z) * ez) / L2, 0, 1) : 0.f;
    float px = a.x + ex * t - x, pz = a.z + ez * t - z, d = sqrtf(px * px + pz * pz), hw = r.width * 0.5f, e = d - hw;
    if (e < best.e) {
      float u = std::min(1.f, d / hw), crown = r.gravel ? 0.10f : 0.06f;
      best.e = e; best.d = d; best.hw = hw; best.road = gSeg[k].first; best.h = lerpf(a.y, b.y, t) + crown * (1 - u * u);
    }
  }
  return best;
}
static void buildRoadIndex() {
  GX = (int)ceilf(MW * RES / GCELL) + 1; GZ = (int)ceilf(MH * RES / GCELL) + 1;
  std::vector<int> cnt((size_t)GX * GZ + 1, 0);
  auto each = [&](auto fn) {
    for (int ri = 0; ri < (int)roads.size(); ri++) {
      const Road& r = roads[ri]; float m = r.width * 0.5f + VERGE + 0.5f;
      for (int i = 0; i + 1 < (int)r.p.size(); i++) {
        const vec3 &a = r.p[i], &b = r.p[i + 1];
        int x0 = std::max(0, (int)floorf((std::min(a.x, b.x) - m) / GCELL)), x1 = std::min(GX - 1, (int)floorf((std::max(a.x, b.x) + m) / GCELL));
        int z0 = std::max(0, (int)floorf((std::min(-a.z, -b.z) - m) / GCELL)), z1 = std::min(GZ - 1, (int)floorf((std::max(-a.z, -b.z) + m) / GCELL));
        for (int gz = z0; gz <= z1; gz++) for (int gx = x0; gx <= x1; gx++) fn(gz * GX + gx, ri, i);
      }
    }
  };
  each([&](int c, int, int) { cnt[c]++; });
  gOff.assign((size_t)GX * GZ + 1, 0);
  for (size_t c = 0; c < (size_t)GX * GZ; c++) gOff[c + 1] = gOff[c] + cnt[c];
  gSeg.resize(gOff.back()); std::vector<int> fillp(gOff.begin(), gOff.end() - 1);
  each([&](int c, int ri, int i) { gSeg[fillp[c]++] = {ri, i}; });
}

Chunk* chunkAt(float x, float z) {
  int cx = (int)floorf(colOf(x) / CH), cz = (int)floorf(rowOf(z) / CH);
  if (cx < 0 || cz < 0 || cx >= NCX || cz >= NCZ) return nullptr;
  return &chunks[cz * NCX + cx];
}

// ------------------------------------------------------------ mesh helpers
void push(std::vector<float>& v, vec3 p, vec3 n, vec3 c) { float a[9] = {p.x, p.y, p.z, n.x, n.y, n.z, c.x, c.y, c.z}; v.insert(v.end(), a, a + 9); }
void litLayout() { for (int i = 0; i < 3; i++) { glEnableVertexAttribArray(i); glVertexAttribPointer(i, 3, GL_FLOAT, GL_FALSE, 36, (void*)(intptr_t)(i * 12)); } }
Mesh upload(const std::vector<float>& v) {
  Mesh m; if (v.empty()) return m;
  glGenVertexArrays(1, &m.vao); glBindVertexArray(m.vao); glGenBuffers(1, &m.vbo); glBindBuffer(GL_ARRAY_BUFFER, m.vbo);
  glBufferData(GL_ARRAY_BUFFER, v.size() * 4, v.data(), GL_STATIC_DRAW); litLayout(); m.n = (int)v.size() / 9; glBindVertexArray(0); return m;
}
void freeMesh(Mesh& m) { if (m.vao) { glDeleteVertexArrays(1, &m.vao); glDeleteBuffers(1, &m.vbo); } m = Mesh(); }
void addBox(std::vector<float>& v, vec3 a, vec3 b, vec3 c) {
  vec3 P[8] = {{a.x, a.y, a.z}, {b.x, a.y, a.z}, {b.x, b.y, a.z}, {a.x, b.y, a.z}, {a.x, a.y, b.z}, {b.x, a.y, b.z}, {b.x, b.y, b.z}, {a.x, b.y, b.z}};
  int F[6][4] = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 4, 7, 3}, {1, 2, 6, 5}, {3, 7, 6, 2}, {0, 1, 5, 4}};
  vec3 N[6] = {{0, 0, -1}, {0, 0, 1}, {-1, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, -1, 0}};
  for (int f = 0; f < 6; f++) { int* q = F[f]; int t[6] = {q[0], q[1], q[2], q[0], q[2], q[3]}; for (int k : t) push(v, P[k], N[f], c); }
}
void addTube(std::vector<float>& v, vec3 a, vec3 b, float r0, float r1, int seg, vec3 c, bool caps) {
  vec3 ax = normalize(b - a); vec3 t = fabsf(ax.y) < 0.9f ? vec3{0, 1, 0} : vec3{1, 0, 0};
  vec3 u = normalize(cross(ax, t)), w = cross(ax, u);
  for (int i = 0; i < seg; i++) {
    float a0 = i * 6.2831853f / seg, a1 = (i + 1) * 6.2831853f / seg;
    vec3 d0 = u * cosf(a0) + w * sinf(a0), d1 = u * cosf(a1) + w * sinf(a1);
    vec3 p00 = a + d0 * r0, p01 = a + d1 * r0, p10 = b + d0 * r1, p11 = b + d1 * r1;
    push(v, p00, d0, c); push(v, p01, d1, c); push(v, p11, d1, c); push(v, p00, d0, c); push(v, p11, d1, c); push(v, p10, d0, c);
    if (caps) { push(v, a, -ax, c); push(v, p01, -ax, c); push(v, p00, -ax, c); push(v, b, ax, c); push(v, p10, ax, c); push(v, p11, ax, c); }
  }
}
void addBlob(std::vector<float>& v, vec3 ctr, vec3 rad, vec3 c, int su, int sv) {
  auto P = [&](int i, int j, vec3& n) {
    float th = 3.14159265f * j / sv, ph = 6.2831853f * i / su;
    vec3 d{sinf(th) * cosf(ph), cosf(th), sinf(th) * sinf(ph)};
    n = normalize({d.x / rad.x, d.y / rad.y, d.z / rad.z});
    return ctr + vec3{d.x * rad.x, d.y * rad.y, d.z * rad.z};
  };
  for (int j = 0; j < sv; j++)
    for (int i = 0; i < su; i++) {
      vec3 n00, n10, n01, n11; vec3 p00 = P(i, j, n00), p10 = P(i + 1, j, n10), p01 = P(i, j + 1, n01), p11 = P(i + 1, j + 1, n11);
      vec3 cc = c * (0.85f + 0.3f * (float)j / sv) * (j == 0 ? 1.12f : 1.f);
      if (j > 0) { push(v, p00, n00, cc); push(v, p10, n10, cc); push(v, p11, n11, cc); }
      if (j < sv - 1) { push(v, p00, n00, cc); push(v, p11, n11, cc); push(v, p01, n01, cc); }
    }
}

// ------------------------------------------------------------ terrain
static vec3 classColor(uint8_t s, float h, float ny, uint32_t hh) {
  vec3 c; float v = 0.9f + 0.2f * frand(hh);
  switch (s) {
    case 0: c = h > 2 ? vec3{0.12f, 0.25f, 0.30f} : vec3{0.82f, 0.76f, 0.58f}; break;
    case 1: c = vec3{0.13f, 0.25f, 0.08f} * v; break;
    case 2: c = vec3{0.40f, 0.50f, 0.20f} * v; break;
    case 3: c = {0.50f, 0.48f, 0.43f}; break;
    case 4: c = {0.60f, 0.51f, 0.38f}; break;
    case 5: c = {0.18f, 0.30f, 0.18f}; break;
    case 10: c = {0.33f, 0.33f, 0.31f}; break;
    case 11: c = {0.56f, 0.46f, 0.33f}; break;
    default: c = {0.3f, 0.4f, 0.2f};
  }
  if (s == 1 || s == 2) c = lerp(c, vec3{0.20f, 0.30f, 0.20f}, clampf((h - 450.f) / 400.f, 0, 0.5f));  // montane forest
  if (ny < 0.82f && s != 10 && s != 11) c = lerp(c, vec3{0.45f, 0.38f, 0.28f}, std::min(1.f, (0.82f - ny) * 3.f));
  if (h < -0.5f) c = {0.66f, 0.60f, 0.45f};
  return c;
}
static void buildTerrain(Chunk& ch, float s) {
  int n = (int)(CH / s); std::vector<float> v; std::vector<uint32_t> idx;
  v.reserve((size_t)(n + 1) * (n + 5) * 9);
  for (int j = 0; j <= n; j++)
    for (int i = 0; i <= n; i++) {
      float c = std::min(ch.cx * CH + i * s, (float)(MW - 1)), r = std::min(ch.cz * CH + j * s, (float)(MH - 1));
      float h; vec3 nn;
      if (s < 1.f) { h = heightAt(xOf(c), zOf(r)); nn = normalAt(xOf(c), zOf(r)); }
      else {
        int ci = (int)c, ri = (int)r, si = (int)s; h = Hc(ci, ri);
        float dx = (Hc(ci + si, ri) - Hc(ci - si, ri)) / (2 * s * RES), dz = (Hc(ci, ri + si) - Hc(ci, ri - si)) / (2 * s * RES);
        nn = normalize({-dx, 1, -dz});
      }
      int ci = (int)lroundf(c), ri = (int)lroundf(r);
      push(v, {xOf(c), h, zOf(r)}, nn, classColor(Sc(ci, ri), h, nn.y, hash2(ci * 7, ri * 13)));
    }
  for (int j = 0; j < n; j++)
    for (int i = 0; i < n; i++) {
      uint32_t a = j * (n + 1) + i;
      uint32_t t[6] = {a, a + n + 1, a + 1, a + 1, a + n + 1, a + n + 2}; idx.insert(idx.end(), t, t + 6);
    }
  float drop = 3.f + s * 4.f;  // skirts hide cracks between LOD levels
  for (int e = 0; e < 4; e++) {
    uint32_t base = v.size() / 9; std::vector<uint32_t> ed;
    for (int k = 0; k <= n; k++) {
      int i = e == 0 || e == 1 ? k : (e == 2 ? 0 : n), j = e == 0 ? 0 : (e == 1 ? n : k);
      uint32_t gi = j * (n + 1) + i; ed.push_back(gi);
      float tmp[9]; memcpy(tmp, &v[gi * 9], 36); tmp[1] -= drop; v.insert(v.end(), tmp, tmp + 9);
    }
    for (int k = 0; k < n; k++) { uint32_t t[6] = {ed[k], base + k, ed[k + 1], ed[k + 1], base + k, base + k + 1}; idx.insert(idx.end(), t, t + 6); }
  }
  if (!ch.vao) { glGenVertexArrays(1, &ch.vao); glGenBuffers(1, &ch.vbo); glGenBuffers(1, &ch.ibo); }
  glBindVertexArray(ch.vao);
  glBindBuffer(GL_ARRAY_BUFFER, ch.vbo); glBufferData(GL_ARRAY_BUFFER, v.size() * 4, v.data(), GL_STATIC_DRAW); litLayout();
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ch.ibo); glBufferData(GL_ELEMENT_ARRAY_BUFFER, idx.size() * 4, idx.data(), GL_STATIC_DRAW);
  glBindVertexArray(0); ch.nIdx = idx.size(); ch.lod = s;
}

// ------------------------------------------------------------ trees (deterministic per 10 m cell)
bool treeAt(int c, int r, bool sparse, float* o, int& sp) {
  uint8_t s = Sc(c, r);
  if (s != 1 && s != 2 && s != 3 && s != 5) return false;
  for (int dj = -1; dj <= 1; dj++)
    for (int di = -1; di <= 1; di++) if (Sc(c + di, r + dj) == 0) return false;
  uint32_t h = hash2(c, r); float p = frand(h >> 3), q = frand(h >> 9); float hv = Hc(c, r);
  if (s == 1) { if ((h & 255) > 225) return false; sp = (hv < 45 && q < 0.45f) ? T_PALM : (q < 0.25f ? T_TALL : T_BROAD); }
  else if (s == 2) { if (p < 0.14f) sp = T_BUSH; else if (p < 0.19f && hv < 90) sp = T_PALM; else if (p < 0.22f) sp = T_BROAD; else return false; }
  else if (s == 3) { if (p < 0.05f) sp = T_PALM; else if (p < 0.07f) sp = T_BROAD; else return false; }
  else { if (p < 0.55f) sp = T_BUSH; else return false; }
  if (sparse && (sp == T_BUSH || (h >> 8) % 3)) return false;
  uint32_t h2 = hash2(h, 77);
  float x = xOf(c - 0.4f + 0.8f * frand(h >> 12)), z = zOf(r - 0.4f + 0.8f * frand(h2));
  if (roadQuery(x, z).e < (sp == T_BUSH ? 2.6f : 3.2f)) return false;  // keep the road and verge clear
  o[0] = x; o[1] = heightAt(x, z) - 0.2f; o[2] = z; o[3] = 0.75f + 0.6f * frand(h2 >> 16);
  o[4] = 0.8f + 0.45f * frand(h >> 4); o[5] = frand(h2 >> 7);
  if (s == 5) o[3] *= 1.6f;
  return true;
}

// ------------------------------------------------------------ buildings
static FILE* openAsset(const char* name, std::vector<uint8_t>& keep) {
  std::string b = std::string("/assets/") + name;
  if (FILE* f = fopen((b + ".bin").c_str(), "rb")) return f;
  int w, h, c; uint8_t* px = stbi_load((b + "_bin.png").c_str(), &w, &h, &c, 1);
  if (!px) return nullptr;
  uint32_t n; memcpy(&n, px, 4);
  if ((size_t)n + 4 > (size_t)w * h) { stbi_image_free(px); return nullptr; }
  keep.assign(px + 4, px + 4 + n); stbi_image_free(px);
  return fmemopen(keep.data(), n, "rb");
}
static int droppedBld = 0;
static void loadBuildings() {
  std::vector<uint8_t> keep; FILE* f = openAsset("buildings", keep); if (!f) return;
  uint32_t n; fread(&n, 4, 1, f);
  for (uint32_t i = 0; i < n; i++) {
    float ht; uint32_t np; fread(&ht, 4, 1, f); fread(&np, 4, 1, f);
    std::vector<float> p(np * 2); fread(p.data(), 4, np * 2, f);
    if (np < 3) continue;
    bool onRoad = false; float cx = 0, cz = 0;
    for (uint32_t k = 0; k < np && !onRoad; k++) {
      float x = p[k * 2], z = -p[k * 2 + 1], x2 = p[((k + 1) % np) * 2], z2 = -p[((k + 1) % np) * 2 + 1]; cx += x; cz += z;
      onRoad = roadQuery(x, z).e < 0.2f || roadQuery((x + x2) / 2, (z + z2) / 2).e < 0.2f;
    }
    if (onRoad || roadQuery(cx / np, cz / np).e < 0.2f) { droppedBld++; continue; }
    int id = bStart.size(); bStart.push_back(bPts.size() / 2); bCnt.push_back(np); bHt.push_back(ht);
    float mnx = 1e9, mxx = -1e9, mnz = 1e9, mxz = -1e9;
    for (uint32_t k = 0; k < np; k++) {
      float x = p[k * 2], z = -p[k * 2 + 1]; bPts.push_back(x); bPts.push_back(z);
      mnx = std::min(mnx, x); mxx = std::max(mxx, x); mnz = std::min(mnz, z); mxz = std::max(mxz, z);
    }
    bBox.insert(bBox.end(), {mnx, mxx, mnz, mxz});
    { uint32_t hh = hash2(id, 991); float hi = -1e9f; for (uint32_t k = 0; k < np; k++) hi = std::max(hi, heightAt(p[k * 2], -p[k * 2 + 1]));
      float bh = ht > 0 ? ht : 3.0f + 3.5f * frand(hh) + (frand(hh >> 7) < 0.15f ? 3.f : 0.f); bTop.push_back(hi + clampf(bh, 2.5f, 80.f) + 1.5f); }
    if (Chunk* c = chunkAt((mnx + mxx) / 2, (mnz + mxz) / 2)) c->blds.push_back(id);
  }
  fclose(f);
}
static void quad(std::vector<float>& v, vec3 a, vec3 b, vec3 c, vec3 d, vec3 col, bool up) {
  vec3 n = normalize(cross(b - a, d - a)); if (up && n.y < 0) n = -n;
  push(v, a, n, col); push(v, b, n, col); push(v, c, n, col); push(v, a, n, col); push(v, c, n, col); push(v, d, n, col);
}
static void buildBuildingMesh(Chunk& ch) {
  std::vector<float> v;
  static const vec3 walls[] = {{0.93f, 0.89f, 0.78f}, {0.95f, 0.80f, 0.62f}, {0.72f, 0.86f, 0.82f}, {0.96f, 0.93f, 0.90f}, {0.98f, 0.76f, 0.70f}, {0.80f, 0.84f, 0.93f}, {0.97f, 0.90f, 0.55f}, {0.70f, 0.85f, 0.65f}};
  static const vec3 roofs[] = {{0.62f, 0.20f, 0.15f}, {0.48f, 0.50f, 0.52f}, {0.18f, 0.42f, 0.40f}, {0.66f, 0.35f, 0.20f}, {0.72f, 0.72f, 0.70f}, {0.20f, 0.30f, 0.55f}};
  for (int id : ch.blds) {
    int s = bStart[id], n = bCnt[id]; uint32_t h = hash2(id, 991);
    float lo = 1e9, hi = -1e9, cx = 0, cz = 0;
    for (int k = 0; k < n; k++) { float x = bPts[(s + k) * 2], z = bPts[(s + k) * 2 + 1]; float g = heightAt(x, z); lo = std::min(lo, g); hi = std::max(hi, g); cx += x; cz += z; }
    cx /= n; cz /= n;
    float ht = bHt[id] > 0 ? bHt[id] : 3.0f + 3.5f * frand(h) + (frand(h >> 7) < 0.15f ? 3.f : 0.f); ht = clampf(ht, 2.5f, 80.f);
    float y0 = lo - 0.8f, y1 = hi + ht;
    vec3 wc = walls[h % 8], rc = roofs[(h >> 5) % 6];
    auto P = [&](int k, float y) { return vec3{bPts[(s + k % n) * 2], y, bPts[(s + k % n) * 2 + 1]}; };
    for (int k = 0; k < n; k++) {
      vec3 a = P(k, 0), b = P(k + 1, 0); vec3 d = b - a; vec3 nn = normalize({-d.z, 0, d.x});
      if (dot(nn, (a + b) * 0.5f - vec3{cx, 0, cz}) < 0) nn = -nn;
      vec3 A0{a.x, y0, a.z}, B0{b.x, y0, b.z}, A1{a.x, y1, a.z}, B1{b.x, y1, b.z};
      push(v, A0, nn, wc); push(v, B0, nn, wc); push(v, B1, nn, wc); push(v, A0, nn, wc); push(v, B1, nn, wc); push(v, A1, nn, wc);
    }
    // gable roof on small four-sided houses, flat roof otherwise
    float area = (bBox[id * 4 + 1] - bBox[id * 4]) * (bBox[id * 4 + 3] - bBox[id * 4 + 2]);
    if (n == 4 && area < 500 && frand(h >> 11) < 0.75f) {
      int o = length(P(1, 0) - P(0, 0)) >= length(P(2, 0) - P(1, 0)) ? 0 : 1;
      vec3 p0 = P(o, y1), p1 = P(o + 1, y1), p2 = P(o + 2, y1), p3 = P(o + 3, y1);
      float rise = 0.35f * length(p2 - p1) + 0.3f;
      vec3 ma = (p3 + p0) * 0.5f + vec3{0, rise, 0}, mb = (p1 + p2) * 0.5f + vec3{0, rise, 0};
      vec3 ov0 = normalize(p0 - p3) * 0.35f, ov1 = normalize(p3 - p0) * 0.35f;  // eaves overhang
      quad(v, p0 + ov0, p1 + ov0, mb, ma, rc, true); quad(v, p2 + ov1, p3 + ov1, ma, mb, rc, true);
      vec3 gn = normalize(cross(p2 - p1, mb - p1)); push(v, p1, gn, wc); push(v, p2, gn, wc); push(v, mb, gn, wc);
      gn = normalize(cross(p0 - p3, ma - p3)); push(v, p3, gn, wc); push(v, p0, gn, wc); push(v, ma, gn, wc);
    } else {
      for (int k = 0; k < n; k++) { push(v, {cx, y1, cz}, {0, 1, 0}, rc * 0.85f); push(v, P(k, y1), {0, 1, 0}, rc * 0.85f); push(v, P(k + 1, y1), {0, 1, 0}, rc * 0.85f); }
    }
  }
  ch.bm = upload(v);
}

// ------------------------------------------------------------ roads (ribbon meshes + graph for traffic)
static vec3 catmull(vec3 p0, vec3 p1, vec3 p2, vec3 p3, float t) {
  float t2 = t * t, t3 = t2 * t;
  return (p1 * 2.f + (p2 - p0) * t + (p0 * 2.f - p1 * 5.f + p2 * 4.f - p3) * t2 + (p1 * 3.f - p0 - p2 * 3.f + p3) * t3) * 0.5f;
}
static void loadRoads() {
  double TR0 = emscripten_get_now();
  std::vector<uint8_t> keep; FILE* f = openAsset("roads", keep); if (!f) { printf("no roads\n"); return; }
  std::unordered_map<uint64_t, int> nodes;
  auto node = [&](vec3 p) {
    uint64_t k = ((uint64_t)(uint32_t)lroundf(p.x) << 32) | (uint32_t)lroundf(-p.z);
    auto it = nodes.find(k); if (it != nodes.end()) return it->second;
    int id = nodes.size(); nodes[k] = id; nodeRoads.emplace_back(); return id;
  };
  uint32_t n; fread(&n, 4, 1, f);
  for (uint32_t i = 0; i < n; i++) {
    uint8_t g, maj; float w; uint32_t np;
    fread(&g, 1, 1, f); fread(&maj, 1, 1, f); fread(&w, 4, 1, f); fread(&np, 4, 1, f);
    std::vector<float> raw(np * 3); fread(raw.data(), 4, np * 3, f);
    if (np < 2) continue;
    std::vector<vec3> P(np); for (uint32_t k = 0; k < np; k++) P[k] = {raw[k * 3], 0, -raw[k * 3 + 1]};
    Road rd; rd.gravel = g; rd.major = maj;
    rd.width = clampf(w, g ? 4.5f : (maj ? 7.5f : 5.5f), 12.f);  // generous minimum widths for a 1.8 m car
    rd.p.push_back(P[0]);
    for (uint32_t k = 0; k + 1 < np; k++) {  // Catmull-Rom resample to ~4 m
      vec3 p0 = P[k > 0 ? k - 1 : 0], p1 = P[k], p2 = P[k + 1], p3 = P[k + 2 < np ? k + 2 : np - 1];
      int m = std::max(1, (int)ceilf(length(p2 - p1) / 4.f));
      for (int j = 1; j <= m; j++) rd.p.push_back(j == m ? p2 : catmull(p0, p1, p2, p3, (float)j / m));
    }
    float acc = 0; rd.d.push_back(0);
    for (size_t k = 1; k < rd.p.size(); k++) { acc += length(vec3{rd.p[k].x - rd.p[k - 1].x, 0, rd.p[k].z - rd.p[k - 1].z}); rd.d.push_back(acc); }
    rd.len = acc;
    for (auto& q : rd.p) q.y = std::max(heightAt(q.x, q.z), 0.6f);  // raw terrain height, never below sea
    rd.n0 = node(P.front()); rd.n1 = node(P.back());
    int rid = roads.size(); nodeRoads[rd.n0].push_back(rid); if (rd.n1 != rd.n0) nodeRoads[rd.n1].push_back(rid);
    roads.push_back(std::move(rd));
  }
  fclose(f);
  double TR = emscripten_get_now(); printf("  roads: parse+resample %.0f ms\n", TR - TR0); 
  // smooth each profile (Gaussian, sigma 12 m), then pin both ends to a shared junction height
  const float SIG = 12.f;
  for (auto& r : roads) {
    std::vector<float> y(r.p.size());
    for (size_t i = 0; i < r.p.size(); i++) {
      float sw = 0, sy = 0;
      for (size_t j = i; j < r.p.size() && r.d[j] - r.d[i] < 3 * SIG; j++) { float u = (r.d[j] - r.d[i]) / SIG, wgt = expf(-0.5f * u * u); sw += wgt; sy += wgt * r.p[j].y; }
      for (size_t j = i; j-- > 0 && r.d[i] - r.d[j] < 3 * SIG;) { float u = (r.d[i] - r.d[j]) / SIG, wgt = expf(-0.5f * u * u); sw += wgt; sy += wgt * r.p[j].y; }
      y[i] = sy / sw;
    }
    for (size_t i = 0; i < r.p.size(); i++) r.p[i].y = y[i];
  }
  std::vector<float> nh(nodeRoads.size(), 0), nc(nodeRoads.size(), 0);
  for (auto& r : roads) { nh[r.n0] += r.p.front().y; nc[r.n0]++; nh[r.n1] += r.p.back().y; nc[r.n1]++; }
  for (auto& r : roads) {
    float d0 = nh[r.n0] / nc[r.n0] - r.p.front().y, d1 = nh[r.n1] / nc[r.n1] - r.p.back().y;
    for (size_t i = 0; i < r.p.size(); i++) r.p[i].y += lerpf(d0, d1, r.len > 0 ? r.d[i] / r.len : 0);
  }
  printf("  roads: smoothing %.0f ms\n", emscripten_get_now() - TR); TR = emscripten_get_now();
  buildRoadIndex();
  printf("  roads: index %.0f ms\n", emscripten_get_now() - TR); TR = emscripten_get_now();
  // Roads that cross or overlap without sharing an end node: agree on one height there, hold junction ends,
  // then relax the rest of each profile (Laplacian smoothing with those points fixed) so the change ramps in.
  // Which points overlap another road (or a far-away stretch of their own) never changes: find those pairs once.
  struct Pair { int oi, seg; float t; };
  std::vector<std::vector<std::vector<Pair>>> pairs(roads.size());
  for (size_t ri = 0; ri < roads.size(); ri++) {
    const Road& r = roads[ri]; float hw = r.width * 0.5f; size_t np = r.p.size(); pairs[ri].resize(np);
    for (size_t i = 0; i < np; i++) {
      const vec3& P = r.p[i]; int gx = (int)floorf(P.x / GCELL), gz = (int)floorf(-P.z / GCELL);
      if (gx < 0 || gz < 0 || gx >= GX || gz >= GZ) continue;
      int c = gz * GX + gx, lastRoad = -1;
      for (int k = gOff[c]; k < gOff[c + 1]; k++) {
        int oi = gSeg[k].first; const Road& o = roads[oi];
        if (oi == (int)ri && fabsf(r.d[gSeg[k].second] - r.d[i]) < std::max(15.f, 3.f * r.width)) continue;  // same stretch of road
        const vec3 &a = o.p[gSeg[k].second], &b = o.p[gSeg[k].second + 1];
        float ex = b.x - a.x, ez = b.z - a.z, L2 = std::max(ex * ex + ez * ez, 1e-6f), t = clampf(((P.x - a.x) * ex + (P.z - a.z) * ez) / L2, 0, 1);
        float px = a.x + ex * t - P.x, pz = a.z + ez * t - P.z;
        if (sqrtf(px * px + pz * pz) < std::min(hw, o.width * 0.5f) + 0.5f && (oi != lastRoad || oi == (int)ri)) { pairs[ri][i].push_back({oi, gSeg[k].second, t}); lastRoad = oi; }
      }
    }
  }
  printf("  roads: crossing pairs %.0f ms\n", emscripten_get_now() - TR); TR = emscripten_get_now();
  for (int pass = 0; pass < 5; pass++) {
    std::vector<std::vector<float>> tgt(roads.size()); std::vector<std::vector<uint8_t>> fixd(roads.size());
    for (size_t ri = 0; ri < roads.size(); ri++) {
      const Road& r = roads[ri]; size_t np = r.p.size();
      tgt[ri].assign(np, 0); fixd[ri].assign(np, 0);
      for (size_t i = 0; i < np; i++) {
        float sum = r.p[i].y; const auto& pl = pairs[ri][i];
        for (const Pair& q : pl) { const Road& o = roads[q.oi]; sum += lerpf(o.p[q.seg].y, o.p[q.seg + 1].y, q.t); }
        if (!pl.empty()) { tgt[ri][i] = sum / (pl.size() + 1); fixd[ri][i] = 1; } else tgt[ri][i] = r.p[i].y;
      }
    }
    // junction ends: average of every incident road's (crossing-aware) end height
    std::fill(nh.begin(), nh.end(), 0.f); std::fill(nc.begin(), nc.end(), 0.f);
    for (size_t ri = 0; ri < roads.size(); ri++) { auto& r = roads[ri]; nh[r.n0] += tgt[ri].front(); nc[r.n0]++; nh[r.n1] += tgt[ri].back(); nc[r.n1]++; }
    for (size_t ri = 0; ri < roads.size(); ri++) {
      auto& r = roads[ri]; size_t np = r.p.size();
      tgt[ri][0] = nh[r.n0] / nc[r.n0]; fixd[ri][0] = 1; tgt[ri][np - 1] = nh[r.n1] / nc[r.n1]; fixd[ri][np - 1] = 1;
    }
    std::vector<float> A, Bv; std::vector<int> fx;
    for (size_t ri = 0; ri < roads.size(); ri++) {  // Jacobi relaxation, double-buffered; fixed points re-pinned each sweep
      Road& r = roads[ri]; size_t np = r.p.size();
      A.resize(np); Bv.resize(np); fx.clear();
      for (size_t i = 0; i < np; i++) { A[i] = fixd[ri][i] ? tgt[ri][i] : r.p[i].y; if (fixd[ri][i]) fx.push_back(i); }
      if (np > 2)
        for (int it = 0; it < 40; it++) {
          float* a = A.data(); float* b = Bv.data();
          b[0] = a[0]; b[np - 1] = a[np - 1];
          for (size_t i = 1; i + 1 < np; i++) b[i] = 0.5f * a[i] + 0.25f * (a[i - 1] + a[i + 1]);
          for (int fi : fx) b[fi] = a[fi];
          A.swap(Bv);
        }
      for (size_t i = 0; i < np; i++) r.p[i].y = A[i];
    }
  }
  printf("  roads: crossing reconciliation %.0f ms\n", emscripten_get_now() - TR); TR = emscripten_get_now();
  // Final pass: limit grades to 30 % (ends stay put).
  for (auto& r : roads) {
    size_t np = r.p.size(); if (np < 3) continue; std::vector<float> y(np);
    (void)y;
    for (int it = 0; it < 30; it++) {
      bool changed = false;
      for (size_t i = 0; i + 1 < np; i++) {
        float dd = std::max(r.d[i + 1] - r.d[i], 0.1f), dy = r.p[i + 1].y - r.p[i].y, lim = 0.30f * dd;
        if (fabsf(dy) <= lim) continue;
        float ex = (fabsf(dy) - lim) * (dy > 0 ? 1.f : -1.f); changed = true;
        bool f0 = i == 0, f1 = i + 1 == np - 1;
        if (f0 && f1) continue;
        if (f0) r.p[i + 1].y -= ex; else if (f1) r.p[i].y += ex; else { r.p[i].y += ex * 0.5f; r.p[i + 1].y -= ex * 0.5f; }
      }
      if (!changed) break;
    }
  }
  // cut and fill: pull the terrain within 14 m of a road edge onto the road profile (embankments and cuttings)
  const float R = 14.f;
  std::vector<uint8_t> bestE((size_t)MW * MH, 255); std::vector<int16_t> tgt((size_t)MW * MH, 0);
  for (int ri = 0; ri < (int)roads.size(); ri++) {
    const Road& r = roads[ri]; float hw = r.width * 0.5f, m = hw + R;
    Chunk* lastC = nullptr;
    for (size_t i = 0; i + 1 < r.p.size(); i++) {
      const vec3 &a = r.p[i], &b = r.p[i + 1]; float ex = b.x - a.x, ez = b.z - a.z, L2 = std::max(ex * ex + ez * ez, 1e-6f);
      int c0 = std::max(0, (int)floorf(colOf(std::min(a.x, b.x) - m))), c1 = std::min(MW - 1, (int)ceilf(colOf(std::max(a.x, b.x) + m)));
      int r0 = std::max(0, (int)floorf(rowOf(std::min(a.z, b.z) - m))), r1 = std::min(MH - 1, (int)ceilf(rowOf(std::max(a.z, b.z) + m)));
      for (int rr = r0; rr <= r1; rr++)
        for (int cc = c0; cc <= c1; cc++) {
          float x = xOf(cc), z = zOf(rr), t = clampf(((x - a.x) * ex + (z - a.z) * ez) / L2, 0, 1);
          float px = a.x + ex * t - x, pz = a.z + ez * t - z, d2 = px * px + pz * pz;
          if (d2 > m * m) continue;  // cheap reject before the square root
          float e = std::max(0.f, sqrtf(d2) - hw);
          size_t idx = (size_t)rr * MW + cc; uint8_t q = (uint8_t)std::min(254.f, e * 4.f + 0.5f);
          if (q < bestE[idx]) { bestE[idx] = q; tgt[idx] = (int16_t)lroundf(lerpf(a.y, b.y, t) * 20.f); }
        }
      Chunk* c = chunkAt((a.x + b.x) / 2, (a.z + b.z) / 2);
      if (c) { c->segs.push_back(ri); c->segs.push_back(i); if (c != lastC && (c->roads.empty() || c->roads.back() != ri)) c->roads.push_back(ri); lastC = c; }
    }
  }
  printf("  roads: grade limit + carve scan %.0f ms\n", emscripten_get_now() - TR); TR = emscripten_get_now();
  size_t carved = 0;
  for (size_t idx = 0; idx < bestE.size(); idx++) {
    if (bestE[idx] == 255) continue;
    float e = bestE[idx] / 4.f, k = clampf((e - 1.5f) / (R - 1.5f), 0, 1); k = k * k * (3 - 2 * k);
    hgt[idx] = lerpf(tgt[idx] / 20.f - 0.3f, hgt[idx], k); carved++;
  }
  printf("roads %zu (%zu segments), junction nodes %zu, terrain cells shaped %zu\n", roads.size(), gSeg.size(), nodeRoads.size(), carved);
}

// Road ribbons with a crowned surface plus soft verges, built per chunk when it comes into detail range.
static void buildRoadMesh(Chunk& ch) {
  std::vector<float> rv, vv;
  auto vx = [](std::vector<float>& o, vec3 q, float u, float v, float t) { float a[6] = {q.x, q.y, q.z, u, v, t}; o.insert(o.end(), a, a + 6); };
  for (size_t k = 0; k + 1 < ch.segs.size(); k += 2) {
    const Road& r = roads[ch.segs[k]]; int i = ch.segs[k + 1], n = r.p.size();
    float hw = r.width * 0.5f, cr = r.gravel ? 0.10f : 0.06f, type = r.gravel ? 1.f : (r.major ? 2.f : 0.f);
    vec3 L[2], M[2], Rr[2], VL[2], VR[2]; float V[2];
    for (int s = 0; s < 2; s++) {
      int j = i + s, a = std::max(j - 1, 0), b = std::min(j + 1, n - 1);
      vec3 C = r.p[j]; vec3 d = normalize(vec3{r.p[b].x - r.p[a].x, 0, r.p[b].z - r.p[a].z}), rt{-d.z, 0, d.x};
      C.y += 0.05f;
      L[s] = C - rt * hw; Rr[s] = C + rt * hw; M[s] = C + vec3{0, cr, 0};
      VL[s] = C - rt * (hw + VERGE); VL[s].y = heightAt(VL[s].x, VL[s].z) + 0.03f;
      VR[s] = C + rt * (hw + VERGE); VR[s].y = heightAt(VR[s].x, VR[s].z) + 0.03f;
      V[s] = r.d[j];
    }
    vx(rv, L[0], -1, V[0], type); vx(rv, M[0], 0, V[0], type); vx(rv, M[1], 0, V[1], type);
    vx(rv, L[0], -1, V[0], type); vx(rv, M[1], 0, V[1], type); vx(rv, L[1], -1, V[1], type);
    vx(rv, M[0], 0, V[0], type); vx(rv, Rr[0], 1, V[0], type); vx(rv, Rr[1], 1, V[1], type);
    vx(rv, M[0], 0, V[0], type); vx(rv, Rr[1], 1, V[1], type); vx(rv, M[1], 0, V[1], type);
    float vt = 3.f + r.gravel;  // 3 = asphalt verge, 4 = gravel verge
    vx(vv, VL[0], 2, V[0], vt); vx(vv, L[0], 1, V[0], vt); vx(vv, L[1], 1, V[1], vt);
    vx(vv, VL[0], 2, V[0], vt); vx(vv, L[1], 1, V[1], vt); vx(vv, VL[1], 2, V[1], vt);
    vx(vv, Rr[0], 1, V[0], vt); vx(vv, VR[0], 2, V[0], vt); vx(vv, VR[1], 2, V[1], vt);
    vx(vv, Rr[0], 1, V[0], vt); vx(vv, VR[1], 2, V[1], vt); vx(vv, Rr[1], 1, V[1], vt);
  }
  if (rv.empty()) return;
  ch.rN = rv.size() / 6; ch.vN = vv.size() / 6; rv.insert(rv.end(), vv.begin(), vv.end());
  glGenVertexArrays(1, &ch.rvao); glBindVertexArray(ch.rvao); glGenBuffers(1, &ch.rvbo); glBindBuffer(GL_ARRAY_BUFFER, ch.rvbo);
  glBufferData(GL_ARRAY_BUFFER, rv.size() * 4, rv.data(), GL_STATIC_DRAW);
  glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 24, 0);
  glEnableVertexAttribArray(1); glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 24, (void*)12);
  glEnableVertexAttribArray(2); glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, 24, (void*)20);
}

static void setDetail(Chunk& ch, int level) {  // 0 none, 1 full, 2 sparse
  if (ch.detail == level) return;
  if (ch.rvao) { glDeleteVertexArrays(1, &ch.rvao); glDeleteBuffers(1, &ch.rvbo); ch.rvao = 0; }
  for (int s = 0; s < T_NUM; s++) if (ch.tvao[s]) { glDeleteVertexArrays(1, &ch.tvao[s]); glDeleteBuffers(1, &ch.tvbo[s]); ch.tvao[s] = 0; ch.tN[s] = 0; }
  freeMesh(ch.bm);
  ch.detail = level; if (!level) return;
  ch.rN = ch.vN = 0;
  if (!ch.segs.empty()) buildRoadMesh(ch);
  std::vector<float> inst[T_NUM]; float o[6]; int sp;
  for (int j = 0; j < CH; j++)
    for (int i = 0; i < CH; i++)
      if (treeAt(ch.cx * CH + i, ch.cz * CH + j, level == 2, o, sp)) inst[sp].insert(inst[sp].end(), o, o + 6);
  for (int s = 0; s < T_NUM; s++) {
    if (inst[s].empty()) continue;
    Mesh& base = level == 1 ? treeMesh[s] : treeFar[s];
    glGenVertexArrays(1, &ch.tvao[s]); glBindVertexArray(ch.tvao[s]);
    glBindBuffer(GL_ARRAY_BUFFER, base.vbo); litLayout();
    glGenBuffers(1, &ch.tvbo[s]); glBindBuffer(GL_ARRAY_BUFFER, ch.tvbo[s]); glBufferData(GL_ARRAY_BUFFER, inst[s].size() * 4, inst[s].data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(3); glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, 24, 0); glVertexAttribDivisor(3, 1);
    glEnableVertexAttribArray(4); glVertexAttribPointer(4, 2, GL_FLOAT, GL_FALSE, 24, (void*)16); glVertexAttribDivisor(4, 1);
    ch.tN[s] = inst[s].size() / 6;
  }
  glBindVertexArray(0);
  if (!ch.blds.empty()) buildBuildingMesh(ch);
}

void buildFarTiles() {
  const int FS = 8, FT = 1024;  // 80 m spacing, 10.24 km tiles
  for (int ty = 0; ty * FT < MH - 1; ty++)
    for (int tx = 0; tx * FT < MW - 1; tx++) {
      int c0 = tx * FT, r0 = ty * FT, c1 = std::min(c0 + FT, MW - 1), r1 = std::min(r0 + FT, MH - 1);
      int nx = (c1 - c0 + FS - 1) / FS, ny = (r1 - r0 + FS - 1) / FS;
      std::vector<float> v; std::vector<uint32_t> idx; float mnh = 1e9f, mxh = -1e9f; bool land = false;
      for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++) {
          int c = std::min(c0 + i * FS, c1), r = std::min(r0 + j * FS, r1); float h = Hc(c, r);
          float dx = (Hc(c + FS, r) - Hc(c - FS, r)) / (2 * FS * RES), dz = (Hc(c, r + FS) - Hc(c, r - FS)) / (2 * FS * RES);
          vec3 nn = normalize({-dx, 1, -dz}); mnh = std::min(mnh, h); mxh = std::max(mxh, h); land = land || h > 0.2f;
          push(v, {xOf(c), h, zOf(r)}, nn, classColor(Sc(c, r), h, nn.y, hash2(c * 7, r * 13)));
        }
      if (!land) continue;
      for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++) {
          uint32_t a = j * (nx + 1) + i; uint32_t t[6] = {a, a + nx + 1, a + 1, a + 1, a + nx + 1, a + nx + 2}; idx.insert(idx.end(), t, t + 6);
        }
      FarTile ft; ft.mn = {xOf(c0), mnh, zOf(r0)}; ft.mx = {xOf(c1), mxh, zOf(r1)}; ft.nIdx = idx.size();
      glGenVertexArrays(1, &ft.vao); glBindVertexArray(ft.vao);
      glGenBuffers(1, &ft.vbo); glBindBuffer(GL_ARRAY_BUFFER, ft.vbo); glBufferData(GL_ARRAY_BUFFER, v.size() * 4, v.data(), GL_STATIC_DRAW); litLayout();
      glGenBuffers(1, &ft.ibo); glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ft.ibo); glBufferData(GL_ELEMENT_ARRAY_BUFFER, idx.size() * 4, idx.data(), GL_STATIC_DRAW);
      glBindVertexArray(0); farTiles.push_back(ft);
    }
  printf("far terrain: %zu tiles\n", farTiles.size());
}

static float stepFor(float d) {
  float k = lodScale;
  return d < 330 * k ? 0.5f : d < 900 * k ? 1.f : d < 2000 * k ? 2.f : d < 4500 * k ? 4.f : d < 9000 * k ? 8.f : 16.f;
}
int updateLod(const std::vector<vec3>& cams, bool all) {  // detail follows the nearest of the players' cameras
  std::vector<std::pair<float, Chunk*>> todo;
  for (auto& c : chunks) {
    if (!c.land) continue;
    float x0 = xOf(c.cx * CH), x1 = xOf((c.cx + 1) * CH), z0 = zOf(c.cz * CH), z1 = zOf((c.cz + 1) * CH);
    c.dmin = 1e9f;
    for (const vec3& cam : cams) {
      float dx = std::max({x0 - cam.x, 0.f, cam.x - x1}), dz = std::max({z0 - cam.z, 0.f, cam.z - z1});
      float dy = std::max({c.minH - cam.y, 0.f, cam.y - c.maxH});
      c.dmin = std::min(c.dmin, sqrtf(dx * dx + dz * dz + dy * dy));
    }
    if (c.dmin > 3300.f) {  // only the far tiles draw this far out
      if (c.vao) { glDeleteVertexArrays(1, &c.vao); glDeleteBuffers(1, &c.vbo); glDeleteBuffers(1, &c.ibo); c.vao = c.vbo = c.ibo = 0; c.lod = -1; }
      setDetail(c, 0); continue;
    }
    float s = stepFor(c.dmin); if (s != c.lod) todo.push_back({c.dmin, &c});
    setDetail(c, s <= 1.f ? 1 : s <= 2.f ? 2 : 0);
  }
  std::sort(todo.begin(), todo.end(), [](auto& a, auto& b) { return a.first < b.first; });
  int budget = all ? 1 << 30 : 5, built = 0;
  for (auto& t : todo) { if (budget-- <= 0) break; buildTerrain(*t.second, stepFor(t.first)); built++; }
  return built;
}

// ------------------------------------------------------------ loading
static void loadSpawns(const char* path, std::vector<Spawn>& out) {
  FILE* f = fopen(path, "r"); char nm[128]; Spawn s;
  while (f && fscanf(f, "%f %f %f %127s", &s.x, &s.n, &s.hd, nm) == 4) { s.name = nm; out.push_back(s); }
  if (f) fclose(f);
}
static void loadText() {
  loadSpawns("/assets/spawns.txt", spawns); loadSpawns("/assets/boats.txt", boatSpawns); loadSpawns("/assets/helipads.txt", heliSpawns);
  FILE* f;
  f = fopen("/assets/stages.txt", "r"); char tag[16]; int k, ncp; float lat, lon;
  while (f) {
    Stage st; if (fscanf(f, "%15s %d %f %f %f %f %d %f", tag, &k, &st.len, &st.gravel, &lat, &lon, &ncp, &st.hd) != 8) break;
    for (int i = 0; i < ncp; i++) { float x, n; fscanf(f, "%f %f", &x, &n); st.cps.push_back({x, groundAt(x, -n), -n}); }
    stages.push_back(st);
  }
  if (f) fclose(f);
}
void loadWorld() {
  double T0 = emscripten_get_now();
  if (FILE* f = fopen("/assets/meta.json", "r")) {
    char b[256] = {0}; fread(b, 1, 255, f); fclose(f);
    if (char* p = strstr(b, "\"hmax\":")) HMAX = atof(p + 7);
    if (char* p = strstr(b, "\"res\":")) RES = atof(p + 6);
  }
  int w, h, c;
  uint16_t* hp = stbi_load_16("/assets/height.png", &w, &h, &c, 1);
  MW = w; MH = h; hgt.resize((size_t)w * h);
  for (size_t i = 0; i < hgt.size(); i++) hgt[i] = hp[i] / 65535.f * HMAX;
  stbi_image_free(hp);
  uint8_t* sp = stbi_load("/assets/surface.png", &w, &h, &c, 1);
  surf.assign(sp, sp + (size_t)w * h); stbi_image_free(sp);
  for (size_t i = 0; i < hgt.size(); i++) { if (surf[i] == 0 && hgt[i] < 0.6f) hgt[i] = -4.f; else if (hgt[i] < 0.15f) hgt[i] = 0.15f; }
  NCX = (MW - 1 + CH - 1) / CH; NCZ = (MH - 1 + CH - 1) / CH; chunks.resize(NCX * NCZ);
  for (int cz = 0; cz < NCZ; cz++) for (int cx = 0; cx < NCX; cx++) { chunks[cz * NCX + cx].cx = cx; chunks[cz * NCX + cx].cz = cz; }
  printf("load: heightmap %.0f ms\n", emscripten_get_now() - T0); T0 = emscripten_get_now();
  loadRoads();  // shapes the terrain, so it runs before chunk bounds are measured
  printf("load: roads %.0f ms\n", emscripten_get_now() - T0); T0 = emscripten_get_now();
  for (int cz = 0; cz < NCZ; cz++)
    for (int cx = 0; cx < NCX; cx++) {
      Chunk& ch = chunks[cz * NCX + cx];
      for (int j = 0; j <= CH; j++) for (int i = 0; i <= CH; i++) { float v = Hc(cx * CH + i, cz * CH + j); ch.minH = std::min(ch.minH, v); ch.maxH = std::max(ch.maxH, v); }
      ch.land = ch.maxH > 0.2f;
    }
  printf("load: chunk bounds %.0f ms\n", emscripten_get_now() - T0); T0 = emscripten_get_now();
  loadBuildings(); loadText();
  printf("load: buildings %.0f ms\n", emscripten_get_now() - T0);
  printf("buildings %zu (dropped %d that sat on roads)\n", bStart.size(), droppedBld);
}

