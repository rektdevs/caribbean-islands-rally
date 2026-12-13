// Procedural models: rally car, wheels, cockpit, traffic vehicles, trees, gates.
// Model space for vehicles: x = right, y = up (0 = ground), -z = forward.
#include "game.h"
#include <functional>

Mesh boatHull, boatProp, heliBody, heliRotor, heliTail, padMesh, wheelPlain, carBody, carGlass, carDetail, carInterior, carSteering, wheelMesh, caliperMesh, gateMesh, finishMesh;
VehType vtypes[5];

// Loft: connect closed rings (built from mirrored half-profiles) with smooth normals and per-face colours.
using ColFn = std::function<vec3(int seg, int edge)>;
static std::vector<vec3> ring(const std::vector<std::pair<float, float>>& half, float z) {
  std::vector<vec3> r; int k = half.size();
  for (int i = 0; i < k; i++) r.push_back({half[i].first, half[i].second, z});
  for (int i = k - 2; i >= 1; i--) r.push_back({-half[i].first, half[i].second, z});
  return r;
}
static void loft(std::vector<float>& v, const std::vector<std::vector<vec3>>& R, int k, ColFn col, bool capF, bool capB, vec3 capCol) {
  int nr = R.size(), per = R[0].size();
  std::vector<vec3> ctr(nr);
  for (int i = 0; i < nr; i++) { vec3 s{0, 0, 0}; for (auto& p : R[i]) s = s + p; ctr[i] = s * (1.f / per); }
  std::vector<std::vector<vec3>> N(nr, std::vector<vec3>(per, vec3{0, 0, 0}));
  auto fnorm = [&](int i, int j) {
    vec3 a = R[i][j], b = R[i][(j + 1) % per], c = R[i + 1][(j + 1) % per], d = R[i + 1][j];
    vec3 fn = cross(b - a, d - a); if (length(fn) < 1e-7f) fn = cross(c - b, a - b);
    fn = normalize(fn); vec3 m = (a + b + c + d) * 0.25f, cc = (ctr[i] + ctr[i + 1]) * 0.5f;
    if (dot(fn, m - cc) < 0) fn = -fn; return fn;
  };
  for (int i = 0; i + 1 < nr; i++)
    for (int j = 0; j < per; j++) {
      vec3 fn = fnorm(i, j);
      N[i][j] = N[i][j] + fn; N[i][(j + 1) % per] = N[i][(j + 1) % per] + fn; N[i + 1][j] = N[i + 1][j] + fn; N[i + 1][(j + 1) % per] = N[i + 1][(j + 1) % per] + fn;
    }
  for (int i = 0; i + 1 < nr; i++)
    for (int j = 0; j < per; j++) {
      int j1 = (j + 1) % per, e = j < k - 1 ? j : per - 1 - j;
      vec3 c = col(i, e);
      auto P = [&](int a, int b) { push(v, R[a][b], normalize(N[a][b]), c); };
      P(i, j); P(i, j1); P(i + 1, j1); P(i, j); P(i + 1, j1); P(i + 1, j);
    }
  auto cap = [&](int i, vec3 n) { for (int j = 0; j < per; j++) { push(v, ctr[i], n, capCol); push(v, R[i][j], n, capCol); push(v, R[i][(j + 1) % per], n, capCol); } };
  if (capF) cap(0, normalize(ctr[0] - ctr[1]));
  if (capB) cap(nr - 1, normalize(ctr[nr - 1] - ctr[nr - 2]));
}
// Lathe around the X axis: profile of (x, radius).
static void lathe(std::vector<float>& v, const std::vector<std::pair<float, float>>& pr, int seg, std::function<vec3(int, int)> col, float xc) {
  for (int s = 0; s < seg; s++) {
    float a0 = s * 6.2831853f / seg, a1 = (s + 1) * 6.2831853f / seg;
    for (size_t e = 0; e + 1 < pr.size(); e++) {
      auto P = [&](int k, float a) { return vec3{pr[k].first, pr[k].second * cosf(a), pr[k].second * sinf(a)}; };
      vec3 p0 = P(e, a0), p1 = P(e, a1), p2 = P(e + 1, a1), p3 = P(e + 1, a0);
      vec3 fn = normalize(cross(p1 - p0, p3 - p0)); vec3 m = (p0 + p1 + p2 + p3) * 0.25f;
      if (fabsf(fn.x) > 0.7f) { if ((fn.x > 0) != (m.x > xc)) fn = -fn; }
      else if (dot(fn, vec3{0, m.y, m.z}) < 0) fn = -fn;
      vec3 c = col(s, e);
      push(v, p0, fn, c); push(v, p1, fn, c); push(v, p2, fn, c); push(v, p0, fn, c); push(v, p2, fn, c); push(v, p3, fn, c);
    }
  }
}
static void arch(std::vector<float>& v, vec3 c, float r, float w, float side, vec3 col) {  // wheel-arch flare
  const int SEG = 10;
  for (int i = 0; i < SEG; i++) {
    float a0 = 3.14159f * i / SEG, a1 = 3.14159f * (i + 1) / SEG;
    vec3 d0{0, sinf(a0), -cosf(a0)}, d1{0, sinf(a1), -cosf(a1)};
    vec3 o{side * w, 0, 0};
    vec3 p00 = c + d0 * r, p01 = c + d1 * r, p10 = c + d0 * (r + 0.07f) + o, p11 = c + d1 * (r + 0.07f) + o;
    push(v, p00, d0, col); push(v, p01, d1, col); push(v, p11, d1, col); push(v, p00, d0, col); push(v, p11, d1, col); push(v, p10, d0, col);
    vec3 q00 = c + d0 * r + o, q01 = c + d1 * r + o;
    vec3 sn{side, 0, 0};
    push(v, q00, sn, col); push(v, q01, sn, col); push(v, p11, sn, col); push(v, q00, sn, col); push(v, p11, sn, col); push(v, p10, sn, col);
  }
}

// ------------------------------------------------------------ rally car
static void buildRallyCar() {
  std::vector<float> v;
  const vec3 dark{0.06f, 0.06f, 0.07f};
  // lower body: (z, halfWidth, bottom, top)
  float sec[][4] = {{-2.06f, 0.70f, 0.30f, 0.55f}, {-2.00f, 0.84f, 0.25f, 0.66f}, {-1.80f, 0.89f, 0.24f, 0.76f}, {-1.30f, 0.91f, 0.25f, 0.86f},
                    {-0.60f, 0.91f, 0.27f, 0.93f}, {0.20f, 0.90f, 0.28f, 0.96f}, {1.00f, 0.91f, 0.28f, 0.97f}, {1.60f, 0.91f, 0.27f, 0.96f},
                    {1.90f, 0.88f, 0.28f, 0.93f}, {2.03f, 0.78f, 0.34f, 0.86f}};
  std::vector<std::vector<vec3>> R;
  for (auto& s : sec) {
    float w = s[1], b = s[2], t = s[3];
    R.push_back(ring({{0, t}, {w * 0.80f, t - 0.01f}, {w * 0.97f, t - 0.06f}, {w, t - 0.16f}, {w, b + 0.12f}, {w * 0.96f, b + 0.03f}, {w * 0.85f, b}, {0, b}}, s[0]));
  }
  loft(v, R, 8, [&](int, int e) { return e >= 5 ? dark : PAINT; }, true, true, PAINT);
  // flares over the wheels
  for (int i = 0; i < 4; i++) { float x = i % 2 ? 0.86f : -0.86f, z = i < 2 ? -1.32f : 1.22f; arch(v, {x, 0.34f, z}, 0.40f, 0.09f, x > 0 ? 1.f : -1.f, dark); }
  carBody = upload(v); v.clear();

  // greenhouse: (z, wBottom, bottom, wTop, top)
  float gs[][5] = {{-0.62f, 0.86f, 0.93f, 0.80f, 0.94f}, {-0.05f, 0.84f, 0.95f, 0.70f, 1.40f}, {0.30f, 0.83f, 0.96f, 0.70f, 1.45f}, {0.62f, 0.83f, 0.97f, 0.70f, 1.45f},
                   {0.70f, 0.83f, 0.97f, 0.70f, 1.45f}, {1.35f, 0.83f, 0.96f, 0.71f, 1.43f}, {1.80f, 0.85f, 0.93f, 0.78f, 1.00f}};
  R.clear();
  for (auto& s : gs) {
    float wb = s[1], b = s[2], wt = s[3], t = s[4];
    R.push_back(ring({{0, t}, {wt * 0.75f, t}, {wt, t - 0.04f}, {wt + (wb - wt) * 0.12f, t - 0.08f}, {wb, b + 0.03f}, {wb, b}, {0, b}}, s[0]));
  }
  loft(v, R, 7, [&](int seg, int e) {
    if (e >= 4) return PAINT;
    bool glassSeg = seg == 0 || seg == 5;
    if (e == 3) return seg == 3 ? PAINT : GLASS;            // side windows, B-pillar
    if (glassSeg) return e == 2 && seg == 0 ? PAINT : GLASS;  // windscreen + A-pillar, rear window
    return PAINT;                                             // roof
  }, false, false, PAINT);
  carGlass = upload(v); v.clear();

  // details
  const vec3 yel{1.f, 0.88f, 0.35f}, lamp{0.98f, 0.97f, 0.88f}, red{0.80f, 0.06f, 0.05f}, white{0.95f, 0.95f, 0.95f}, grey{0.35f, 0.36f, 0.38f};
  addBox(v, {-0.66f, 0.27f, -2.10f}, {0.66f, 0.44f, -2.02f}, dark);                  // bumper intake
  addBox(v, {-0.80f, 0.22f, -2.12f}, {0.80f, 0.27f, -1.90f}, dark);                  // splitter
  addBox(v, {-0.78f, 0.58f, -2.0f}, {-0.42f, 0.68f, -1.93f}, lamp); addBox(v, {0.42f, 0.58f, -2.0f}, {0.78f, 0.68f, -1.93f}, lamp);
  for (float x : {-0.54f, -0.18f, 0.18f, 0.54f}) { addTube(v, {x, 0.78f, -1.96f}, {x, 0.78f, -2.08f}, 0.10f, 0.10f, 10, dark); addTube(v, {x, 0.78f, -2.081f}, {x, 0.78f, -2.09f}, 0.085f, 0.085f, 10, yel); }
  addBox(v, {-0.70f, 0.73f, -1.97f}, {0.70f, 0.75f, -1.90f}, dark);                  // light-pod bar
  addBox(v, {-0.82f, 0.74f, 1.98f}, {-0.50f, 0.86f, 2.05f}, red); addBox(v, {0.50f, 0.74f, 1.98f}, {0.82f, 0.86f, 2.05f}, red);
  addBox(v, {-0.22f, 0.44f, 2.02f}, {0.22f, 0.56f, 2.06f}, white); addBox(v, {-0.22f, 0.36f, -2.11f}, {0.22f, 0.46f, -2.08f}, white);  // plates
  addBox(v, {-0.88f, 1.17f, 1.70f}, {0.88f, 1.21f, 2.18f}, dark);                    // rear wing
  addBox(v, {-0.90f, 1.05f, 1.68f}, {-0.86f, 1.26f, 2.20f}, PAINT); addBox(v, {0.86f, 1.05f, 1.68f}, {0.90f, 1.26f, 2.20f}, PAINT);
  addTube(v, {-0.5f, 0.98f, 1.85f}, {-0.5f, 1.17f, 1.95f}, 0.03f, 0.03f, 6, dark); addTube(v, {0.5f, 0.98f, 1.85f}, {0.5f, 1.17f, 1.95f}, 0.03f, 0.03f, 6, dark);
  addBox(v, {-0.18f, 1.45f, -0.05f}, {0.18f, 1.52f, 0.40f}, PAINT); addBox(v, {-0.15f, 1.46f, -0.06f}, {0.15f, 1.50f, -0.04f}, dark);  // roof scoop
  addBox(v, {-1.02f, 0.98f, -0.55f}, {-0.86f, 1.10f, -0.40f}, PAINT); addBox(v, {0.86f, 0.98f, -0.55f}, {1.02f, 1.10f, -0.40f}, PAINT);  // mirrors
  addTube(v, {0.45f, 0.30f, 1.95f}, {0.45f, 0.30f, 2.12f}, 0.05f, 0.055f, 8, grey);   // exhaust
  for (int i = 0; i < 4; i++) { float x = i % 2 ? 0.80f : -0.80f, z = (i < 2 ? -1.32f : 1.22f) + 0.48f; addBox(v, {x - 0.16f, 0.06f, z}, {x + 0.16f, 0.42f, z + 0.02f}, i < 2 ? dark : red); }
  addTube(v, {0.4f, 1.45f, 1.0f}, {0.42f, 1.95f, 1.1f}, 0.006f, 0.004f, 4, dark);    // antenna
  addBox(v, {-0.75f, 0.14f, -1.9f}, {0.75f, 0.24f, -0.9f}, grey);                    // sump guard
  carDetail = upload(v); v.clear();

  // cockpit (right-hand drive)
  const vec3 dash{0.10f, 0.10f, 0.11f}, cage{0.75f, 0.76f, 0.78f}, seat{0.08f, 0.08f, 0.09f}, seatSide{0.65f, 0.08f, 0.08f};
  addBox(v, {-0.82f, 0.84f, -0.62f}, {0.82f, 0.98f, -0.30f}, dash);
  addBox(v, {0.16f, 0.97f, -0.44f}, {0.56f, 1.07f, -0.30f}, dash);
  addBox(v, {0.20f, 1.0f, -0.305f}, {0.52f, 1.06f, -0.30f}, {0.15f, 0.35f, 0.55f});   // gauges
  addBox(v, {-0.12f, 0.35f, -0.35f}, {0.12f, 0.85f, 0.40f}, dash);                    // console
  addTube(v, {0.0f, 0.85f, 0.10f}, {0.02f, 1.02f, 0.05f}, 0.012f, 0.012f, 6, cage);   // gear lever
  addTube(v, {0.10f, 0.80f, 0.35f}, {0.12f, 1.02f, 0.18f}, 0.012f, 0.012f, 6, cage);  // hydraulic handbrake
  addBox(v, {-0.73f, 1.40f, -0.05f}, {0.73f, 1.43f, 1.40f}, {0.20f, 0.20f, 0.21f});   // roof liner
  for (float x : {-0.78f, 0.78f}) { addTube(v, {x, 0.95f, -0.62f}, {x * 0.9f, 1.41f, -0.06f}, 0.05f, 0.04f, 6, dash); addTube(v, {x, 0.97f, 0.66f}, {x * 0.9f, 1.42f, 0.66f}, 0.05f, 0.05f, 6, dash); }
  addBox(v, {-0.75f, 1.37f, -0.10f}, {0.75f, 1.42f, -0.02f}, dash);                  // screen header
  for (float x : {-0.68f, 0.68f}) { addTube(v, {x, 0.30f, 0.62f}, {x, 1.36f, 0.62f}, 0.022f, 0.022f, 6, cage); addTube(v, {x, 0.85f, -0.55f}, {x * 0.93f, 1.36f, -0.02f}, 0.022f, 0.022f, 6, cage); addTube(v, {x, 0.5f, 0.62f}, {x, 0.7f, -0.5f}, 0.022f, 0.022f, 6, cage); }
  addTube(v, {-0.68f, 1.36f, 0.62f}, {0.68f, 1.36f, 0.62f}, 0.022f, 0.022f, 6, cage); addTube(v, {-0.68f, 0.35f, 0.62f}, {0.68f, 1.36f, 0.62f}, 0.02f, 0.02f, 6, cage);
  addTube(v, {-0.63f, 1.36f, -0.02f}, {0.63f, 1.36f, -0.02f}, 0.022f, 0.022f, 6, cage);
  for (float x : {-0.36f, 0.36f}) { addBox(v, {x - 0.25f, 0.30f, 0.05f}, {x + 0.25f, 0.48f, 0.55f}, seat); addBox(v, {x - 0.25f, 0.45f, 0.48f}, {x + 0.25f, 1.20f, 0.62f}, seat); addBox(v, {x - 0.27f, 0.45f, 0.2f}, {x - 0.22f, 0.95f, 0.6f}, seatSide); addBox(v, {x + 0.22f, 0.45f, 0.2f}, {x + 0.27f, 0.95f, 0.6f}, seatSide); }
  addBox(v, {-0.08f, 1.30f, -0.12f}, {0.08f, 1.35f, -0.08f}, dash);                  // mirror
  carInterior = upload(v); v.clear();
  const int SEG = 14;
  for (int i = 0; i < SEG; i++) { float a0 = 6.2831853f * i / SEG, a1 = 6.2831853f * (i + 1) / SEG; addTube(v, {0.18f * cosf(a0), 0.18f * sinf(a0), 0}, {0.18f * cosf(a1), 0.18f * sinf(a1), 0}, 0.022f, 0.022f, 6, dash, false); }
  for (float a : {0.f, 3.14159f, -1.5708f}) addTube(v, {0, 0, 0.01f}, {0.17f * cosf(a), 0.17f * sinf(a), 0}, 0.018f, 0.014f, 5, a < -1 ? vec3{0.7f, 0.1f, 0.1f} : dash);
  addTube(v, {0, 0, 0.03f}, {0, 0, -0.06f}, 0.04f, 0.035f, 8, dash);
  carSteering = upload(v); v.clear();

  // wheel: tyre + spoked rim + disc (axis X, outer face +x)
  lathe(v, {{-0.12f, 0.24f}, {-0.125f, 0.30f}, {-0.11f, 0.335f}, {0.f, 0.34f}, {0.11f, 0.335f}, {0.125f, 0.30f}, {0.12f, 0.24f}}, 20,
        [](int s, int e) { return (e == 2 || e == 3) && (s % 2) ? vec3{0.03f, 0.03f, 0.03f} : vec3{0.07f, 0.07f, 0.075f}; }, 0.f);
  const vec3 rim{0.86f, 0.72f, 0.36f};
  lathe(v, {{0.12f, 0.24f}, {0.115f, 0.225f}, {0.07f, 0.225f}}, 20, [&](int, int) { return rim; }, 0.f);
  lathe(v, {{0.04f, 0.22f}, {0.04f, 0.0f}}, 14, [](int, int) { return vec3{0.06f, 0.06f, 0.06f}; }, -1.f);
  lathe(v, {{0.02f, 0.18f}, {0.02f, 0.05f}}, 14, [](int, int) { return vec3{0.45f, 0.45f, 0.47f}; }, -1.f);
  for (int i = 0; i < 6; i++) { float a = 6.2831853f * i / 6; addTube(v, {0.10f, 0.05f * cosf(a), 0.05f * sinf(a)}, {0.09f, 0.225f * cosf(a + 0.15f), 0.225f * sinf(a + 0.15f)}, 0.024f, 0.018f, 5, rim); }
  addTube(v, {0.06f, 0, 0}, {0.115f, 0, 0}, 0.06f, 0.045f, 8, rim);
  wheelMesh = upload(v); v.clear();
  lathe(v, {{-0.11f, 0.22f}, {-0.115f, 0.28f}, {-0.10f, 0.315f}, {0.f, 0.32f}, {0.10f, 0.315f}, {0.115f, 0.28f}, {0.11f, 0.22f}}, 14,
        [](int, int) { return vec3{0.07f, 0.07f, 0.075f}; }, 0.f);
  lathe(v, {{0.11f, 0.22f}, {0.10f, 0.20f}, {0.10f, 0.0f}}, 14, [](int, int e) { return e ? vec3{0.70f, 0.71f, 0.73f} : vec3{0.45f, 0.45f, 0.47f}; }, 0.f);
  wheelPlain = upload(v); v.clear();
  addBox(v, {-0.01f, 0.07f, 0.06f}, {0.07f, 0.19f, 0.17f}, {0.85f, 0.10f, 0.08f});
  caliperMesh = upload(v); v.clear();
}

// ------------------------------------------------------------ traffic vehicles
struct VP { float L, w, hood, belt, roof, cabS, roofS, roofE, cabE, rear; float wzF, wzR; };
static Mesh buildVehicle(const VP& p, bool minibus, bool pickup) {
  std::vector<float> v; const vec3 dark{0.07f, 0.07f, 0.08f}, grey{0.55f, 0.56f, 0.58f};
  float z0 = -p.L / 2, z1 = p.L / 2, w = p.w;
  float sec[][4] = {{z0, w * 0.86f, 0.32f, p.hood - 0.18f}, {z0 + 0.12f, w * 0.96f, 0.26f, p.hood - 0.05f}, {z0 + 0.45f, w, 0.25f, p.hood},
                    {p.cabS, w, 0.26f, p.belt}, {p.cabE, w, 0.27f, p.belt}, {z1 - 0.35f, w, 0.27f, p.rear}, {z1 - 0.1f, w * 0.96f, 0.29f, p.rear - 0.04f}, {z1, w * 0.86f, 0.33f, p.rear - 0.18f}};
  std::vector<std::vector<vec3>> R;
  for (auto& s : sec) { float ww = s[1], b = s[2], t = s[3]; R.push_back(ring({{0, t}, {ww * 0.85f, t - 0.01f}, {ww * 0.98f, t - 0.06f}, {ww, t - 0.15f}, {ww, b + 0.1f}, {ww * 0.9f, b}, {0, b}}, s[0])); }
  loft(v, R, 7, [&](int, int e) { return e >= 5 ? dark : (e == 4 ? (minibus ? PAINT : grey * 0.6f) : PAINT); }, true, true, PAINT);
  R.clear();
  float gs[][5] = {{p.cabS, w * 0.97f, p.belt - 0.01f, w * 0.9f, p.belt}, {p.roofS, w * 0.95f, p.belt, w * 0.8f, p.roof}, {p.roofE, w * 0.95f, p.belt, w * 0.8f, p.roof}, {p.cabE, w * 0.97f, p.belt - 0.01f, w * 0.88f, minibus ? p.roof - 0.05f : p.belt + 0.03f}};
  for (auto& s : gs) { float wb = s[1], b = s[2], wt = s[3], t = s[4]; R.push_back(ring({{0, t}, {wt * 0.8f, t}, {wt, t - 0.04f}, {wb, b + 0.03f}, {wb, b}, {0, b}}, s[0])); }
  loft(v, R, 6, [&](int seg, int e) {
    if (e >= 3) return PAINT;
    if (e == 2) return GLASS;
    return (seg == 1) ? PAINT : GLASS;
  }, false, minibus, PAINT);
  if (pickup) addBox(v, {-w * 0.9f, p.rear - 0.25f, p.cabE + 0.1f}, {w * 0.9f, p.rear - 0.02f, z1 - 0.12f}, dark);  // open bed
  addBox(v, {-w * 0.85f, 0.25f, z0 - 0.04f}, {w * 0.85f, 0.42f, z0 + 0.1f}, minibus ? grey : dark);
  addBox(v, {-w * 0.85f, 0.25f, z1 - 0.1f}, {w * 0.85f, 0.42f, z1 + 0.04f}, minibus ? grey : dark);
  addBox(v, {-w * 0.85f, p.hood - 0.22f, z0 - 0.02f}, {-w * 0.5f, p.hood - 0.12f, z0 + 0.05f}, {0.98f, 0.96f, 0.85f});
  addBox(v, {w * 0.5f, p.hood - 0.22f, z0 - 0.02f}, {w * 0.85f, p.hood - 0.12f, z0 + 0.05f}, {0.98f, 0.96f, 0.85f});
  addBox(v, {-w * 0.9f, p.rear - 0.3f, z1 - 0.05f}, {-w * 0.6f, p.rear - 0.15f, z1 + 0.02f}, {0.8f, 0.07f, 0.05f});
  addBox(v, {w * 0.6f, p.rear - 0.3f, z1 - 0.05f}, {w * 0.9f, p.rear - 0.15f, z1 + 0.02f}, {0.8f, 0.07f, 0.05f});
  for (float x : {-w - 0.08f, w}) addBox(v, {x, p.belt, p.cabS + 0.15f}, {x + 0.08f, p.belt + 0.1f, p.cabS + 0.3f}, PAINT);
  return upload(v);
}
static void buildTraffic() {
  //            L     w     hood  belt  roof  cabS   roofS  roofE  cabE   rear  wzF    wzR
  VP hatch  {3.9f, 0.84f, 0.82f, 0.95f, 1.48f, -0.55f, -0.05f, 1.05f, 1.62f, 1.00f, -1.25f, 1.25f};
  VP sedan  {4.6f, 0.88f, 0.80f, 0.93f, 1.44f, -0.55f, -0.02f, 1.05f, 1.55f, 0.92f, -1.45f, 1.30f};
  VP bus    {4.9f, 0.88f, 1.05f, 1.15f, 2.05f, -1.95f, -1.55f, 2.35f, 2.45f, 1.15f, -1.55f, 1.40f};
  VP pickup {5.0f, 0.90f, 1.00f, 1.08f, 1.80f, -0.85f, -0.35f, 0.45f, 0.62f, 1.00f, -1.70f, 1.45f};
  VP suv    {4.6f, 0.92f, 1.00f, 1.12f, 1.80f, -0.65f, -0.15f, 1.75f, 2.05f, 1.15f, -1.45f, 1.35f};
  VP* P[5] = {&hatch, &sedan, &bus, &pickup, &suv};
  for (int i = 0; i < 5; i++) {
    VehType& t = vtypes[i]; t.body = buildVehicle(*P[i], i == 2, i == 3);
    t.hl = P[i]->L / 2; t.hw = P[i]->w + 0.05f; t.wx = P[i]->w - 0.06f; t.wzF = P[i]->wzF; t.wzR = P[i]->wzR; t.R = 0.34f;
  }
}

// ------------------------------------------------------------ trees and gates
static void buildTrees() {
  std::vector<float> v; const vec3 bark{0.30f, 0.22f, 0.15f}, leaf{0.15f, 0.33f, 0.10f}, palmLeaf{0.30f, 0.45f, 0.12f};
  addTube(v, {0, 0, 0}, {0.15f, 3.4f, 0.1f}, 0.30f, 0.20f, 6, bark, false);
  addTube(v, {0.1f, 2.6f, 0}, {1.3f, 4.0f, 0.4f}, 0.12f, 0.07f, 4, bark, false);
  addBlob(v, {0.1f, 5.2f, 0}, {3.0f, 2.0f, 3.0f}, leaf); addBlob(v, {1.5f, 4.5f, 0.6f}, {2.0f, 1.5f, 2.0f}, leaf * 1.1f); addBlob(v, {-1.2f, 4.7f, -0.8f}, {2.1f, 1.6f, 2.0f}, leaf * 0.9f);
  treeMesh[T_BROAD] = upload(v); v.clear();
  addTube(v, {0, 0, 0}, {0.1f, 3.6f, 0}, 0.28f, 0.2f, 4, bark, false); addBlob(v, {0.1f, 5.0f, 0}, {3.2f, 2.3f, 3.2f}, leaf, 5, 3);
  treeFar[T_BROAD] = upload(v); v.clear();
  // palm: curved trunk + drooping fronds
  vec3 tp[5] = {{0, 0, 0}, {0.3f, 2.0f, 0}, {0.8f, 4.0f, 0}, {1.4f, 5.8f, 0}, {1.9f, 7.3f, 0}};
  for (int i = 0; i < 4; i++) addTube(v, tp[i], tp[i + 1], 0.22f - i * 0.02f, 0.20f - i * 0.02f, 6, vec3{0.45f, 0.38f, 0.28f} * (i % 2 ? 0.9f : 1.f), false);
  auto fronds = [&](int nf, int segs) {
    for (int f = 0; f < nf; f++) {
      float a = 6.2831853f * f / nf + 0.3f; vec3 d{cosf(a), 0, sinf(a)}, side{-d.z, 0, d.x};
      for (int s = 0; s < segs; s++) {
        float t0 = (float)s / segs, t1 = (float)(s + 1) / segs, L = 3.2f;
        vec3 p0 = tp[4] + d * (L * t0) + vec3{0, 0.5f * t0 - 1.9f * t0 * t0, 0}, p1 = tp[4] + d * (L * t1) + vec3{0, 0.5f * t1 - 1.9f * t1 * t1, 0};
        float w0 = 0.55f * (1 - t0 * 0.8f), w1 = 0.55f * (1 - t1 * 0.8f);
        vec3 n = normalize(cross(p1 - p0, side)); if (n.y < 0) n = -n;
        vec3 c = palmLeaf * (0.85f + 0.3f * t0);
        push(v, p0 - side * w0, n, c); push(v, p0 + side * w0, n, c); push(v, p1 + side * w1, n, c);
        push(v, p0 - side * w0, n, c); push(v, p1 + side * w1, n, c); push(v, p1 - side * w1, n, c);
      }
    }
  };
  fronds(9, 3); addBlob(v, tp[4] + vec3{0, -0.3f, 0}, {0.45f, 0.35f, 0.45f}, {0.35f, 0.28f, 0.12f}, 5, 3);
  treeMesh[T_PALM] = upload(v); v.clear();
  for (int i = 0; i < 4; i += 2) addTube(v, tp[i], tp[i + 2], 0.22f, 0.18f, 4, {0.45f, 0.38f, 0.28f}, false);
  fronds(6, 1); treeFar[T_PALM] = upload(v); v.clear();
  addTube(v, {0, 0, 0}, {0, 7.0f, 0}, 0.28f, 0.15f, 6, bark, false);
  addBlob(v, {0, 7.5f, 0}, {1.9f, 3.2f, 1.9f}, leaf * 0.85f); addBlob(v, {0.2f, 10.5f, 0.1f}, {1.3f, 2.0f, 1.3f}, leaf * 0.95f);
  treeMesh[T_TALL] = upload(v); v.clear();
  addTube(v, {0, 0, 0}, {0, 6.0f, 0}, 0.28f, 0.15f, 4, bark, false); addBlob(v, {0, 8.3f, 0}, {1.8f, 4.0f, 1.8f}, leaf * 0.85f, 5, 3);
  treeFar[T_TALL] = upload(v); v.clear();
  addBlob(v, {0, 0.6f, 0}, {1.2f, 0.85f, 1.2f}, leaf * 1.2f); addBlob(v, {0.7f, 0.5f, 0.4f}, {0.8f, 0.6f, 0.8f}, leaf * 1.35f, 5, 3);
  treeMesh[T_BUSH] = upload(v); v.clear();
  addBlob(v, {0, 0.6f, 0}, {1.3f, 0.9f, 1.3f}, leaf * 1.2f, 5, 2); treeFar[T_BUSH] = upload(v); v.clear();
}
static void buildGates() {
  std::vector<float> v; const vec3 og{1.f, 0.45f, 0.05f}, white{0.95f, 0.95f, 0.95f}, blk{0.05f, 0.05f, 0.05f};
  for (float x : {-7.0f, 7.0f}) { addTube(v, {x, -1, 0}, {x, 5.5f, 0}, 0.28f, 0.28f, 10, og); addBlob(v, {x, 5.6f, 0}, {0.35f, 0.35f, 0.35f}, og); }
  addBox(v, {-7.0f, 4.4f, -0.12f}, {7.0f, 5.4f, 0.12f}, white);
  addBox(v, {-6.8f, 4.55f, -0.13f}, {6.8f, 4.65f, 0.13f}, og); addBox(v, {-6.8f, 5.15f, -0.13f}, {6.8f, 5.25f, 0.13f}, og);
  gateMesh = upload(v); v.clear();
  for (float x : {-7.0f, 7.0f}) addTube(v, {x, -1, 0}, {x, 5.5f, 0}, 0.28f, 0.28f, 10, blk);
  for (int i = 0; i < 14; i++)
    for (int j = 0; j < 2; j++) addBox(v, {-7.0f + i * 1.0f, 4.4f + j * 0.5f, -0.12f}, {-6.0f + i * 1.0f, 4.9f + j * 0.5f, 0.12f}, ((i + j) % 2) ? white : blk);
  finishMesh = upload(v);
}


// ------------------------------------------------------------ speedboat (waterline y = 0, -z forward)
static void buildBoat() {
  std::vector<float> v; const vec3 deck{0.92f, 0.90f, 0.85f}, white{0.96f, 0.96f, 0.97f}, anti{0.55f, 0.10f, 0.09f}, dark{0.08f, 0.08f, 0.09f}, chrome{0.75f, 0.76f, 0.78f};
  float sec[][4] = {{-3.3f, 0.06f, 0.60f, 0.98f}, {-2.8f, 0.55f, 0.05f, 0.94f}, {-2.0f, 0.95f, -0.25f, 0.90f}, {-0.8f, 1.15f, -0.35f, 0.86f},
                    {0.8f, 1.15f, -0.35f, 0.83f}, {2.2f, 1.10f, -0.30f, 0.81f}, {2.6f, 1.05f, -0.28f, 0.81f}};
  std::vector<std::vector<vec3>> R;
  for (auto& q : sec) { float w = q[1], k = q[2], d = q[3]; R.push_back(ring({{0, d}, {w * 0.93f, d}, {w, d - 0.06f}, {w * 0.96f, (d + k) * 0.5f + 0.1f}, {w * 0.6f, k + 0.12f}, {0, k}}, q[0])); }
  loft(v, R, 6, [&](int, int e) { return e == 0 ? deck : e == 1 ? white : e == 2 ? PAINT : anti; }, false, true, white);
  addBox(v, {-0.45f, 0.80f, -0.35f}, {0.45f, 1.45f, 0.35f}, white);                      // helm console
  addBox(v, {-0.50f, 1.45f, -0.42f}, {0.50f, 1.80f, -0.36f}, GLASS);                     // windscreen
  addTube(v, {0.15f, 1.47f, 0.05f}, {0.15f, 1.55f, 0.25f}, 0.13f, 0.13f, 10, dark, true); // wheel
  for (float x : {-0.5f, 0.5f}) addBox(v, {x - 0.32f, 0.80f, 0.75f}, {x + 0.32f, 1.25f, 1.35f}, {0.20f, 0.30f, 0.55f});  // seats
  addBox(v, {-1.0f, 0.80f, 1.6f}, {1.0f, 1.20f, 2.3f}, {0.20f, 0.30f, 0.55f});            // rear bench
  for (float x : {-1.0f, 1.0f}) addTube(v, {x * 0.9f, 1.25f, -0.5f}, {x * 0.35f, 1.25f, -2.9f}, 0.025f, 0.025f, 6, chrome);  // bow rails
  addBox(v, {-0.28f, 0.45f, 2.62f}, {0.28f, 1.45f, 3.05f}, dark);                         // outboard
  addBox(v, {-0.10f, -0.55f, 2.75f}, {0.10f, 0.45f, 2.95f}, dark);                        // leg
  addBox(v, {-0.29f, 1.15f, 2.6f}, {0.29f, 1.25f, 3.06f}, PAINT);
  boatHull = upload(v); v.clear();
  for (int i = 0; i < 3; i++) { float a = 6.2831853f * i / 3; addTube(v, {0, 0, 0}, {0.22f * cosf(a), 0.22f * sinf(a), 0.02f}, 0.05f, 0.03f, 4, chrome); }
  boatProp = upload(v);
}

// ------------------------------------------------------------ helicopter (skids at y = 0, -z forward)
static void buildHeli() {
  std::vector<float> v; const vec3 dark{0.07f, 0.07f, 0.08f}, grey{0.55f, 0.56f, 0.58f}, white{0.95f, 0.95f, 0.95f};
  float sec[][4] = {{-2.3f, 0.15f, 1.10f, 1.35f}, {-2.0f, 0.55f, 0.75f, 1.90f}, {-1.3f, 0.80f, 0.55f, 2.25f}, {-0.3f, 0.85f, 0.55f, 2.35f},
                    {0.7f, 0.80f, 0.60f, 2.30f}, {1.4f, 0.55f, 0.85f, 2.15f}, {1.9f, 0.30f, 1.30f, 2.00f}};
  std::vector<std::vector<vec3>> R;
  for (auto& q : sec) { float w = q[1], b = q[2], t = q[3]; R.push_back(ring({{0, t}, {w * 0.7f, t - 0.03f}, {w, (t + b) * 0.5f + 0.2f}, {w * 0.9f, b + 0.1f}, {0, b}}, q[0])); }
  loft(v, R, 5, [&](int seg, int e) {
    if (seg <= 1) return e <= 2 ? GLASS : PAINT;      // bubble canopy
    if (seg == 2) return e == 2 ? GLASS : (e == 3 ? white : PAINT);
    return e == 3 ? white : PAINT;
  }, true, true, PAINT);
  addTube(v, {0, 1.75f, 1.6f}, {0, 2.0f, 6.2f}, 0.28f, 0.12f, 10, PAINT);
  addBox(v, {-0.05f, 1.9f, 5.7f}, {0.05f, 3.0f, 6.35f}, PAINT);
  addBox(v, {-0.75f, 1.95f, 5.1f}, {0.75f, 2.01f, 5.45f}, white);
  addTube(v, {0, 2.3f, 0}, {0, 2.75f, 0}, 0.09f, 0.07f, 8, dark);
  addBox(v, {-0.45f, 2.25f, -0.4f}, {0.45f, 2.45f, 0.8f}, PAINT);                          // engine cowling
  for (float x : {-1.0f, 1.0f}) {
    addTube(v, {x, 0.06f, -1.6f}, {x, 0.06f, 1.5f}, 0.05f, 0.05f, 8, grey);
    addTube(v, {x, 0.06f, -1.6f}, {x, 0.28f, -1.95f}, 0.05f, 0.05f, 8, grey);
    for (float z : {-0.8f, 0.7f}) addTube(v, {x, 0.06f, z}, {x * 0.6f, 0.62f, z}, 0.04f, 0.04f, 6, grey);
  }
  addBox(v, {-0.1f, 0.9f, -2.2f}, {0.1f, 1.0f, -2.05f}, white);                             // nose light
  heliBody = upload(v); v.clear();
  for (int i = 0; i < 4; i++) {
    float a = 1.5707963f * i; vec3 d{cosf(a), 0, sinf(a)}, s{-d.z, 0, d.x};
    vec3 p0 = d * 0.25f, p1 = d * 5.3f; float w = 0.14f;
    vec3 c = i % 2 ? dark : vec3{0.12f, 0.12f, 0.13f};
    push(v, p0 - s * w, {0, 1, 0}, c); push(v, p0 + s * w, {0, 1, 0}, c); push(v, p1 + s * w, {0, 1, 0}, c);
    push(v, p0 - s * w, {0, 1, 0}, c); push(v, p1 + s * w, {0, 1, 0}, c); push(v, p1 - s * w, {0, 1, 0}, c);
    push(v, p1 - s * w * 0.9f, {0, 1, 0}, vec3{0.9f, 0.85f, 0.2f}); push(v, p1 + s * w * 0.9f, {0, 1, 0}, vec3{0.9f, 0.85f, 0.2f}); push(v, p1 * 0.97f + s * w * 0.9f, {0, 1, 0}, vec3{0.9f, 0.85f, 0.2f});
  }
  addBlob(v, {0, 0, 0}, {0.3f, 0.12f, 0.3f}, grey, 8, 3);
  heliRotor = upload(v); v.clear();
  addBox(v, {-0.02f, -0.75f, -0.07f}, {0.02f, 0.75f, 0.07f}, dark); addBox(v, {-0.02f, -0.07f, -0.75f}, {0.02f, 0.07f, 0.75f}, dark);
  heliTail = upload(v); v.clear();
  // helipad: dark disc, yellow ring, white H
  const int SEG = 32; const vec3 asph{0.2f, 0.2f, 0.21f}, yel{0.95f, 0.8f, 0.15f};
  for (int i = 0; i < SEG; i++) {
    float a0 = 6.2831853f * i / SEG, a1 = 6.2831853f * (i + 1) / SEG;
    auto P = [](float r, float a, float y) { return vec3{r * cosf(a), y, r * sinf(a)}; };
    push(v, P(0, 0, 0.30f), {0, 1, 0}, asph); push(v, P(10, a0, 0.30f), {0, 1, 0}, asph); push(v, P(10, a1, 0.30f), {0, 1, 0}, asph);
    push(v, P(8.4f, a0, 0.32f), {0, 1, 0}, yel); push(v, P(9.2f, a0, 0.32f), {0, 1, 0}, yel); push(v, P(9.2f, a1, 0.32f), {0, 1, 0}, yel);
    push(v, P(8.4f, a0, 0.32f), {0, 1, 0}, yel); push(v, P(9.2f, a1, 0.32f), {0, 1, 0}, yel); push(v, P(8.4f, a1, 0.32f), {0, 1, 0}, yel);
    vec3 o0 = P(10, a0, 0.30f), o1 = P(10, a1, 0.30f), n{cosf(a0), 0, sinf(a0)};
    push(v, o0, n, asph); push(v, o1, n, asph); push(v, o1 - vec3{0, 1.5f, 0}, n, asph); push(v, o0, n, asph); push(v, o1 - vec3{0, 1.5f, 0}, n, asph); push(v, o0 - vec3{0, 1.5f, 0}, n, asph);
  }
  addBox(v, {-3.0f, 0.30f, -3.5f}, {-1.9f, 0.34f, 3.5f}, white); addBox(v, {1.9f, 0.30f, -3.5f}, {3.0f, 0.34f, 3.5f}, white); addBox(v, {-1.9f, 0.30f, -0.55f}, {1.9f, 0.34f, 0.55f}, white);
  padMesh = upload(v);
}

void buildModels() { buildRallyCar(); buildTraffic(); buildTrees(); buildGates(); buildBoat(); buildHeli(); }
