// AI traffic on the real road graph. Saint Lucia drives on the LEFT.
#include "game.h"

std::vector<TrafficCar> traffic;
static uint32_t rng = 12345;
static uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static float rndf() { return (rnd() & 0xffffff) / 16777216.f; }
static const vec3 PAINTS[] = {{0.85f, 0.85f, 0.87f}, {0.10f, 0.10f, 0.11f}, {0.55f, 0.56f, 0.58f}, {0.70f, 0.08f, 0.07f}, {0.08f, 0.22f, 0.55f},
                              {0.95f, 0.95f, 0.95f}, {0.15f, 0.40f, 0.20f}, {0.92f, 0.75f, 0.10f}, {0.35f, 0.15f, 0.40f}, {0.20f, 0.55f, 0.70f}};

static void sample(const Road& r, float u, vec3& p, vec3& t) {  // u = distance from road start
  u = clampf(u, 0, r.len);
  size_t k = std::upper_bound(r.d.begin(), r.d.end(), u) - r.d.begin();
  if (k == 0) k = 1; if (k >= r.p.size()) k = r.p.size() - 1;
  float seg = r.d[k] - r.d[k - 1], f = seg > 1e-3f ? (u - r.d[k - 1]) / seg : 0;
  p = lerp(r.p[k - 1], r.p[k], f); t = normalize(vec3{r.p[k].x - r.p[k - 1].x, 0, r.p[k].z - r.p[k - 1].z});
}
static void place(TrafficCar& v) {
  const Road& r = roads[v.road]; vec3 p, t;
  sample(r, v.dir > 0 ? v.s : r.len - v.s, p, t); if (v.dir < 0) t = -t;
  vec3 left{t.z, 0, -t.x};
  float lane = r.width < 5.f ? 1.0f : clampf(r.width * 0.25f, 1.4f, 2.6f);
  vec3 q = p + left * lane + v.knock; q.y = groundAt(q.x, q.z);
  VehType& vt = vtypes[v.type];
  float hf = groundAt(q.x + t.x * vt.wzR, q.z + t.z * vt.wzR), hb = groundAt(q.x - t.x * vt.wzR, q.z - t.z * vt.wzR);
  v.fwd = normalize(vec3{t.x, (hf - hb) / (2 * vt.wzR), t.z});
  v.up = normalize(cross(cross(v.fwd, normalAt(q.x, q.z)), v.fwd));
  if (v.up.y < 0) v.up = -v.up;
  v.pos = q;
}
static float headingAt(const Road& r, int dir, float s) {
  vec3 p, t; sample(r, dir > 0 ? s : r.len - s, p, t); if (dir < 0) t = -t; return atan2f(t.x, -t.z);
}
static bool advance(TrafficCar& v) {  // move onto the next road at a junction; false = despawn
  const Road& r = roads[v.road]; int node = v.dir > 0 ? r.n1 : r.n0;
  const auto& opts = nodeRoads[node]; std::vector<int> c;
  for (int o : opts) if (o != v.road && (!roads[o].gravel || rndf() < 0.15f)) c.push_back(o);
  if (c.empty()) { if (opts.size() <= 1) { v.dir = -v.dir; v.s = 0; return true; } return false; }
  int nr = c[rnd() % c.size()]; v.s -= r.len; v.road = nr; v.dir = roads[nr].n0 == node ? 1 : -1;
  return true;
}
void trafficClear() { traffic.clear(); }

static void spawnOne(const std::vector<vec3>& cams, const std::vector<vec3>& camFwds) {
  vec3 cam = cams[rnd() % cams.size()];
  float ang = rndf() * 6.2831853f, dist = 250 + rndf() * 650;
  vec3 p{cam.x + cosf(ang) * dist, 0, cam.z + sinf(ang) * dist};
  Chunk* ch = chunkAt(p.x, p.z); if (!ch || ch->roads.empty()) return;
  int rid = ch->roads[rnd() % ch->roads.size()]; const Road& r = roads[rid];
  if (r.gravel || r.len < 30) return;
  TrafficCar v; v.road = rid; v.dir = rndf() < 0.5f ? 1 : -1; v.s = rndf() * r.len;
  float rt = rndf(); v.type = rt < 0.30f ? 2 : rt < 0.55f ? 0 : rt < 0.72f ? 1 : rt < 0.86f ? 3 : 4;  // minibuses are everywhere
  v.paint = PAINTS[rnd() % 10];
  if (v.type == 2) { static const vec3 bus[] = {{0.95f, 0.85f, 0.15f}, {0.15f, 0.55f, 0.85f}, {0.90f, 0.35f, 0.10f}, {0.95f, 0.95f, 0.95f}, {0.20f, 0.65f, 0.35f}}; v.paint = bus[rnd() % 5]; }
  v.speed = r.major ? 14.f : 9.f; place(v);
  for (size_t i = 0; i < cams.size(); i++) {  // never pop in close to, or in view of, any player
    vec3 d = v.pos - cams[i]; float dl = length(d);
    if (dl < 200 || (dl < 600 && dot(d * (1.f / dl), camFwds[i]) > 0.5f)) return;
  }
  for (auto& o : traffic) if (length(o.pos - v.pos) < 30) return;
  traffic.push_back(v);
}

void trafficUpdate(float dt, bool enabled, const std::vector<vec3>& cams, const std::vector<vec3>& camFwds, const std::vector<Actor>& actors) {
  static const int counts[4] = {0, 12, 26, 45};
  int want = enabled ? counts[S.traffic] : 0;
  auto nearest = [&](vec3 p) { float d = 1e9f; for (auto& c : cams) d = std::min(d, length(p - c)); return d; };
  for (size_t i = 0; i < traffic.size();)
    if (nearest(traffic[i].pos) > 1150 || (int)traffic.size() > want) { traffic[i] = traffic.back(); traffic.pop_back(); } else i++;
  for (int k = 0; k < 3 && (int)traffic.size() < want; k++) spawnOne(cams, camFwds);

  for (auto& v : traffic) {
    const Road& r = roads[v.road];
    float base = r.gravel ? 8.f : r.major ? 17.f : 11.f;
    float h0 = headingAt(r, v.dir, v.s + 4), h1 = headingAt(r, v.dir, v.s + 30);
    float turn = fabsf(remainderf(h1 - h0, 6.2831853f)) / 26.f;
    float target = std::min(base, sqrtf(3.2f / std::max(turn, 1e-4f)));
    vec3 rt{-v.fwd.z, 0, v.fwd.x};
    auto obstacle = [&](vec3 p, float extra) {
      vec3 d = p - v.pos; float ahead = dot(d, v.fwd), lat = dot(d, rt);
      if (ahead > 0 && ahead < 35 && fabsf(lat) < 2.3f) target = std::min(target, std::max(0.f, (ahead - 7.f - extra) * 0.6f));
    };
    for (auto& a : actors) obstacle(a.pos, 1.f);
    if (v.ghostT <= 0) for (auto& o : traffic) if (&o != &v) obstacle(o.pos, 0);
    if (v.knockV.x != 0 || v.knockV.z != 0) target = 0;
    v.ghostT -= dt;
    if (v.speed < 0.5f && target < 0.5f) { v.stuckT += dt; if (v.stuckT > 5) { v.ghostT = 3; v.stuckT = 0; } } else v.stuckT = 0;
    v.speed += clampf(target - v.speed, -6.f * dt, 2.2f * dt); v.speed = std::max(0.f, v.speed);
    v.s += v.speed * dt;
    bool alive = true;
    while (alive && v.s > roads[v.road].len) alive = advance(v);
    if (!alive) { v.pos = {1e9f, 0, 1e9f}; continue; }
    // knocked by the player: slide, then ease back into the lane
    v.knock = v.knock + v.knockV * dt; v.knockV = v.knockV * std::max(0.f, 1.f - 3.f * dt);
    if (length(v.knockV) < 0.3f) { v.knockV = {0, 0, 0}; v.knock = v.knock * std::max(0.f, 1.f - 0.6f * dt); }
    place(v);
    v.spin += v.speed / vtypes[v.type].R * dt;
    // collision with players' cars (two circles per vehicle)
    VehType& vt = vtypes[v.type];
    for (auto& act : actors) {
    if (!act.car) continue;
    Car& car = *act.car; vec3 cf = car.fwd(); vec3 cff = normalize(vec3{cf.x, 0, cf.z});
    for (float a : {-1.2f, 1.2f})
      for (float b : {-(vt.hl - 0.9f), vt.hl - 0.9f}) {
        vec3 pc = car.pos + cff * a, tc = v.pos + v.fwd * b; vec3 d{pc.x - tc.x, 0, pc.z - tc.z}; float L = length(d), rr = 0.95f + vt.hw;
        if (L < rr && L > 1e-3f && fabsf(car.pos.y - v.pos.y - 0.6f) < 2.5f) {
          vec3 n = d * (1.f / L); vec3 tv = v.fwd * v.speed;
          float J = carImpulse(car, pc - n * 0.95f, n, rr - L, tv, 1400.f);
          if (J > 0) { v.knockV = v.knockV - n * (J / 1400.f); v.speed = 0; }
        }
      }
    }
  }
  traffic.erase(std::remove_if(traffic.begin(), traffic.end(), [](const TrafficCar& v) { return v.pos.x > 1e8f; }), traffic.end());
}
