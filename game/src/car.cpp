// Player car: rigid body on four spring/damper wheels with a friction-circle tyre model,
// engine torque curve, 6-speed gearbox (auto or manual), AWD, ABS, handbrake, rollovers.
#include "game.h"

const vec3 COM{0, 0.52f, -0.05f};
const vec3 HARD[4] = {{-0.80f, 0.71f, -1.32f}, {0.80f, 0.71f, -1.32f}, {-0.80f, 0.71f, 1.22f}, {0.80f, 0.71f, 1.22f}};
static const float MASS = 1250.f, LMAX = 0.45f;
static const vec3 INERTIA{1950.f, 2150.f, 520.f};  // body x (pitch), y (yaw), z (roll)
static const float GEARS[6] = {3.25f, 2.15f, 1.62f, 1.28f, 1.05f, 0.88f}, FINAL = 4.4f;

struct SP { float mu, rr, B, C; };
static SP surfParams(uint8_t s) {
  switch (s) {
    case 10: case 3: return {1.05f, 0.012f, 10.f, 1.45f};  // asphalt / town
    case 11: return {0.78f, 0.030f, 6.0f, 1.35f};          // gravel
    case 12: return {0.70f, 0.045f, 6.0f, 1.30f};          // loose verge
    case 4: return {0.72f, 0.040f, 6.0f, 1.35f};           // dirt
    case 2: return {0.62f, 0.060f, 6.0f, 1.30f};           // grass
    case 1: return {0.55f, 0.090f, 5.5f, 1.30f};           // forest floor
    case 5: return {0.42f, 0.180f, 5.0f, 1.30f};           // swamp
    default: return {0.60f, 0.120f, 5.0f, 1.30f};          // sand
  }
}
static float torqueAt(float rpm) {
  static const float P[][2] = {{900, 250}, {2000, 330}, {3500, 410}, {4800, 430}, {6200, 400}, {7200, 340}, {7600, 300}};
  if (rpm <= P[0][0]) return P[0][1];
  for (int i = 0; i < 6; i++) if (rpm < P[i + 1][0]) return lerpf(P[i][1], P[i + 1][1], (rpm - P[i][0]) / (P[i + 1][0] - P[i][0]));
  return 300;
}
static vec3 toWorld(const Car& car, vec3 pm) { return car.pos + qrot(car.q, pm - COM); }
static vec3 IinvW(const Car& car, vec3 v) { vec3 b = qrotInv(car.q, v); b = {b.x / INERTIA.x, b.y / INERTIA.y, b.z / INERTIA.z}; return qrot(car.q, b); }

void carReset(Car& car, float x, float z, float yaw) {
  Car c; c.q = qaxis({0, 1, 0}, -yaw); c.pos = {x, groundAt(x, z) + COM.y + 0.08f, z};
  c.safePos = c.pos; c.safeYaw = yaw; car = c;
}
void carShift(Car& car, int d) {
  if (!S.manual) return;
  car.gear = std::max(-1, std::min(6, car.gear + d)); car.shiftT = 0.12f;
}

float carImpulse(Car& car, vec3 point, vec3 n, float depth, vec3 otherVel, float otherMass) {
  car.pos = car.pos + n * (depth * 0.9f);
  vec3 r = point - car.pos; vec3 vp = car.vel + cross(car.w, r) - otherVel; float vn = dot(vp, n);
  if (vn >= 0) return 0;
  float k = 1.f / MASS + dot(n, cross(IinvW(car, cross(r, n)), r)) + (otherMass > 0 ? 1.f / otherMass : 0.f);
  float J = -1.3f * vn / k;
  car.vel = car.vel + n * (J / MASS); car.w = car.w + IinvW(car, cross(r, n * J));
  vec3 vt = vp - n * vn; car.vel = car.vel - vt * 0.15f;  // scrape friction
  car.crash = std::max(car.crash, -vn);
  return J;
}

static void obstacles(Car& car) {
  vec3 F = car.fwd(); vec3 ff = normalize(vec3{F.x, 0, F.z}); const float R = 0.95f;
  for (float o : {-1.2f, 1.2f}) {
    vec3 c = car.pos + ff * o; c.y = car.pos.y;
    int c0 = (int)lroundf(colOf(c.x)), r0 = (int)lroundf(rowOf(c.z)); float t[6]; int sp;
    for (int dj = -1; dj <= 1; dj++)
      for (int di = -1; di <= 1; di++)
        if (treeAt(c0 + di, r0 + dj, false, t, sp) && sp != T_BUSH) {
          vec3 d{c.x - t[0], 0, c.z - t[2]}; float L = length(d), rr = R + 0.3f * t[3];
          if (L < rr && L > 1e-3f) { vec3 n = d * (1.f / L); carImpulse(car, c - n * R, n, rr - L, {0, 0, 0}, 0); }
        }
    for (int dz = -1; dz <= 1; dz++)
      for (int dx = -1; dx <= 1; dx++) {
        Chunk* ch = chunkAt(c.x + dx * CH * RES, c.z + dz * CH * RES); if (!ch) continue;
        for (int id : ch->blds) {
          float* bb = &bBox[id * 4];
          if (c.x < bb[0] - R || c.x > bb[1] + R || c.z < bb[2] - R || c.z > bb[3] + R) continue;
          int s = bStart[id], n = bCnt[id]; bool inside = false; float best = 1e9; vec3 bq{0, 0, 0}; vec3 p{c.x, 0, c.z};
          for (int k = 0, j = n - 1; k < n; j = k++) {
            float xi = bPts[(s + k) * 2], zi = bPts[(s + k) * 2 + 1], xj = bPts[(s + j) * 2], zj = bPts[(s + j) * 2 + 1];
            if (((zi > p.z) != (zj > p.z)) && (p.x < (xj - xi) * (p.z - zi) / (zj - zi) + xi)) inside = !inside;
            vec3 a{xi, 0, zi}, e{xj - xi, 0, zj - zi};
            float tt = clampf(dot(p - a, e) / std::max(dot(e, e), 1e-6f), 0, 1); vec3 q = a + e * tt; float d = length(p - q);
            if (d < best) { best = d; bq = q; }
          }
          if (inside) { vec3 nn = normalize(bq - p); carImpulse(car, c - nn * R, nn, best + R, {0, 0, 0}, 0); }
          else if (best < R) { vec3 nn = normalize(p - bq); carImpulse(car, c - nn * R, nn, R - best, {0, 0, 0}, 0); }
        }
      }
  }
}

void carStep(Car& car, float dt, const CarInput& in) {
  vec3 RT = car.right(), U = car.up(), FW = car.fwd();
  float speed = length(car.vel), vf = dot(car.vel, FW);
  vec3 F{0, -9.81f * MASS, 0}, T{0, 0, 0};
  auto force = [&](vec3 f, vec3 p) { F = F + f; T = T + cross(p - car.pos, f); };

  // ---- gearbox & engine
  float thr = in.thr, brk = in.brk;
  if (!S.manual) {
    if (car.gear >= 1 && speed < 1.0f && brk > 0.3f && thr < 0.1f) { car.holdT += dt; if (car.holdT > 0.3f) { car.gear = -1; car.holdT = 0; } }
    else if (car.gear == -1 && speed < 1.0f && thr > 0.3f && brk < 0.1f) { car.holdT += dt; if (car.holdT > 0.12f) { car.gear = 1; car.holdT = 0; } }
    else car.holdT = std::min(0.f, car.holdT + dt);
    if (car.gear == -1) std::swap(thr, brk);  // in reverse the brake pedal drives
  }
  float ratio = car.gear > 0 ? GEARS[car.gear - 1] : car.gear < 0 ? 3.4f : 0.f;
  float wv = (car.wspd[0] + car.wspd[1] + car.wspd[2] + car.wspd[3]) * 0.25f;
  float target = std::max(900.f, fabsf(wv) / WHEEL_R * 9.549f * ratio * FINAL);
  if (car.gear == 0) target = 900 + thr * 6500;
  else if (abs(car.gear) == 1) target = std::max(target, 900 + thr * 3200 * (1 - std::min(1.f, fabsf(wv) / 9.f)));
  target += thr * 1800 * car.slipAmt;
  car.rpm += (target - car.rpm) * std::min(1.f, dt * 12.f); car.rpm = std::min(car.rpm, 7600.f);
  float Te = thr > 0.02f ? torqueAt(car.rpm) * thr : 0.f;
  if (car.rpm > 7450) Te = 0;                          // limiter
  Te -= (1 - thr) * 0.006f * car.rpm;                  // engine braking
  float drive = (car.gear == 0 || car.shiftT > 0) ? 0.f : Te * ratio * FINAL * 0.9f / WHEEL_R * (car.gear < 0 ? -1.f : 1.f);
  car.shiftT -= dt;
  if (!S.manual && car.shiftT <= 0 && car.gear >= 1) {
    float wheelRpm = fabsf(vf) / WHEEL_R * 9.549f * GEARS[car.gear - 1] * FINAL;  // road-speed rpm, ignores wheelspin
    if (wheelRpm > 7100 && car.gear < 6) { car.gear++; car.shiftT = 0.14f; car.holdT = -0.8f; }
    else if (car.holdT >= 0 && car.gear > 1 && wheelRpm < (thr > 0.8f ? 4200.f : 2800.f)) { car.gear--; car.shiftT = 0.10f; car.holdT = -0.5f; }
  }

  // ---- steering (speed-sensitive with the assist on)
  float maxA = S.assist ? 0.08f + 0.47f / (1.f + speed / 13.f) : 0.07f + 0.48f / (1.f + speed / 45.f);
  float steerA = car.steer * maxA;
  if (S.assist && in.digital && speed > 4.f && vf > 0) {  // keyboard countersteer: steer into the slide automatically
    float beta = atan2f(dot(car.vel, RT), std::max(vf, 1.f));
    steerA = clampf(steerA + clampf(beta, -0.35f, 0.35f) * 0.65f, -0.6f, 0.6f);
  }

  // ---- suspension
  vec3 hp[4]; float Fs[4]; bool con[4];
  for (int i = 0; i < 4; i++) {
    hp[i] = toWorld(car, HARD[i]);
    float gy = groundAt(hp[i].x, hp[i].z), L = LMAX;
    con[i] = false;
    if (U.y > 0.25f) { L = (hp[i].y - gy) / U.y - WHEEL_R; con[i] = L < LMAX; }
    float x = LMAX - L, xdot = (x - car.x[i]) / dt; car.x[i] = x;
    Fs[i] = 0;
    if (con[i]) {
      Fs[i] = 38000.f * x + (xdot > 0 ? 3200.f : 4200.f) * xdot;
      if (x > 0.33f) Fs[i] += (x - 0.33f) * 250000.f;
      Fs[i] = std::max(0.f, Fs[i]);
    }
    car.len[i] = clampf(LMAX - x, 0.12f, LMAX);
    car.contact[i] = con[i];
  }
  for (int a = 0; a < 2; a++) {  // anti-roll bars
    int l = a * 2, r = l + 1; float d = (car.x[l] - car.x[r]) * (a ? 12000.f : 16000.f);
    if (con[l]) Fs[l] = std::max(0.f, Fs[l] + d);
    if (con[r]) Fs[r] = std::max(0.f, Fs[r] - d);
  }
  for (int i = 0; i < 4; i++) if (con[i]) force(U * Fs[i], hp[i]);

  // ---- tyres
  float slipSum = 0; uint8_t sCar = surfAt(car.pos.x, car.pos.z);
  for (int i = 0; i < 4; i++) {
    car.wspd[i] = vf;
    if (!con[i] || Fs[i] <= 0) { car.spin[i] += (car.gear != 0 && i ? thr * 25.f : 0.f) * dt; continue; }
    vec3 cp = hp[i] - U * (car.len[i] + WHEEL_R);
    vec3 n = groundNormal(cp.x, cp.z);
    float a = i < 2 ? steerA : 0.f;
    vec3 wf = FW * cosf(a) + RT * sinf(a); wf = normalize(wf - n * dot(wf, n)); vec3 wr = cross(wf, n);
    vec3 vp = car.vel + cross(car.w, cp - car.pos);
    float vx = dot(vp, wf), vy = dot(vp, wr);
    SP sp = surfParams(surfAt(cp.x, cp.z));
    float Fz = Fs[i], mu = sp.mu * clampf(1.06f - 0.06f * Fz / 3000.f, 0.8f, 1.1f);
    float Fmax = mu * Fz;
    float sgn = vx >= 0 ? 1.f : -1.f, lowv = std::min(1.f, fabsf(vx) / 0.6f);
    float Fd = drive * (i < 2 ? 0.23f : 0.27f);
    float Fb = brk * (i < 2 ? 6500.f : 4500.f) * lowv;
    bool lock = in.hb && i >= 2;
    float demand = Fd - sgn * Fb, Fx, latCap, slip = 0;
    if (lock) { Fx = -sgn * Fmax * 0.8f * lowv; latCap = 0.35f; slip = 1; }
    else if (fabsf(demand) > Fmax) {
      if (S.abs && Fb > 0 && fabsf(Fd) < Fb) { Fx = clampf(demand, -Fmax * 0.95f, Fmax * 0.95f); latCap = 0.5f; }
      else { Fx = (demand > 0 ? 1.f : -1.f) * Fmax * 0.85f; latCap = 0.45f; slip = 1; }
    } else { Fx = demand; float r = Fx / std::max(Fmax, 1.f); latCap = sqrtf(std::max(0.f, 1 - r * r)); }
    Fx -= sgn * Fz * sp.rr * lowv;
    if (thr < 0.05f && speed < 0.6f && !lock) Fx += clampf(-vx * 6000.f, -Fmax * 0.6f, Fmax * 0.6f);  // hill hold (car in gear)
    float alpha = atan2f(vy, std::max(fabsf(vx), 3.f));
    float Fy = -Fmax * sinf(sp.C * atanf(sp.B * alpha));
    Fy = clampf(Fy, -Fmax * latCap, Fmax * latCap);
    force(wf * Fx + wr * Fy, cp + U * 0.22f);
    slip = std::max(slip, clampf((fabsf(alpha) - 0.12f) / 0.25f, 0, 1)) * std::min(1.f, speed / 6.f);
    slipSum += slip;
    float excess = clampf((fabsf(demand) - Fmax) / std::max(Fmax, 1.f), 0, 1);
    float wspd = lock ? 0.f : vx + (Fd * sgn > 0 ? sgn * excess * 5.f : 0.f);
    car.wspd[i] = lock ? vx : wspd;
    car.spin[i] += wspd / WHEEL_R * dt;
  }
  car.slipAmt = slipSum / 4; car.surf = sCar;

  // ---- aero
  F = F - car.vel * (speed * 0.5f * 1.2f * 0.80f) - U * (0.4f * speed * speed);

  // ---- body contact with the ground (rollovers, bellying out)
  static const vec3 BODY[] = {{-0.85f, 0.25f, -2.0f}, {0.85f, 0.25f, -2.0f}, {-0.85f, 0.25f, 2.0f}, {0.85f, 0.25f, 2.0f}, {0, 0.28f, -2.08f}, {0, 0.30f, 2.06f},
                              {-0.7f, 1.45f, -0.2f}, {0.7f, 1.45f, -0.2f}, {-0.7f, 1.45f, 1.3f}, {0.7f, 1.45f, 1.3f}, {-0.92f, 0.9f, 0.5f}, {0.92f, 0.9f, 0.5f}};
  for (auto& bp : BODY) {
    vec3 wp = toWorld(car, bp); float g = heightAt(wp.x, wp.z), pen = g - wp.y;
    if (pen <= 0) continue;
    vec3 n = normalAt(wp.x, wp.z), vp = car.vel + cross(car.w, wp - car.pos); float vn = dot(vp, n);
    float Fn = pen * 100000.f - vn * 5000.f; if (Fn <= 0) continue;
    vec3 vt = vp - n * vn; float vtl = length(vt);
    vec3 Ff = vtl > 0.01f ? vt * (-std::min(Fn * 0.7f, vtl * MASS * 2.f) / vtl) : vec3{0, 0, 0};
    force(n * Fn + Ff, wp);
    if (vn < -3) car.crash = std::max(car.crash, -vn);
  }

  // ---- water
  bool water = heightAt(car.pos.x, car.pos.z) < -0.3f && car.pos.y < 0.6f;
  if (water) { F = F + vec3{0, 0.75f * MASS * 9.81f, 0} - car.vel * (MASS * 1.5f); car.waterT += dt; } else car.waterT = 0;

  // ---- integrate
  car.vel = car.vel + F * (dt / MASS);
  vec3 tb = qrotInv(car.q, T), wb = qrotInv(car.q, car.w);
  wb = wb + vec3{tb.x / INERTIA.x, tb.y / INERTIA.y, tb.z / INERTIA.z} * dt;
  wb = wb * (1.f - 0.1f * dt);
  car.w = qrot(car.q, wb);
  car.pos = car.pos + car.vel * dt;
  car.q = qintegrate(car.q, car.w, dt);
  car.pos.x = clampf(car.pos.x, 20, (MW - 3) * RES); car.pos.z = clampf(car.pos.z, zOf(2), zOf(MH - 3));
  obstacles(car);

  // ---- bookkeeping: safe respawn point, flipped / drowned detection
  car.safeT += dt;
  bool allDown = con[0] && con[1] && con[2] && con[3];
  if (allDown && (sCar == 10 || sCar == 11) && speed > 3 && U.y > 0.9f && car.safeT > 0.5f && !water) { car.safePos = car.pos; car.safeYaw = car.yaw(); car.safeT = 0; }
  car.upsideT = (U.y < 0.35f && speed < 2.f) ? car.upsideT + dt : 0;
}
