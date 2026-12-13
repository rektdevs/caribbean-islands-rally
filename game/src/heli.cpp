// Helicopter: rotor spool-up, attitude-stabilised cyclic (stick tilts the disc, releases level it), yaw pedals,
// altitude-hold collective (input = climb rate), skid landings, rotor strikes on trees/buildings, water = crash.
#include "game.h"

void heliReset(Heli& h, float x, float z, float yaw, bool setHome) {
  vec3 home = h.home; float hy = h.homeYaw;
  h = Heli(); h.pos = {x, groundAt(x, z), z}; h.yaw = yaw;
  if (setHome) { home = h.pos; hy = yaw; }
  h.home = home; h.homeYaw = hy;
}
static void crashOut(Heli& h) { if (h.crashT <= 0) { h.crashT = 2.5f; h.crash = 20.f; h.vel = {0, 0, 0}; } }

static bool obstacleHit(Heli& h, vec3& push) {  // rotor disc (r 5 m) against tree crowns and buildings below their tops
  const float R = 4.8f; bool hit = false; push = {0, 0, 0};
  int c0 = (int)lroundf(colOf(h.pos.x)), r0 = (int)lroundf(rowOf(h.pos.z)); float t[6]; int sp;
  for (int dj = -1; dj <= 1; dj++)
    for (int di = -1; di <= 1; di++)
      if (treeAt(c0 + di, r0 + dj, false, t, sp)) {
        float top = t[1] + (sp == T_TALL ? 12.f : sp == T_PALM ? 7.5f : sp == T_BUSH ? 1.4f : 7.f) * t[3] * t[4];
        vec3 d{h.pos.x - t[0], 0, h.pos.z - t[2]}; float L = length(d), rr = R + (sp == T_BUSH ? 1.f : 2.2f) * t[3];
        if (h.pos.y + 0.5f < top && L < rr && L > 1e-3f) { push = push + d * ((rr - L) / L); hit = true; }
      }
  for (int dz = -1; dz <= 1; dz++)
    for (int dx = -1; dx <= 1; dx++) {
      Chunk* ch = chunkAt(h.pos.x + dx * CH * RES, h.pos.z + dz * CH * RES); if (!ch) continue;
      for (int id : ch->blds) {
        if (h.pos.y > bTop[id]) continue;
        float* bb = &bBox[id * 4];
        float qx = clampf(h.pos.x, bb[0], bb[1]), qz = clampf(h.pos.z, bb[2], bb[3]);
        vec3 d{h.pos.x - qx, 0, h.pos.z - qz}; float L = length(d);
        if (L < R) { push = push + (L > 1e-3f ? d * ((R - L) / L) : vec3{0, 0, 0}); hit = true; }
      }
    }
  return hit;
}

void heliStep(Heli& h, float dt, const CarInput& in) {
  if (h.crashT > 0) { h.crashT -= dt; h.rotor *= 1.f - dt; if (h.crashT <= 0) heliReset(h, h.home.x, h.home.z, h.homeYaw, false); return; }
  bool wantFly = in.lift > 0.1f || !h.onGround;
  h.rotor += ((wantFly ? 1.f : (h.rotor > 0.05f ? 0.3f : 0.f)) - h.rotor) * dt * 1.2f;
  float hs = length(vec3{h.vel.x, 0, h.vel.z});
  float pitchT = -in.pitch * 0.5f, rollT = in.steer * 0.45f + clampf(h.yawRate * hs * 0.03f, -0.35f, 0.35f);
  if (h.onGround) pitchT = rollT = 0;
  h.pitch += (pitchT - h.pitch) * std::min(1.f, dt * 2.2f);
  h.roll += (rollT - h.roll) * std::min(1.f, dt * 2.2f);
  float yawT = (h.onGround && h.rotor < 0.8f) ? 0.f : in.yaw * 1.3f;
  h.yawRate += (yawT - h.yawRate) * std::min(1.f, dt * 3.f);
  h.yaw += h.yawRate * dt;
  vec3 up = qrot(h.q(), {0, 1, 0});
  float T = 0;
  if (!(h.onGround && in.lift < 0.1f)) {
    float agl = h.pos.y - (heightAt(h.pos.x, h.pos.z) < -0.3f ? 0.f : groundAt(h.pos.x, h.pos.z));
    float vyT = in.lift > 0 ? in.lift * 8.f : std::max(in.lift * 6.f, -(0.7f + agl * 0.45f));  // auto-flare near the ground
    float ay = (vyT - h.vel.y) * 2.0f + 9.81f;  // collective holds altitude; input commands climb rate
    T = clampf(ay / std::max(up.y, 0.4f), 0.f, 26.f) * h.rotor * h.rotor;
  }
  vec3 acc = up * T + vec3{0, -9.81f, 0} - h.vel * 0.08f - h.vel * (length(h.vel) * 0.0025f);
  h.vel = h.vel + acc * dt; h.pos = h.pos + h.vel * dt;
  h.pos.x = clampf(h.pos.x, 30, (MW - 4) * RES); h.pos.z = clampf(h.pos.z, zOf(3), zOf(MH - 4)); h.pos.y = std::min(h.pos.y, 1500.f);
  bool water = heightAt(h.pos.x, h.pos.z) < -0.3f;
  float floorY = water ? 0.f : groundAt(h.pos.x, h.pos.z);
  if (h.pos.y <= floorY) {
    if (water || h.vel.y < -7.f || fabsf(h.pitch) > 0.6f || fabsf(h.roll) > 0.6f) { h.pos.y = floorY; crashOut(h); return; }
    h.pos.y = floorY; h.vel.y = std::max(0.f, h.vel.y);
    h.vel.x *= std::max(0.f, 1.f - dt * 6.f); h.vel.z *= std::max(0.f, 1.f - dt * 6.f); h.onGround = true;
  } else if (h.pos.y > floorY + 0.15f) h.onGround = false;
  vec3 push;
  if (!h.onGround && obstacleHit(h, push)) {
    if (hs > 6.f) { crashOut(h); return; }  // rotor strike
    h.pos = h.pos + push; vec3 n = normalize(push); float vn = dot(h.vel, n); if (vn < 0) h.vel = h.vel - n * vn;
  }
  h.rotorAng += h.rotor * 42.f * dt; h.tailAng += h.rotor * 130.f * dt;
  h.crash = std::max(0.f, h.crash - dt * 20.f);
}
