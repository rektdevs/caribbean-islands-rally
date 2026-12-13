// Speedboat: planar hull dynamics (thrust, planing drag, keel grip, rudder authority that grows with speed and
// prop wash) with buoyant heave, pitch and roll riding the swell. Runs aground in shallow water.
#include "game.h"

float waveH(float x, float z, float t) {
  return 0.14f * sinf(x * 0.045f + t) + 0.07f * sinf((x + z) * 0.13f + t * 1.7f) + 0.12f * cosf(z * 0.05f + t * 1.2f);
}
void boatReset(Boat& b, float x, float z, float yaw) { b = Boat(); b.pos = {x, 0, z}; b.yaw = yaw; }

void boatStep(Boat& b, float dt, const CarInput& in, float t) {
  // propulsion and hull drag (planing hull: drag grows with v^2, top speed ~ 22 m/s)
  float thrust = in.thr * 8.5f - in.brk * 4.0f;
  b.vf += (thrust - 0.017f * b.vf * fabsf(b.vf) - 0.30f * b.vf) * dt;
  b.vs -= b.vs * std::min(1.f, dt * 2.2f);                 // keel resists sideways motion
  b.vs -= b.yawRate * b.vf * 0.10f * dt;                    // stern slides out in hard turns
  float auth = 0.16f + 0.065f * std::min(fabsf(b.vf), 14.f) + 0.18f * fabsf(in.thr);
  float target = clampf(in.steer * auth * (b.vf < -0.3f ? -1.f : 1.f), -0.9f, 0.9f);
  b.yawRate += (target - b.yawRate) * std::min(1.f, dt * 2.0f);
  b.yaw += b.yawRate * dt;
  vec3 v = b.vel(); b.pos.x += v.x * dt; b.pos.z += v.z * dt;
  b.pos.x = clampf(b.pos.x, 30, (MW - 4) * RES); b.pos.z = clampf(b.pos.z, zOf(3), zOf(MH - 4));
  b.rpm += (900 + fabsf(in.thr - in.brk * 0.5f) * 4800 + fabsf(b.vf) * 70 - b.rpm) * std::min(1.f, dt * 4.f);
  b.prop += (b.vf * 2.f + (in.thr - in.brk) * 40.f) * dt;

  // ride the swell: heave/pitch/roll springs toward the wave surface under bow, stern and sides
  vec3 f = b.fwd(), r{-f.z, 0, f.x};
  float wB = waveH(b.pos.x + f.x * 2.5f, b.pos.z + f.z * 2.5f, t), wS = waveH(b.pos.x - f.x * 2.5f, b.pos.z - f.z * 2.5f, t);
  float wL = waveH(b.pos.x - r.x * 1.1f, b.pos.z - r.z * 1.1f, t), wR = waveH(b.pos.x + r.x * 1.1f, b.pos.z + r.z * 1.1f, t);
  float plan = clampf(fabsf(b.vf) / 12.f, 0, 1);
  float hT = (wB + wS) * 0.5f + 0.10f * plan;
  b.heaveV += ((hT - b.pos.y) * 30.f - b.heaveV * 6.f) * dt; b.pos.y += b.heaveV * dt;
  float pitchT = (wB - wS) / 5.f + 0.09f * sinf(plan * 3.14159f) + 0.03f * plan + clampf(thrust - 0.017f * b.vf * fabsf(b.vf), -3, 3) * 0.01f;
  float rollT = clampf(b.yawRate * b.vf * 0.035f, -0.32f, 0.32f) + (wL - wR) / 2.2f;
  b.pitchV += ((pitchT - b.pitch) * 22.f - b.pitchV * 5.f) * dt; b.pitch += b.pitchV * dt;
  b.rollV += ((rollT - b.roll) * 18.f - b.rollV * 4.f) * dt; b.roll += b.rollV * dt;

  // shallows: the keel touches bottom, the boat is pushed back toward deeper water
  float hb = heightAt(b.pos.x + f.x * 2.6f, b.pos.z + f.z * 2.6f), hc = heightAt(b.pos.x, b.pos.z), depthBottom = std::max(hb, hc);
  b.aground = 0;
  if (depthBottom > -0.7f) {
    const float e = 3.f;
    vec3 g{heightAt(b.pos.x + e, b.pos.z) - heightAt(b.pos.x - e, b.pos.z), 0, heightAt(b.pos.x, b.pos.z + e) - heightAt(b.pos.x, b.pos.z - e)};
    vec3 out = length(g) > 1e-4f ? normalize(g) * -1.f : f * -1.f;
    float pen = depthBottom + 0.7f;
    b.pos = b.pos + out * (pen * 6.f * dt);
    if (fabsf(b.vf) > 5.f && b.crash < 1.f) b.crash = fabsf(b.vf);
    float into = dot(v, out * -1.f);
    if (into > 0) { b.vf *= std::max(0.f, 1.f - dt * 6.f); b.vs *= std::max(0.f, 1.f - dt * 6.f); }
    b.aground = pen;
    if (hc > 0.2f) b.pos = b.pos + out * (hc * 4.f * dt);  // beached: slide back into the water
  }
  b.crash = std::max(0.f, b.crash - dt * 20.f);
}
