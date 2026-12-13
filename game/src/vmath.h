#pragma once
#include <cmath>

struct vec3 { float x, y, z; };
inline vec3 operator+(vec3 a, vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline vec3 operator-(vec3 a, vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline vec3 operator*(vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline vec3 operator-(vec3 a) { return {-a.x, -a.y, -a.z}; }
inline float dot(vec3 a, vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline vec3 cross(vec3 a, vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float length(vec3 a) { return std::sqrt(dot(a, a)); }
inline vec3 normalize(vec3 a) { float l = length(a); return l > 1e-6f ? a * (1.0f / l) : vec3{0, 1, 0}; }
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
inline vec3 lerp(vec3 a, vec3 b, float t) { return a + (b - a) * t; }
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Column-major 4x4, m[col*4+row] (OpenGL layout)
struct mat4 { float m[16]; };
inline mat4 identity() { mat4 r{}; r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1; return r; }
inline mat4 operator*(const mat4& a, const mat4& b) {
  mat4 r{};
  for (int c = 0; c < 4; c++)
    for (int rr = 0; rr < 4; rr++) {
      float s = 0;
      for (int k = 0; k < 4; k++) s += a.m[k * 4 + rr] * b.m[c * 4 + k];
      r.m[c * 4 + rr] = s;
    }
  return r;
}
inline mat4 perspective(float fovy, float aspect, float n, float f) {
  mat4 r{}; float t = 1.0f / std::tan(fovy / 2);
  r.m[0] = t / aspect; r.m[5] = t; r.m[10] = (f + n) / (n - f); r.m[11] = -1; r.m[14] = 2 * f * n / (n - f);
  return r;
}
inline mat4 lookAt(vec3 eye, vec3 c, vec3 up) {
  vec3 f = normalize(c - eye), s = normalize(cross(f, up)), u = cross(s, f);
  mat4 r = identity();
  r.m[0] = s.x; r.m[4] = s.y; r.m[8] = s.z;
  r.m[1] = u.x; r.m[5] = u.y; r.m[9] = u.z;
  r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z;
  r.m[12] = -dot(s, eye); r.m[13] = -dot(u, eye); r.m[14] = dot(f, eye);
  return r;
}
inline mat4 translate(vec3 t) { mat4 r = identity(); r.m[12] = t.x; r.m[13] = t.y; r.m[14] = t.z; return r; }
inline mat4 basis(vec3 x, vec3 y, vec3 z, vec3 p) {
  mat4 r = identity();
  r.m[0] = x.x; r.m[1] = x.y; r.m[2] = x.z;
  r.m[4] = y.x; r.m[5] = y.y; r.m[6] = y.z;
  r.m[8] = z.x; r.m[9] = z.y; r.m[10] = z.z;
  r.m[12] = p.x; r.m[13] = p.y; r.m[14] = p.z;
  return r;
}
inline mat4 rotX(float a) { mat4 r = identity(); float c = std::cos(a), s = std::sin(a); r.m[5] = c; r.m[6] = s; r.m[9] = -s; r.m[10] = c; return r; }
inline mat4 rotY(float a) { mat4 r = identity(); float c = std::cos(a), s = std::sin(a); r.m[0] = c; r.m[2] = -s; r.m[8] = s; r.m[10] = c; return r; }

inline mat4 inverse(const mat4& M) {
  const float* m = M.m; float inv[16];
  inv[0] = m[5]*m[10]*m[15]-m[5]*m[11]*m[14]-m[9]*m[6]*m[15]+m[9]*m[7]*m[14]+m[13]*m[6]*m[11]-m[13]*m[7]*m[10];
  inv[4] = -m[4]*m[10]*m[15]+m[4]*m[11]*m[14]+m[8]*m[6]*m[15]-m[8]*m[7]*m[14]-m[12]*m[6]*m[11]+m[12]*m[7]*m[10];
  inv[8] = m[4]*m[9]*m[15]-m[4]*m[11]*m[13]-m[8]*m[5]*m[15]+m[8]*m[7]*m[13]+m[12]*m[5]*m[11]-m[12]*m[7]*m[9];
  inv[12] = -m[4]*m[9]*m[14]+m[4]*m[10]*m[13]+m[8]*m[5]*m[14]-m[8]*m[6]*m[13]-m[12]*m[5]*m[10]+m[12]*m[6]*m[9];
  inv[1] = -m[1]*m[10]*m[15]+m[1]*m[11]*m[14]+m[9]*m[2]*m[15]-m[9]*m[3]*m[14]-m[13]*m[2]*m[11]+m[13]*m[3]*m[10];
  inv[5] = m[0]*m[10]*m[15]-m[0]*m[11]*m[14]-m[8]*m[2]*m[15]+m[8]*m[3]*m[14]+m[12]*m[2]*m[11]-m[12]*m[3]*m[10];
  inv[9] = -m[0]*m[9]*m[15]+m[0]*m[11]*m[13]+m[8]*m[1]*m[15]-m[8]*m[3]*m[13]-m[12]*m[1]*m[11]+m[12]*m[3]*m[9];
  inv[13] = m[0]*m[9]*m[14]-m[0]*m[10]*m[13]-m[8]*m[1]*m[14]+m[8]*m[2]*m[13]+m[12]*m[1]*m[10]-m[12]*m[2]*m[9];
  inv[2] = m[1]*m[6]*m[15]-m[1]*m[7]*m[14]-m[5]*m[2]*m[15]+m[5]*m[3]*m[14]+m[13]*m[2]*m[7]-m[13]*m[3]*m[6];
  inv[6] = -m[0]*m[6]*m[15]+m[0]*m[7]*m[14]+m[4]*m[2]*m[15]-m[4]*m[3]*m[14]-m[12]*m[2]*m[7]+m[12]*m[3]*m[6];
  inv[10] = m[0]*m[5]*m[15]-m[0]*m[7]*m[13]-m[4]*m[1]*m[15]+m[4]*m[3]*m[13]+m[12]*m[1]*m[7]-m[12]*m[3]*m[5];
  inv[14] = -m[0]*m[5]*m[14]+m[0]*m[6]*m[13]+m[4]*m[1]*m[14]-m[4]*m[2]*m[13]-m[12]*m[1]*m[6]+m[12]*m[2]*m[5];
  inv[3] = -m[1]*m[6]*m[11]+m[1]*m[7]*m[10]+m[5]*m[2]*m[11]-m[5]*m[3]*m[10]-m[9]*m[2]*m[7]+m[9]*m[3]*m[6];
  inv[7] = m[0]*m[6]*m[11]-m[0]*m[7]*m[10]-m[4]*m[2]*m[11]+m[4]*m[3]*m[10]+m[8]*m[2]*m[7]-m[8]*m[3]*m[6];
  inv[11] = -m[0]*m[5]*m[11]+m[0]*m[7]*m[9]+m[4]*m[1]*m[11]-m[4]*m[3]*m[9]-m[8]*m[1]*m[7]+m[8]*m[3]*m[5];
  inv[15] = m[0]*m[5]*m[10]-m[0]*m[6]*m[9]-m[4]*m[1]*m[10]+m[4]*m[2]*m[9]+m[8]*m[1]*m[6]-m[8]*m[2]*m[5];
  float det = m[0]*inv[0]+m[1]*inv[4]+m[2]*inv[8]+m[3]*inv[12];
  mat4 r; float id = det != 0 ? 1.0f / det : 0;
  for (int i = 0; i < 16; i++) r.m[i] = inv[i] * id;
  return r;
}

struct Frustum {
  float p[6][4];
  void from(const mat4& M) {
    const float* m = M.m;
    for (int i = 0; i < 3; i++)
      for (int s = 0; s < 2; s++) {
        float sg = s ? -1.f : 1.f; float* q = p[i * 2 + s];
        for (int k = 0; k < 4; k++) q[k] = m[k * 4 + 3] + sg * m[k * 4 + i];
      }
  }
  bool box(vec3 mn, vec3 mx) const {
    for (auto& q : p) {
      vec3 v{q[0] > 0 ? mx.x : mn.x, q[1] > 0 ? mx.y : mn.y, q[2] > 0 ? mx.z : mn.z};
      if (q[0] * v.x + q[1] * v.y + q[2] * v.z + q[3] < 0) return false;
    }
    return true;
  }
};

// ---- quaternions (rigid-body orientation)
struct quat { float w, x, y, z; };
inline quat qmul(quat a, quat b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
inline quat qnorm(quat q) { float l = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z); return {q.w / l, q.x / l, q.y / l, q.z / l}; }
inline quat qaxis(vec3 a, float ang) { float s = std::sin(ang / 2); return {std::cos(ang / 2), a.x * s, a.y * s, a.z * s}; }
inline vec3 qrot(quat q, vec3 v) {
  vec3 u{q.x, q.y, q.z}; vec3 t = cross(u, v) * 2.f; return v + t * q.w + cross(u, t);
}
inline vec3 qrotInv(quat q, vec3 v) { return qrot({q.w, -q.x, -q.y, -q.z}, v); }
inline quat qintegrate(quat q, vec3 w, float dt) {
  quat d = qmul({0, w.x, w.y, w.z}, q); return qnorm({q.w + 0.5f * dt * d.w, q.x + 0.5f * dt * d.x, q.y + 0.5f * dt * d.y, q.z + 0.5f * dt * d.z});
}
inline mat4 ortho(float l, float r, float b, float t, float n, float f) {
  mat4 m = identity(); m.m[0] = 2 / (r - l); m.m[5] = 2 / (t - b); m.m[10] = -2 / (f - n);
  m.m[12] = -(r + l) / (r - l); m.m[13] = -(t + b) / (t - b); m.m[14] = -(f + n) / (f - n); return m;
}
inline mat4 scaleM(vec3 s) { mat4 m = identity(); m.m[0] = s.x; m.m[5] = s.y; m.m[10] = s.z; return m; }
inline mat4 rotZ(float a) { mat4 r = identity(); float c = std::cos(a), s = std::sin(a); r.m[0] = c; r.m[1] = s; r.m[4] = -s; r.m[5] = c; return r; }
inline vec3 xformP(const mat4& m, vec3 p) { return {m.m[0]*p.x + m.m[4]*p.y + m.m[8]*p.z + m.m[12], m.m[1]*p.x + m.m[5]*p.y + m.m[9]*p.z + m.m[13], m.m[2]*p.x + m.m[6]*p.y + m.m[10]*p.z + m.m[14]}; }
