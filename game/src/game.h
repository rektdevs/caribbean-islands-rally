// Shared declarations for Saint Lucia Rally.
// World space: X = east (m), Y = up (m), Z = south (m) (Z = -north). 1 unit = 1 metre.
#pragma once
#include <emscripten.h>
#include <emscripten/html5.h>
#include <GLES3/gl3.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <vector>
#include <string>
#include <algorithm>
#include "vmath.h"

// ------------------------------------------------------------ settings (set from the JS menu)
struct Settings {
  int quality = 1;      // 0 low, 1 medium, 2 high
  int traffic = 2;      // 0 off, 1 light, 2 normal, 3 busy
  int manual = 0;       // 0 automatic, 1 manual gearbox
  int abs = 1;          // anti-lock brakes
  int assist = 1;       // speed-sensitive steering
  int steerSens = 1;    // 0 low, 1 normal, 2 high
  int autoRes = 1;      // dynamic resolution: lower the render scale when the frame rate drops
};
extern Settings S;

// ------------------------------------------------------------ map
extern int MW, MH;
extern float RES, HMAX;
extern std::vector<float> hgt;
extern std::vector<uint8_t> surf;  // 0 sea,1 forest,2 grass,3 urban,4 bare,5 wetland,10 asphalt,11 gravel
inline float Hc(int c, int r) { c = c < 0 ? 0 : (c >= MW ? MW - 1 : c); r = r < 0 ? 0 : (r >= MH ? MH - 1 : r); return hgt[(size_t)r * MW + c]; }
inline uint8_t Sc(int c, int r) { c = c < 0 ? 0 : (c >= MW ? MW - 1 : c); r = r < 0 ? 0 : (r >= MH ? MH - 1 : r); return surf[(size_t)r * MW + c]; }
inline float colOf(float x) { return x / RES; }
inline float rowOf(float z) { return z / RES + (MH - 1); }
inline float xOf(float c) { return c * RES; }
inline float zOf(float r) { return (r - (MH - 1)) * RES; }
float heightAt(float x, float z);       // smooth (bicubic) terrain height
float groundAt(float x, float z);       // drivable surface: road geometry, verges, terrain + surface roughness
vec3 normalAt(float x, float z);        // smooth terrain normal
vec3 groundNormal(float x, float z);    // normal of groundAt
struct RoadHit { int road = -1; float e = 1e9f, h = 0, hw = 0, d = 0; };  // e = distance beyond the road edge (<0 = on road)
RoadHit roadQuery(float x, float z);
uint8_t surfAt(float x, float z);
inline uint32_t hash2(uint32_t a, uint32_t b) {
  uint32_t h = a * 0x8da6b343u ^ b * 0xd8163841u; h ^= h >> 13; h *= 0x5bd1e995u; h ^= h >> 15; h *= 0x27d4eb2du; h ^= h >> 16; return h;
}
inline float frand(uint32_t h) { return (h & 0xffff) / 65535.f; }

// ------------------------------------------------------------ meshes (lit vertex = pos3 nrm3 col3)
struct Mesh { GLuint vao = 0, vbo = 0; int n = 0; };
void push(std::vector<float>& v, vec3 p, vec3 n, vec3 c);
void litLayout();
Mesh upload(const std::vector<float>& v);
void freeMesh(Mesh& m);
void addBox(std::vector<float>& v, vec3 a, vec3 b, vec3 c);
void addTube(std::vector<float>& v, vec3 a, vec3 b, float r0, float r1, int seg, vec3 c, bool caps = true);
void addBlob(std::vector<float>& v, vec3 ctr, vec3 rad, vec3 c, int su = 6, int sv = 3);
const vec3 PAINT{1, 0, 1};  // vertex colour key: replaced by body paint / livery in the shader
const vec3 GLASS{0.05f, 0.07f, 0.09f};

// ------------------------------------------------------------ world chunks
const int CH = 64;
enum { T_BROAD, T_PALM, T_TALL, T_BUSH, T_NUM };
struct Chunk {
  int cx, cz; float minH = 1e9f, maxH = -1e9f; bool land = false;
  float lod = -1; GLuint vao = 0, vbo = 0, ibo = 0; int nIdx = 0; float dmin = 0;
  std::vector<int> segs, blds, roads;  // segs: (road, segment) pairs whose midpoint is in this chunk
  int detail = 0; GLuint rvao = 0, rvbo = 0; int rN = 0, vN = 0;
  GLuint tvao[T_NUM] = {0}, tvbo[T_NUM] = {0}; int tN[T_NUM] = {0};
  Mesh bm;
};
extern int NCX, NCZ;
extern std::vector<Chunk> chunks;
Chunk* chunkAt(float x, float z);
bool treeAt(int c, int r, bool sparse, float* o, int& species);  // o: x,y,z,scale,hscale,var
extern Mesh treeMesh[T_NUM], treeFar[T_NUM];
void loadWorld();
int updateLod(const std::vector<vec3>& cams, bool all);  // returns chunks rebuilt
// distant terrain: a few large static tiles (80 m grid) drawn in the far pass instead of hundreds of chunks
struct FarTile { GLuint vao = 0, vbo = 0, ibo = 0; int nIdx = 0; vec3 mn, mx; };
extern std::vector<FarTile> farTiles;
void buildFarTiles();
extern float lodScale;

// buildings
extern std::vector<float> bPts, bBox, bHt;
extern std::vector<int> bStart, bCnt;

// road graph (for traffic)
struct Road { uint8_t gravel, major; float width, len; std::vector<vec3> p; std::vector<float> d; int n0, n1; };
extern std::vector<Road> roads;
extern std::vector<std::vector<int>> nodeRoads;

// spawns & stages
struct Spawn { float x, n, hd; std::string name; };
struct Stage { float len, gravel, hd; std::vector<vec3> cps; };
extern std::vector<Spawn> spawns;
extern std::vector<Stage> stages;

// ------------------------------------------------------------ player car
// One input frame for any vehicle. Car: thr/brk/steer/hb. Boat: thr/brk/steer. Helicopter: pitch/steer(roll)/yaw/lift.
struct CarInput { float thr = 0, brk = 0, steer = 0, pitch = 0, yaw = 0, lift = 0; bool hb = false, digital = true; };
struct Car {
  vec3 pos{0, 0, 0}, vel{0, 0, 0}, w{0, 0, 0}; quat q{1, 0, 0, 0};
  float steer = 0, rpm = 900, shiftT = 0, holdT = 0; int gear = 1;
  float x[4] = {0}, len[4] = {0.37f, 0.37f, 0.37f, 0.37f}, spin[4] = {0}, wspd[4] = {0};
  bool contact[4] = {false}; float slipAmt = 0, crash = 0, waterT = 0, upsideT = 0, bumpT = 0;
  uint8_t surf = 1;
  vec3 safePos{0, 0, 0}; float safeYaw = 0, safeT = 0;
  vec3 right() const { return qrot(q, {1, 0, 0}); }
  vec3 up() const { return qrot(q, {0, 1, 0}); }
  vec3 fwd() const { return qrot(q, {0, 0, -1}); }
  float yaw() const { vec3 f = fwd(); return atan2f(f.x, -f.z); }
};
extern const vec3 COM;            // centre of mass in model space (model: y = 0 at ground, -Z forward)
extern const vec3 HARD[4];        // suspension hardpoints, model space: FL FR RL RR
const float WHEEL_R = 0.34f;
void carReset(Car& car, float x, float z, float yaw);
void carStep(Car& car, float dt, const CarInput& in);
void carShift(Car& car, int d);
float carImpulse(Car& car, vec3 point, vec3 n, float depth, vec3 otherVel, float otherMass);  // returns impulse

// ------------------------------------------------------------ boat (planar hull dynamics + buoyant heave/pitch/roll)
struct Boat {
  vec3 pos{0, 0, 0}; float yaw = 0, vf = 0, vs = 0, yawRate = 0, heaveV = 0, pitch = 0, roll = 0, pitchV = 0, rollV = 0;
  float rpm = 800, prop = 0, aground = 0, crash = 0;
  struct WakePt { float x, z, rx, rz, t, v; };
  std::vector<WakePt> wake; float wakeT = 0;  // stern track, newest last
  vec3 fwd() const { return {sinf(yaw), 0, -cosf(yaw)}; }
  vec3 vel() const { vec3 f = fwd(); return f * vf + vec3{-f.z, 0, f.x} * vs; }
};
void boatReset(Boat& b, float x, float z, float yaw);
void boatStep(Boat& b, float dt, const CarInput& in, float t);
float waveH(float x, float z, float t);

// ------------------------------------------------------------ helicopter (attitude-stabilised, altitude-hold collective)
struct Heli {
  vec3 pos{0, 0, 0}, vel{0, 0, 0}; float yaw = 0, pitch = 0, roll = 0, yawRate = 0, rotor = 0, rotorAng = 0, tailAng = 0;
  bool onGround = true; float crashT = 0, crash = 0; vec3 home{0, 0, 0}; float homeYaw = 0;
  quat q() const { return qnorm(qmul(qmul(qaxis({0, 1, 0}, -yaw), qaxis({1, 0, 0}, pitch)), qaxis({0, 0, 1}, -roll))); }
};
void heliReset(Heli& h, float x, float z, float yaw, bool setHome);
void heliStep(Heli& h, float dt, const CarInput& in);
extern std::vector<Spawn> boatSpawns, heliSpawns;
extern std::vector<float> bTop;  // building roof heights (for helicopter collisions)

// ------------------------------------------------------------ traffic
struct VehType { Mesh body; float hl, hw, wx, wzF, wzR, R; };
extern VehType vtypes[5];
struct TrafficCar {
  int road, dir, type; float s, speed, stuckT = 0, ghostT = 0, spin = 0; vec3 paint, pos, fwd, up;
  vec3 knock{0, 0, 0}, knockV{0, 0, 0};
};
extern std::vector<TrafficCar> traffic;
struct Actor { vec3 pos; Car* car; };  // players' vehicles that traffic should avoid (car != null: can be hit)
void trafficUpdate(float dt, bool enabled, const std::vector<vec3>& cams, const std::vector<vec3>& camFwds, const std::vector<Actor>& actors);
void trafficClear();

// ------------------------------------------------------------ models
extern Mesh boatHull, boatProp, heliBody, heliRotor, heliTail, padMesh, wheelPlain, carBody, carGlass, carDetail, carInterior, carSteering, wheelMesh, caliperMesh, gateMesh, finishMesh;
void buildModels();
