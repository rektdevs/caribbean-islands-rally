// Saint Lucia Rally — main loop, rendering, cameras, input, stages.
#include "game.h"
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#include "stb_image.h"



// ------------------------------------------------------------ shaders
static GLuint compile(GLenum t, const std::string& src) {
  GLuint s = glCreateShader(t); const char* p = src.c_str(); glShaderSource(s, 1, &p, nullptr); glCompileShader(s);
  GLint ok; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
  if (!ok) { char log[4096]; glGetShaderInfoLog(s, 4096, nullptr, log); printf("shader error: %s\n", log); }
  return s;
}
static const char* HDR = "#version 300 es\nprecision highp float;\nprecision highp sampler2DShadow;\n";
static const char* COMMON = R"(
uniform vec3 uCam; uniform vec3 uSun; uniform vec3 uFogCol; uniform float uFogDen; uniform float uTime;
uniform sampler2DShadow uShadow; uniform mat4 uShadowVP; uniform float uShadowOn; uniform float uShadowTexel;
vec3 fogit(vec3 c, vec3 w){ float d=length(w-uCam); float f=1.0-exp(-pow(d*uFogDen,1.5)); return mix(c,uFogCol,clamp(f,0.,1.)); }
float shadowAt(vec3 w, vec3 n){
  if(uShadowOn<0.5) return 1.0;
  vec4 p=uShadowVP*vec4(w+n*0.10,1.0); vec3 q=p.xyz/p.w*0.5+0.5;
  if(q.x<0.0||q.x>1.0||q.y<0.0||q.y>1.0||q.z>1.0) return 1.0;
  float s=0.0;
  for(int i=0;i<4;i++){ vec2 o=(vec2(float(i%2),float(i/2))-0.5)*1.4*uShadowTexel; s+=texture(uShadow,vec3(q.xy+o,q.z-0.0006)); }
  vec2 e=min(q.xy,1.0-q.xy); return mix(1.0,s*0.25,smoothstep(0.0,0.08,min(e.x,e.y)));
}
vec3 light(vec3 c, vec3 n, float sh){ float d=max(dot(n,uSun),0.0); float hemi=0.55+0.45*n.y; return c*(d*sh*vec3(1.08,1.0,0.86)+hemi*vec3(0.32,0.39,0.50)); }
float hsh(vec2 p){ p=mod(p,512.); return fract(sin(dot(p,vec2(127.1,311.7)))*43758.5453); }
float vnoise(vec2 p){ vec2 i=floor(p), f=fract(p); f=f*f*(3.-2.*f); return mix(mix(hsh(i),hsh(i+vec2(1,0)),f.x),mix(hsh(i+vec2(0,1)),hsh(i+vec2(1,1)),f.x),f.y); }
)";
static const char* LIT_VS = R"(
layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNrm; layout(location=2) in vec3 aCol;
layout(location=3) in vec4 iPos; layout(location=4) in vec2 iVar;
uniform mat4 uVP; uniform mat4 uModel; uniform int uInst; uniform float uTime;
out vec3 vN; out vec3 vC; out vec3 vW; out vec3 vL;
void main(){
  vec3 p=aPos, n=aNrm, c=aCol; vec4 w; vL=aPos;
  if(uInst==1){
    float a=iVar.y*6.2831; mat2 R=mat2(cos(a),-sin(a),sin(a),cos(a));
    p.xz=R*p.xz; n.xz=R*n.xz; p*=vec3(iPos.w,iPos.w*iVar.x,iPos.w);
    p.x+=sin(uTime*1.3+iPos.x*0.07+iPos.z*0.05)*0.012*p.y*p.y/(1.0+p.y);
    w=vec4(iPos.xyz+p,1.); c*=0.72+0.56*fract(iVar.y*7.13);
  } else { w=uModel*vec4(p,1.); n=mat3(uModel)*n; }
  vN=n; vC=c; vW=w.xyz; gl_Position=uVP*w;
})";
static const char* LIT_FS = R"(
in vec3 vN; in vec3 vC; in vec3 vW; in vec3 vL; out vec4 o;
uniform int uMode; uniform vec3 uPaint; uniform int uLivery;
vec3 livery(vec3 p){
  vec3 c=vec3(0.96,0.96,0.97);
  if(p.y<0.50+(p.z+2.1)*0.05) c=vec3(0.04,0.20,0.60);
  float s=p.y-0.60-(p.z+2.1)*0.09;
  if(abs(s)<0.05) c=vec3(0.86,0.08,0.06);
  if(abs(s-0.10)<0.022) c=vec3(0.98,0.74,0.10);
  if(p.y>1.40) c=vec3(0.04,0.20,0.60);
  if(abs(p.x)<0.10 && p.z<-0.7 && p.y>0.8) c=vec3(0.05,0.05,0.06);
  vec2 d=vec2(p.z-0.25,p.y-0.70); if(abs(p.x)>0.84 && length(d)<0.17) c=length(d)<0.15?vec3(1.0):vec3(0.05);
  return c;
}
void main(){
  vec3 n=normalize(vN); vec3 c=vC; float spec=0.0;
  bool key=vC.r>0.99&&vC.g<0.01&&vC.b>0.99;
  if(uMode==3){ if(key) c=(uLivery==1)?livery(vL):uPaint; spec=key?1.0:((c.r<0.1&&c.b<0.12)?1.6:0.15); }
  else if(uMode==1){ vec2 q=vW.xz; float nz=vnoise(q*0.35)*0.55+vnoise(q*1.9)*0.3+vnoise(q*7.0)*0.15; c*=0.78+0.44*nz; }
  else if(uMode==2 && abs(n.y)<0.3){
    float along=dot(vW.xz,vec2(-n.z,n.x)); float fl=fract((vW.y-0.4)/3.1), col=fract(along/2.7);
    if(col>0.28&&col<0.72&&fl>0.32&&fl<0.78){ c=vec3(0.16,0.20,0.25); spec=0.8; }
    if(fl<0.05) c*=0.85;
  }
  float sh=shadowAt(vW,n); vec3 col=light(c,n,sh);
  if(spec>0.0){ vec3 v=normalize(uCam-vW), h=normalize(uSun+v);
    col+=vec3(1.0,0.97,0.9)*pow(max(dot(n,h),0.0),70.0)*0.7*spec*sh;
    float fr=pow(1.0-max(dot(n,v),0.0),4.0); col=mix(col,mix(uFogCol,vec3(0.35,0.55,0.85),max(n.y,0.0)),fr*0.45*spec); }
  o=vec4(fogit(col,vW),1.);
})";
static const char* DEPTH_FS = "out vec4 o; void main(){ o=vec4(1.0); }";
static const char* ROAD_VS = R"(
layout(location=0) in vec3 aPos; layout(location=1) in vec2 aUV; layout(location=2) in float aT;
uniform mat4 uVP; out vec2 vUV; out float vT; out vec3 vW;
void main(){ vUV=aUV; vT=aT; vW=aPos; gl_Position=uVP*vec4(aPos,1.); })";
static const char* ROAD_FS = R"(
in vec2 vUV; in float vT; in vec3 vW; out vec4 o;
void main(){
  float u=vUV.x, v=vUV.y; vec2 q=vW.xz; float nz=vnoise(q*2.0)*0.5+vnoise(q*9.0)*0.3+vnoise(q*31.0)*0.2; vec3 c;
  vec3 n=normalize(cross(dFdx(vW),dFdy(vW))); if(n.y<0.0) n=-n;
  if(vT>2.5){  // verge: loose shoulder fading into grass
    float t=clamp(u-1.0,0.0,1.0);
    vec3 dirt=(vT>3.5?vec3(0.52,0.43,0.30):vec3(0.46,0.42,0.35))*(0.82+0.36*nz);
    c=mix(dirt,vec3(0.30,0.40,0.16)*(0.8+0.4*nz),smoothstep(0.15,0.85,t+0.25*(nz-0.5)));
    o=vec4(fogit(light(c,n,shadowAt(vW,n)),vW),1.); return;
  }
  if(vT>0.5&&vT<1.5){
    c=vec3(0.58,0.47,0.33)*(0.80+0.40*nz);
    float rut=smoothstep(0.16,0.0,abs(abs(u)-0.42)); c*=1.0-0.30*rut;
    c=mix(c,vec3(0.34,0.40,0.20)*(0.8+0.4*nz),smoothstep(0.14,0.0,abs(u))*0.55);
    c=mix(c,vec3(0.36,0.40,0.22),smoothstep(0.72,1.0,abs(u))*0.75);
  } else {
    c=vec3(0.21,0.21,0.22)*(0.86+0.28*nz);
    float wear=smoothstep(0.2,0.0,abs(abs(u)-0.5)); c*=1.0-0.08*wear;
    if(vT>1.5){ if(abs(u)>0.84&&abs(u)<0.90) c=vec3(0.85); if(abs(u)<0.03&&fract(v/12.)<0.5) c=vec3(0.92,0.80,0.30); }
    if(abs(u)>0.90&&abs(u)<0.95) c=vec3(0.78);
  }
  o=vec4(fogit(light(c,n,shadowAt(vW,n)),vW),1.);
})";
static const char* SEA_VS = R"(
layout(location=0) in vec3 aPos; uniform mat4 uVP; uniform vec3 uSea; out vec3 vW;  // uSea: centre x, z and half-size
void main(){ vW=vec3(uSea.x+aPos.x*uSea.z,0.0,uSea.y+aPos.z*uSea.z); gl_Position=uVP*vec4(vW,1.); })";
static const char* SEA_FS = R"(
in vec3 vW; out vec4 o;
void main(){
  vec2 q=mod(vW.xz,8192.); float t=uTime;
  vec3 n=normalize(vec3(sin(q.x*0.045+t)*0.05+sin((q.x+q.y)*0.13+t*1.7)*0.025+sin(q.x*0.7+t*3.)*0.01, 1.0,
                        cos(q.y*0.05+t*1.2)*0.05+sin((q.x-q.y)*0.21+t*2.1)*0.02+cos(q.y*0.8+t*2.7)*0.01));
  vec3 v=normalize(uCam-vW); float fr=pow(1.0-max(dot(n,v),0.0),4.0);
  vec3 c=mix(vec3(0.02,0.25,0.36),vec3(0.55,0.72,0.86),fr*0.85);
  vec3 h=normalize(uSun+v); c+=vec3(1.0,0.95,0.8)*pow(max(dot(n,h),0.0),180.0)*1.4;
  o=vec4(fogit(c,vW),1.);
})";
static const char* WAKE_VS = R"(
layout(location=0) in vec3 aPos; layout(location=1) in vec2 aUA; layout(location=2) in float aK;
uniform mat4 uVP; out vec3 vW; out vec2 vUA; out float vK;
void main(){ vW=aPos; vUA=aUA; vK=aK; gl_Position=uVP*vec4(aPos,1.); })";
static const char* WAKE_FS = R"(
in vec3 vW; in vec2 vUA; in float vK; out vec4 o;
void main(){
  float u=abs(vUA.x), a=vUA.y;
  float n=vnoise(vW.xz*1.6+vec2(uTime*0.4,0.0))*0.6+vnoise(vW.xz*5.0-vec2(0.0,uTime*0.7))*0.4;
  float foam=vK<0.5 ? smoothstep(0.25,0.7,n*0.8+(1.0-u)*0.45)   // churned prop wash
                    : smoothstep(0.35,0.75,n*0.6+(1.0-u)*0.55); // breaking wake crest
  float alpha=a*foam*pow(1.0-u,0.6);
  vec3 c=vec3(0.90,0.94,0.96)*(0.75+0.25*max(dot(vec3(0,1,0),uSun),0.0));
  float d=length(vW-uCam); float f=1.0-exp(-pow(d*uFogDen,1.5));
  o=vec4(mix(c,uFogCol,f),alpha*(1.0-f));
})";
static const char* SKY_VS = R"(
layout(location=0) in vec2 aP; out vec2 vP; void main(){ vP=aP; gl_Position=vec4(aP,0.9999,1.); })";
static const char* SKY_FS = R"(
in vec2 vP; out vec4 o; uniform mat4 uInvVP;
void main(){
  vec4 p=uInvVP*vec4(vP,1.,1.); vec3 d=normalize(p.xyz/p.w-uCam);
  vec3 c=mix(uFogCol,vec3(0.24,0.46,0.80),pow(clamp(d.y,0.,1.),0.55));
  if(d.y>0.0){
    vec2 uv=d.xz/(d.y+0.12)*1.2+vec2(uTime*0.004,uTime*0.002);
    float cl=vnoise(uv*1.5)*0.5+vnoise(uv*3.1)*0.3+vnoise(uv*6.7)*0.2;
    cl=smoothstep(0.52,0.80,cl)*smoothstep(0.0,0.18,d.y);
    c=mix(c,vec3(1.0,0.99,0.97)*(0.85+0.15*dot(d,uSun)),cl*0.85);
  }
  c+=vec3(1.0,0.9,0.7)*pow(max(dot(d,uSun),0.),300.)*2.0+vec3(1.,0.8,0.5)*pow(max(dot(d,uSun),0.),8.)*0.16;
  o=vec4(c,1.);
})";
struct Prog {
  GLuint id; GLint uVP, uModel, uInst, uCam, uSun, uFogCol, uFogDen, uTime, uInvVP, uMode, uPaint, uLivery, uShadow, uShadowVP, uShadowOn, uShadowTexel;
};
static Prog mk(const char* vs, const char* fs) {
  Prog p; p.id = glCreateProgram();
  glAttachShader(p.id, compile(GL_VERTEX_SHADER, std::string(HDR) + vs));
  glAttachShader(p.id, compile(GL_FRAGMENT_SHADER, std::string(HDR) + COMMON + fs));
  glLinkProgram(p.id); GLint ok; glGetProgramiv(p.id, GL_LINK_STATUS, &ok);
  if (!ok) { char log[4096]; glGetProgramInfoLog(p.id, 4096, nullptr, log); printf("link error: %s\n", log); }
  auto L = [&](const char* n) { return glGetUniformLocation(p.id, n); };
  p.uVP = L("uVP"); p.uModel = L("uModel"); p.uInst = L("uInst"); p.uCam = L("uCam"); p.uSun = L("uSun"); p.uFogCol = L("uFogCol");
  p.uFogDen = L("uFogDen"); p.uTime = L("uTime"); p.uInvVP = L("uInvVP"); p.uMode = L("uMode"); p.uPaint = L("uPaint"); p.uLivery = L("uLivery");
  p.uShadow = L("uShadow"); p.uShadowVP = L("uShadowVP"); p.uShadowOn = L("uShadowOn"); p.uShadowTexel = L("uShadowTexel");
  glUseProgram(p.id); glUniform1i(p.uShadow, 0);
  return p;
}
static Prog litP, depthP, roadP, seaP, skyP, wakeP;
// ---- frame statistics (read by the page with perf_ptr): timings in ms, draw calls, triangles
static float PERF[24]; static double perfDraws = 0, perfTris = 0; static int perfCat = 0; static double perfCatDraws[8];  // 0 sky/sea/misc 1 terrain-far 2 terrain-near 3 trees 4 buildings 5 roads 6 shadow 7 vehicles
static inline void DA(GLenum m, GLint f, GLsizei n) { perfCatDraws[perfCat]++; perfDraws++; perfTris += n / 3; glDrawArrays(m, f, n); }
static inline void DE(GLenum m, GLsizei n, GLenum t, const void* o) { perfCatDraws[perfCat]++; perfDraws++; perfTris += n / 3; glDrawElements(m, n, t, o); }
static inline void DAI(GLenum m, GLint f, GLsizei n, GLsizei inst) { perfCatDraws[perfCat]++; perfDraws++; perfTris += (double)n / 3 * inst; glDrawArraysInstanced(m, f, n, inst); } static GLuint wakeVao = 0, wakeVbo = 0;


// ------------------------------------------------------------ players
enum { VEH_CAR, VEH_BOAT, VEH_HELI };
enum { V_CHASE, V_FAR, V_HOOD, V_BUMPER, V_COCKPIT, V_HELI, V_TV, V_NUM };
struct Cam {
  int view = V_CHASE; float yaw = 0, fov = 1.1f, oYaw = 0, oPitch = 0, zoom = 1, idleT = 10;
  vec3 pos{0, 0, 0}, look{0, 0, -1}, up{0, 1, 0}, vel{0, 0, 0}, tvPos{0, 0, 0}; bool init = false, tvSet = false;
};
struct Player {
  int veh = VEH_CAR; Car car; Boat boat; Heli heli; CarInput in; float steerTarget = 0; bool lookBack = false;
  Cam cam; int nextCp = 0; double stageT = 0; bool done = false; float hud[40] = {0};
};
static Player P[2]; static int nP = 1;

static int cw = 0, chh = 0;
static GLuint seaVao, skyVao, shadowFbo = 0, shadowTex = 0; static int shadowSize = -1; static mat4 shadowVP = identity();
static vec3 SUN = normalize(vec3{0.45f, 0.72f, 0.38f}); static const vec3 FOG{0.70f, 0.79f, 0.88f};
static double lastT = 0, accT = 0, timeS = 0;
static bool paused = false; static int mode = 0;  // 0 title (attract), 1 playing
static int stageIdx = -1, stageState = 0; static double countdown = 0;  // 0 none, 1 countdown, 2 running, 3 all finished
static vec3 viewCam{0, 0, 0}; static float fpsAvg = 60; static int qualityApplied = -1;

static vec3 ppos(const Player& p) { return p.veh == VEH_CAR ? p.car.pos : p.veh == VEH_BOAT ? p.boat.pos : p.heli.pos; }
static vec3 pvel(const Player& p) { return p.veh == VEH_CAR ? p.car.vel : p.veh == VEH_BOAT ? p.boat.vel() : p.heli.vel; }
static float pyaw(const Player& p) { return p.veh == VEH_CAR ? p.car.yaw() : p.veh == VEH_BOAT ? p.boat.yaw : p.heli.yaw; }
static mat4 carMatrix(const Car& c) { vec3 r = c.right(), u = c.up(), f = c.fwd(); return basis(r, u, -f, c.pos) * translate(-COM); }
static mat4 boatMatrix(const Boat& b) {
  quat q = qnorm(qmul(qmul(qaxis({0, 1, 0}, -b.yaw), qaxis({1, 0, 0}, b.pitch)), qaxis({0, 0, 1}, -b.roll)));
  return basis(qrot(q, {1, 0, 0}), qrot(q, {0, 1, 0}), qrot(q, {0, 0, 1}), b.pos);
}
static mat4 heliMatrix(const Heli& h) { quat q = h.q(); return basis(qrot(q, {1, 0, 0}), qrot(q, {0, 1, 0}), qrot(q, {0, 0, 1}), h.pos); }
static mat4 pMatrix(const Player& p) { return p.veh == VEH_CAR ? carMatrix(p.car) : p.veh == VEH_BOAT ? boatMatrix(p.boat) : heliMatrix(p.heli); }

// placement helpers
static int nearestSpawn(const std::vector<Spawn>& v, float x, float n) {
  int best = 0; float bd = 1e18f;
  for (size_t i = 0; i < v.size(); i++) { float d = (v[i].x - x) * (v[i].x - x) + (v[i].n - n) * (v[i].n - n); if (d < bd) { bd = d; best = i; } }
  return best;
}
static void nearestRoadPoint(vec3 at, vec3& out, float& hd) {
  float bd = 1e18f; out = at; hd = 0;
  for (auto& r : roads) {
    if (r.gravel && r.len < 50) continue;
    for (size_t i = 0; i + 1 < r.p.size(); i += 2) {
      float d = (r.p[i].x - at.x) * (r.p[i].x - at.x) + (r.p[i].z - at.z) * (r.p[i].z - at.z);
      if (d < bd) { bd = d; out = r.p[i]; hd = atan2f(r.p[i + 1].x - r.p[i].x, -(r.p[i + 1].z - r.p[i].z)); }
    }
  }
}
static void placeVehicle(Player& p, int veh, float x, float z, float yaw) {
  p.veh = veh; p.cam.init = false; p.cam.tvSet = false;
  if (veh == VEH_CAR) carReset(p.car, x, z, yaw);
  else if (veh == VEH_BOAT) boatReset(p.boat, x, z, yaw);
  else heliReset(p.heli, x, z, yaw, true);
}
static void resetPlayer(Player& p) {
  if (p.veh == VEH_CAR) { carReset(p.car, p.car.safePos.x, p.car.safePos.z, p.car.safeYaw); }
  else if (p.veh == VEH_BOAT) { int i = nearestSpawn(boatSpawns, p.boat.pos.x, -p.boat.pos.z); boatReset(p.boat, boatSpawns[i].x, -boatSpawns[i].n, boatSpawns[i].hd); }
  else heliReset(p.heli, p.heli.home.x, p.heli.home.z, p.heli.homeYaw, false);
  p.cam.init = false;
}

// ------------------------------------------------------------ JS API
extern "C" {
EMSCRIPTEN_KEEPALIVE float* hud_ptr(int p) { return P[p & 1].hud; }
EMSCRIPTEN_KEEPALIVE float* perf_ptr() { return PERF; }
EMSCRIPTEN_KEEPALIVE void set_players(int n) { nP = n == 2 ? 2 : 1; for (auto& p : P) p.cam.init = false; }
EMSCRIPTEN_KEEPALIVE void set_input(int pi, float thr, float brk, float steer, float pitch, float yaw, float lift, int hb, int digital, int look) {
  Player& p = P[pi & 1];
  p.in.thr = clampf(thr, 0, 1); p.in.brk = clampf(brk, 0, 1); p.steerTarget = clampf(steer, -1, 1); p.in.pitch = clampf(pitch, -1, 1);
  p.in.yaw = clampf(yaw, -1, 1); p.in.lift = clampf(lift, -1, 1); p.in.hb = hb; p.in.digital = digital; p.lookBack = look;
}
EMSCRIPTEN_KEEPALIVE void cam_orbit(int pi, float dYaw, float dPitch, float dZoom) {
  Cam& c = P[pi & 1].cam; c.oYaw = remainderf(c.oYaw + dYaw, 6.2831853f); c.oPitch = clampf(c.oPitch + dPitch, -0.5f, 1.2f);
  c.zoom = clampf(c.zoom * expf(dZoom), 0.45f, 3.5f); c.idleT = 0;
}
// Free roam: area = index of a town spawn; boats and helicopters start at the harbour / airport nearest to it.
EMSCRIPTEN_KEEPALIVE void spawn(int pi, int veh, int area) {
  if (area < 0 || area >= (int)spawns.size()) area = 0;
  stageIdx = -1; stageState = 0;
  Player& p = P[pi & 1]; const Spawn& t = spawns[area];
  const Spawn& s = veh == VEH_CAR ? t : veh == VEH_BOAT ? boatSpawns[nearestSpawn(boatSpawns, t.x, t.n)] : heliSpawns[nearestSpawn(heliSpawns, t.x, t.n)];
  float x = s.x, z = -s.n;
  if (pi == 1 && P[0].veh == veh && nP == 2) {  // second player beside / behind the first
    vec3 f{sinf(s.hd), 0, -cosf(s.hd)}, r{-f.z, 0, f.x};
    vec3 o = veh == VEH_CAR ? f * -9.f : veh == VEH_BOAT ? r * 7.f : r * 16.f; x += o.x; z += o.z;
  }
  placeVehicle(p, veh, x, z, s.hd);
}
// Switch vehicle where the player is: car to the nearest road, boat to the nearest harbour, helicopter here if on land.
EMSCRIPTEN_KEEPALIVE void change_vehicle(int pi, int veh) {
  Player& p = P[pi & 1]; vec3 at = ppos(p); float yaw = pyaw(p);
  stageIdx = -1; stageState = 0;
  if (veh == VEH_CAR) { vec3 q; float hd; nearestRoadPoint(at, q, hd); placeVehicle(p, veh, q.x, q.z, hd); }
  else if (veh == VEH_BOAT) { int i = nearestSpawn(boatSpawns, at.x, -at.z); placeVehicle(p, veh, boatSpawns[i].x, -boatSpawns[i].n, boatSpawns[i].hd); }
  else if (heightAt(at.x, at.z) > 0.5f) { placeVehicle(p, veh, at.x, at.z, yaw); }
  else { int i = nearestSpawn(heliSpawns, at.x, -at.z); placeVehicle(p, veh, heliSpawns[i].x, -heliSpawns[i].n, heliSpawns[i].hd); }
}
// Start at any map point (from the island map): car on the nearest road, helicopter right here if on land,
// boat right here if the water is deep enough (bow facing deeper water). Otherwise the nearest harbour / airport.
EMSCRIPTEN_KEEPALIVE float terrain_h(float x, float n) { return heightAt(x, -n); }
EMSCRIPTEN_KEEPALIVE void start_at(int pi, int veh, float x, float n) {
  stageIdx = -1; stageState = 0;
  Player& p = P[pi & 1]; float z = -n, yaw = 0;
  if (pi == 1) { vec3 o = ppos(P[0]); x = o.x; z = o.z; }  // second player joins the first
  if (veh == VEH_CAR) {
    vec3 q; float hd; nearestRoadPoint({x, 0, z}, q, hd);
    if (pi == 1) { vec3 f{sinf(hd), 0, -cosf(hd)}; nearestRoadPoint(q - f * 9.f, q, hd); }
    placeVehicle(p, veh, q.x, q.z, hd); return;
  }
  if (veh == VEH_BOAT) {
    bool deep = true;
    for (int a = 0; a < 8 && deep; a++) deep = heightAt(x + cosf(a * 0.785f) * 6.f, z + sinf(a * 0.785f) * 6.f) < -1.f;
    if (!deep) { int i = nearestSpawn(boatSpawns, x, -z); x = boatSpawns[i].x; z = -boatSpawns[i].n; yaw = boatSpawns[i].hd; }
    else { const float e = 25.f; float gx = heightAt(x + e, z) - heightAt(x - e, z), gz = heightAt(x, z + e) - heightAt(x, z - e); yaw = atan2f(-gx, gz); }
    if (pi == 1) { vec3 f{sinf(yaw), 0, -cosf(yaw)}; x += f.z * 7.f; z -= f.x * 7.f; }
    placeVehicle(p, veh, x, z, yaw); return;
  }
  if (heightAt(x, z) < 0.5f) { int i = nearestSpawn(heliSpawns, x, -z); x = heliSpawns[i].x; z = -heliSpawns[i].n; yaw = heliSpawns[i].hd; }
  if (pi == 1) x += 16.f;
  placeVehicle(p, veh, x, z, yaw);
}
EMSCRIPTEN_KEEPALIVE void start_stage(int i) {
  if (i < 0 || i >= (int)stages.size()) return;
  stageIdx = i; stageState = 1; countdown = -3; trafficClear();
  vec3 p0 = stages[i].cps[0]; float hd = stages[i].hd; vec3 r{cosf(hd), 0, sinf(hd)};
  for (int k = 0; k < nP; k++) {
    float off = nP == 2 ? (k ? 1.4f : -1.4f) : 0.f;
    placeVehicle(P[k], VEH_CAR, p0.x + r.x * off, p0.z + r.z * off, hd);
    P[k].nextCp = 1; P[k].stageT = 0; P[k].done = false;
  }
}
EMSCRIPTEN_KEEPALIVE void cmd(int pi, int c) {
  Player& p = P[pi & 1];
  if (c == 1) resetPlayer(p);
  else if (c == 2) { p.cam.view = (p.cam.view + 1) % V_NUM; p.cam.tvSet = false; p.cam.init = false; }
  else if (c == 3) { p.cam.view = (p.cam.view + V_NUM - 1) % V_NUM; p.cam.tvSet = false; p.cam.init = false; }
  else if (c == 4 && p.veh == VEH_CAR) carShift(p.car, 1);
  else if (c == 5 && p.veh == VEH_CAR) carShift(p.car, -1);
  else if (c == 6 && stageIdx >= 0) start_stage(stageIdx);
  else if (c == 7) { stageIdx = -1; stageState = 0; }
}
EMSCRIPTEN_KEEPALIVE void set_view(int pi, int v) { Cam& c = P[pi & 1].cam; c.view = ((v % V_NUM) + V_NUM) % V_NUM; c.tvSet = false; c.init = false; }
EMSCRIPTEN_KEEPALIVE void set_paused(int p) { paused = p; }
EMSCRIPTEN_KEEPALIVE void set_mode(int m) { mode = m; for (auto& p : P) p.cam.init = false; }
EMSCRIPTEN_KEEPALIVE void set_setting(int k, int v) {
  switch (k) { case 0: S.quality = std::max(0, std::min(2, v)); break; case 1: S.traffic = std::max(0, std::min(3, v)); break;
               case 2: S.manual = v; for (auto& p : P) if (!v && p.car.gear == 0) p.car.gear = 1; break;
               case 3: S.abs = v; break; case 4: S.assist = v; break; case 5: S.steerSens = std::max(0, std::min(2, v)); break; case 6: S.autoRes = v; break; }
}
}

// ------------------------------------------------------------ drawing helpers
static void setCommon(const Prog& p, const mat4& vp, bool shadowOn) {
  glUseProgram(p.id); glUniformMatrix4fv(p.uVP, 1, GL_FALSE, vp.m);
  glUniform3f(p.uCam, viewCam.x, viewCam.y, viewCam.z); glUniform3f(p.uSun, SUN.x, SUN.y, SUN.z);
  glUniform3f(p.uFogCol, FOG.x, FOG.y, FOG.z); glUniform1f(p.uFogDen, 1.f / 9000.f); glUniform1f(p.uTime, (float)timeS);
  glUniformMatrix4fv(p.uShadowVP, 1, GL_FALSE, shadowVP.m); glUniform1f(p.uShadowOn, shadowOn && shadowSize > 0 ? 1.f : 0.f);
  glUniform1f(p.uShadowTexel, shadowSize > 0 ? 1.f / shadowSize : 0.f);
  glUniform1i(p.uInst, 0); glUniform1i(p.uMode, 0); glUniform1i(p.uLivery, 0);
}
static void drawMesh(const Prog& p, const Mesh& m, const mat4& model) {
  if (!m.vao) return;
  glUniformMatrix4fv(p.uModel, 1, GL_FALSE, model.m); glBindVertexArray(m.vao); DA(GL_TRIANGLES, 0, m.n);
}
static float visSteer(const Car& c) { float sp = length(c.vel); return c.steer * (S.assist ? 0.08f + 0.47f / (1.f + sp / 13.f) : 0.07f + 0.48f / (1.f + sp / 45.f)); }
static void drawCar(const Prog& p, const Car& car, bool cockpit) {
  mat4 M = carMatrix(car);
  glUniform1i(p.uMode, 3); glUniform1i(p.uLivery, 1);
  drawMesh(p, carBody, M); drawMesh(p, carDetail, M);
  if (!cockpit) drawMesh(p, carGlass, M);
  else { drawMesh(p, carInterior, M); drawMesh(p, carSteering, M * translate({0.36f, 1.02f, -0.22f}) * rotX(-0.30f) * rotZ(-car.steer * 2.4f)); }
  glUniform1i(p.uLivery, 0);
  float sa = visSteer(car);
  for (int i = 0; i < 4; i++) {
    bool left = (i % 2) == 0; vec3 c = HARD[i] - vec3{0, car.len[i], 0};
    mat4 base = M * translate(c) * rotY(i < 2 ? -sa : 0.f) * (left ? rotY(3.14159265f) : identity());
    drawMesh(p, wheelMesh, base * rotX(left ? car.spin[i] : -car.spin[i]));
    drawMesh(p, caliperMesh, base);
  }
  glUniform1i(p.uMode, 0);
}
static const vec3 PCOL[2] = {{0.08f, 0.25f, 0.70f}, {0.80f, 0.12f, 0.10f}};
static void drawPlayer(const Prog& p, int k, bool ownCockpit) {
  const Player& pl = P[k];
  if (pl.veh == VEH_CAR) { drawCar(p, pl.car, ownCockpit); return; }
  glUniform1i(p.uMode, 3); glUniform3f(p.uPaint, PCOL[k].x, PCOL[k].y, PCOL[k].z);
  if (pl.veh == VEH_BOAT) {
    mat4 M = boatMatrix(pl.boat);
    drawMesh(p, boatHull, M); drawMesh(p, boatProp, M * translate({0, -0.42f, 3.0f}) * rotZ(pl.boat.prop));
  } else {
    mat4 M = heliMatrix(pl.heli);
    if (!ownCockpit) drawMesh(p, heliBody, M);
    drawMesh(p, heliRotor, M * translate({0, 2.8f, 0}) * rotY(pl.heli.rotorAng));
    drawMesh(p, heliTail, M * translate({0.18f, 2.1f, 6.15f}) * rotX(pl.heli.tailAng));
  }
  glUniform1i(p.uMode, 0);
}
static void drawTraffic(const Prog& p, vec3 center, float radius) {
  glUniform1i(p.uMode, 3);
  for (auto& v : traffic) {
    if (length(v.pos - center) > radius) continue;
    VehType& t = vtypes[v.type]; vec3 r = normalize(cross(v.fwd, v.up));
    mat4 M = basis(r, v.up, -v.fwd, v.pos);
    glUniform3f(p.uPaint, v.paint.x, v.paint.y, v.paint.z);
    drawMesh(p, t.body, M);
    if (length(v.pos - center) > 250.f) continue;  // wheels are not visible further out
    for (int i = 0; i < 4; i++) {
      bool left = i % 2 == 0; vec3 c{left ? -t.wx : t.wx, t.R, i < 2 ? t.wzF : t.wzR};
      drawMesh(p, wheelPlain, M * translate(c) * (left ? rotY(3.14159265f) : identity()) * rotX(left ? v.spin : -v.spin));
    }
  }
  glUniform1i(p.uMode, 0);
}
static void drawTrees(const Prog& p, const std::vector<Chunk*>& vis) {
  glUniform1i(p.uInst, 1);
  for (auto* c : vis)
    for (int s = 0; s < T_NUM; s++)
      if (c->tvao[s]) { glBindVertexArray(c->tvao[s]); DAI(GL_TRIANGLES, 0, (c->detail == 1 ? treeMesh[s] : treeFar[s]).n, c->tN[s]); }
  glUniform1i(p.uInst, 0);
}

// ------------------------------------------------------------ boat wakes (translucent foam on the water)
static const float WAKE_LIFE = 6.f;
static void updateWake(Boat& b, float dt) {
  b.wakeT += dt;
  float age0 = (float)timeS;
  b.wake.erase(std::remove_if(b.wake.begin(), b.wake.end(), [&](const Boat::WakePt& w) { return age0 - w.t > WAKE_LIFE; }), b.wake.end());
  float v = fabsf(b.vf);
  if (b.wakeT > 0.12f && v > 1.0f && b.aground <= 0) {
    b.wakeT = 0; vec3 f = b.fwd();
    b.wake.push_back({b.pos.x - f.x * 2.7f, b.pos.z - f.z * 2.7f, -f.z, f.x, age0, v});
  }
}
static void drawWakes() {
  std::vector<float> vb;
  auto vtx = [&](float x, float z, float u, float a, float k) { float q[6] = {x, 0.15f, z, u, a, k}; vb.insert(vb.end(), q, q + 6); };
  for (int k = 0; k < nP; k++) {
    Boat& b = P[k].boat; if (P[k].veh != VEH_BOAT || b.wake.size() < 2) continue;
    float now = (float)timeS; vec3 f = b.fwd();
    std::vector<Boat::WakePt> pts(b.wake.rbegin(), b.wake.rend());
    pts.insert(pts.begin(), {b.pos.x - f.x * 2.7f, b.pos.z - f.z * 2.7f, -f.z, f.x, now, fabsf(b.vf)});
    for (int strip = 0; strip < 3; strip++) {  // 0: prop wash, 1/2: left and right arms of the V
      float side = strip == 1 ? -1.f : 1.f;
      for (size_t i = 0; i + 1 < pts.size(); i++) {
        auto P0 = pts[i], P1 = pts[i + 1];
        auto edge = [&](const Boat::WakePt& w, float& cx, float& cz, float& hw, float& a) {
          float age = now - w.t, sp = std::min(1.f, w.v / 8.f);
          if (strip == 0) { hw = 0.9f + age * 0.9f; cx = w.x; cz = w.z; a = std::max(0.f, 1.f - age / (WAKE_LIFE * 0.45f)) * (0.35f + 0.65f * sp); }
          else { float off = 1.0f + age * std::max(w.v, 2.f) * 0.33f; hw = 0.45f + age * 0.35f; cx = w.x + w.rx * off * side; cz = w.z + w.rz * off * side;
                 a = powf(std::max(0.f, 1.f - age / WAKE_LIFE), 1.5f) * sp; }
        };
        float x0, z0, h0, a0, x1, z1, h1, a1; edge(P0, x0, z0, h0, a0); edge(P1, x1, z1, h1, a1);
        if (a0 <= 0.01f && a1 <= 0.01f) continue;
        float kind = strip ? 1.f : 0.f;
        vtx(x0 - P0.rx * h0, z0 - P0.rz * h0, -1, a0, kind); vtx(x0 + P0.rx * h0, z0 + P0.rz * h0, 1, a0, kind); vtx(x1 + P1.rx * h1, z1 + P1.rz * h1, 1, a1, kind);
        vtx(x0 - P0.rx * h0, z0 - P0.rz * h0, -1, a0, kind); vtx(x1 + P1.rx * h1, z1 + P1.rz * h1, 1, a1, kind); vtx(x1 - P1.rx * h1, z1 - P1.rz * h1, -1, a1, kind);
      }
    }
  }
  if (vb.empty()) return;
  if (!wakeVao) {
    glGenVertexArrays(1, &wakeVao); glBindVertexArray(wakeVao); glGenBuffers(1, &wakeVbo); glBindBuffer(GL_ARRAY_BUFFER, wakeVbo);
    glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 24, 0);
    glEnableVertexAttribArray(1); glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 24, (void*)12);
    glEnableVertexAttribArray(2); glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, 24, (void*)20);
  }
  glBindVertexArray(wakeVao); glBindBuffer(GL_ARRAY_BUFFER, wakeVbo); glBufferData(GL_ARRAY_BUFFER, vb.size() * 4, vb.data(), GL_STREAM_DRAW);
  glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA); glDepthMask(GL_FALSE);
  glEnable(GL_POLYGON_OFFSET_FILL); glPolygonOffset(-2.f, -16.f);
  DA(GL_TRIANGLES, 0, vb.size() / 6);
  glDisable(GL_POLYGON_OFFSET_FILL); glDepthMask(GL_TRUE); glDisable(GL_BLEND);
}

// ------------------------------------------------------------ shadows
static void ensureShadow(int size) {
  if (size == shadowSize) return;
  if (shadowTex) { glDeleteTextures(1, &shadowTex); shadowTex = 0; }
  if (!shadowFbo) glGenFramebuffers(1, &shadowFbo);
  int sz = size > 0 ? size : 16;  // a tiny map keeps the sampler valid when shadows are off
  glGenTextures(1, &shadowTex); glBindTexture(GL_TEXTURE_2D, shadowTex);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, sz, sz, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
  glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo); glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadowTex, 0);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  shadowSize = size;
}
static void shadowPass(vec3 center) {
  if (shadowSize <= 0) return;
  float R = S.quality == 2 ? 120.f : 85.f, tex = 2 * R / shadowSize;
  center.x = floorf(center.x / tex) * tex; center.z = floorf(center.z / tex) * tex;
  mat4 lv = lookAt(center + SUN * 260.f, center, {0, 1, 0});
  shadowVP = ortho(-R, R, -R, R, 30.f, 520.f) * lv;
  perfCat = 6; glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo); glViewport(0, 0, shadowSize, shadowSize); glDisable(GL_SCISSOR_TEST); glClear(GL_DEPTH_BUFFER_BIT);
  glEnable(GL_POLYGON_OFFSET_FILL); glPolygonOffset(2.f, 4.f);
  setCommon(depthP, shadowVP, false);
  std::vector<Chunk*> near;
  for (auto& c : chunks) {
    if (!c.land || !c.detail) continue;
    float cx = xOf((c.cx + 0.5f) * CH), cz = zOf((c.cz + 0.5f) * CH);
    if (fabsf(cx - center.x) < R + 330 && fabsf(cz - center.z) < R + 330) near.push_back(&c);
  }
  for (auto* c : near) if (c->bm.vao) drawMesh(depthP, c->bm, identity());
  drawTrees(depthP, near);
  for (int k = 0; k < nP; k++) drawPlayer(depthP, k, false);
  drawTraffic(depthP, center, R + 20);
  glDisable(GL_POLYGON_OFFSET_FILL);
  glBindFramebuffer(GL_FRAMEBUFFER, 0); perfCat = 0;
}

// ------------------------------------------------------------ scene passes
static void renderPass(int viewer, const mat4& view, float aspect, float nearP, float farP, bool nearPass, bool cockpit) {
  const Cam& cm = P[viewer].cam;
  mat4 vp = perspective(cm.fov, aspect, nearP, farP) * view; Frustum fr; fr.from(vp);
  setCommon(litP, vp, nearPass); glUniform1i(litP.uMode, 1);
  mat4 I = identity(); glUniformMatrix4fv(litP.uModel, 1, GL_FALSE, I.m);
  std::vector<Chunk*> vis; perfCat = nearPass ? 2 : 1;
  if (!nearPass) {  // distant terrain: a handful of big tiles
    for (auto& t : farTiles) {
      if (!fr.box(t.mn - vec3{0, 60, 0}, t.mx + vec3{0, 60, 0})) continue;
      glBindVertexArray(t.vao); DE(GL_TRIANGLES, t.nIdx, GL_UNSIGNED_INT, 0);
    }
  }
  if (nearPass) for (auto& c : chunks) {
    if (!c.land || !c.vao) continue;
    vec3 mn{xOf(c.cx * CH), c.minH - 60, zOf(c.cz * CH)}, mx{xOf((c.cx + 1) * CH), c.maxH + 60, zOf((c.cz + 1) * CH)};
    float dx = std::max({mn.x - viewCam.x, 0.f, viewCam.x - mx.x}), dz = std::max({mn.z - viewCam.z, 0.f, viewCam.z - mx.z});
    float dmin = sqrtf(dx * dx + dz * dz);
    if (dmin > farP) continue;
    if (!fr.box(mn, mx)) continue;
    vis.push_back(&c); glBindVertexArray(c.vao); DE(GL_TRIANGLES, c.nIdx, GL_UNSIGNED_INT, 0);
  }
  if (nearPass) {
    glUniform1i(litP.uMode, 2); perfCat = 4;
    for (auto* c : vis) if (c->bm.vao) drawMesh(litP, c->bm, I);
    glUniform1i(litP.uMode, 0); perfCat = 3;
    drawTrees(litP, vis); perfCat = 7;
    drawTraffic(litP, viewCam, 1300);
    for (int k = 0; k < nP; k++) drawPlayer(litP, k, cockpit && k == viewer);
    for (auto& h : heliSpawns) { float x = h.x, z = -h.n; drawMesh(litP, padMesh, translate({x, groundAt(x, z) - 0.2f, z})); }
    if (stageIdx >= 0 && stageState >= 1) {
      auto& cps = stages[stageIdx].cps; const Player& pl = P[viewer];
      if (!pl.done) {
        int i = std::min(pl.nextCp, (int)cps.size() - 1);
        vec3 a = cps[std::max(i - 1, 0)], b = cps[i]; float hd = atan2f(b.x - a.x, -(b.z - a.z));
        drawMesh(litP, i == (int)cps.size() - 1 ? finishMesh : gateMesh, translate({b.x, groundAt(b.x, b.z), b.z}) * rotY(-hd));
      }
      if (stageState == 1) { float h0 = stages[stageIdx].hd; vec3 s0 = cps[0] + vec3{sinf(h0), 0, -cosf(h0)} * 10.f; drawMesh(litP, finishMesh, translate({s0.x, groundAt(s0.x, s0.z), s0.z}) * rotY(-h0)); }
    }
    setCommon(roadP, vp, true); glEnable(GL_POLYGON_OFFSET_FILL); perfCat = 5;
    glPolygonOffset(-1.f, -2.f);  // verges first, so road surfaces win where roads meet
    for (auto* c : vis) if (c->rvao && c->vN) { glBindVertexArray(c->rvao); DA(GL_TRIANGLES, c->rN, c->vN); }
    glPolygonOffset(-2.f, -8.f);
    for (auto* c : vis) if (c->rvao) { glBindVertexArray(c->rvao); DA(GL_TRIANGLES, 0, c->rN); }
    glDisable(GL_POLYGON_OFFSET_FILL);
  }
  perfCat = 0; setCommon(seaP, vp, false);  // camera-centred quad sized to this depth range (huge quads clip unreliably)
  glUniform3f(glGetUniformLocation(seaP.id, "uSea"), viewCam.x, viewCam.z, nearPass ? farP * 1.05f : 60000.f);
  glBindVertexArray(seaVao); DA(GL_TRIANGLES, 0, 6);
  if (nearPass) { setCommon(wakeP, vp, false); drawWakes(); }
}

// ------------------------------------------------------------ cameras (orbitable with mouse / right stick)
static void updateCamera(Player& pl, float dt) {
  Cam& c = pl.cam; vec3 pos = ppos(pl), vel = pvel(pl); float sp = length(vel);
  mat4 M = pMatrix(pl);
  vec3 f = normalize(vec3{M.m[8], M.m[9], M.m[10]}) * -1.f, u = normalize(vec3{M.m[4], M.m[5], M.m[6]});
  float hy = pyaw(pl);
  if (sp > 4 && pl.veh != VEH_HELI) { float vy = atan2f(vel.x, -vel.z); hy += remainderf(vy - hy, 6.2831853f) * 0.3f; }
  if (pl.veh == VEH_CAR && pl.car.up().y < 0.3f) hy = c.yaw;  // keep the camera steady while rolling
  if (!c.init) c.yaw = hy;
  c.yaw += remainderf(hy - c.yaw, 6.2831853f) * std::min(1.f, dt * 3.5f);
  c.idleT += dt;
  if (c.idleT > 2.5f) { float k = std::min(1.f, dt * 1.5f); c.oYaw -= c.oYaw * k; c.oPitch -= c.oPitch * k; }  // drift back behind
  float yawV = c.yaw + c.oYaw + (pl.lookBack ? 3.14159265f : 0.f);
  vec3 cf{sinf(yawV), 0, -cosf(yawV)};
  c.up = {0, 1, 0};
  if (mode == 0) {
    float a = (float)timeS * 0.12f; vec3 o{sinf(a) * 9.f, 2.6f, cosf(a) * 9.f};
    if (pl.veh == VEH_HELI) o = o * 1.8f;
    c.pos = pos + o; c.pos.y = std::max(c.pos.y, heightAt(c.pos.x, c.pos.z) + 1.0f); c.look = pos + vec3{0, 0.6f, 0}; c.fov = 0.9f; c.init = true; return;
  }
  // per-vehicle rig: chase distance/height, eye points (model space)
  float dist[3] = {6.4f, 9.f, 13.f}, rigH[3] = {2.2f, 3.2f, 4.5f};
  vec3 hood[3] = {{0, 1.28f, -0.70f}, {0, 1.95f, -0.10f}, {0, 1.05f, -2.45f}};
  vec3 bump[3] = {{0, 0.55f, -2.2f}, {0, 1.25f, -3.1f}, {1.15f, 0.45f, -0.6f}};
  vec3 cock[3] = {{0.36f, 1.24f, 0.12f}, {0.15f, 1.95f, 0.45f}, {0.32f, 1.80f, -1.0f}};
  int vt = pl.veh;
  vec3 target = pos + u * (vt == VEH_HELI ? 1.6f : 0.f);
  switch (c.view) {
    case V_CHASE: case V_FAR: case V_HELI: {
      float d = c.view == V_CHASE ? dist[vt] : c.view == V_FAR ? dist[vt] * 1.65f : 22.f + dist[vt];
      float h = c.view == V_CHASE ? rigH[vt] : c.view == V_FAR ? rigH[vt] * 1.6f : 30.f;
      float e = clampf(atan2f(h, d) + c.oPitch, -0.15f, 1.45f), r = sqrtf(d * d + h * h) * c.zoom;
      vec3 want = target - cf * (cosf(e) * r) + vec3{0, sinf(e) * r, 0};
      if (!c.init) { c.pos = want; c.vel = {0, 0, 0}; }
      vec3 acc = (want - c.pos) * 90.f - c.vel * 17.f;  // critically damped follow
      c.vel = c.vel + acc * dt; c.pos = c.pos + c.vel * dt;
      if (length(c.pos - want) > 15 + sp * 0.3f) c.pos = want;
      float floorY = std::max(heightAt(c.pos.x, c.pos.z), 0.f) + 0.9f; c.pos.y = std::max(c.pos.y, floorY);
      c.look = target + vec3{0, c.view == V_HELI ? 0.f : 0.9f, 0} + cf * (c.view == V_HELI ? 6.f : 2.5f);
      c.fov = (c.view == V_CHASE ? 1.08f : 0.98f) + std::min(sp, 50.f) * 0.003f; break;
    }
    case V_HOOD: case V_BUMPER: case V_COCKPIT: {  // orbit = turning your head
      vec3 eye = c.view == V_HOOD ? hood[vt] : c.view == V_BUMPER ? bump[vt] : cock[vt];
      c.pos = xformP(M, eye);
      quat head = qmul(qaxis(u, -(c.oYaw + (pl.lookBack ? 3.14159265f : 0.f))), qaxis(normalize(cross(f, u)), c.oPitch * 0.8f));
      vec3 dir = qrot(head, f);
      c.look = c.pos + dir * 20.f - u * (c.view == V_COCKPIT ? 1.0f : 0.8f); c.up = u;
      c.fov = c.view == V_COCKPIT ? 1.0f : 1.1f; break;
    }
    case V_TV: {
      vec3 vd = sp > 2 ? normalize(vec3{vel.x, 0, vel.z}) : normalize(vec3{f.x, 0.001f, f.z});
      if (!c.tvSet || length(c.tvPos - pos) > 85 + (vt == VEH_HELI ? 60 : 0)) {
        vec3 side{-vd.z, 0, vd.x}; c.tvPos = pos + vd * 55.f + side * 9.f;
        c.tvPos.y = std::max(heightAt(c.tvPos.x, c.tvPos.z), 0.f) + 3.5f + (vt == VEH_HELI ? std::max(0.f, pos.y - heightAt(pos.x, pos.z)) * 0.5f : 0.f); c.tvSet = true;
      }
      c.pos = c.tvPos; c.look = pos + vec3{0, 0.6f, 0}; float d = length(c.look - c.pos);
      c.fov = clampf(2.f * atanf(9.f / d) / c.zoom, 0.12f, 1.1f); break;
    }
  }
  c.init = true;
}

// ------------------------------------------------------------ frame
static void applyQuality() {
  if (qualityApplied == S.quality) return;
  qualityApplied = S.quality;
  static const float lod[3] = {0.65f, 1.f, 1.35f}; static const int sh[3] = {0, 1536, 2048};
  lodScale = lod[S.quality]; ensureShadow(sh[S.quality]);
  for (auto& c : chunks) c.lod = -1;
}
static void stepPlayer(Player& pl, int k, float dt) {
  static const float rates[3] = {2.0f, 2.8f, 4.0f};
  float& steer = pl.veh == VEH_CAR ? pl.car.steer : pl.in.steer;  // the car keeps its own steering-rack state
  if (pl.in.digital) {
    float rate = pl.steerTarget == 0 ? 5.f : (pl.steerTarget * steer < 0 ? 7.f : rates[S.steerSens]);
    steer += clampf(pl.steerTarget - steer, -rate * dt, rate * dt);
  } else steer += (pl.steerTarget - steer) * std::min(1.f, dt * 18.f);
  CarInput in = pl.in; in.steer = steer;
  if (mode == 0 || stageState == 1 || pl.done) { in = CarInput(); in.hb = pl.done; }
  const float STEP = 1.f / 240.f; int n = (int)(accT / STEP);
  for (int i = 0; i < n && i < 24; i++) {
    if (pl.veh == VEH_CAR) { carStep(pl.car, STEP, in); if (stageState == 1) { pl.car.vel.x = pl.car.vel.z = 0; pl.car.w = {0, 0, 0}; } }
    else if (pl.veh == VEH_BOAT) boatStep(pl.boat, STEP, in, (float)timeS);
    else heliStep(pl.heli, STEP, in);
  }
  if (pl.veh == VEH_BOAT && !paused) updateWake(pl.boat, dt);
  if (pl.veh == VEH_CAR) {
    pl.car.crash = std::max(0.f, pl.car.crash - dt * 25.f);
    if (pl.car.upsideT > 4.f || pl.car.waterT > 2.f) resetPlayer(pl);
  }
  (void)k;
}
static void carVsCar(float dt) {  // the two players' cars bump into each other
  if (nP < 2 || P[0].veh != VEH_CAR || P[1].veh != VEH_CAR) return;
  Car &a = P[0].car, &b = P[1].car;
  vec3 fa = a.fwd(), fb = b.fwd(); fa = normalize(vec3{fa.x, 0, fa.z}); fb = normalize(vec3{fb.x, 0, fb.z});
  for (float oa : {-1.2f, 1.2f})
    for (float ob : {-1.2f, 1.2f}) {
      vec3 pa = a.pos + fa * oa, pb = b.pos + fb * ob; vec3 d{pa.x - pb.x, 0, pa.z - pb.z}; float L = length(d);
      if (L < 1.9f && L > 1e-3f && fabsf(a.pos.y - b.pos.y) < 1.5f) {
        vec3 n = d * (1.f / L); vec3 va = a.vel, vb = b.vel;
        carImpulse(a, pa - n * 0.95f, n, (1.9f - L) * 0.5f, vb, 1250.f);
        carImpulse(b, pb + n * 0.95f, -n, (1.9f - L) * 0.5f, va, 1250.f);
      }
    }
  (void)dt;
}
static void fillHud(int k) {
  Player& pl = P[k]; vec3 pos = ppos(pl), vel = pvel(pl);
  float arrow = 0, distNext = 0; int ncp = 0;
  if (stageIdx >= 0) { auto& cps = stages[stageIdx].cps; ncp = cps.size(); vec3 c = cps[std::min(pl.nextCp, ncp - 1)];
    arrow = atan2f(c.x - pos.x, -(c.z - pos.z)) - pyaw(pl); distNext = length(vec3{c.x - pos.x, 0, c.z - pos.z}); }
  float rpm = 0, gear = 1, surfC = 0, crash = 0, slip = 0, contacts = 4, upside = 0, water = 0, rotor = 0, crashT = 0, aground = 0;
  if (pl.veh == VEH_CAR) { Car& c = pl.car; rpm = c.rpm; gear = c.gear; surfC = c.surf; crash = c.crash; slip = c.slipAmt; upside = c.upsideT; water = c.waterT;
    contacts = c.contact[0] + c.contact[1] + c.contact[2] + c.contact[3]; }
  else if (pl.veh == VEH_BOAT) { rpm = pl.boat.rpm; crash = pl.boat.crash; aground = pl.boat.aground; surfC = 0; }
  else { rpm = 900 + pl.heli.rotor * 5200; rotor = pl.heli.rotor; crash = pl.heli.crash; crashT = pl.heli.crashT; contacts = pl.heli.onGround ? 4 : 0; }
  float agl = pos.y - std::max(heightAt(pos.x, pos.z), 0.f);
  const Player& o = P[1 - k];
  float st = stageIdx < 0 ? 0 : (pl.done ? 3 : stageState);
  float vals[] = {length(vel), pos.x, -pos.z, pyaw(pl), surfC, rpm, gear, (float)stageIdx, st, (float)(stageState == 1 ? countdown : pl.stageT),
                  (float)pl.nextCp, (float)ncp, arrow, distNext, crash, pl.in.thr, slip, (float)pl.cam.view, upside, water, fpsAvg,
                  (float)traffic.size(), contacts, (float)S.manual, (float)pl.veh, agl, vel.y, rotor, ppos(o).x, -ppos(o).z, pyaw(o), crashT, aground, (float)nP};
  memcpy(pl.hud, vals, sizeof(vals));
}
static void renderView(int k, int x, int y, int w, int h) {
  Player& pl = P[k]; Cam& c = pl.cam; viewCam = c.pos;
  bool cockpit = c.view == V_COCKPIT && mode == 1;
  shadowPass(ppos(pl) + normalize(vec3{c.look.x - c.pos.x, 0.001f, c.look.z - c.pos.z}) * 45.f);
  glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, shadowTex);
  glViewport(x, y, w, h); glEnable(GL_SCISSOR_TEST); glScissor(x, y, w, h);
  glClearColor(FOG.x, FOG.y, FOG.z, 1); glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  float aspect = (float)w / h; mat4 V = lookAt(c.pos, c.look, c.up);
  glDisable(GL_DEPTH_TEST);
  mat4 vpS = perspective(c.fov, aspect, 1.f, 1000.f) * V; mat4 inv = inverse(vpS);
  setCommon(skyP, vpS, false); glUniformMatrix4fv(skyP.uInvVP, 1, GL_FALSE, inv.m); glBindVertexArray(skyVao); DA(GL_TRIANGLES, 0, 3);
  glEnable(GL_DEPTH_TEST);
  renderPass(k, V, aspect, 1800.f, 70000.f, false, cockpit);
  glClear(GL_DEPTH_BUFFER_BIT);
  renderPass(k, V, aspect, cockpit ? 0.05f : 0.3f, 2600.f, true, cockpit);
  glDisable(GL_SCISSOR_TEST);
}
static void frame() {
  double now = emscripten_get_now() / 1000.0; float dt = (float)std::min(now - lastT, 0.05); lastT = now;
  if (dt > 0) fpsAvg = lerpf(fpsAvg, 1.f / dt, 0.05f);
  if (!paused) timeS += dt;
  applyQuality();
  double w, h; emscripten_get_element_css_size("#canvas", &w, &h);
  static const double dprCap[3] = {1.0, 1.25, 1.75};
  // dynamic resolution: step the render scale down below 50 fps, back up when there is headroom
  static float renderScale = 1.f, resT = 0; resT += dt;
  if (!S.autoRes) renderScale = 1.f;
  else if (resT > 1.f) {
    resT = 0;
    if (fpsAvg < 50.f && renderScale > 0.6f) renderScale = std::max(0.6f, renderScale - 0.1f);
    else if (fpsAvg > 58.f && renderScale < 1.f) renderScale = std::min(1.f, renderScale + 0.05f);
  }
  double dpr = std::min(emscripten_get_device_pixel_ratio(), dprCap[S.quality] * (nP == 2 ? 0.85 : 1.0)) * renderScale;
  int tw = std::max(1, (int)(w * dpr)), th = std::max(1, (int)(h * dpr));
  if (tw != cw || th != chh) { cw = tw; chh = th; emscripten_set_canvas_element_size("#canvas", cw, chh); }

  double tA = emscripten_get_now(), tPhys = 0, tTraf = 0;
  if (!paused) {
    accT += dt;
    for (int k = 0; k < nP; k++) stepPlayer(P[k], k, dt);
    tPhys = emscripten_get_now() - tA;
    accT = fmod(accT, 1.0 / 240.0);
    carVsCar(dt);
    std::vector<vec3> cams, fwds; std::vector<Actor> actors;
    for (int k = 0; k < nP; k++) {
      cams.push_back(P[k].cam.pos); fwds.push_back(normalize(P[k].cam.look - P[k].cam.pos));
      if (P[k].veh == VEH_CAR) actors.push_back({P[k].car.pos, &P[k].car});
      else if (P[k].veh == VEH_HELI && P[k].heli.onGround) actors.push_back({P[k].heli.pos, nullptr});
    }
    double tT = emscripten_get_now(); trafficUpdate(dt, stageIdx < 0, cams, fwds, actors); tTraf = emscripten_get_now() - tT;
    if (stageIdx >= 0) {
      auto& St = stages[stageIdx];
      if (stageState == 1) { countdown += dt; if (countdown >= 0) stageState = 2; }
      else if (stageState == 2) {
        bool all = true;
        for (int k = 0; k < nP; k++) {
          Player& pl = P[k]; if (pl.done) continue;
          pl.stageT += dt; vec3 c = St.cps[pl.nextCp], pos = ppos(pl);
          if (length(vec3{c.x - pos.x, 0, c.z - pos.z}) < 20.f) {
            pl.nextCp++;
            if (pl.nextCp >= (int)St.cps.size()) { pl.done = true; pl.nextCp = St.cps.size() - 1; EM_ASM({ if (window.stageFinished) stageFinished($0, $1, $2); }, k, stageIdx, pl.stageT); }
          }
          all = all && pl.done;
        }
        if (all) stageState = 3;
      }
    }
  }
  std::vector<vec3> cams;
  for (int k = 0; k < nP; k++) { updateCamera(P[k], dt); cams.push_back(P[k].cam.pos); }
  double tL = emscripten_get_now(); int rebuilt = updateLod(cams, false); double tLod = emscripten_get_now() - tL;
  perfDraws = perfTris = 0; for (double& d : perfCatDraws) d = 0; double tR = emscripten_get_now();
  if (nP == 1) renderView(0, 0, 0, cw, chh);
  else { int hh = chh / 2; renderView(0, 0, chh - hh, cw, hh); renderView(1, 0, 0, cw, chh - hh - 2); }
  double tRen = emscripten_get_now() - tR;
  float pv[] = {(float)tPhys, (float)tTraf, (float)tLod, (float)tRen, (float)(emscripten_get_now() - tA), (float)perfDraws, (float)perfTris, (float)rebuilt, (float)cw, (float)chh};  // [8],[9]: render size after dynamic scaling
  memcpy(PERF, pv, sizeof(pv)); for (int i = 0; i < 8; i++) PERF[10 + i] = (float)perfCatDraws[i];
  for (int k = 0; k < 2; k++) fillHud(k);
}

int main() {
  loadWorld();
  EmscriptenWebGLContextAttributes at; emscripten_webgl_init_context_attributes(&at);
  at.majorVersion = 2; at.antialias = true; at.depth = true; at.powerPreference = EM_WEBGL_POWER_PREFERENCE_HIGH_PERFORMANCE;
  EMSCRIPTEN_WEBGL_CONTEXT_HANDLE ctx = emscripten_webgl_create_context("#canvas", &at);
  if (ctx <= 0) { EM_ASM({ if (window.fatal) fatal('WebGL2 is not available in this browser.'); }); return 1; }
  emscripten_webgl_make_context_current(ctx);
  litP = mk(LIT_VS, LIT_FS); depthP = mk(LIT_VS, DEPTH_FS); roadP = mk(ROAD_VS, ROAD_FS); seaP = mk(SEA_VS, SEA_FS); skyP = mk(SKY_VS, SKY_FS); wakeP = mk(WAKE_VS, WAKE_FS);
  buildModels(); buildFarTiles();
  float sea[] = {-1, 0, -1, 1, 0, -1, 1, 0, 1, -1, 0, -1, 1, 0, 1, -1, 0, 1};
  GLuint b; glGenVertexArrays(1, &seaVao); glBindVertexArray(seaVao); glGenBuffers(1, &b); glBindBuffer(GL_ARRAY_BUFFER, b);
  glBufferData(GL_ARRAY_BUFFER, sizeof(sea), sea, GL_STATIC_DRAW); glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 12, 0);
  float sky[] = {-1, -1, 3, -1, -1, 3};
  glGenVertexArrays(1, &skyVao); glBindVertexArray(skyVao); glGenBuffers(1, &b); glBindBuffer(GL_ARRAY_BUFFER, b);
  glBufferData(GL_ARRAY_BUFFER, sizeof(sky), sky, GL_STATIC_DRAW); glEnableVertexAttribArray(0); glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 8, 0);
  glBindVertexArray(0);
  applyQuality();
  spawn(0, VEH_CAR, 0); spawn(1, VEH_CAR, 0);
  P[0].cam.pos = P[0].car.pos; P[1].cam.pos = P[1].car.pos;
  updateLod({P[0].cam.pos}, true);
  lastT = emscripten_get_now() / 1000.0;
  EM_ASM({ if (window.gameReady) gameReady(); });
  emscripten_set_main_loop(frame, 0, false);
  return 0;
}
