/**
 * ============================================================
 *  Dr. Parking 
 *  OpenGL + GLUT, single file
 * ============================================================ 
 *
 * ─────────────────────────────────────────────────────────
 *  Compile (Linux / macOS):
 *      g++ parking.cpp  -lGL -lGLU -lglut -lm
 *  Compile (Windows / MinGW + FreeGLUT):
 *      g++ parking.cpp -o parking.cpp.exe -lopengl32 -lglu32 -lfreeglut -lm
 * ============================================================
 *  Controls:
 *      W / S          Forward / Backward
 *      A / D          Steer Left / Right
 *      1              Camera: Third-person follow
 *      2              Camera: Top-down view
 *      3              Camera: First-person (driver)
 *      4              Camera: Side view
 *      5              Camera: Orbit (arrow keys rotate)
 *      P              Toggle Perspective / Orthographic
 *      N              Toggle Day / Night
 *      + / -          Adjust FOV (zoom)
 *      R              Restart / advance level
 *      ESC            Quit
 * ============================================================
 */

#include <GL/glut.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include <algorithm>

// ─────────────────────────────────────────────────────────────
//  Math constants & helpers
// ─────────────────────────────────────────────────────────────
static const float PI  = 3.14159265f;
static const float D2R = PI / 180.0f;

inline float clamp(float v, float lo, float hi)
{ return v < lo ? lo : (v > hi ? hi : v); }

inline float lerp(float a, float b, float t) { return a + (b - a) * t; }

// 2-D vector for OBB collision (X-Z plane)
struct Vec2 { float x, z; };
inline Vec2  operator+(Vec2 a, Vec2 b)  { return {a.x+b.x, a.z+b.z}; }
inline Vec2  operator-(Vec2 a, Vec2 b)  { return {a.x-b.x, a.z-b.z}; }
inline Vec2  operator*(Vec2 a, float s) { return {a.x*s,   a.z*s  }; }
inline float dot(Vec2 a, Vec2 b)        { return a.x*b.x + a.z*b.z;  }

// ─────────────────────────────────────────────────────────────
//  OBB (Oriented Bounding Box) — SAT collision
// ─────────────────────────────────────────────────────────────
struct OBB {
    Vec2  centre;
    float halfW, halfH;
    float angle;   // degrees, matches glRotatef convention

    void corners(Vec2 out[4]) const {
        float c = cosf(angle * D2R), s = sinf(angle * D2R);
        Vec2 ax = { c,  s };   // local +X axis in world
        Vec2 az = {-s,  c };   // local +Z axis in world
        Vec2 hw = ax * halfW;
        Vec2 hh = az * halfH;
        out[0] = centre + hw + hh;
        out[1] = centre - hw + hh;
        out[2] = centre - hw - hh;
        out[3] = centre + hw - hh;
    }
};

static bool obbOverlap(const OBB& a, const OBB& b)
{
    Vec2 ca[4], cb[4];
    a.corners(ca); b.corners(cb);
    float ac=cosf(a.angle*D2R), as_=sinf(a.angle*D2R);
    float bc=cosf(b.angle*D2R), bs_=sinf(b.angle*D2R);
    Vec2 axes[4]={{ac,as_},{-as_,ac},{bc,bs_},{-bs_,bc}};
    for (int i=0;i<4;++i){
        Vec2& ax=axes[i];
        float mnA=1e9f,mxA=-1e9f,mnB=1e9f,mxB=-1e9f;
        for (int j=0;j<4;++j){
            float da=dot(ca[j],ax), db=dot(cb[j],ax);
            mnA=std::min(mnA,da); mxA=std::max(mxA,da);
            mnB=std::min(mnB,db); mxB=std::max(mxB,db);
        }
        if (mxA<mnB||mxB<mnA) return false;
    }
    return true;
}

static bool obbContains(const OBB& outer, const OBB& inner)
{
    Vec2 ci[4]; inner.corners(ci);
    float oc=cosf(outer.angle*D2R), os_=sinf(outer.angle*D2R);
    Vec2 axes[2]={{oc,os_},{-os_,oc}};
    float ext[2]={outer.halfW,outer.halfH};
    for (int i=0;i<2;++i){
        float cen=dot(outer.centre,axes[i]);
        for (int j=0;j<4;++j)
            if (fabsf(dot(ci[j],axes[i])-cen)>ext[i]) return false;
    }
    return true;
}

// ─────────────────────────────────────────────────────────────
//  Data structures
// ─────────────────────────────────────────────────────────────
// Car half-extents must match drawCar geometry:
//   width (X axis) = 1.60 (wheel axle edge), depth (Z axis = forward) = 0.82 (bumper edge)
static const float CAR_HW = 0.95f;   // half-width  (X)
static const float CAR_HH = 2.22f;   // half-depth / length (Z)

struct Slot {
    float cx, cz, hw, hh, angle;
    bool  isTarget;
};
struct Obstacle {
    float cx, cz, hw, hh, angle;
    float r, g, b;
};
struct Level {
    float startX, startZ, startAngle;
    std::vector<Slot>     slots;
    std::vector<Obstacle> obstacles;
};

static std::vector<Level> gLevels;

// ─────────────────────────────────────────────────────────────
//  Level definitions — 4 levels
// ─────────────────────────────────────────────────────────────
static void buildLevels()
{
    gLevels.clear();

    // New Level 1 : straight-in row
    {
        Level lv; lv.startX=0; lv.startZ=8; lv.startAngle=0;
        for (int i=0;i<5;++i){
            Slot s; s.cx=-8+i*4; s.cz=-4;
            s.hw=1.3f; s.hh=2.6f; s.angle=0; s.isTarget=(i==2); lv.slots.push_back(s);
        }
        lv.obstacles.push_back({ 0,-7,14,.4f,0,.55f,.55f,.60f});
        lv.obstacles.push_back({-14, 0,.4f,12,0,.55f,.55f,.60f});
        lv.obstacles.push_back({ 14, 0,.4f,12,0,.55f,.55f,.60f});
        gLevels.push_back(lv);
    }

        
    
    // New Level 2 : tight corridor
    {
        Level lv; lv.startX=0; lv.startZ=+8; lv.startAngle=0;
        Slot s; s.cx=0; s.cz=-5; s.hw=1.3f; s.hh=2.6f;
        s.angle=0; s.isTarget=true; lv.slots.push_back(s);
        lv.obstacles.push_back({ 6.5f, 2,.4f,10,0,.5f,.5f,.5f});
        lv.obstacles.push_back({-6.5f, 2,.4f,10,0,.5f,.5f,.5f});
        lv.obstacles.push_back({ 0,-8.5f,6,.4f,0,.5f,.5f,.5f});
        lv.obstacles.push_back({-3.5f, 6,CAR_HW,CAR_HH,0,.3f,.6f,.3f});
        lv.obstacles.push_back({ 3.5f, 4,CAR_HW,CAR_HH,0,.6f,.3f,.3f});
        lv.obstacles.push_back({-3.5f,-.5f,CAR_HW,CAR_HH,0,.3f,.3f,.7f});
        gLevels.push_back(lv);
    }

    // New Level 3 : parallel parking (Increased spacing for longer cars)
    {
        Level lv; lv.startX=-6; lv.startZ=6; lv.startAngle=0;
        for (int i=0;i<4;++i){
            Slot s; s.cx=-10; s.cz=-8.0f+i*5.5f;
            s.hw=1.3f; s.hh=2.6f; s.angle=0; s.isTarget=(i==1);
            lv.slots.push_back(s);
        }
        for (int i=0;i<3;++i)
            lv.obstacles.push_back({6,-8.0f+i*5.5f,CAR_HW,CAR_HH,0,.2f+i*.15f,.3f,.6f});
        lv.obstacles.push_back({ 0,-13,14,.4f,0,.5f,.5f,.5f});
        lv.obstacles.push_back({ 0, 10,14,.4f,0,.5f,.5f,.5f});
        gLevels.push_back(lv);
    }

    // New Level 4 : Tight Parallel Row (Straight but harder than Lv 3)
    {
        Level lv; lv.startX = 8; lv.startZ = 12; lv.startAngle = 180; // Start at far end facing back
        
        // Create 5 straight slots along a tight wall
        for (int i = 0; i < 5; ++i) {
            Slot s; 
            s.cx = -10 + i * 5; 
            s.cz = -8;            // Tucked against the top wall
            s.hw = 1.5f; 
            s.hh = 2.6f; 
            s.angle = 0;          // Straight (0 degrees)
            s.isTarget = (i == 0); // The target is the hardest one in the corner
            lv.slots.push_back(s);
        }

        // Obstacles to create a narrow "S-curve" approach
        // Back wall
        lv.obstacles.push_back({ 0, -11, 15, 0.5f, 0, 0.5f, 0.5f, 0.5f });
        // Bottleneck obstacles (parked cars)
        lv.obstacles.push_back({ -2, -2, CAR_HW, CAR_HH, 0, 0.7f, 0.2f, 0.2f });
        lv.obstacles.push_back({ 6, 4, CAR_HW, CAR_HH, 0, 0.2f, 0.2f, 0.7f });
        
        // Side boundary
        lv.obstacles.push_back({ 13, 0, 0.4f, 12, 0, 0.5f, 0.5f, 0.6f });
        
        gLevels.push_back(lv);
    }
}

// ─────────────────────────────────────────────────────────────
//  Game state
// ─────────────────────────────────────────────────────────────
enum GameStatus { STATUS_PLAYING, STATUS_PARKED, STATUS_CRASHED };

struct CarState {
    float x, z, angle;   // angle: 0=facing +Z, increases CCW (matching sin/cos movement)
    float speed;          // signed units/frame
    float wheelSpin;
    bool  keyFwd, keyBwd, keyLeft, keyRight;
} gCar;

static int        gLevel  = 0;
static GameStatus gStatus = STATUS_PLAYING;

// Physics
static const float MAX_SPEED = 0.20f;
static const float ACCEL     = 0.010f;
static const float FRICTION  = 0.88f;
static const float TURN_RATE = 2.8f;
static const int   TIMER_MS  = 10;

// Window
static int winW = 1100, winH = 700;

// ─────────────────────────────────────────────────────────────
//  Camera system
// ─────────────────────────────────────────────────────────────
enum CameraMode {
    CAM_THIRD_PERSON = 0,
    CAM_TOP          = 1,
    CAM_FIRST_PERSON = 2,
    CAM_SIDE         = 3,
    CAM_ORBIT        = 4
};
static CameraMode gCamMode   = CAM_THIRD_PERSON;
static float      gCamBlend  = 1.0f;

struct CamPos { float ex,ey,ez, lx,ly,lz; };
static CamPos gCamCurrent = {0,4,10, 0,0.9f,0};
static CamPos gCamPrev    = {0,4,10, 0,0.9f,0};

static float gOrbitAngle = 0.0f;

// Projection
static bool  gUsePerspective = true;
static float gFOV            = 50.0f;

// Night mode
static bool  gNightMode = false;

// Camera shake
static float gShakeTimer = 0.0f;
static const float SHAKE_DUR = 0.4f;

// ─────────────────────────────────────────────────────────────
//  Street light positions
// ─────────────────────────────────────────────────────────────
struct StreetLight { float x, z; };
static const StreetLight STREET_LIGHTS[] = {
    {-12,-12},{ 12,-12},
    {-12, 12},{ 12, 12},
    {  0,-12},{  0, 12},
};
static const int NUM_STREET_LIGHTS = 6;

static void addStreetLightPoles()
{
    for (Level &lv : gLevels){
        for (int i=0;i<NUM_STREET_LIGHTS;++i){
            const StreetLight &sl = STREET_LIGHTS[i];
            // small blocking box centered at the lamp base
            Obstacle pole = { sl.x, sl.z, 0.28f, 0.28f, 0.0f, 0.45f, 0.45f, 0.45f };
            lv.obstacles.push_back(pole);
        }
    }
}

// ─────────────────────────────────────────────────────────────
//  Procedural textures
// ─────────────────────────────────────────────────────────────
static GLuint gTexAsphalt  = 0;
static GLuint gTexConcrete = 0;
static GLuint gTexSky      = 0;

static unsigned int gRandState = 12345u;
static unsigned int fastRand()
{
    gRandState ^= gRandState << 13;
    gRandState ^= gRandState >> 17;
    gRandState ^= gRandState << 5;
    return gRandState;
}
static float frand() { return (fastRand() & 0xFFFF) / 65535.0f; }

static void loadTextures()
{
    const int SZ = 128;
    std::vector<unsigned char> data(SZ*SZ*3);

    // Asphalt: dark grey noise
    gRandState = 0xABCDEF01u;
    for (int i=0;i<SZ*SZ;++i){
        unsigned char b = 58+(unsigned char)(frand()*22);
        data[i*3+0]=b; data[i*3+1]=b; data[i*3+2]=(unsigned char)(b+4);
    }
    for (int y=0;y<SZ;y+=8)
        for (int x=0;x<SZ;++x){
            int idx=(y*SZ+x)*3;
            data[idx+0]=(unsigned char)std::min(255,data[idx+0]+9);
            data[idx+1]=(unsigned char)std::min(255,data[idx+1]+9);
            data[idx+2]=(unsigned char)std::min(255,data[idx+2]+9);
        }
    glGenTextures(1,&gTexAsphalt);
    glBindTexture(GL_TEXTURE_2D,gTexAsphalt);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_REPEAT);
    gluBuild2DMipmaps(GL_TEXTURE_2D,GL_RGB,SZ,SZ,GL_RGB,GL_UNSIGNED_BYTE,data.data());

    // Concrete: brick pattern
    gRandState = 0x13579BDFu;
    for (int i=0;i<SZ*SZ;++i){
        int by=(i/SZ)/12;
        float grout=((i%SZ)%16==0||(i/SZ)%12==0)?0.6f:1.0f;
        if (by%2==1){ int ox=((i%SZ)+8)%SZ; grout=(ox%16==0||(i/SZ)%12==0)?0.6f:1.0f; }
        unsigned char b=(unsigned char)(138.0f*grout+frand()*18.0f);
        data[i*3+0]=b;
        data[i*3+1]=(unsigned char)(b*0.92f);
        data[i*3+2]=(unsigned char)(b*0.84f);
    }
    glGenTextures(1,&gTexConcrete);
    glBindTexture(GL_TEXTURE_2D,gTexConcrete);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_REPEAT);
    gluBuild2DMipmaps(GL_TEXTURE_2D,GL_RGB,SZ,SZ,GL_RGB,GL_UNSIGNED_BYTE,data.data());

    // Sky gradient (horizon → zenith)
    std::vector<unsigned char> sky(SZ*SZ*3);
    for (int y=0;y<SZ;++y){
        float t=(float)y/(SZ-1);
        for (int x=0;x<SZ;++x){
            int idx=(y*SZ+x)*3;
            sky[idx+0]=(unsigned char)lerp(135,40,t);
            sky[idx+1]=(unsigned char)lerp(206,80,t);
            sky[idx+2]=(unsigned char)lerp(235,150,t);
        }
    }
    glGenTextures(1,&gTexSky);
    glBindTexture(GL_TEXTURE_2D,gTexSky);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP);
    gluBuild2DMipmaps(GL_TEXTURE_2D,GL_RGB,SZ,SZ,GL_RGB,GL_UNSIGNED_BYTE,sky.data());
}

// ─────────────────────────────────────────────────────────────
//  setupLighting — one-time GL state for all lights
// ─────────────────────────────────────────────────────────────
/**
 *   GL_LIGHT0      — directional sun / moon
 *   GL_LIGHT1..6   — 6 street-lamp spotlights (one per pole)
 *   GL_LIGHT7      — left  car headlight spotlight
 *   (no GL_LIGHT8 in legacy GL — we simulate right HL via LIGHT7 centre position)
 *
 *  Standard OpenGL only guarantees 8 lights (LIGHT0..LIGHT7).
 *  We use all 8: LIGHT0=sun, LIGHT1-6=street lamps, LIGHT7=headlights (merged centre).
 */
static void setupLighting()
{
    glEnable(GL_LIGHTING);
    glShadeModel(GL_SMOOTH); // Gouraud shading for smooth light interpolation
    glEnable(GL_NORMALIZE);            // keep normals unit-length after scaling
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK,GL_AMBIENT_AND_DIFFUSE);

    // Material specular
    //  Specular reflectance 0.45 = moderate shininess, 55.0f shininess exponent = tight highlight
    GLfloat mspec[]  = {0.45f,0.45f,0.45f,1.0f};
    GLfloat mshine[] = {55.0f};
    glMaterialfv(GL_FRONT,GL_SPECULAR, mspec);
    glMaterialfv(GL_FRONT,GL_SHININESS,mshine);

    // LIGHT0 — sun (position set per-frame in updateDynamicLights)
    glEnable(GL_LIGHT0);

    // LIGHT1..6 — street lamps
    for (int i=0;i<NUM_STREET_LIGHTS&&i<6;++i){
        GLenum lid=(GLenum)(GL_LIGHT1+i);
        glEnable(lid);
        // Attenuation as required: constant=1, linear=0.09, quadratic=0.032
        glLightf(lid,GL_CONSTANT_ATTENUATION,  1.0f);
        glLightf(lid,GL_LINEAR_ATTENUATION,    0.09f);
        glLightf(lid,GL_QUADRATIC_ATTENUATION, 0.032f);
        // Spotlight: narrow 40° cone pointing straight down
        glLightf(lid,GL_SPOT_CUTOFF,   15.0f); // cone angle
        glLightf(lid,GL_SPOT_EXPONENT, 18.0f); //  controls how brightness falls off from the cone center toward its edge.
    }

    // LIGHT7 — car headlight (updated per frame)
    glEnable(GL_LIGHT7);
    glLightf(GL_LIGHT7,GL_CONSTANT_ATTENUATION,  1.0f);
    glLightf(GL_LIGHT7,GL_LINEAR_ATTENUATION,    0.04f);
    glLightf(GL_LIGHT7,GL_QUADRATIC_ATTENUATION, 0.005f);
    glLightf(GL_LIGHT7,GL_SPOT_CUTOFF,   22.0f);
    glLightf(GL_LIGHT7,GL_SPOT_EXPONENT, 14.0f);
}

// ─────────────────────────────────────────────────────────────
//  updateDynamicLights — called each frame after ModelView set
// ─────────────────────────────────────────────────────────────
/**
 * Coordinate convention reminder:
 *   Car forward = +Z in local space.
 *   In world space:  fwdX = sinf(angle*D2R),  fwdZ = cosf(angle*D2R)
 *   The front face of the car is at local Z = +CAR_HW from centre.
 */
static void updateDynamicLights()
{
    // ── LIGHT 0: Sun or Moon ──────────────────────────────────
    if (!gNightMode){
        // Bright daytime directional light
        GLfloat sunPos[]  = {30.0f,60.0f,20.0f,1.0f};  // positional (w=1) → directional feel
        GLfloat diff0[]   = {0.92f,0.88f,0.80f,1.0f};  // main color of the light , a warm yellowish-white — like daylight
        GLfloat amb0[]    = {0.35f,0.33f,0.28f,1.0f};  // background light -   the amount of light present even on surfaces facing away from the sun
        GLfloat spec0[]   = {0.55f,0.55f,0.50f,1.0f};  // shiny sparkle color -  a soft white highlight 
        glLightfv(GL_LIGHT0,GL_POSITION,sunPos); // Place the light at that address
        glLightfv(GL_LIGHT0,GL_DIFFUSE, diff0); // Use this as the main light color
        glLightfv(GL_LIGHT0,GL_AMBIENT, amb0); // Also add this small everywhere-light.
        glLightfv(GL_LIGHT0,GL_SPECULAR,spec0); // Use this for shiny highlights
        // Disable spot for LIGHT0 (must set cutoff=180 to make it a point/directional)
        glLightf(GL_LIGHT0,GL_SPOT_CUTOFF,180.0f);
    } else {
        // Night: near-black moonlight — scene truly dark except near lamps/headlights
        GLfloat moonPos[] = {-8.0f,40.0f,-15.0f,1.0f};
        GLfloat diff0[]   = {0.015f,0.015f,0.04f,1.0f};  // barely visible
        GLfloat amb0[]    = {0.008f,0.008f,0.018f,1.0f}; // very low global ambient
        GLfloat spec0[]   = {0.0f,  0.0f,  0.0f, 1.0f};
        glLightfv(GL_LIGHT0,GL_POSITION,moonPos);
        glLightfv(GL_LIGHT0,GL_DIFFUSE, diff0);
        glLightfv(GL_LIGHT0,GL_AMBIENT, amb0);
        glLightfv(GL_LIGHT0,GL_SPECULAR,spec0);
        glLightf(GL_LIGHT0,GL_SPOT_CUTOFF,180.0f);
    }

    // ── LIGHTS 1–6: Street lamp spotlights ───────────────────
    // In daytime they are off (dim). At night they cast warm yellow cones.
    if (!gNightMode){
        GLfloat offD[]={0.04f,0.04f,0.02f,1.0f};  //  diffuse color for each lamp now: very small numbers
        GLfloat offA[]={0.0f, 0.0f, 0.0f, 1.0f};  // ambient color for each lamp: zero, so they don't add to overall ambient
        GLfloat dir[] ={0.0f,-1.0f, 0.0f}; // spotlight direction: straight down in world space
        for (int i=0;i<NUM_STREET_LIGHTS&&i<6;++i){
            GLenum lid=(GLenum)(GL_LIGHT1+i);
            const StreetLight& sl=STREET_LIGHTS[i]; 
            GLfloat pos[]={sl.x,6.8f,sl.z,1.0f}; 
            glLightfv(lid,GL_POSITION,      pos);
            glLightfv(lid,GL_SPOT_DIRECTION,dir);
            glLightfv(lid,GL_DIFFUSE,       offD);
            glLightfv(lid,GL_AMBIENT,       offA); 
            GLfloat offS[]={0.0f,0.0f,0.0f,1.0f}; // specular color for each lamp: zero, so they don't produce shiny highlights
            glLightfv(lid,GL_SPECULAR,offS); 
        }
    } else {
        // Night: warm yellow spotlights pointing straight down
        GLfloat diffS[] = {1.10f,1.00f,0.55f,1.0f};  // warm yellow, bright
        GLfloat specS[] = {0.55f,0.50f,0.20f,1.0f};
        GLfloat ambS[]  = {0.0f, 0.0f, 0.0f, 1.0f};  // no ambient from lamp
        GLfloat dir[]   = {0.0f,-1.0f, 0.0f};
        for (int i=0;i<NUM_STREET_LIGHTS&&i<6;++i){
            GLenum lid=(GLenum)(GL_LIGHT1+i);
            const StreetLight& sl=STREET_LIGHTS[i];
            // Position at top of pole
            GLfloat pos[]={sl.x,6.8f,sl.z,1.0f};
            glLightfv(lid,GL_POSITION,      pos);
            glLightfv(lid,GL_SPOT_DIRECTION,dir);
            glLightfv(lid,GL_DIFFUSE,       diffS);
            glLightfv(lid,GL_SPECULAR,      specS);
            glLightfv(lid,GL_AMBIENT,       ambS);
            // Attenuation already set in setupLighting; re-affirm here
            glLightf(lid,GL_CONSTANT_ATTENUATION,  1.0f);
            glLightf(lid,GL_LINEAR_ATTENUATION,    0.09f);
            glLightf(lid,GL_QUADRATIC_ATTENUATION, 0.032f);
            glLightf(lid,GL_SPOT_CUTOFF,   15.0f);
            glLightf(lid,GL_SPOT_EXPONENT, 18.0f);
        }
    }

    // ── LIGHT 7: Car headlights (centred between two visual lights) ──
    //   fwdX = sin(angle),  fwdZ = cos(angle)
    float rad  = gCar.angle * D2R;
    float fwdX = sinf(rad);
    float fwdZ = cosf(rad);

    // Centre front of car: local (0, 0.55, CAR_HW) = world offset fwdX*CAR_HW, fwdZ*CAR_HW
    float hx = gCar.x + fwdX * CAR_HH;   // CAR_HW is half-depth along Z
    float hz = gCar.z + fwdZ * CAR_HH;
    float hy = 0.55f;

    GLfloat headPos[]={hx, hy, hz, 1.0f};
    // Spotlight direction: forward and slightly downward to illuminate road
    GLfloat headDir[]={fwdX, -0.18f, fwdZ};

    if (!gNightMode){
        // Daytime: subtle
        GLfloat dD[]={0.35f,0.35f,0.30f,1.0f};
        GLfloat dA[]={0.0f, 0.0f, 0.0f, 1.0f};
        GLfloat dS[]={0.15f,0.15f,0.10f,1.0f};
        glLightfv(GL_LIGHT7,GL_DIFFUSE, dD);
        glLightfv(GL_LIGHT7,GL_AMBIENT, dA);
        glLightfv(GL_LIGHT7,GL_SPECULAR,dS);
        glLightf (GL_LIGHT7,GL_SPOT_CUTOFF,  22.0f);
        glLightf (GL_LIGHT7,GL_SPOT_EXPONENT, 6.0f);
        glLightf (GL_LIGHT7,GL_LINEAR_ATTENUATION,    0.12f);
        glLightf (GL_LIGHT7,GL_QUADRATIC_ATTENUATION, 0.015f);
    } else {
        // Night: intense white beam — clearly illuminates road ahead
        GLfloat nD[]={2.8f,2.6f,2.2f,1.0f};   // very bright
        GLfloat nA[]={0.0f,0.0f,0.0f,1.0f};
        GLfloat nS[]={1.2f,1.2f,1.0f,1.0f};
        glLightfv(GL_LIGHT7,GL_DIFFUSE, nD);
        glLightfv(GL_LIGHT7,GL_AMBIENT, nA);
        glLightfv(GL_LIGHT7,GL_SPECULAR,nS);
        glLightf (GL_LIGHT7,GL_SPOT_CUTOFF,   22.0f);
        glLightf (GL_LIGHT7,GL_SPOT_EXPONENT, 14.0f);
        glLightf (GL_LIGHT7,GL_LINEAR_ATTENUATION,    0.02f);
        glLightf (GL_LIGHT7,GL_QUADRATIC_ATTENUATION, 0.003f);
    }
    glLightfv(GL_LIGHT7,GL_POSITION,      headPos);
    glLightfv(GL_LIGHT7,GL_SPOT_DIRECTION,headDir);
}

// ─────────────────────────────────────────────────────────────
//  Camera helpers
// ─────────────────────────────────────────────────────────────

/**
 * computeCamera — ideal eye/look-at for a given mode.
 */
static CamPos computeCamera(CameraMode mode)
{
    float rad  = gCar.angle * D2R;
    float sinA = sinf(rad), cosA = cosf(rad);
    CamPos p = {};

    switch (mode){
    case CAM_THIRD_PERSON:
        // Behind and above: subtract forward vector from car position
        p.ex = gCar.x - sinA * 9.0f;
        p.ey = 4.5f;
        p.ez = gCar.z - cosA * 9.0f;
        p.lx = gCar.x;  p.ly = 0.9f;  p.lz = gCar.z;
        break;

    case CAM_TOP:
        // Straight up, no offset
        p.ex = gCar.x;  p.ey = 32.0f;  p.ez = gCar.z + 0.001f;
        p.lx = gCar.x;  p.ly = 0.0f;   p.lz = gCar.z;
        break;

    case CAM_FIRST_PERSON:
        // ─────────────────────────────────────────────────────
        {
            float eyeFwd  =  1.1f;   // slightly ahead of car centre (local Z)
            float eyeH    =  1.3f;   // dashboard eye height

            // World position of driver eye
            p.ex = gCar.x + sinA * eyeFwd;
            p.ey = eyeH;
            p.ez = gCar.z + cosA * eyeFwd;

            // Look target: 10 units ahead, slightly below eye height for road feel
            p.lx = p.ex + sinA * 10.0f;
            p.ly = eyeH - 0.20f;
            p.lz = p.ez + cosA * 10.0f;
        }
        break;

    case CAM_SIDE:
        // Right side of the car: right vector = (cosA, 0, -sinA)
        {
            float dist = 7.5f;
            p.ex = gCar.x + cosA * dist;
            p.ey = 2.8f;
            p.ez = gCar.z - sinA * dist;
            p.lx = gCar.x;  p.ly = 0.7f;  p.lz = gCar.z;
        }
        break;

    case CAM_ORBIT:
        {
            float orb = gOrbitAngle * D2R;
            float d   = 12.0f;
            p.ex = gCar.x + sinf(orb)*d;
            p.ey = 5.5f;
            p.ez = gCar.z + cosf(orb)*d;
            p.lx = gCar.x;  p.ly = 1.0f;  p.lz = gCar.z;
        }
        break;
    }
    return p;
}

static void switchCameraMode(CameraMode newMode)
{
    if (newMode == gCamMode) return;
    gCamPrev  = gCamCurrent;
    gCamMode  = newMode;
    gCamBlend = 0.0f;
    if (newMode == CAM_ORBIT) gOrbitAngle = gCar.angle;
}

/**
 * setupCamera — applies smoothly interpolated camera.
 */
static void setupCamera()
{
    const float BLEND_SPEED = 0.08f;
    gCamBlend = std::min(1.0f, gCamBlend + BLEND_SPEED);

    CamPos tgt = computeCamera(gCamMode);

    gCamCurrent.ex = lerp(gCamPrev.ex,tgt.ex,gCamBlend);
    gCamCurrent.ey = lerp(gCamPrev.ey,tgt.ey,gCamBlend);
    gCamCurrent.ez = lerp(gCamPrev.ez,tgt.ez,gCamBlend);
    gCamCurrent.lx = lerp(gCamPrev.lx,tgt.lx,gCamBlend);
    gCamCurrent.ly = lerp(gCamPrev.ly,tgt.ly,gCamBlend);
    gCamCurrent.lz = lerp(gCamPrev.lz,tgt.lz,gCamBlend);

    float ex=gCamCurrent.ex, ey=gCamCurrent.ey, ez=gCamCurrent.ez;
    float lx=gCamCurrent.lx, ly=gCamCurrent.ly, lz=gCamCurrent.lz;

    // Camera shake on collision
    if (gShakeTimer > 0.0f){
        float intensity = gShakeTimer / SHAKE_DUR * 0.25f;
        ex += (frand()-0.5f)*intensity;
        ey += (frand()-0.5f)*intensity*0.5f;
        ez += (frand()-0.5f)*intensity;
        gShakeTimer -= TIMER_MS/1000.0f;
        if (gShakeTimer<0.0f) gShakeTimer=0.0f;
    }

    // Top-down: align screen-up with car's forward so car always faces "up"
    if (gCamMode == CAM_TOP){
        float rad2=gCar.angle*D2R;
        gluLookAt(ex,ey,ez, lx,ly,lz, sinf(rad2),0.0f,cosf(rad2)); // Rotate "up" vector to match car angle, so car faces up the screen
    } else {
        gluLookAt(ex,ey,ez, lx,ly,lz, 0.0f,1.0f,0.0f); 
    }
}

static void setupProjection()
{
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity(); // Reset projection matrix before applying new projection
    float aspect=(float)winW/(float)winH;

    if (!gUsePerspective){
        float halfW=24.0f, halfH=halfW/aspect;
        glOrtho(-halfW, halfW, -halfH, halfH, -5.0f, 300.0f); 
    } else {
        gluPerspective(gFOV, aspect, 0.5f, 600.0f);
    }
    glMatrixMode(GL_MODELVIEW); // Switch back to ModelView for drawing
    glLoadIdentity();
}

// ─────────────────────────────────────────────────────────────
//  Level loading
// ─────────────────────────────────────────────────────────────
static void loadLevel(int idx)
{
    if (idx>=(int)gLevels.size()) idx=(int)gLevels.size()-1;
    gLevel=idx; gStatus=STATUS_PLAYING;
    const Level& lv=gLevels[gLevel];
    gCar.x=lv.startX; gCar.z=lv.startZ; gCar.angle=lv.startAngle;
    gCar.speed=0; gCar.wheelSpin=0;
    gCar.keyFwd=gCar.keyBwd=gCar.keyLeft=gCar.keyRight=false;
    gShakeTimer=0;
    gCamCurrent=computeCamera(gCamMode);
    gCamPrev=gCamCurrent; gCamBlend=1.0f;
}

// ─────────────────────────────────────────────────────────────
//  Collision helpers
// ─────────────────────────────────────────────────────────────
static OBB carOBB(){ return {{gCar.x,gCar.z},CAR_HW,CAR_HH,gCar.angle}; }

static bool checkCollision()
{
    OBB car=carOBB();
    for (const Obstacle& obs:gLevels[gLevel].obstacles){
        OBB box={{obs.cx,obs.cz},obs.hw,obs.hh,obs.angle};
        if (obbOverlap(car,box)) return true;
    }
    return false;
}

static bool checkParking()
{
    OBB car=carOBB();
    for (const Slot& sl:gLevels[gLevel].slots){
        if (!sl.isTarget) continue;
        OBB slot={{sl.cx,sl.cz},sl.hw,sl.hh,sl.angle};
        if (obbContains(slot,car)) return true;
    }
    return false;
}

// ─────────────────────────────────────────────────────────────
//  Physics update
// ─────────────────────────────────────────────────────────────
static void updateGameState()
{
    if (gStatus!=STATUS_PLAYING) return;

    // Speed-proportional steering
    float sf=fabsf(gCar.speed)/MAX_SPEED;
    float ta=TURN_RATE*sf;
    if (gCar.keyLeft)  gCar.angle+=(gCar.speed>=0?  ta:-ta);    // Steer left or right based on current speed direction (forward or backward)
    if (gCar.keyRight) gCar.angle+=(gCar.speed>=0? -ta: ta);    
    while (gCar.angle<   0.0f) gCar.angle+=360.0f;
    while (gCar.angle>=360.0f) gCar.angle-=360.0f;
  
    // logic for forward and backward keys ...  Acceleration and friction
    if (gCar.keyFwd){
        gCar.speed+=ACCEL;
        if (gCar.speed>MAX_SPEED) gCar.speed=MAX_SPEED;
    } else if (gCar.keyBwd){
        gCar.speed-=ACCEL;
        if (gCar.speed<-MAX_SPEED) gCar.speed=-MAX_SPEED;
    } else {
        gCar.speed*=FRICTION;
        if (fabsf(gCar.speed)<0.001f) gCar.speed=0.0f;
    }

    float prevX=gCar.x, prevZ=gCar.z;
    float rad=gCar.angle*D2R;
    gCar.x+=gCar.speed*sinf(rad);
    gCar.z+=gCar.speed*cosf(rad);
    gCar.wheelSpin-=gCar.speed*20.0f;

    static const float BOUND=37.5f;
    bool hitBound=false;
    if (gCar.x> BOUND){gCar.x= BOUND;hitBound=true;}
    if (gCar.x<-BOUND){gCar.x=-BOUND;hitBound=true;}
    if (gCar.z> BOUND){gCar.z= BOUND;hitBound=true;}
    if (gCar.z<-BOUND){gCar.z=-BOUND;hitBound=true;}
    if (hitBound){gCar.speed=0;gStatus=STATUS_CRASHED;gShakeTimer=SHAKE_DUR;return;}

    if (checkCollision()){
        gCar.x=prevX; gCar.z=prevZ;
        gCar.speed=0; gStatus=STATUS_CRASHED; gShakeTimer=SHAKE_DUR; return;
    }
    if (fabsf(gCar.speed)<0.01f&&checkParking()){gCar.speed=0;gStatus=STATUS_PARKED;}
}

// ─────────────────────────────────────────────────────────────
//  Drawing helpers
// ─────────────────────────────────────────────────────────────
static void drawBox(float w,float h,float d)
{ glPushMatrix(); glScalef(w,h,d); glutSolidCube(1.0f); glPopMatrix(); }

static void drawWheel(float ox,float oy,float oz,float spin)
{
    glPushMatrix();
    glTranslatef(ox,oy,oz);
    glRotatef(spin,1,0,0);
    glRotatef(90,0,1,0);
    glColor3f(0.12f,0.12f,0.12f);
    glutSolidTorus(0.18f,0.38f,12,24);
    glColor3f(0.75f,0.75f,0.80f);
    glutSolidTorus(0.06f,0.22f,8,16);
    glPopMatrix();
}

// ─────────────────────────────────────────────────────────────
//  setupCar / drawCar
//  Body extents in LOCAL space:
//    X (side):    ±1.55 → CAR_HH = 1.55
//    Z (forward): ±0.78 → CAR_HW = 0.78
//    Y (up):      0..1.35
//
//  Front face = +Z.  Rear = -Z.  Left = -X.  Right = +X.
// ─────────────────────────────────────────────────────────────
static void setupCar()
{
    // Called once if any one-time car GL resources were needed.
    // Currently nothing needed; geometry is immediate-mode.
}

static void drawCar(float r,float g,float b)
{
    // ── Main body ─────────────────────────────────────────────
    glColor3f(r,g,b);
    glPushMatrix(); glTranslatef(0,0.44f,0); drawBox(1.70f,0.72f,4.20f); glPopMatrix();

    // ── Cabin / roof ──────────────────────────────────────────
    glColor3f(r*0.85f,g*0.85f,b*0.85f);
    glPushMatrix(); glTranslatef(0,1.04f,-0.20f); drawBox(1.40f,0.60f,2.00f); glPopMatrix();

    // ── Windshield — on FRONT (+Z) face ───────────────────────
    glColor3f(0.52f,0.78f,0.95f);
    glPushMatrix();
    glTranslatef(0, 0.98f, 0.82f);
    glRotatef(-20.0f,1,0,0);
    drawBox(1.30f, 0.52f, 0.06f);
    glPopMatrix();

    // ── Rear window — on REAR (-Z) face ───────────────────────
    glColor3f(0.46f,0.66f,0.84f);
    glPushMatrix();
    glTranslatef(0, 0.98f,-1.22f);
    glRotatef(20.0f,1,0,0);
    drawBox(1.30f, 0.52f, 0.06f);
    glPopMatrix();

    // (Side windows/glasses completely removed)

    // ── Front bumper — on FRONT (+Z) face ────────────────────
    glColor3f(0.18f,0.18f,0.20f);
    glPushMatrix(); glTranslatef(0, 0.22f, 2.16f); drawBox(1.60f,0.30f,0.12f); glPopMatrix();

    // ── Rear bumper — on REAR (-Z) face ──────────────────────
    glPushMatrix(); glTranslatef(0, 0.22f,-2.16f); drawBox(1.60f,0.30f,0.12f); glPopMatrix();

    // ── Front grille ──────────────────────────────────────────
    glColor3f(0.12f,0.12f,0.14f);
    glPushMatrix(); glTranslatef(0, 0.44f, 2.12f); drawBox(0.90f,0.22f,0.05f); glPopMatrix();

    // ── HEADLIGHTS ────────────────────────────────────────────
    GLfloat emitHL[]={0.9f,0.9f,0.7f,1.0f};
    glMaterialfv(GL_FRONT,GL_EMISSION,emitHL);
    glColor3f(1.0f,0.97f,0.80f);
    glPushMatrix(); glTranslatef( 0.55f,0.50f, 2.12f); drawBox(0.35f,0.18f,0.06f); glPopMatrix();
    glPushMatrix(); glTranslatef(-0.55f,0.50f, 2.12f); drawBox(0.35f,0.18f,0.06f); glPopMatrix();
    
    GLfloat noEmit[]={0.0f,0.0f,0.0f,1.0f};
    glMaterialfv(GL_FRONT,GL_EMISSION,noEmit);

    // ── TAIL LIGHTS ───────────────────────────────────────────
    GLfloat emitTL[]={0.7f,0.0f,0.0f,1.0f};
    glMaterialfv(GL_FRONT,GL_EMISSION,emitTL);
    glColor3f(0.92f,0.05f,0.05f);
    glPushMatrix(); glTranslatef( 0.55f,0.50f,-2.12f); drawBox(0.35f,0.18f,0.06f); glPopMatrix();
    glPushMatrix(); glTranslatef(-0.55f,0.50f,-2.12f); drawBox(0.35f,0.18f,0.06f); glPopMatrix();
    glMaterialfv(GL_FRONT,GL_EMISSION,noEmit);

    // ── Hood (bonnet) ─────────────────────────────────────────
    glColor3f(r*0.93f,g*0.93f,b*0.93f);
    glPushMatrix(); glTranslatef(0, 0.83f, 1.45f); drawBox(1.60f,0.08f,1.30f); glPopMatrix();

    // ── Boot (trunk) ──────────────────────────────────────────
    glPushMatrix(); glTranslatef(0, 0.83f,-1.65f); drawBox(1.60f,0.08f,0.90f); glPopMatrix();

    // ── Wheels ────────────────────────────────────────────────
    drawWheel( 0.90f,0.38f,  1.30f, gCar.wheelSpin);
    drawWheel(-0.90f,0.38f,  1.30f, gCar.wheelSpin);
    drawWheel( 0.90f,0.38f, -1.30f, gCar.wheelSpin);
    drawWheel(-0.90f,0.38f, -1.30f, gCar.wheelSpin);
}

// ─────────────────────────────────────────────────────────────
//  setupHeadlights — visual spotlight cones drawn as geometry
//  (separate from GL_LIGHT7 which handles actual illumination)
// ─────────────────────────────────────────────────────────────
static void setupHeadlights()
{
    // This function draws visual headlight cone geometry in night mode.
    // The actual light source is GL_LIGHT7 updated in updateDynamicLights().
    if (!gNightMode) return;

    float rad  = gCar.angle * D2R;
    float sinA = sinf(rad), cosA = cosf(rad);

    // Right vector in world (perpendicular to forward, in XZ plane)
    float rgtX =  cosA, rgtZ = -sinA;

    // Front-centre of car in world
    float fcX = gCar.x + sinA * CAR_HH;
    float fcZ = gCar.z + cosA * CAR_HH;

    // Draw translucent cone from each headlight
    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);

    // Offset left/right headlight positions
    float hlOffsets[][2] = {{0.55f, 0}, {-0.55f, 0}};  // local X offsets
    float coneLen = 8.0f;
    float coneW   = 2.5f;
    for (int h=0;h<2;++h){
        float ox = hlOffsets[h][0];
        // World position of this headlight
        float hx = fcX + rgtX*ox;
        float hz = fcZ + rgtZ*ox;
        float hy = 0.50f;

        // Draw a simple triangle as a 2D cone projected on the ground
        float tipX = hx + sinA*coneLen;
        float tipZ = hz + cosA*coneLen;

        glColor4f(1.0f,0.95f,0.70f,0.10f);
        glBegin(GL_TRIANGLES);
        glVertex3f(hx, hy, hz);
        glVertex3f(tipX + rgtX*coneW*0.5f, 0.02f, tipZ + rgtZ*coneW*0.5f);
        glVertex3f(tipX - rgtX*coneW*0.5f, 0.02f, tipZ - rgtZ*coneW*0.5f);
        glEnd();
    }

    glDisable(GL_BLEND);
    glEnable(GL_LIGHTING);
}

// ─────────────────────────────────────────────────────────────
//  setupStreetLights — draw lamp-pool halos on ground at night
// ─────────────────────────────────────────────────────────────
static void setupStreetLights()
{
    // Draw a soft yellow disc under each lamp when night mode is active.
    // This gives a visible bright zone that contrasts with dark surroundings.
    if (!gNightMode) return;
    // Draw additive halos slightly above the ground to avoid z-fighting.
    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    // Additive blending prevents halos from darkening the ground (light adds up)
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    glDisable(GL_TEXTURE_2D);

    glDepthMask(GL_FALSE);

    for (int i=0;i<NUM_STREET_LIGHTS;++i){
        const StreetLight& sl=STREET_LIGHTS[i];
        float cx=sl.x, cz=sl.z;
        float radius=1.2f;
        int   segs=24;

        // Center slightly above ground to avoid z-fighting with textured ground
        float centerY = 0.03f;
        float edgeY   = 0.02f;

        // Gradient disc: bright centre, transparent edge (additive)
        glBegin(GL_TRIANGLE_FAN);
        glColor4f(1.0f,0.92f,0.50f, 0.40f);   // centre colour
        glVertex3f(cx, centerY, cz);
        for (int s=0;s<=segs;++s){
            float a=(float)s/segs*2.0f*PI;
            glColor4f(1.0f,0.88f,0.40f, 0.0f); // transparent at edge
            glVertex3f(cx+cosf(a)*radius, edgeY, cz+sinf(a)*radius);
        }
        glEnd();
    }

    // Restore depth writes and GL state
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_LIGHTING);
}

// ─────────────────────────────────────────────────────────────
//  drawShadow — flat projected shadow under car
// ─────────────────────────────────────────────────────────────
static void drawShadow()
{
    glPushMatrix();
    glTranslatef(gCar.x,0.015f,gCar.z);
    glRotatef(gCar.angle,0,1,0);
    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    
    // Shadow footprint matches NEW car dimensions
    glColor4f(0,0,0,0.32f);
    glBegin(GL_QUADS);
    glVertex3f(-0.95f,0,  2.20f);
    glVertex3f( 0.95f,0,  2.20f);
    glVertex3f( 0.95f,0, -2.20f);
    glVertex3f(-0.95f,0, -2.20f);
    glEnd();
    
    glDisable(GL_BLEND);
    glEnable(GL_LIGHTING);
    glPopMatrix();
}
// ─────────────────────────────────────────────────────────────
//  drawGround — textured asphalt + lane markings
// ─────────────────────────────────────────────────────────────
static void drawGround()
{
    glDisable(GL_LIGHTING);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D,gTexAsphalt);
    glColor3f(1,1,1);

    float rep=6.0f;
    glBegin(GL_QUADS);
    glNormal3f(0,1,0);
    glTexCoord2f(0,0);   glVertex3f(-40,0,-40);
    glTexCoord2f(rep,0); glVertex3f( 40,0,-40);
    glTexCoord2f(rep,rep);glVertex3f( 40,0, 40);
    glTexCoord2f(0,rep); glVertex3f(-40,0, 40);
    glEnd();
    glDisable(GL_TEXTURE_2D);

    // Centre dashes
    glColor3f(0.95f,0.95f,0.95f);
    glLineWidth(2.0f);
    glBegin(GL_LINES);
    for (float z=-38;z<38;z+=3.5f){
        glVertex3f(0,0.025f,z);
        glVertex3f(0,0.025f,z+2.0f);
    }
    glEnd();
    glLineWidth(1.0f);

    // Boundary line
    glColor3f(0.95f,0.80f,0.10f);
    glLineWidth(2.5f);
    glBegin(GL_LINE_LOOP);
    glVertex3f(-38,0.03f,-38); glVertex3f(38,0.03f,-38);
    glVertex3f( 38,0.03f, 38); glVertex3f(-38,0.03f,38);
    glEnd();
    glLineWidth(1.0f);

    glEnable(GL_LIGHTING);
}

// ─────────────────────────────────────────────────────────────
//  drawSkybox
// ─────────────────────────────────────────────────────────────
static void drawSkybox()
{
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D,gTexSky);
    glColor3f(gNightMode?0.05f:1.0f, gNightMode?0.05f:1.0f, gNightMode?0.12f:1.0f);

    float S=200.0f;
    glBegin(GL_QUADS);
    glTexCoord2f(0,0); glVertex3f(-S,S,-S);
    glTexCoord2f(1,0); glVertex3f( S,S,-S);
    glTexCoord2f(1,1); glVertex3f( S,S, S);
    glTexCoord2f(0,1); glVertex3f(-S,S, S);

    glTexCoord2f(0,0); glVertex3f(-S,-S,-S);
    glTexCoord2f(1,0); glVertex3f( S,-S,-S);
    glTexCoord2f(1,1); glVertex3f( S, S,-S);
    glTexCoord2f(0,1); glVertex3f(-S, S,-S);

    glTexCoord2f(0,0); glVertex3f( S,-S, S);
    glTexCoord2f(1,0); glVertex3f(-S,-S, S);
    glTexCoord2f(1,1); glVertex3f(-S, S, S);
    glTexCoord2f(0,1); glVertex3f( S, S, S);

    glTexCoord2f(0,0); glVertex3f(-S,-S, S);
    glTexCoord2f(1,0); glVertex3f(-S,-S,-S);
    glTexCoord2f(1,1); glVertex3f(-S, S,-S);
    glTexCoord2f(0,1); glVertex3f(-S, S, S);

    glTexCoord2f(0,0); glVertex3f( S,-S,-S);
    glTexCoord2f(1,0); glVertex3f( S,-S, S);
    glTexCoord2f(1,1); glVertex3f( S, S, S);
    glTexCoord2f(0,1); glVertex3f( S, S,-S);
    glEnd();

    glDisable(GL_TEXTURE_2D);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
}

// ─────────────────────────────────────────────────────────────
//  drawStreetLightPoles
// ─────────────────────────────────────────────────────────────
static void drawStreetLightPoles()
{
    for (int i=0;i<NUM_STREET_LIGHTS;++i){
        const StreetLight& sl=STREET_LIGHTS[i];
        glPushMatrix();
        glTranslatef(sl.x,0,sl.z);

        // Pole
        glColor3f(0.40f,0.40f,0.42f);
        glPushMatrix(); glTranslatef(0,3.0f,0); drawBox(0.12f,6.0f,0.12f); glPopMatrix();

        // Arm
        glPushMatrix(); glTranslatef(0.5f,6.2f,0); drawBox(1.0f,0.10f,0.10f); glPopMatrix();

        // Lamp head housing
        glPushMatrix(); glTranslatef(1.0f,6.1f,0);
        glColor3f(0.22f,0.22f,0.22f);
        drawBox(0.40f,0.18f,0.40f);

        // Lamp face glow
        if (gNightMode){
            GLfloat em[]={0.9f,0.85f,0.40f,1.0f};
            glMaterialfv(GL_FRONT,GL_EMISSION,em);
            glColor3f(1.0f,0.95f,0.60f);
        } else {
            glColor3f(0.80f,0.78f,0.50f);
        }
        glPushMatrix(); glTranslatef(0,-0.12f,0); drawBox(0.32f,0.06f,0.32f); glPopMatrix();
        GLfloat ne[]={0,0,0,1}; glMaterialfv(GL_FRONT,GL_EMISSION,ne);
        glPopMatrix();

        glPopMatrix();
    }
}

// ─────────────────────────────────────────────────────────────
//  drawParkingSlots
// ─────────────────────────────────────────────────────────────
static void drawParkingSlots()
{
    glDisable(GL_LIGHTING);
    glLineWidth(3.0f);

    const Level& lv=gLevels[gLevel];
    for (const Slot& sl:lv.slots){
        OBB obb={{sl.cx,sl.cz},sl.hw,sl.hh,sl.angle};
        Vec2 c[4]; obb.corners(c);

        if (sl.isTarget) glColor3f(0.10f,0.95f,0.10f);
        else             glColor3f(0.95f,0.88f,0.12f);
        glBegin(GL_LINE_LOOP);
        for (int i=0;i<4;++i) glVertex3f(c[i].x,0.03f,c[i].z);
        glEnd();

        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
        if (sl.isTarget) glColor4f(0.10f,0.95f,0.10f,0.20f);
        else             glColor4f(0.95f,0.88f,0.12f,0.10f);
        glBegin(GL_QUADS);
        for (int i=0;i<4;++i) glVertex3f(c[i].x,0.02f,c[i].z);
        glEnd();
        glDisable(GL_BLEND);

        // Arrow
        Vec2 front=(c[0]+c[3])*0.5f, back=(c[1]+c[2])*0.5f;
        Vec2 dir={(back.x-front.x)*0.45f,(back.z-front.z)*0.45f};
        Vec2 tip={front.x+dir.x,front.z+dir.z};
        Vec2 perp={-dir.z*0.35f,dir.x*0.35f};
        glColor3f(sl.isTarget?0.0f:0.95f, sl.isTarget?1.0f:0.75f, 0.0f);
        glBegin(GL_TRIANGLES);
        glVertex3f(tip.x,              0.04f,tip.z);
        glVertex3f(front.x+perp.x,     0.04f,front.z+perp.z);
        glVertex3f(front.x-perp.x,     0.04f,front.z-perp.z);
        glEnd();
    }
    glLineWidth(1.0f);
    glEnable(GL_LIGHTING);
}

// ─────────────────────────────────────────────────────────────
//  drawObstacles
// ─────────────────────────────────────────────────────────────
static void drawObstacles()
{
    const Level& lv=gLevels[gLevel];
    glEnable(GL_TEXTURE_2D);

    for (const Obstacle& obs:lv.obstacles){
        bool isWall=(obs.hh<1.0f||obs.hw<1.0f);
        glPushMatrix();
        glTranslatef(obs.cx,0,obs.cz);
        glRotatef(obs.angle,0,1,0);

        if (isWall){
            glBindTexture(GL_TEXTURE_2D,gTexConcrete);
            glColor3f(0.85f,0.82f,0.78f);
            glPushMatrix();
            glTranslatef(0,0.75f,0);
            
            glScalef(obs.hw*2.0f, 1.5f, obs.hh*2.0f); 
            
            float hw=0.5f,hh=0.5f,hd=0.5f;
            glBegin(GL_QUADS);
            glNormal3f(0,0,1);
            glTexCoord2f(0,0); glVertex3f(-hw,-hh,hd);
            glTexCoord2f(1,0); glVertex3f( hw,-hh,hd);
            glTexCoord2f(1,1); glVertex3f( hw, hh,hd);
            glTexCoord2f(0,1); glVertex3f(-hw, hh,hd);
            glNormal3f(0,0,-1);
            glTexCoord2f(0,0); glVertex3f( hw,-hh,-hd);
            glTexCoord2f(1,0); glVertex3f(-hw,-hh,-hd);
            glTexCoord2f(1,1); glVertex3f(-hw, hh,-hd);
            glTexCoord2f(0,1); glVertex3f( hw, hh,-hd);
            glNormal3f(-1,0,0);
            glTexCoord2f(0,0); glVertex3f(-hw,-hh,-hd);
            glTexCoord2f(1,0); glVertex3f(-hw,-hh, hd);
            glTexCoord2f(1,1); glVertex3f(-hw, hh, hd);
            glTexCoord2f(0,1); glVertex3f(-hw, hh,-hd);
            glNormal3f(1,0,0);
            glTexCoord2f(0,0); glVertex3f( hw,-hh, hd);
            glTexCoord2f(1,0); glVertex3f( hw,-hh,-hd);
            glTexCoord2f(1,1); glVertex3f( hw, hh,-hd);
            glTexCoord2f(0,1); glVertex3f( hw, hh, hd);
            glNormal3f(0,1,0);
            glTexCoord2f(0,0); glVertex3f(-hw,hh, hd);
            glTexCoord2f(1,0); glVertex3f( hw,hh, hd);
            glTexCoord2f(1,1); glVertex3f( hw,hh,-hd);
            glTexCoord2f(0,1); glVertex3f(-hw,hh,-hd);
            glEnd();
            glPopMatrix();
        } else {
            glDisable(GL_TEXTURE_2D);
            glColor3f(obs.r,obs.g,obs.b);
            glPushMatrix(); glTranslatef(0,0.44f,0);
            drawBox(obs.hw*2.0f,0.72f,obs.hh*2.0f); 
            glPopMatrix();
            glColor3f(obs.r*0.85f,obs.g*0.85f,obs.b*0.85f);
            glPushMatrix(); glTranslatef(0,1.02f,0);
            drawBox(obs.hw*1.1f,0.55f,obs.hh*1.8f); glPopMatrix();
            glEnable(GL_TEXTURE_2D);
        }
        glPopMatrix();
    }
    glDisable(GL_TEXTURE_2D);
}


static void drawText(int x,int y,const char* s,void* font=GLUT_BITMAP_HELVETICA_12)
{ glRasterPos2i(x,y); for (const char* c=s;*c;++c) glutBitmapCharacter(font,*c); }

static void drawHUD()
{
    glMatrixMode(GL_PROJECTION);
    glPushMatrix(); glLoadIdentity();
    gluOrtho2D(0,winW,0,winH);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix(); glLoadIdentity();
    glDisable(GL_LIGHTING); glDisable(GL_DEPTH_TEST);

    // Top bar
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    glColor4f(0,0,0,0.55f);
    glBegin(GL_QUADS);
    glVertex2i(0,winH); glVertex2i(winW,winH);
    glVertex2i(winW,winH-40); glVertex2i(0,winH-40);
    glEnd();
    glDisable(GL_BLEND);

    static const char* camNames[]={"3rd Person","Top View","1st Person","Side View","Orbit"};
    char buf[300];
    std::snprintf(buf,sizeof(buf),
        "LEVEL %d/%d  |  Cam: %s [1-5]  |  Proj: %s [P]  |  %s [N]  |  [R] Restart  [ESC] Quit",
        gLevel+1,(int)gLevels.size(),camNames[gCamMode],
        gUsePerspective?"Perspective":"Ortho",
        gNightMode?"Night [ON]":"Night [off]");
    glColor3f(1,1,1);
    drawText(10,winH-26,buf,GLUT_BITMAP_HELVETICA_12);

    // Speed
    float kmh=fabsf(gCar.speed)/MAX_SPEED*60.0f;
    std::snprintf(buf,sizeof(buf),"Speed: %4.1f km/h",kmh);
    glColor3f(0.7f,1.0f,0.7f);
    drawText(10,20,buf,GLUT_BITMAP_HELVETICA_18);

    // FOV
    std::snprintf(buf,sizeof(buf),"FOV: %.0f  [+/-]",gFOV);
    glColor3f(0.8f,0.8f,0.8f);
    drawText(winW-120,20,buf,GLUT_BITMAP_HELVETICA_12);

    // Status banners
    if (gStatus==STATUS_PARKED){
        glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
        glColor4f(0,0.5f,0,0.82f);
        glBegin(GL_QUADS);
        glVertex2i(winW/2-240,winH/2-35); glVertex2i(winW/2+240,winH/2-35);
        glVertex2i(winW/2+240,winH/2+45); glVertex2i(winW/2-240,winH/2+45);
        glEnd();
        glDisable(GL_BLEND);
        glColor3f(1,1,0.2f);
        drawText(winW/2-185,winH/2+12,"PARKED SUCCESSFULLY!",GLUT_BITMAP_TIMES_ROMAN_24);
        glColor3f(0.9f,0.9f,0.9f);
        bool last=(gLevel>=(int)gLevels.size()-1);
        drawText(winW/2-145,winH/2-18,
            last?"All levels complete! [R] to restart | [ESC] Exit":"Press [R] for next level",
            GLUT_BITMAP_HELVETICA_12);
    } else if (gStatus==STATUS_CRASHED){
        glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
        glColor4f(0.65f,0,0,0.82f);
        glBegin(GL_QUADS);
        glVertex2i(winW/2-240,winH/2-35); glVertex2i(winW/2+240,winH/2-35);
        glVertex2i(winW/2+240,winH/2+45); glVertex2i(winW/2-240,winH/2+45);
        glEnd();
        glDisable(GL_BLEND);
        glColor3f(1,0.95f,0.1f);
        drawText(winW/2-170,winH/2+12,"CRASHED!  TRY AGAIN",GLUT_BITMAP_TIMES_ROMAN_24);
        glColor3f(0.9f,0.9f,0.9f);
        drawText(winW/2-105,winH/2-18,"Press [R] to restart level",GLUT_BITMAP_HELVETICA_12);
    } else {
        glColor3f(0.85f,0.85f,0.85f);
        drawText(winW/2-85,20,"Park in the GREEN slot!",GLUT_BITMAP_HELVETICA_12);
    }

    glEnable(GL_DEPTH_TEST); glEnable(GL_LIGHTING);
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
}

// ─────────────────────────────────────────────────────────────
//  Display callback
// ─────────────────────────────────────────────────────────────
static void display()
{
    if (gNightMode)
        glClearColor(0.03f,0.03f,0.08f,1.0f);
    else
        glClearColor(0.53f,0.73f,0.92f,1.0f);
    glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);

    setupProjection();
    setupCamera();

    // Skybox centred on camera eye so it never clips
    CamPos& cam=gCamCurrent;
    glPushMatrix();
    glTranslatef(cam.ex,cam.ey,cam.ez);
    drawSkybox();
    glPopMatrix();

    // Update all dynamic lights 
    updateDynamicLights();

    // Draw ground first, then street-light halos on top to avoid blending issues
    drawGround();
    setupStreetLights();
    drawParkingSlots();
    drawObstacles();
    drawStreetLightPoles();

    // Shadow before car
    drawShadow();

    // Player car: translate then rotate (correct order)
    glPushMatrix();
    glTranslatef(gCar.x,0.0f,gCar.z);
    glRotatef(gCar.angle,0,1,0);
    drawCar(0.88f,0.10f,0.10f);
    glPopMatrix();

    // Headlight cone visuals (drawn after car so they blend over ground)
    setupHeadlights();

    drawHUD();
    glutSwapBuffers();
}

// ─────────────────────────────────────────────────────────────
//  Reshape
// ─────────────────────────────────────────────────────────────
static void reshape(int w,int h)
{ if (!h)h=1; winW=w; winH=h; glViewport(0,0,w,h); }

// ─────────────────────────────────────────────────────────────
//  Timer
// ─────────────────────────────────────────────────────────────
static void timerCB(int)
{ updateGameState(); glutPostRedisplay(); glutTimerFunc(TIMER_MS,timerCB,0); }

// ─────────────────────────────────────────────────────────────
//  Keyboard
// ─────────────────────────────────────────────────────────────
static void keyDown(unsigned char key,int,int)
{
    switch (key){
    case 'w':case 'W': gCar.keyFwd  =true;  break;
    case 's':case 'S': gCar.keyBwd  =true;  break;
    case 'a':case 'A': gCar.keyLeft =true;  break;
    case 'd':case 'D': gCar.keyRight=true;  break;
    case '1': switchCameraMode(CAM_THIRD_PERSON); break;
    case '2': switchCameraMode(CAM_TOP);          break;
    case '3': switchCameraMode(CAM_FIRST_PERSON); break;
    case '4': switchCameraMode(CAM_SIDE);         break;
    case '5': switchCameraMode(CAM_ORBIT);        break;
    case 'p':case 'P': gUsePerspective=!gUsePerspective; break;
    case 'n':case 'N': gNightMode=!gNightMode;           break;
    case '+':case '=': gFOV=clamp(gFOV-2.0f,15.0f,120.0f); break;
    case '-':case '_': gFOV=clamp(gFOV+2.0f,15.0f,120.0f); break;
    case 'r':case 'R':
            if (gStatus == STATUS_PARKED) {
                if (gLevel < (int)gLevels.size() - 1) {
                    loadLevel(gLevel + 1); // Go to next level
                } else {
                    loadLevel(0);          // Game finished! Restart from Level 1
                }
            } else {
                loadLevel(gLevel);         // Restart current level if playing or crashed
            }
            break;
    case 27: exit(0);
    }
}

static void keyUp(unsigned char key,int,int)
{
    switch (key){
    case 'w':case 'W': gCar.keyFwd  =false; break;
    case 's':case 'S': gCar.keyBwd  =false; break;
    case 'a':case 'A': gCar.keyLeft =false; break;
    case 'd':case 'D': gCar.keyRight=false; break;
    }
}

static void specialDown(int key,int,int)
{
    if (gCamMode==CAM_ORBIT){
        if (key==GLUT_KEY_LEFT)  gOrbitAngle-=3.0f;
        if (key==GLUT_KEY_RIGHT) gOrbitAngle+=3.0f;
    }
}

// ─────────────────────────────────────────────────────────────
//  main
// ─────────────────────────────────────────────────────────────
int main(int argc,char** argv)
{
    buildLevels();
    addStreetLightPoles();
    loadLevel(0);

    glutInit(&argc,argv);
    glutInitDisplayMode(GLUT_DOUBLE|GLUT_RGB|GLUT_DEPTH);
    glutInitWindowSize(winW,winH);
    glutInitWindowPosition(60,40);
    glutCreateWindow("Dr. Parking");

    glEnable(GL_DEPTH_TEST);
    glShadeModel(GL_SMOOTH);
    glEnable(GL_NORMALIZE);
    setupLighting();
    setupCar();
    loadTextures();

    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutKeyboardFunc(keyDown);
    glutKeyboardUpFunc(keyUp);
    glutSpecialFunc(specialDown);
    glutTimerFunc(TIMER_MS,timerCB,0);

    printf("╔════════════════════════════════════════════════╗\n");
    printf("║                Dr. Parking                     ║\n");
    printf("╠════════════════════════════════════════════════╣\n");
    printf("║  W / S     Forward / Backward                  ║\n");
    printf("║  A / D     Steer Left / Right                  ║\n");
    printf("║  1         Camera: Third-person follow         ║\n");
    printf("║  2         Camera: Top-down                    ║\n");
    printf("║  3         Camera: First-person (driver)       ║\n");
    printf("║  4         Camera: Side view                   ║\n");
    printf("║  5         Camera: Orbit (arrow keys rotate)   ║\n");
    printf("║  P         Toggle Perspective / Ortho          ║\n");
    printf("║  N         Toggle Day / Night                  ║\n");
    printf("║  + / -     Zoom FOV in / out                   ║\n");
    printf("║  R         Restart / advance level             ║\n");
    printf("║  ESC       Quit                                ║\n");
    printf("╚════════════════════════════════════════════════╝\n");

    glutMainLoop();
    return 0;
}