// Host preview: renders frames from horizon/render.h to BMP files and sanity-checks the sim.
// Build: clang++ -std=c++17 -O2 -o preview tools/preview.cpp && ./preview
#include "../horizon/render.h"
#include <string>

static uint16_t fb[W * H];
template <class Fn> static void frame(Fn draw) {
  for (int y0 = 0; y0 < H; y0 += STRIP) { Strip s{fb + y0 * W, y0}; draw(s); }
}
static void save(const std::string &name) {
  FILE *f = fopen(name.c_str(), "wb");
  uint8_t h[54] = {'B', 'M'};
  *(uint32_t *)(h + 2) = 54 + W * 3 * H; *(uint32_t *)(h + 10) = 54; *(uint32_t *)(h + 14) = 40;
  *(int32_t *)(h + 18) = W; *(int32_t *)(h + 22) = -H; *(uint16_t *)(h + 26) = 1; *(uint16_t *)(h + 28) = 24;
  fwrite(h, 1, 54, f);
  for (int i = 0; i < W * H; i++) {
    uint16_t c = (uint16_t)(fb[i] >> 8 | fb[i] << 8);
    uint8_t px[3] = {(uint8_t)((c & 31) << 3), (uint8_t)(((c >> 5) & 63) << 2), (uint8_t)((c >> 11) << 3)};
    fwrite(px, 1, 3, f);
  }
  fclose(f);
}
static Sim sim;
static View v;
// every step also collects the sounds the sim raised, as the buzzer would
static uint32_t heard;
static void stepAndListen(Sim &s, float r, float p, float dt) { simStep(s, r, p, dt); heard |= s.sound; s.sound = 0; }
#define simStep stepAndListen
static void shot1(const char *n) { simView(sim, v); frame([&](Strip &s) { drawSim(s, v); }); save(n); }
// every camera view: name.bmp (cockpit), name_chase.bmp, name_far.bmp
static void shot(const char *n) {
  uint8_t c0 = sim.cam;
  const char *suf[CAM_COUNT] = {"", "_chase", "_far", "_photo"};
  for (int c = 0; c < CAM_COUNT; c++) {
    sim.cam = c;
    std::string f(n);
    f.insert(f.size() - 4, suf[c]);
    shot1(f.c_str());
  }
  sim.cam = c0;
}
static const char *ph[] = {"TAKEOFF", "AIR", "ROLLOUT", "TAXI", "PARKING", "PARKED", "PUSHBACK", "CRASHED"};
static void st(const char *t) {
  printf("%-10s %-8s x=%6.0f y=%6.0f h=%6.1f v=%5.1f vs=%5.1f pitch=%5.1f gate=%d hit=%d score=%d best=%d\n", t,
         ph[sim.phase], sim.x, sim.y, sim.h, sim.v, sim.vs, sim.pitch * RAD, sim.gate, sim.gatesHit, sim.score, sim.best);
}
// crude autopilot: steer toward target (x,y,z) using the same tilt inputs a player would give
static void fly(float tx, float ty, float tz, float &inR, float &inP) {
  float brg = atan2f(tx - sim.x, ty - sim.y), d = brg - sim.yaw;
  while (d > M_PI) d -= 2 * M_PI; while (d < -M_PI) d += 2 * M_PI;
  float wantBank = fmaxf(-0.6f, fminf(0.6f, d * 2));
  inR = (wantBank - sim.bank) * RAD * 0.5f;
  float dist = hypotf(tx - sim.x, ty - sim.y);
  float wantPitch = atan2f(tz - sim.h, fmaxf(dist, 200));
  inP = (wantPitch - sim.pitch) * RAD * 2 + 3 * (wantPitch > sim.pitch ? 1 : -1);
}
int main() {
  static HView hv;
  horizonView(25, 10, hv); frame([&](Strip &s) { drawHorizon(s, hv); }); save("h_bank.bmp");

  if (getenv("MAP")) sim.location = (Location)atoi(getenv("MAP"));  // MAP=6..9: Sydney, Singapore, Kuala Lumpur, San Francisco
  simReset(sim);
  st("gate"); shot("s0_gate.bmp");
  for (int i = 0; i < 300; i++) simStep(sim, 0, 0, 0.02f);
  st("pushback"); shot("s0_pushback.bmp");
  int n = 0;
  while (sim.phase == P_PUSHBACK && n++ < 50 * 120) {
    simStep(sim, 0, 0, 0.02f);
    if (n == 50 * 25) { st("taxi out"); shot("s0_taxiout.bmp"); }
  }
  printf("pushback+taxi took %.0f s\n", n * 0.02f);
  st("lined up"); shot("s0_runway.bmp");
  if (sim.phase != P_TAKEOFF) { printf("FAIL: not lined up\n"); return 1; }

  // autopilot both legs: takeoff, gates, land, taxi to the free gate, park (return leg pushes back itself)
  for (int leg = 0; leg < 2; leg++) {
    int t = 0;
    bool shotApp = false, taxiInit = false, shotTaxi = false;
    float wx[4], wy[4];
    int nw = 0, wi = 0;
    char nm[32];
    while (sim.phase != P_PARKED && sim.phase != P_CRASHED && t < 60 * 50 * 14) {
      float r = 0, p = 0, tx, ty;
      int dir;
      legDest(sim, tx, ty, dir);
      if (sim.phase == P_TAKEOFF) { r = 0; p = sim.v >= PLANES[sim.plane].rotate ? 12 : 0; }
      else if (sim.phase == P_AIR && sim.gate < NG) fly(sim.g[sim.gate].x, sim.g[sim.gate].y, sim.g[sim.gate].z, r, p);
      else if (sim.phase == P_AIR) {
        float dist = (ty - sim.y) * dir + 200;
        float lookahead = fmaxf(500, sim.v * 8);  // a gentle intercept of the centreline
        fly(tx, sim.y + dir * lookahead, fmaxf(0, dist * 0.052f) - 3, r, p);
        if (sim.h < 15) {  // near the ground: small banks only, still lining up with the centreline
          float want = fmaxf(-0.35f, fminf(0.35f, wrapPi(atan2f(tx - sim.x, dir * 300.0f) - sim.yaw) * 2));
          r = (want - sim.bank) * RAD * 0.5f;
        }
        if (sim.h < 6) p = (-1.0f * DEG - sim.pitch) * RAD * 2;  // flare
      } else if (sim.phase == P_ROLLOUT) {  // hold the centreline
        float ox, oy;
        airportOrigin(sim, sim.ap, ox, oy);
        float fwd = cosf(sim.yaw) > 0 ? 1 : -1;
        float err = wrapPi(atan2f(ox - sim.x, fwd * 150) - sim.yaw);
        r = fmaxf(-43, fminf(43, err * 300));
      } else if (sim.phase == P_TAXI) {
        if (!taxiInit) {  // route: nearest link -> taxiway -> lead-in line of the free gate
          taxiInit = true;
          float ox, oy, gx, gy;
          airportOrigin(sim, sim.ap, ox, oy);
          parkPoint(sim, sim.ap, gx, gy);
          int k = 0;
          for (int i = 1; i < 4; i++) if (fabsf(sim.y - oy - AIRPORT_LAYOUTS[sim.ap].link(i)) < fabsf(sim.y - oy - AIRPORT_LAYOUTS[sim.ap].link(k))) k = i;
          wx[0] = ox; wy[0] = oy + AIRPORT_LAYOUTS[sim.ap].link(k);
          wx[1] = ox + AIRPORT_LAYOUTS[sim.ap].taxi; wy[1] = oy + AIRPORT_LAYOUTS[sim.ap].link(k);
          wx[2] = ox + AIRPORT_LAYOUTS[sim.ap].taxi; wy[2] = gy;
          wx[3] = gx - 30; wy[3] = gy;
          nw = 4; wi = 0;
          st("taxi");
        }
        if (wi < nw) {
          float err = wrapPi(atan2f(wx[wi] - sim.x, wy[wi] - sim.y) - sim.yaw);
          r = fmaxf(-43, fminf(43, err * 80));
          p = fabsf(err) > 0.5f ? 16 : 0;
          if (hypotf(wx[wi] - sim.x, wy[wi] - sim.y) < 10) wi++;
        }
        if (!shotTaxi && wi == 2) { snprintf(nm, sizeof nm, "s5_taxi%d.bmp", leg); shot(nm); shotTaxi = true; }
      }
      simStep(sim, r, p, 0.02f);
      if (t % 1500 == 0) st("...");
      if (sim.gate == 3 && sim.h > 20 && !shotApp && leg == 0) { shot("s3_cruise.bmp"); }
      if (sim.phase == P_AIR && sim.gate >= NG && !shotApp && (ty - sim.y) * dir < 700) {
        st("final"); snprintf(nm, sizeof nm, "s4_final%d.bmp", leg); shot(nm); shotApp = true;
      }
      t++;
    }
    st(leg ? "home" : "parked");
    printf("leg=%d ap=%d phase=%s flash=%s\n", sim.leg, sim.ap, ph[sim.phase], sim.flash ? sim.flash : "-");
    snprintf(nm, sizeof nm, "s6_parked%d.bmp", leg); shot(nm);
    if (sim.phase != P_PARKED) { printf("FAIL: leg %d did not park\n", leg); return 1; }
    if (leg == 0) {
      for (int i = 0; i < 400 && sim.leg == 0; i++) simStep(sim, 0, 0, 0.02f);
      if (sim.leg != 1 || sim.phase != P_PUSHBACK) { printf("FAIL: no return pushback\n"); return 1; }
      st("return pb");
    }
  }
  for (int i = 0; i < 400 && sim.phase == P_PARKED; i++) simStep(sim, 0, 0, 0.02f);
  st("new trip");
  // crash: dive into grass
  sim.phase = P_AIR; sim.gate = 0; sim.h = 40; sim.v = 55; sim.x = 3000; sim.pitch = -0.4f;
  for (int i = 0; i < 500 && sim.phase == P_AIR; i++) simStep(sim, 0, -20, 0.02f);
  st("crash"); shot("s7_crash.bmp");
  static const char *const SOUND_NAME[SND_COUNT] = {"good", "warning", "radio", "stall", "alarm", "gear", "touchdown", "hard landing",
                                                    "crash", "50", "30", "10"};
  int missing = 0;
  for (Sound need : {SND_GOOD, SND_RADIO, SND_GEAR, SND_CALL_50, SND_CALL_30, SND_CALL_10, SND_CRASH})
    if (!(heard & (1u << need))) { printf("FAIL: never heard %s\n", SOUND_NAME[need]); missing++; }
  if (!(heard & (1u << SND_TOUCHDOWN | 1u << SND_HARD))) { printf("FAIL: never heard a touchdown\n"); missing++; }
  printf("sounds heard:");
  for (int k = 0; k < SND_COUNT; k++) if (heard & (1u << k)) printf(" %s", SOUND_NAME[k]);
  printf("\n");
  return missing != 0;
}
