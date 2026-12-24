// Flies a whole long haul trip, out and back, hands off except for takeoff and landing.
//   clang++ -std=c++17 -O2 -o /tmp/long-haul tools/long-haul.cpp && /tmp/long-haul [aircraft 0-5] [seed] [quiet] [failure 3-5, 0 none] [skip: skip every taxi]
// Checks the flight time, the order of the radio calls, the scenery change over the sea and that it parks at both ends.
// Writes lh_*.bmp pictures along the way.
#include "../horizon/render.h"
static uint16_t fb[W * H];
static Sim s;
static View v;
static void save(const char *name) {
  simView(s, v);
  for (int y = 0; y < H; y += STRIP) { Strip st{fb + y * W, y}; drawSim(st, v); }
  FILE *f = fopen(name, "wb");
  uint8_t head[54] = {'B', 'M'};
  const int32_t fields[] = {54 + W * H * 3, 0, 54, 40, W, -H, 0x180001, 0, W * H * 3};
  memcpy(head + 2, fields, sizeof fields);
  fwrite(head, 1, 54, f);
  for (int i = 0; i < W * H; i++) {
    int r, g, b;
    unpack565(fb[i], r, g, b);
    uint8_t p[3] = {(uint8_t)b, (uint8_t)g, (uint8_t)r};
    fwrite(p, 1, 3, f);
  }
  fclose(f);
}
int main(int argc, char **argv) {
  const int plane = argc > 1 ? atoi(argv[1]) : 0;
  const bool quiet = argc > 3 && argv[3][0] == 'q';  // args: aircraft seed q(uiet)|v failure skip
  s.mode = ROUTE; s.longHaul = true; s.plane = plane; s.rng = argc > 2 ? atoi(argv[2]) : 1234; s.tod = 0.35f;
  if (getenv("MAP")) s.homeLand = (Location)atoi(getenv("MAP"));  // MAP=6..9: leave from a real place
  s.wxChoice = getenv("WX") ? atoi(getenv("WX")) : 1;  // WX=0: random weather at both ends
  s.apEnabled = true;  // AUTOPILOT: AUTO HOLD in the pause menu; it flies the crossing
  simReset(s);
  printf("%s: %s to %s, %.0f km at %.0f m\n", PLANES[plane].name, HAUL_LANDS[s.homeLand].city, HAUL_LANDS[s.awayLand].city,
         s.airports[1].y / 1000, s.haulCruise);
  const int failure = argc > 4 ? atoi(argv[4]) : 0;  // happens five minutes after takeoff, handled ten seconds later
  const bool skip = argc > 5;
  int failures = 0;
  for (int leg = 0; leg < 2; leg++) {
    float t = 0, top = 0, airborne = 0;
    int way = 0, calls = 0, shots = 0;
    char last[150] = "";
    Phase before = s.phase;
    float lastX = s.x, lastY = s.y;
    for (; t < 1500 && s.phase != P_CRASHED && !(t > 5 && s.phase == P_PARKED); t += 0.02f) {
      float roll = 0, pitch = 0, tx, ty;
      int dir;
      legDest(s, tx, ty, dir);
      const float toGo = haulToGo(s);  // along the flight path (out and back on a turn-back)
      if (s.phase == P_TAKEOFF) pitch = s.v >= PLANES[plane].rotate ? 18 : 0;
      else if (s.phase == P_AIR && !s.apOn) {  // by hand: climb away, or land
        bool landing = toGo < haulFinal(s.plane) && s.talk > TALK_AIRBORNE;
        float want = landing ? -0.052f + atan2f(toGo * 0.0524f + 5 - s.h, 300) : 0.2f;
        if (landing && s.h < 9) want = -0.012f;
        if (landing || s.h < 160) {
          pitch = (want - s.pitch) * RAD * 2; pitch += pitch > 0 ? 3 : -3;
          // steer the ground track, not the nose, so a crosswind is crabbed into
          float track = (dir > 0 ? 0 : (float)M_PI) + (landing ? atan2f((tx - s.x) * dir, 500) : 0);
          float moved = atan2f(s.x - lastX, s.y - lastY), drift = hypotf(s.x - lastX, s.y - lastY) > 0.1f ? wrapPi(moved - s.yaw) : 0;
          roll = (fmaxf(-0.3f, fminf(0.3f, wrapPi(track - drift - s.yaw) * 1.5f)) - s.bank) * RAD * 0.6f; roll += roll > 0 ? 3 : -3;
        }
      } else if (s.phase == P_ROLLOUT) {
        roll = fmaxf(-43, fminf(43, wrapPi(atan2f(s.airports[s.ap].x - s.x, dir * 150) - s.yaw) * 300));
      } else if (s.phase == P_TAXI) {
        const AirportLayout &f = AIRPORT_LAYOUTS[s.ap];
        const float ox = s.airports[s.ap].x, oy = s.airports[s.ap].y;
        static float link;
        if (before != P_TAXI) {
          way = 0; link = f.link(0);
          for (int i = 1; i < 4; i++) if (fabsf(s.y - oy - f.link(i)) < fabsf(s.y - oy - link)) link = f.link(i);
        }
        float gx, gy;
        parkPoint(s, s.ap, gx, gy);
        const float wx[] = {ox, ox + f.taxi, ox + f.taxi, gx - 30}, wy[] = {oy + link, oy + link, gy, gy};
        float err = wrapPi(atan2f(wx[way] - s.x, wy[way] - s.y) - s.yaw);
        roll = fmaxf(-43, fminf(43, err * 80));
        pitch = fabsf(err) > 0.5f ? 16 : 0;
        if (way < 3 && hypotf(wx[way] - s.x, wy[way] - s.y) < 10) way++;
      }
      if (skip && t > 1 && !radioPending(s) && (s.phase == P_PUSHBACK || (s.phase == P_ROLLOUT && s.v < 30))) skipTaxi(s);
      before = s.phase;
      const float when = failure == FAIL_BIRD ? 8 : 300;  // birds in the climb-out, the rest at cruise
      if (failure && !leg && s.phase == P_AIR && airborne > when && airborne < when + 0.03f) failureStart(s, failure);
      if (s.emergT > 10) failureHandle(s);
      lastX = s.x; lastY = s.y;
      uint8_t side = s.landSide;
      simStep(s, roll, pitch, 0.02f);
      if (s.phase == P_AIR) { airborne += 0.02f; top = fmaxf(top, s.h); }
      if (side != s.landSide && !quiet) printf("   [%d:%02d  scenery changes at %.0f km, %.0f m up]\n", (int)t / 60, (int)t % 60, s.y / 1000, s.h);
      if (strcmp(last, s.talkText)) {
        strcpy(last, s.talkText);
        if (last[0]) {
          calls++;
          if (strchr(last, '$') || strlen(last) >= sizeof s.talkText - 1) { printf("FAIL: bad call %s\n", last); failures++; }
          if (!quiet) printf("%2d:%02d %5.0fm %s %s\n", (int)t / 60, (int)t % 60, s.h, s.talkPilot ? "YOU" : "ATC", last);
        }
      }
      const struct { bool now; const char *name; uint8_t cam; } shot[] = {
          {t > 9, "gate", CAM_CHASE}, {s.phase == P_AIR && s.h > 900, "coast", CAM_CHASE}, {s.h > 4500, "climb", CAM_COCKPIT},
          {s.talk >= TALK_LEVEL, "cruise", CAM_CHASE}, {s.talk >= TALK_LEVEL, "cruise_deck", CAM_COCKPIT},
          {s.talk >= TALK_DESCENT && toGo < 9500, "arrival", CAM_CHASE}, {s.talk >= TALK_DESCENT && toGo < 1500, "final", CAM_COCKPIT}};
      if (!quiet && shots < 7 && shot[shots].now) {
        char name[40];
        snprintf(name, sizeof name, "lh_%d_%s.bmp", leg, shot[shots].name);
        uint8_t cam = s.cam;
        s.cam = shot[shots++].cam;
        save(name);
        s.cam = cam;
      }
    }
    if (failure == FAIL_BIRD) {  // turns back and lands where it took off
      const bool back = s.phase == P_PARKED && s.ap == 0 && s.turnBack && airborne < 480 && calls >= 12;
      printf("%s turn-back: %s at %s, airborne %d:%02d, %d calls\n", back ? "OK  " : "FAIL", s.phase == P_PARKED ? "parked" : s.flash ? s.flash : "not parked",
             s.ap ? "the destination" : "the departure field", (int)airborne / 60, (int)airborne % 60, calls);
      failures += !back;
      for (int i = 0; i < 50 * 12 && s.phase == P_PARKED; i++) simStep(s, 0, 0, 0.02f);  // the card, then the same crossing again
      const bool again = s.phase != P_PARKED && !s.turnBack && s.leg == 0 && s.emergAt < 0 && destAirport(s) == 1;
      printf("%s then the same crossing again, with no failure planned\n", again ? "OK  " : "FAIL");
      failures += !again;
      break;
    }
    const bool ok = s.phase == P_PARKED && s.ap == (leg ? 0 : 1) && airborne > 540 && airborne < (failure ? 900 : 720) && t < (failure ? 1260 : 960) && calls >= (skip ? 25 : 35) && s.landSide == s.ap &&
                    top > s.haulCruise - 150 && s.fuel > 0;
    printf("%s leg %d: %s, gate to gate %d:%02d, airborne %d:%02d, top %.0f m, %d calls\n", ok ? "OK  " : "FAIL", leg,
           s.phase == P_PARKED ? "parked" : s.flash ? s.flash : "not parked", (int)t / 60, (int)t % 60, (int)airborne / 60,
           (int)airborne % 60, top, calls);
    if (!ok) { failures++; break; }
    for (int i = 0; i < 500 && s.phase == P_PARKED; i++) simStep(s, 0, 0, 0.02f);
  }
  printf("%d failures\n", failures);
  return failures != 0;
}
