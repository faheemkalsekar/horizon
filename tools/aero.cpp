// Host check of aerobatics: every fixed-wing aircraft flies a loop, a half loop with a roll off the top and a
// split-S; the attitude and the chase camera must stay continuous through vertical, and the AEROBATICS mission
// must be completable. Build: clang++ -std=c++17 -O2 -o /tmp/aero tools/aero.cpp && /tmp/aero   (writes aero_*.bmp)
#include "../horizon/render.h"
#include <algorithm>
#include <cmath>

static uint16_t fb[W * H];
static Sim sim;
static View v;
static int failures;

static void save(const char *file) {
  for (int y0 = 0; y0 < H; y0 += STRIP) { Strip s{fb + y0 * W, y0}; drawSim(s, v, true); }
  uint8_t head[54] = {'B', 'M'};
  *(uint32_t *)(head + 2) = 54 + W * 3 * H; *(uint32_t *)(head + 10) = 54; *(uint32_t *)(head + 14) = 40;
  *(int32_t *)(head + 18) = W; *(int32_t *)(head + 22) = -H; *(uint16_t *)(head + 26) = 1; *(uint16_t *)(head + 28) = 24;
  FILE *f = fopen(file, "wb");
  fwrite(head, 1, 54, f);
  for (uint16_t p : fb) {
    uint16_t c = uint16_t(p >> 8 | p << 8);
    uint8_t rgb[3] = {uint8_t((c & 31) << 3), uint8_t(((c >> 5) & 63) << 2), uint8_t((c >> 11) << 3)};
    fwrite(rgb, 1, 3, f);
  }
  fclose(f);
}
static void fail(const char *plane, const char *what, float value = 0) {
  failures++;
  printf("  FAIL %-18s %s (%.2f)\n", plane, what, value);
}
static void start(int plane) {
  memset(&sim, 0, sizeof sim);
  sim.plane = plane; sim.mode = MISSION; sim.mission = M_AERO; sim.rng = 77; sim.wxChoice = 1 + WX_CLEAR; sim.clockStop = true;
  sim.tod = 0.45f;
  simReset(sim);
  sim.cam = CAM_CHASE;
}

// One step, checking that nothing jumps: the aircraft's own axes and the chase camera's.
struct Watch {
  const char *plane;
  float F[3], R[3], U[3];
  int32_t cf[3], cu[3];
  bool primed = false;
  float worstBody = 0;
  int worstCamera = 0;
  void step(float roll, float pitch) {
    simStep(sim, roll, pitch, 0.02f);
    float f[3], r[3], u[3];
    attitudeBasis(sim.yaw, sim.pitch, sim.bank, f, r, u);
    simView(sim, v);
    for (float value : {sim.x, sim.y, sim.h, sim.yaw, sim.pitch, sim.bank, sim.v})
      if (!std::isfinite(value)) { fail(plane, "not a number"); break; }
    if (primed)
      for (int k = 0; k < 3; k++) {
        worstBody = fmaxf(worstBody, fmaxf(fabsf(f[k] - F[k]), fmaxf(fabsf(r[k] - R[k]), fabsf(u[k] - U[k]))));
        worstCamera = std::max(worstCamera, std::max(abs(v.F[k] - cf[k]), abs(v.U[k] - cu[k])));
      }
    primed = true;
    memcpy(F, f, sizeof F); memcpy(R, r, sizeof R); memcpy(U, u, sizeof U);
    memcpy(cf, v.F, sizeof cf); memcpy(cu, v.U, sizeof cu);
  }
  void verdict(const char *figure) {
    if (worstBody > 0.2f) { char b[64]; snprintf(b, sizeof b, "%s: attitude jumps", figure); fail(plane, b, worstBody); }
    if (worstCamera > 60) { char b[64]; snprintf(b, sizeof b, "%s: chase camera jumps", figure); fail(plane, b, worstCamera / 256.0f); }
  }
};
static float bankTo(float target) { return fmaxf(-40, fminf(40, wrapPi(target - sim.bank) * RAD * 1.5f)); }

int main() {
  for (int plane = 0; plane < PLANE_COUNT; plane++) {
    if (plane == HELICOPTER) continue;
    const char *name = PLANES[plane].name;

    // loop: wings level, pull all the way round
    start(plane);
    Watch loop{name};
    const float yaw0 = sim.yaw, h0 = sim.h;
    int flips = 0, steps = 0;
    bool was = false, shotTop = false;
    float top = sim.h;
    for (; steps < 50 * 60 && !(sim.aeroMask & 16) && sim.phase == P_AIR; steps++) {
      loop.step(bankTo(sim.viewFlip ? (float)M_PI : 0), 40);
      if (sim.viewFlip != was) { was = sim.viewFlip; flips++; }
      top = fmaxf(top, sim.h);
      if (plane == TWINJET && sim.viewFlip && sim.pitch < 0.1f && !shotTop) {
        shotTop = true;
        save("aero_loop_top_chase.bmp");
        sim.cam = CAM_COCKPIT; simView(sim, v); save("aero_loop_top_cockpit.bmp");
        sim.cam = CAM_FAR; simView(sim, v); save("aero_loop_top_far.bmp");
        sim.cam = CAM_CHASE;
      }
      if (plane == TWINJET && steps && !sim.viewFlip && sim.pitch > 1.35f && flips == 0) save("aero_loop_up_chase.bmp");
      if (plane == TWINJET && flips == 2 && sim.pitch < -1.2f) save("aero_loop_down_chase.bmp");
    }
    loop.verdict("loop");
    if (!(sim.aeroMask & 16)) fail(name, "loop not completed", sim.loopAcc * RAD);
    if (flips != 2 || sim.viewFlip) fail(name, "loop: passes through vertical", flips);
    if (fabsf(wrapPi(sim.yaw - yaw0)) > 25 * DEG) fail(name, "loop: heading changed", wrapPi(sim.yaw - yaw0) * RAD);
    printf("%-18s loop %4.1f s, %4.0f m high, ends %+5.0f m", name, steps * 0.02f, top - h0, sim.h - h0);

    // half loop, then roll upright: ends on the opposite heading, camera level again
    start(plane);
    Watch half{name};
    const float yaw1 = sim.yaw;
    for (steps = 0; steps < 50 * 40 && !(sim.viewFlip && sim.pitch < 0.15f); steps++) half.step(bankTo(sim.viewFlip ? (float)M_PI : 0), 40);
    if (!sim.viewFlip) fail(name, "half loop: never went over the top");
    for (steps = 0; steps < 50 * 20 && (fabsf(sim.bank) > 0.1f || sim.viewRoll != 0); steps++) half.step(bankTo(0), 4);
    half.verdict("roll off the top");
    if (sim.viewFlip || sim.viewRoll != 0) fail(name, "roll off the top: camera still turned", sim.viewRoll);
    if (fabsf(wrapPi(sim.yaw - yaw1 - (float)M_PI)) > 40 * DEG) fail(name, "roll off the top: heading not reversed", wrapPi(sim.yaw - yaw1) * RAD);

    // split-S: roll inverted, pull through
    start(plane);
    sim.h = 1400;
    Watch split{name};
    const float yaw2 = sim.yaw;
    for (steps = 0; steps < 50 * 20 && fabsf(sim.bank) < 170 * DEG; steps++) split.step(40, 4);
    for (steps = 0; steps < 50 * 40 && !(fabsf(sim.bank) < 0.3f && sim.pitch > -0.1f && !sim.viewFlip); steps++)
      split.step(bankTo(sim.viewFlip || fabsf(sim.bank) > 1.6f ? (float)M_PI : 0), 40);
    for (steps = 0; steps < 50 * 4; steps++) split.step(bankTo(0), 3);
    split.verdict("split-S");
    if (sim.phase != P_AIR) fail(name, "split-S: hit the ground", sim.h);
    if (fabsf(wrapPi(sim.yaw - yaw2 - (float)M_PI)) > 40 * DEG) fail(name, "split-S: heading not reversed", wrapPi(sim.yaw - yaw2) * RAD);
    if (sim.viewFlip || sim.viewRoll != 0) fail(name, "split-S: camera still turned", sim.viewRoll);
    printf(", worst step: attitude %.3f, camera %.3f\n", fmaxf(loop.worstBody, fmaxf(half.worstBody, split.worstBody)),
           std::max(loop.worstCamera, std::max(half.worstCamera, split.worstCamera)) / 256.0f);
  }

  // the whole AEROBATICS mission in the twinjet: roll, knife edge, inverted, 360 turn, loop
  start(TWINJET);
  int steps = 0;
  auto level = [&](float bank) {  // hold 650 m with whatever lift this bank leaves; inverted needs a push
    const float want = fmaxf(-0.25f, fminf(0.25f, (650 - sim.h) * 0.002f)), error = (want - sim.pitch) * RAD * 2;
    return fmaxf(-40, fminf(40, cosf(bank) < 0 ? -30 - error : error));
  };
  int stage = 0;  // even: fly the figure; odd: roll upright and climb back before the next one
  for (; steps < 50 * 300 && !sim.done && sim.phase == P_AIR; steps++) {
    float roll = 0, pitch = 0;
    const int figure = stage / 2;
    if (stage & 1) {
      roll = bankTo(0);
      pitch = level(sim.bank);
      if (fabsf(sim.bank) < 0.1f && fabsf(sim.h - 650) < 40 && fabsf(sim.pitch) < 0.1f) stage++;
    } else {
      if (figure == 0) { roll = 40; pitch = 3; }
      else if (figure == 1) { roll = bankTo(90 * DEG); pitch = 0; }
      else if (figure == 2) { roll = bankTo((float)M_PI); pitch = level(sim.bank); }
      else if (figure == 3) { roll = bankTo(58 * DEG); pitch = 15 + (650 - sim.h) * 0.05f - sim.pitch * RAD * 0.5f; }
      else { roll = bankTo(sim.viewFlip ? (float)M_PI : 0); pitch = 40; }
      if (figure < 4 && (sim.aeroMask & (1 << figure))) stage++;
    }
    simStep(sim, roll, pitch, 0.02f);
  }
  printf("mission: figures %d%d%d%d%d, score %d, %s after %.0f s, %s\n", sim.aeroMask & 1, sim.aeroMask >> 1 & 1,
         sim.aeroMask >> 2 & 1, sim.aeroMask >> 3 & 1, sim.aeroMask >> 4 & 1, sim.score, sim.done ? "ended" : "still flying",
         steps * 0.02f, sim.flash ? sim.flash : "");
  if (sim.aeroMask != 31) fail("mission", "not every figure was flown", sim.aeroMask);
  printf("%d failures\n", failures);
  return failures != 0;
}
