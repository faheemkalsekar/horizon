// Host test: the flight deck controls do what they say in every aircraft.
// Build: clang++ -std=c++17 -O2 -o check-decks tools/check-decks.cpp && ./check-decks
#include "../horizon/render.h"

static Sim sim;
static int failures;
static void expect(bool ok, const char *what) {
  printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
  failures += !ok;
}
static void airborne(int plane, float y = -6000, float h = 300, float yaw = 0) {
  memset(&sim, 0, sizeof sim);
  sim.plane = plane;
  sim.mode = FREEPLAY;
  sim.rng = 1234;
  sim.wxChoice = 1 + WX_CLEAR;
  simReset(sim);
  sim.phase = P_AIR;
  sim.onWater = false;
  sim.x = sim.airports[0].x; sim.y = sim.airports[0].y + y;
  sim.h = sim.heliAlt = h; sim.yaw = yaw; sim.v = PLANES[plane].cruise;
  sim.wind = 0;
}
static void fly(float seconds, float roll = 0, float pitch = 0) {
  for (int i = 0; i < seconds * 50 && sim.phase == P_AIR; ++i) simStep(sim, roll, pitch, 0.02f);
}

// Failures: ignored they end badly, handled they don't.
static void checkFailures(int plane) {
  for (uint8_t kind = FAIL_FIRE; kind <= FAIL_DISPLAY; ++kind) {
    if (!failurePossible(sim, kind)) continue;
    for (int handled = 0; handled < 2; ++handled) {
      airborne(plane, -6000, plane == HELICOPTER ? 400 : 600);
      if (plane != HELICOPTER && plane != GLIDER) { cycleDeckAutopilot(sim); cycleDeckAutopilot(sim); }
      failureStart(sim, kind);
      expect(sim.emerg == kind && failureLive(sim), failureControl(sim));
      if (handled) expect(failureHandle(sim) && !failureLive(sim), "  control deals with it");
      if (kind == FAIL_FIRE) {
        fly(FIRE_SPREADS + 5);
        expect(sim.noEngine == !handled, handled ? "  engine power kept" : "  ignored: engines lost");
      } else if (kind == FAIL_GEAR) {
        sim.h = 100; sim.pitch = -0.03f;
        for (int i = 0; i < 250; ++i) { sim.h = 100; simStep(sim, 0, -8, 0.02f); }
        expect((sim.gear > 0.95f) == handled, handled ? "  gear down" : "  ignored: gear stays up");
      } else {
        cycleDeckAutopilot(sim);
        expect(handled == (shownAltitude(sim) > 0) && (handled || !sim.deckAP), handled ? "  readings back" : "  ignored: no readings, no autopilot");
      }
    }
  }
  // hydraulics: no flaps until alternate flaps, then half
  if (failurePossible(sim, FAIL_HYDRAULIC))
    for (int handled = 0; handled < 2; ++handled) {
      airborne(plane, -3000, 120);
      failureStart(sim, FAIL_HYDRAULIC);
      if (handled) failureHandle(sim);
      sim.v = PLANES[plane].approach; sim.vs = -2;
      for (int i = 0; i < 200; ++i) updateWingControls(sim, 0.02f);
      expect(handled ? fabsf(sim.flaps - 0.5f) < 0.02f : sim.flaps < 0.01f, handled ? "  alternate flaps: half flap" : "  ignored: flaps stay up");
    }
  // cabin pressure: masks and down below 3,000 m, or the crew passes out
  airborne(plane, -9000, 5000);
  if (failurePossible(sim, FAIL_PRESSURE))
    for (int handled = 0; handled < 2; ++handled) {
      airborne(plane, -9000, 5000);
      failureStart(sim, FAIL_PRESSURE);
      expect(sim.emerg == FAIL_PRESSURE, failureControl(sim));
      if (handled) {
        failureHandle(sim);
        sim.h = 2500;
        simStep(sim, 0, 0, 0.02f);
        expect(sim.emerg == FAIL_NONE && sim.phase == P_AIR, "  masks on, below 3,000 m: safe");
      } else {
        float faded = 0;
        for (int i = 0; i < 80 * 50 && sim.phase == P_AIR; ++i) { sim.h = 5000; simStep(sim, 0, 0, 0.02f); faded = fmaxf(faded, hypoxia(sim)); }
        expect(faded > 0.5f && sim.phase == P_CRASHED, "  ignored: vision fades, crew passes out");
      }
    }
  // bird strike in the climb: shut the engine down or it catches fire
  airborne(plane, -6000, 300);
  if (failurePossible(sim, FAIL_BIRD))
    for (int handled = 0; handled < 2; ++handled) {
      airborne(plane, -6000, 300);
      failureStart(sim, FAIL_BIRD);
      expect(sim.emerg == FAIL_BIRD && oneEngine(sim), failureControl(sim));
      if (handled) failureHandle(sim);
      for (int i = 0; i < (BIRD_FIRE + 3) * 50 && sim.phase == P_AIR; ++i) { sim.h = fmaxf(sim.h, 300); sim.heliAlt = fmaxf(sim.heliAlt, 300); simStep(sim, 0, 0, 0.02f); }
      expect(handled ? sim.emerg == FAIL_ENGINE : sim.emerg == FAIL_FIRE, handled ? "  shut down: flies on one engine" : "  ignored: engine catches fire");
    }
}

int main() {
  for (int plane = 0; plane < PLANE_COUNT; ++plane) {
    printf("%s\n", PLANES[plane].name);
    sim.plane = plane;
    checkFailures(plane);
    if (plane == GLIDER) {
      float sink[2];
      for (int open = 0; open < 2; ++open) {
        airborne(plane, -6000, 600);
        sim.airbrakes = open;
        sim.pitch = open ? -0.12f : -0.03f;  // hold the speed: below 20 m/s the model adds energy
        fly(20);
        sink[open] = 600 - sim.h + (PLANES[plane].cruise * PLANES[plane].cruise - sim.v * sim.v) / 19.62f;
      }
      expect(sink[1] > sink[0] * 2, "airbrakes lose energy at least twice as fast");
      airborne(plane);
      cycleDeckAutopilot(sim);
      expect(!sim.deckAP && !startDeckGoAround(sim), "no autopilot or go-around");
      continue;
    }
    airborne(plane);
    cycleDeckAutopilot(sim);
    if (plane == HELICOPTER) {
      sim.v = sim.deckSpeed = 30;
      fly(20);
      expect(sim.deckAP == DECK_HDG && fabsf(sim.v - 30) < 2 && fabsf(sim.h - 300) < 5 && fabsf(wrapPi(sim.yaw - sim.apHdg)) < 0.05f, "HDG+SPD holds heading, speed and height");
      cycleDeckAutopilot(sim);
      fly(60);
      expect(sim.v < 1 && fabsf(sim.h - 300) < 5, "HOVER stops and stays up");
      fly(0.1f, 20);
      expect(!sim.deckAP, "tilting takes over");
      expect(!startDeckGoAround(sim), "no go-around");
      continue;
    }
    sim.apHdg = 0.6f;
    cycleDeckAutopilot(sim); cycleDeckAutopilot(sim);
    sim.apHdg = 0.6f;
    fly(45);
    expect(sim.deckAP == (DECK_HDG | DECK_ALT) && fabsf(wrapPi(sim.yaw - 0.6f)) < 0.08f && fabsf(sim.h - 300) < 25, "HDG+ALT turns to heading and holds height");
    fly(0.1f, 20);
    expect(!sim.deckAP, "tilting takes over");

    airborne(plane, -5000, 260, 0.15f);
    sim.deckRunway = 1;
    for (int i = 0; i < 4; ++i) cycleDeckAutopilot(sim);
    expect(sim.deckAP == DECK_APP, "approach mode available with a runway selected");
    while (sim.deckAP && sim.phase == P_AIR && sim.clockT < 300) simStep(sim, 0, 0, 0.02f);
    printf("       handed over %.0f m up, %.0f m off the centreline\n", sim.h, fabsf(sim.x - sim.airports[0].x));
    expect(sim.phase == P_AIR && sim.h > 35 && fabsf(sim.x - sim.airports[0].x) < 30, "approach flown down to the manual final");
    float low = sim.h;
    expect(startDeckGoAround(sim), "go-around accepted");
    fly(12, 0, 8);
    expect(sim.phase == P_AIR && sim.h > low + 40 && sim.v > PLANES[plane].rotate - 8, "go-around climbs away without stalling");
  }
  printf("%d failures\n", failures);
  return failures != 0;
}
