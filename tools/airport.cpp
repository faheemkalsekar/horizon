// Host preview of the home airport, plus checks: AI traffic keeps moving and the scene fits its buffers.
// Build: clang++ -std=c++17 -O2 -o airport tools/airport.cpp && ./airport
#include "../horizon/render.h"
#include <vector>

static uint16_t fb[W * H];
static Sim sim;
static View v;
static int peakTriangles, peakGroups;

static void look(float x, float y, float h, float yaw, float pitch) {
  sim.phase = P_AIR; sim.cam = CAM_COCKPIT; sim.spotting = true;  // no flight deck, no HUD
  sim.x = x; sim.y = y; sim.h = h; sim.yaw = yaw; sim.pitch = pitch; sim.bank = 0; sim.gear = 1; sim.v = 80;
}
static void view(const char *name) {
  Sim saved = sim;
  sim.replay = false;
  saved.spotting = false;
  sim = saved;
  simView(sim, v);
  if (v.nworld > peakTriangles) peakTriangles = v.nworld;
  if (v.ngrp > peakGroups) peakGroups = v.ngrp;
  if (!name) return;
  for (int y0 = 0; y0 < H; y0 += STRIP) { Strip s{fb + y0 * W, y0}; drawSim(s, v, true); }
  printf("%-14s triangles %d, groups %d, lights %d of 40\n", name, v.nworld, v.ngrp, v.nnav);
  char file[40];
  snprintf(file, sizeof file, "air_%s.bmp", name);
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
static void reset(float tod, Location location = LOC_CLASSIC) {
  memset(&sim, 0, sizeof sim);
  sim.plane = TWINJET; sim.mode = FREEPLAY; sim.rng = 1234; sim.wxChoice = 1 + WX_CLEAR; sim.clockStop = true; sim.tod = tod;
  sim.location = location;
  simReset(sim);
}

int main() {
  int failures = 0;
  for (int night = 0; night < 2; ++night) {
    reset(night ? 0.94f : 0.45f);
    auto shot = [&](const char *name, float x, float y, float h, float yaw, float pitch, int ap = 0) {
      look(sim.airports[ap].x + x, sim.airports[ap].y + y, h, yaw, pitch);
      char full[24];
      snprintf(full, sizeof full, "%s%s", name, night ? "_night" : "");
      view(full);
    };
    shot("top", -60, 880, 330, 1.571f, -0.85f);
    shot("west", -150, 900, 90, 1.571f, -0.2f);
    shot("stand", 118, 955, 2, 1.571f, 0);
    shot("south", 60, 480, 120, 0.45f, -0.35f);
    shot("east", 640, 1050, 110, -2.0f, -0.25f);
    shot("other", -150, 900, 160, 1.571f, -0.35f, 3);
    shot("island", -900, 300, 420, 1.1f, -0.4f, ISLAND_AP);
  }
  // worst case for the buffers: circle the terminal at several heights
  for (Location map : {LOC_CLASSIC, LOC_CITY}) {
    reset(0.45f, map);
    for (int i = 0; i < 1440; ++i) {
      float a = i * DEG * 2, r = 150 + i % 5 * 130;
      look(250 - sinf(a) * r, 850 - cosf(a) * r, 5 + i % 7 * 30, a + (i % 3 - 1) * 0.5f, -0.02f * (i % 7));
      view(nullptr);
    }
    printf("map %d: ", (int)map);
  printf("peak: %d of %d triangles, %d of 95 groups\n", peakTriangles, MAX_WORLD_TRI, peakGroups);
  }
  failures += peakTriangles >= MAX_WORLD_TRI || peakGroups >= 95;
  // ten minutes of traffic, away from the player
  reset(0.45f);
  sim.phase = P_TAXI; sim.x = -3000; sim.y = -9000;
  int moves[MAX_AIRPORTS * 2] = {}, last[MAX_AIRPORTS * 2] = {}, landings = 0;
  for (int t = 0; t < 50 * 900; ++t) {
    sim.clockT += 0.02f;
    aiStep(sim, 0.02f);
    for (int i = 0; i < sim.nai; ++i)
      if (sim.ai[i].state != last[i]) { ++moves[i]; if (sim.ai[i].state == AI_ROLLOUT) ++landings; last[i] = sim.ai[i].state; }
  }
  int stuck = 0;
  for (int i = 0; i < sim.nai; ++i) stuck += moves[i] < 4;
  printf("traffic: %d airliners, %d landings, %d stuck\n", sim.nai, landings, stuck);
  failures += stuck > 0 || landings < 6;
  printf("%s\n", failures ? "FAIL" : "OK");
  return failures;
}
