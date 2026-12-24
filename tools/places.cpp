// Host check of the real places (Sydney, Singapore, Kuala Lumpur, San Francisco): draws a map of each and
// views of its landmarks, and checks that airports stay dry and clear, bridges cross water and towers stand on land.
// Build: clang++ -std=c++17 -O2 -o /tmp/places tools/places.cpp && /tmp/places   (writes place_*.bmp)
#include "../horizon/render.h"
#include <chrono>
#include <vector>

static uint16_t fb[W * H];
static Sim sim;
static View v;
static int failures, peakTriangles, peakGroups;

static void bmp(const char *file, int w, int h, const std::vector<uint8_t> &rgb) {
  uint8_t head[54] = {'B', 'M'};
  *(uint32_t *)(head + 2) = 54 + w * 3 * h; *(uint32_t *)(head + 10) = 54; *(uint32_t *)(head + 14) = 40;
  *(int32_t *)(head + 18) = w; *(int32_t *)(head + 22) = -h; *(uint16_t *)(head + 26) = 1; *(uint16_t *)(head + 28) = 24;
  FILE *f = fopen(file, "wb");
  fwrite(head, 1, 54, f);
  fwrite(rgb.data(), 1, rgb.size(), f);
  fclose(f);
}
static void reset(Location location, FlightMode mode = FREEPLAY, float tod = 0.45f) {
  memset(&sim, 0, sizeof sim);
  sim.plane = TWINJET; sim.mode = mode; sim.rng = 1234; sim.wxChoice = 1 + WX_CLEAR; sim.clockStop = true; sim.tod = tod;
  sim.location = location;
  simReset(sim);
}
static void look(float x, float y, float h, float yaw, float pitch) {
  sim.phase = P_AIR; sim.cam = CAM_COCKPIT; sim.spotting = true;  // no flight deck, no HUD
  sim.x = x; sim.y = y; sim.h = h; sim.yaw = yaw; sim.pitch = pitch; sim.bank = 0; sim.gear = 1; sim.v = 80;
}
static void view(const char *name) {
  simView(sim, v);
  if (v.nworld > peakTriangles) peakTriangles = v.nworld;
  if (v.ngrp > peakGroups) peakGroups = v.ngrp;
  if (!name) return;
  for (int y0 = 0; y0 < H; y0 += STRIP) { Strip s{fb + y0 * W, y0}; drawSim(s, v, true); }
  std::vector<uint8_t> rgb;
  for (uint16_t p : fb) {
    uint16_t c = uint16_t(p >> 8 | p << 8);
    rgb.insert(rgb.end(), {uint8_t((c & 31) << 3), uint8_t(((c >> 5) & 63) << 2), uint8_t((c >> 11) << 3)});
  }
  bmp(name, W, H, rgb);
}
// Looks at (tx, ty, tz) from a point `back` metres away on bearing `from` (degrees, where the eye is), at height h.
static void lookAt(const char *name, float tx, float ty, float tz, float from, float back, float h) {
  const float a = from * DEG, x = tx + sinf(a) * back, y = ty + cosf(a) * back;
  look(x, y, h, atan2f(tx - x, ty - y), atan2f(tz - h, back));
  view(name);
}
static void check(bool ok, const char *what, const char *place, int index = -1) {
  if (ok) return;
  failures++;
  printf("  FAIL %s: %s %d\n", place, what, index);
}

static void map(const char *file) {
  constexpr int N = 640;
  constexpr float X0 = -27000, Y1 = 31000, SCALE = 80;
  std::vector<uint8_t> rgb(N * N * 3);
  auto put = [&](float x, float y, uint8_t r, uint8_t g, uint8_t b, int size = 1) {
    int px = (int)((x - X0) / SCALE), py = (int)((Y1 - y) / SCALE);
    for (int j = py - size; j <= py + size; j++)
      for (int i = px - size; i <= px + size; i++)
        if (i >= 0 && i < N && j >= 0 && j < N) { uint8_t *p = &rgb[(j * N + i) * 3]; p[0] = b; p[1] = g; p[2] = r; }
  };
  for (int j = 0; j < N; j++)
    for (int i = 0; i < N; i++) {
      const float x = X0 + (i + 0.5f) * SCALE, y = Y1 - (j + 0.5f) * SCALE;
      const float height = terrainHeight(sim, x, y);
      uint8_t r = 70, g = 140, b = 60;
      if (placeDistrict(sim, x, y)) { r = 150; g = 150; b = 150; }
      if (height > 0) { r = 110 + (int)fminf(120, height / 8); g = 100 + (int)fminf(100, height / 12); b = 70; }
      if (waterAt(sim, x, y) && !onIsland(sim, x, y)) { r = 30; g = 90; b = 170; }
      uint8_t *p = &rgb[(j * N + i) * 3];
      p[0] = b; p[1] = g; p[2] = r;
    }
  for (int ap = 0; ap < airportCount(sim); ap++)
    for (float d = 0; d <= RWY_LEN; d += 40) put(sim.airports[ap].x, sim.airports[ap].y + d, 255, 255, 255, ap == 0 ? 2 : 1);
  for (int k = 0; k < sim.nstrips; k++)
    for (float d = 0; d <= STRIP_LEN; d += 40) put(sim.strips[k].x, sim.strips[k].y + d, 255, 230, 0);
  const Place &place = *placeOf(sim);
  for (int k = 0; k < place.nlandmarks; k++) {
    const Landmark &m = place.landmarks[k];
    if (m.kind == LM_TOWER) put(m.x, m.y, 40, 40, 40, 0);
    else put(m.x, m.y, 255, 40, 40, 2);
  }
  bmp(file, N, N, rgb);
}

int main() {
  static const char *SHORT[] = {"sydney", "singapore", "kl", "sf"};
  for (int n = 0; n < LOC_COUNT - LOC_SYDNEY; n++) {
    const Location location = (Location)(LOC_SYDNEY + n);
    const Place &place = PLACES[n];
    const char *name = LOCATIONS[location].name;
    reset(location);
    char file[64];
    snprintf(file, sizeof file, "place_%s_map.bmp", SHORT[n]);
    map(file);

    // airports: dry, flat, clear approaches, apart from each other
    for (int ap = 0; ap < MAX_AIRPORTS; ap++) {
      const Airport &a = sim.airports[ap];
      const Rect F = airportFootprint(sim, ap);
      bool dry = true, flat = true, clear = true;
      for (float y = F.y0; y <= F.y1; y += 50)
        for (float x = F.x0; x <= F.x1; x += 50) {
          if (ap != ISLAND_AP && waterAt(sim, x, y, 60)) dry = false;
          if (ap == ISLAND_AP && !onIsland(sim, x, y) && y > a.y && y < a.y + RWY_LEN && fabsf(x - a.x) < 150) dry = false;
          if (terrainHeight(sim, x, y) > 0) flat = false;
        }
      for (float d = 200; d < 9000; d += 100)  // nothing above a 2 degree slope off either runway end
        for (float off = -300; off <= 300; off += 300) {
          const float limit = d * 0.035f;
          if (terrainHeight(sim, a.x + off, a.y - d) > limit || terrainHeight(sim, a.x + off, a.y + RWY_LEN + d) > limit) clear = false;
        }
      check(dry, "airport in the water", name, ap);
      check(flat, "airport on a hill", name, ap);
      check(clear, "hill in an approach", name, ap);
      for (int other = 0; other < ap; other++)
        check(hypotf(a.x - sim.airports[other].x, a.y - sim.airports[other].y) > 4500 ||
              fabsf(a.x - sim.airports[other].x) > 1500, "airports too close", name, ap);
    }
    // landmarks: bridges over water with both ends ashore, everything else on dry ground
    for (int k = 0; k < place.nlandmarks; k++) {
      const Landmark &m = place.landmarks[k];
      auto wet = [&](float x, float y) { return placeWater(sim, x, y); };
      if (m.kind == LM_ARCH_BRIDGE || m.kind == LM_SUSPENSION || m.kind == LM_CAUSEWAY) {
        const float end = m.a + (m.kind == LM_ARCH_BRIDGE ? 150 : m.kind == LM_SUSPENSION ? 300 : 20);
        check(wet(m.x, m.y) && !wet(m.x, m.y - end) && !wet(m.x, m.y + end), "bridge does not span the water", name, k);
      } else if (m.kind == LM_BAY_BRIDGE) {
        check(wet(m.x, m.y) && !wet(m.x - m.a - 40, m.y) && !wet(m.x + m.a + 40, m.y), "bridge does not span the water", name, k);
      } else {
        const float half = m.kind == LM_OPERA ? 92 : m.kind == LM_MBS ? 205 : m.kind == LM_TOWER ? m.b * 0.5f : 30;
        check(!wet(m.x, m.y - half) && !wet(m.x, m.y + half) && !wet(m.x - 25, m.y) && !wet(m.x + 25, m.y), "landmark in the water", name, k);
        check(terrainHeight(sim, m.x, m.y) == 0, "landmark on a hill", name, k);
      }
    }
    for (int k = 0; k < place.ndistricts; k++)
      check(!waterAt(sim, place.districts[k].x, place.districts[k].y), "district centre in the water", name, k);
    check(sim.nstrips == 3, "missing grass strips", name, sim.nstrips);
    for (int k = 0; k < sim.nstrips; k++)
      check(!waterAt(sim, sim.strips[k].x, sim.strips[k].y + 300, 100), "grass strip in the water", name, k);

    // views of the main landmarks by day, one by night
    int shots = 0;
    for (int k = 0; k < place.nlandmarks && shots < 4; k++) {
      const Landmark &m = place.landmarks[k];
      if (m.kind == LM_TOWER || m.kind == LM_CAUSEWAY) continue;
      const bool bridge = m.kind == LM_ARCH_BRIDGE || m.kind == LM_SUSPENSION || m.kind == LM_BAY_BRIDGE;
      snprintf(file, sizeof file, "place_%s_%d.bmp", SHORT[n], shots);
      lookAt(file, m.x, m.y, bridge ? 60 : 100, bridge ? 115 : 150, bridge ? 1500 : 900, bridge ? 260 : 220);
      shots++;
    }
    const Landmark &first = place.landmarks[0];
    snprintf(file, sizeof file, "place_%s_far.bmp", SHORT[n]);
    lookAt(file, first.x, first.y, 100, 200, 5000, 700);
    snprintf(file, sizeof file, "place_%s_low.bmp", SHORT[n]);
    lookAt(file, first.x, first.y, 80, 250, 700, 40);
    snprintf(file, sizeof file, "place_%s_home.bmp", SHORT[n]);
    look(-300, -2500, 320, 0.1f, -0.12f);
    view(file);
    reset(location, FREEPLAY, 0.94f);
    snprintf(file, sizeof file, "place_%s_night.bmp", SHORT[n]);
    lookAt(file, first.x, first.y, 100, 150, 1400, 300);

    // buffers and speed: circle the landmarks at several heights
    reset(location);
    peakTriangles = peakGroups = 0;
    const auto start = std::chrono::steady_clock::now();
    int frames = 0;
    for (int i = 0; i < 720; ++i) {
      const float a = i * DEG * 2, r = 300 + i % 5 * 500;
      look(first.x - sinf(a) * r, first.y - cosf(a) * r, 20 + i % 7 * 90, a + (i % 3 - 1) * 0.5f, -0.03f * (i % 7));
      simView(sim, v);
      if (v.nworld > peakTriangles) peakTriangles = v.nworld;
      if (v.ngrp > peakGroups) peakGroups = v.ngrp;
      for (int y0 = 0; y0 < H; y0 += STRIP) { Strip s{fb + y0 * W, y0}; drawSim(s, v, false); }
      frames++;
    }
    const float ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - start).count() / frames;
    printf("%-14s peak %d of %d triangles, %d of 95 groups, %.3f ms a frame on this computer\n", name, peakTriangles,
           MAX_WORLD_TRI, peakGroups, ms);
    check(peakTriangles < MAX_WORLD_TRI && peakGroups < 95, "scene over its buffers", name);

    // every mode starts and steps without the aircraft ending up in the water
    for (FlightMode mode : {ROUTE, FREEPLAY, LANDING}) {
      reset(location, mode);
      for (int i = 0; i < 500; i++) simStep(sim, 0, 0, 0.02f);
      check(sim.phase != P_CRASHED && (mode == LANDING || !placeWater(sim, sim.x, sim.y)), "bad start", name, mode);
      if (mode == ROUTE)
        check(hypotf(sim.airports[1].x - place.apX[1], sim.airports[1].y - place.apY[1]) < 1, "route goes to the wrong field", name);
    }
  }
  // the classic map for comparison
  reset(LOC_CLASSIC);
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 720; ++i) {
    const float a = i * DEG * 2, r = 300 + i % 5 * 500;
    look(1500 - sinf(a) * r, 9000 - cosf(a) * r, 20 + i % 7 * 90, a + (i % 3 - 1) * 0.5f, -0.03f * (i % 7));
    simView(sim, v);
    for (int y0 = 0; y0 < H; y0 += STRIP) { Strip s{fb + y0 * W, y0}; drawSim(s, v, false); }
  }
  printf("%-14s %.3f ms a frame\n", "CLASSIC", std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - start).count() / 720);
  printf("%d failures\n", failures);
  return failures != 0;
}
