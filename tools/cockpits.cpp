// Host preview of every flight deck, one contact sheet per situation.
// Build: clang++ -std=c++17 -O2 -o cockpits tools/cockpits.cpp && ./cockpits
#include "../horizon/render.h"
#include <vector>

static uint16_t fb[W * H];
static Sim sim;
static View v;

struct Sheet {
  int cols, rows;
  std::vector<uint16_t> px;
  Sheet(int c, int r) : cols(c), rows(r), px(c * r * W * H) {}
  void add(int cell) {
    simView(sim, v);
    for (int y0 = 0; y0 < H; y0 += STRIP) { Strip s{fb + y0 * W, y0}; drawSim(s, v); }
    int cx = cell % cols * W, cy = cell / cols * H;
    for (int y = 0; y < H; ++y) memcpy(&px[(cy + y) * cols * W + cx], fb + y * W, W * 2);
  }
  void save(const char *name) const {
    int w = cols * W, h = rows * H;
    uint8_t head[54] = {'B', 'M'};
    *(uint32_t *)(head + 2) = 54 + w * 3 * h; *(uint32_t *)(head + 10) = 54; *(uint32_t *)(head + 14) = 40;
    *(int32_t *)(head + 18) = w; *(int32_t *)(head + 22) = -h; *(uint16_t *)(head + 26) = 1; *(uint16_t *)(head + 28) = 24;
    FILE *f = fopen(name, "wb");
    fwrite(head, 1, 54, f);
    for (uint16_t p : px) {
      uint16_t c = uint16_t(p >> 8 | p << 8);
      uint8_t rgb[3] = {uint8_t((c & 31) << 3), uint8_t(((c >> 5) & 63) << 2), uint8_t((c >> 11) << 3)};
      fwrite(rgb, 1, 3, f);
    }
    fclose(f);
  }
};

static void start(int plane, FlightMode mode, uint8_t weather = WX_CLEAR, uint8_t mission = 0) {
  memset(&sim, 0, sizeof sim);
  sim.plane = plane;
  sim.mode = mode;
  sim.mission = mission;
  sim.rng = sim.seed = 1234;
  sim.clockStop = true;
  sim.tod = 0.45f;
  sim.wxChoice = 1 + weather;
  simReset(sim);
  sim.cam = CAM_COCKPIT;
  sim.camT = 0;
}

int main() {
  const char *names[] = {"air", "final", "ground", "night"};
  for (int scene = 0; scene < 4; ++scene) {
    Sheet sheet(2, 4);
    for (int plane = 0; plane < PLANE_COUNT; ++plane) {
      start(plane, FREEPLAY, scene == 3 ? WX_RAIN : WX_CLEAR);
      sim.manualPower = plane & 1;
      const Airport &home = sim.airports[0];
      if (scene != 2) {
        sim.phase = P_AIR;
        sim.onWater = false;
        sim.atcT = 0;
        sim.x = home.x + (scene == 1 ? 8 : -500); sim.y = home.y - (scene == 1 ? 900 : 2600);
        sim.h = scene == 1 ? 60 : 260;
        sim.yaw = scene == 1 ? 0 : 0.35f;
        sim.bank = scene == 1 ? 0 : 0.28f;
        sim.pitch = scene == 1 ? -0.04f : 0.05f;
        sim.v = scene == 1 ? PLANES[plane].approach : PLANES[plane].cruise;
        sim.vs = sim.v * sinf(sim.pitch);
        sim.gear = scene == 1;
        sim.flaps = scene == 1;
        sim.deckRunway = scene ? 1 : 0;
        if (scene == 3) {
          sim.tod = 0.94f; sim.deckLights = sim.deckDim = sim.deckWipers = true;
          auto cell = weatherCellAt(sim, 0);
          sim.x = cell.x; sim.y = cell.y;
          sim.fuel = 0.1f; sim.deckAP = plane == HELICOPTER ? DECK_HDG : DECK_HDG | DECK_ALT;
          sim.h = 120;
        }
      } else {
        sim.phase = P_TAXI;
        sim.x = home.x + AIRPORT_LAYOUTS[0].taxi; sim.y = home.y + 500; sim.yaw = 0.3f; sim.v = 8;
        sim.deckTaxiCam = true;
      }
      sheet.add(plane);
    }
    char file[32];
    snprintf(file, sizeof file, "deck_%s.bmp", names[scene]);
    sheet.save(file);
  }
  // guidance: the route's gates, and a mission target for the helicopter, seaplane and glider
  Sheet sheet(2, 4);
  for (int plane = 0; plane < PLANE_COUNT; ++plane) {
    uint8_t mission = plane == HELICOPTER ? M_RESCUE : plane == SEAPLANE ? M_FIRE : M_THERMAL;
    start(plane, plane >= SEAPLANE ? MISSION : ROUTE, WX_CLEAR, mission);
    if (plane < SEAPLANE) {
      sim.phase = P_AIR;
      sim.x = sim.airports[0].x + 200; sim.y = sim.airports[0].y + 2300; sim.h = 120;
      sim.yaw = 0.9f; sim.v = PLANES[plane].cruise;
    }
    sim.phase = P_AIR;
    sim.h = fmaxf(sim.h, 60);
    sheet.add(plane);
  }
  sheet.save("deck_guidance.bmp");
}
