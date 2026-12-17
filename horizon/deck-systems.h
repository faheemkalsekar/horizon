// Flight deck systems shared by every cockpit: live displays, wipers, cameras and the flight computer.

static float deckSpeedValue(const Sim &s) { return shownSpeed(s) * (s.units ? 1.944f : 3.6f); }
static float deckAltitudeValue(const Sim &s) { return shownAltitude(s) * (s.units ? 3.281f : 1.0f); }
static int deckHeading(float yaw) { return (720 + (int)lroundf(yaw * RAD)) % 360; }
static const char *deckModeName(const Sim &s) {
  if (s.plane == HELICOPTER && s.deckAP) return s.deckAP == DECK_ALT ? "HOVER" : "HDG+SPD";
  return s.deckAP == DECK_APP ? "APP" : s.deckAP == (DECK_HDG | DECK_ALT) ? "HDG+ALT" :
         s.deckAP == DECK_HDG ? "HDG HOLD" : s.deckAP == DECK_ALT ? "ALT HOLD" : s.apOn ? "CMD" : "MANUAL";
}
// Power the engines are giving right now, 0..1: the notch you set, or what the autothrottle needs.
static float deckEnginePower(const Sim &s, int engine = 0) {
  if (s.noEngine || s.fuel <= 0 || s.plane == GLIDER || (oneEngine(s) && engine == 1)) return 0;
  if (s.phase == P_ROLLOUT || s.phase == P_PUSHBACK) return 0.2f;
  if (s.phase == P_TAXI || s.phase == P_PARKING) return 0.22f + s.v * 0.01f;
  if (s.plane == HELICOPTER) return s.phase == P_AIR ? fminf(1, fmaxf(0.2f, 0.58f + s.vs * 0.05f + s.v * 0.003f)) : 0.25f;
  if (s.manualPower && manualPowerAvailable(s)) return fmaxf(0.2f, s.thrustNotch * 0.25f);
  if (s.phase == P_TAKEOFF) return 1;
  return fminf(1, fmaxf(0.2f, (planeDrag(s.plane) * s.v * s.v + 9.81f * sinf(s.pitch)) / 9));
}

static void deckRain(Strip &st, const View &v, int pivotA, int pivotB, int base, int blade) {
  const Sim &s = *v.sim;
  const int reach = (blade + 13) * (blade + 13);
  if (v.rain) {
    float phase = s.clockT * 0.9f - floorf(s.clockT * 0.9f);
    float travel = phase < 0.5f ? phase * 2 : (1 - phase) * 2;
    float sweep = -0.9f + 1.76f * travel;
    uint32_t seed = (uint32_t)(s.clockT * 2);
    for (int i = 0; i < 92; ++i) {
      uint32_t h = hash2(i, seed, 21);
      int x = 18 + h % 285, y = 15 + (h >> 13) % 118;
      if (y + 6 < st.y0 || y >= st.y0 + STRIP) continue;
      int pivot = x < (pivotA + pivotB + 4) / 2 ? pivotA : pivotB;
      int dx = x - pivot, dy = base - y;
      if (s.deckWipers && blade && dx * dx + dy * dy < reach && dy > 0 &&
          fabsf(atan2f(dx, dy)) < 0.9f && atan2f(dx, dy) < sweep) continue;
      line(st, x, y, x - 2, y + 5, RGB(150, 189, 208));
    }
    if (s.deckWipers && blade) {
      for (int pivot : {pivotA, pivotB}) {
        int x = pivot + sinf(sweep) * blade;
        int y = base - cosf(sweep) * blade;
        thickLine(st, pivot, base + 2, x, y, 3, RGB(21, 28, 33));
        line(st, pivot, base, x, y - 1, RGB(65, 75, 78));
      }
    }
  }
}

// Attitude display with ILS deviations.
static void deckAttitude(Strip &st, const View &v, int left, int top, int width, int height) {
  const Sim &s = *v.sim;
  if (displaysDead(s)) {  // dark screen, red cross
    fillRect(st, left, top, width, height, RGB(6, 9, 12));
    line(st, left, top, left + width - 1, top + height - 1, C_RED);
    line(st, left + width - 1, top, left, top + height - 1, C_RED);
    return;
  }
  constexpr uint16_t magenta = RGB(255, 92, 218);
  const float cb = cosf(s.bank), sb = sinf(s.bank);
  const float offset = s.pitch * RAD * (width / 32.0f);
  int mx = left + width / 2, my = top + height / 2;
  int start = top > st.y0 ? top : st.y0;
  int end = top + height < st.y0 + STRIP ? top + height : st.y0 + STRIP;
  int slope = lroundf(sb * 256);
  int vertical = lroundf(cb * 256);
  int level = lroundf(offset * 256);
  for (int y = start; y < end; ++y) {
    int d = (left - mx) * slope + (y - my) * vertical;
    uint16_t *row = st.buf + (y - st.y0) * W;
    for (int x = left; x < left + width; ++x, d += slope)
      row[x] = d < level ? RGB(41, 121, 194) : RGB(133, 80, 47);
  }
  line(st, mx - 9, my, mx - 3, my, C_YELLOW);
  line(st, mx + 3, my, mx + 9, my, C_YELLOW);
  if (v.ils) {
    int x = mx + v.ilsLoc * width / 64, y = my + v.ilsGs * height / 64;
    line(st, x, top + 2, x, top + height - 3, magenta);
    line(st, left + 2, y, left + width - 3, y, magenta);
  }
}

static void deckGoAroundCue(Strip &st, const Sim &s) {
  constexpr uint16_t magenta = RGB(255, 92, 218);
  if (s.deckGoAround) {
    int cue = s.deckLeg == 0 ? 99 : 111;
    line(st, CX - 20, cue, CX - 5, cue, magenta);
    line(st, CX + 5, cue, CX + 20, cue, magenta);
    const char *label = s.deckLeg == 0 ? "GO AROUND / CLIMB" : "RETURN TO FINAL";
    textO(st, CX - textW(label, 1) / 2, 67, label, 1, magenta);
  }
}

// Ground ahead of the nose, 40 x 38 px at (left, top).
static void deckGroundCamera(Strip &st, const Sim &s, int left, int top) {
  float fx = sinf(s.yaw), fy = cosf(s.yaw);
  for (int y = top; y < top + 38; y += 3) {
    if (y + 3 <= st.y0 || y >= st.y0 + STRIP) continue;
    float ahead = 8 + 185.0f / (y - top + 5);
    for (int x = left; x < left + 40; x += 3) {
      float across = (x - left - 20) * ahead / 34;
      float wx = s.x + ahead * fx + across * fy, wy = s.y + ahead * fy - across * fx;
      uint16_t c = pavedAt(s, wx, wy) ? RGB(81, 84, 85) : RGB(49, 81, 49);
      const auto &field = s.airports[s.ap];
      float lane = AIRPORT_LAYOUTS[s.ap].taxi;
      if (fabsf(wx - field.x - lane) < .6f) c = C_YELLOW;
      else if (fabsf(wx - field.x) < 1 && runwayAt(s, wx, wy)) c = C_WHITE;
      fillRect(st, x, y, 3, 3, c);
    }
  }
}

static void deckDimPanel(Strip &st, const Sim &s, int left, int panelY) {
  if (s.deckDim && st.y0 + STRIP > panelY) {
    int first = panelY > st.y0 ? panelY - st.y0 : 0;
    for (int y = first; y < STRIP && st.y0 + y < H; ++y)
      for (int x = left; x < W; ++x)
        st.buf[y * W + x] = mix565(st.buf[y * W + x], RGB(2, 5, 7), 92);
  }
}

// Bottom line: distance, time and top of descent to the runway chosen in the flight computer.
static void deckComputer(Strip &st, const View &v, int x0, int y0, uint16_t color) {
  if (y0 >= st.y0 + STRIP || y0 + 8 < st.y0) return;
  const Sim &s = *v.sim;
  if (s.deckRunway) {
    float x, y;
    int dir;
    deckThreshold(s, x, y, dir);
    float distance = hypotf(x - s.x, y - s.y);
    int eta = (int)(distance / fmaxf(s.v, 10));
    int descent = (int)fmaxf(0, distance - s.h / 0.0524f + 300);
    char info[42];
    if (s.plane == GLIDER) {  // final glide: height left on arrival (the airbrakes cut the glide ratio to about a quarter)
      int arrival = (int)(s.h - distance / (glideEstimate(GLIDER) * (s.airbrakes ? 0.27f : 1)));
      snprintf(info, sizeof info, "RW%s %.1fKM %+dM", dir > 0 ? "36" : "18", distance / 1000, arrival);
      text(st, x0 - textW(info, 1) / 2, y0, info, 1, arrival > 40 ? C_GREEN : arrival > 0 ? C_YELLOW : C_RED);
      return;
    }
    if (s.phase == P_AIR && descent < 300 && s.h > 60)
      snprintf(info, sizeof info, "RW%s %.1fKM %d:%02d DESCEND", dir > 0 ? "36" : "18", distance / 1000, eta / 60, eta % 60);
    else
      snprintf(info, sizeof info, "RW%s %.1fKM %d:%02d TOD %.1fKM", dir > 0 ? "36" : "18",
               distance / 1000, eta / 60, eta % 60, descent / 1000.0f);
    text(st, x0 - textW(info, 1) / 2, y0, info, 1, color);
    return;
  }
  // No runway chosen: the way to the next gate, target or runway
  char line[27];
  if (s.phase == P_AIR && navLine(s, line, sizeof line)) text(st, x0 - textW(line, 1) / 2, y0, line, 1, color);
  else if (v.gate[0]) text(st, x0 - 16 - textW(v.gate, 1) / 2, y0, v.gate, 1, C_WHITE);
}
