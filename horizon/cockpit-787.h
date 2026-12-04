// Forward view from the captain's seat. Displays use the live simulator state.
static void draw787FlightDeck(Strip &st, const View &v) {
  const Sim &s = *v.sim;
  constexpr uint16_t frame = RGB(51, 57, 60), trim = RGB(115, 112, 105);
  constexpr uint16_t bezel = RGB(27, 32, 36), screen = RGB(7, 15, 19);
  constexpr uint16_t hud = RGB(112, 255, 151), magenta = RGB(255, 92, 218);
  constexpr int panelY = 151, lcdY = 170, lcdH = 54;
  auto centre = [&](int x, int y, const char *label, uint16_t colour) {
    text(st, x - textW(label, 1) / 2, y, label, 1, colour);
  };
  auto value = [&](int x, int y, const char *label, uint16_t colour) {
    textO(st, x - textW(label, 1) / 2, y, label, 1, colour);
  };

  // Angular windscreen surrounds and the canted pillar beside the captain's forward pane.
  fillRect(st, 0, 0, W, 9, bezel);
  fillTri(st, 0, 8, 61, 8, 0, 30, frame);
  fillTri(st, W, 8, W - 66, 8, W, 36, frame);
  fillTri(st, 0, 27, 14, panelY, 0, panelY, frame);
  fillTri(st, W, 19, W, panelY, W - 29, panelY, frame);
  fillTri(st, 248, 8, 259, 8, 289, panelY, frame);
  fillTri(st, 248, 8, 289, panelY, 277, panelY, frame);
  thickLine(st, 248, 9, 277, panelY, 2, trim);

  if (!v.hood && st.y0 < panelY && st.y0 + STRIP > 58) {
    constexpr int hudY = 116;
    // The combiner frame is subdued against the outside view.
    line(st, CX - 63, 73, CX + 63, 73, RGB(119, 158, 150));
    line(st, CX - 63, 73, CX - 56, 143, RGB(119, 158, 150));
    line(st, CX + 63, 73, CX + 56, 143, RGB(119, 158, 150));
    value(CX - 45, 82, v.spd, hud);
    value(CX + 44, 82, v.alt, hud);
    int hdg = (360 + (int)lroundf(s.yaw * RAD)) % 360;
    char heading[8];
    snprintf(heading, sizeof heading, "%03d", hdg);
    value(CX, 78, heading, hud);
    float flightPath = atan2f(s.vs, fmaxf(1, s.v));
    int fpY = hudY + (int)fmaxf(-22, fminf(18, (s.pitch - flightPath) * RAD * 2.6f));
    fillCircle(st, CX, fpY, 4, hud);
    fillCircle(st, CX, fpY, 2, RGB(22, 49, 41));
    line(st, CX - 13, fpY, CX - 4, fpY, hud);
    line(st, CX + 4, fpY, CX + 13, fpY, hud);
    line(st, CX, fpY - 4, CX, fpY - 9, hud);
    if (v.ils) {
      int x = CX + v.ilsLoc;
      line(st, x - 3, 139, x, 136, magenta);
      line(st, x, 136, x + 3, 139, magenta);
    }
  }
  if (st.y0 + STRIP < panelY) return;

  // Four display positions across the main panel, seen from the left seat.
  fillRect(st, 0, panelY, W, H - panelY, frame);
  fillRect(st, 0, panelY, W, 12, bezel);
  line(st, 0, panelY, W, panelY, trim);
  line(st, 0, 164, W, 164, trim);
  fillRect(st, 109, 153, 138, 11, screen);
  char glareshield[27];
  int hdg = (360 + (int)lroundf(s.yaw * RAD)) % 360;
  snprintf(glareshield, sizeof glareshield, "HDG %03d   %s", hdg, s.apOn ? "CMD" : "MANUAL");
  centre(178, 155, glareshield, s.apOn ? hud : RGB(190, 212, 215));
  for (int x : {24, 45, 65, 89, 268, 286, 301}) {
    fillCircle(st, x, 158, 3, trim);
    line(st, x, 156, x, 158, bezel);
  }

  auto lcd = [&](int x, int width) {
    fillRect(st, x - 2, lcdY - 2, width + 4, lcdH + 4, bezel);
    fillRect(st, x, lcdY, width, lcdH, screen);
  };
  lcd(11, 90);
  lcd(108, 80);
  lcd(195, 65);
  lcd(267, 44);

  // Compact PFD with live attitude, speed and altitude windows, and ILS deviations.
  auto attitude = [&](int left, int top, int width, int height) {
    const float cb = cosf(s.bank), sb = sinf(s.bank);
    const float offset = s.pitch * RAD * (width / 32.0f);
    int mx = left + width / 2, my = top + height / 2;
    int start = top > st.y0 ? top : st.y0;
    int end = top + height < st.y0 + STRIP ? top + height : st.y0 + STRIP;
    for (int y = start; y < end; ++y)
      for (int x = left; x < left + width; ++x)
        pset(st, x, y, (x - mx) * sb + (y - my) * cb < offset ? RGB(41, 121, 194) : RGB(133, 80, 47));
    line(st, mx - 9, my, mx - 3, my, C_YELLOW);
    line(st, mx + 3, my, mx + 9, my, C_YELLOW);
    if (v.ils) {
      int x = mx + v.ilsLoc * width / 64, y = my + v.ilsGs * height / 64;
      line(st, x, top + 2, x, top + height - 3, magenta);
      line(st, left + 2, y, left + width - 3, y, magenta);
    }
  };
  attitude(34, 177, 44, 36);
  centre(22, 184, "IAS", C_WHITE);
  char reading[10];
  snprintf(reading, sizeof reading, "%.0f", shownSpeed(s) * (s.units ? 1.944f : 3.6f));
  centre(22, 197, reading, hud);
  centre(89, 184, "ALT", C_WHITE);
  snprintf(reading, sizeof reading, "%.0f", shownAltitude(s) * (s.units ? 3.281f : 1.0f));
  centre(89, 197, reading, hud);
  centre(56, 215, v.ils ? "LOC / G/S" : v.vs, v.ils ? magenta : C_WHITE);

  // Heading-up navigation display. Runway lines and the next gate use world coordinates.
  constexpr int nx = 148, ny = 214;
  const uint16_t grid = RGB(57, 82, 88);
  line(st, nx, 179, nx, ny, grid);
  line(st, nx - 30, 196, nx + 30, 196, grid);
  line(st, nx - 30, 185, nx + 30, 185, grid);
  float sine = sinf(s.yaw), cosine = cosf(s.yaw);
  auto project = [&](float x, float y, int &sx, int &sy) {
    sx = nx + (int)(((x - s.x) * cosine - (y - s.y) * sine) * 0.005f);
    sy = ny - (int)(((x - s.x) * sine + (y - s.y) * cosine) * 0.005f);
    return sx >= 110 && sx < 186 && sy >= 173 && sy <= 218;
  };
  for (int i = 0; i < airportCount(s); ++i) {
    int x, y, endX, endY;
    const auto &a = s.airports[i];
    if (project(a.x, a.y, x, y) && project(a.x, a.y + RWY_LEN, endX, endY))
      line(st, x, y, endX, endY, C_WHITE);
  }
  if (s.gate < NG) {
    int x, y;
    if (project(s.g[s.gate].x, s.g[s.gate].y, x, y))
      line(st, nx, ny, x, y, magenta);
  }
  fillTri(st, nx, ny - 5, nx - 3, ny, nx + 3, ny, C_WHITE);

  centre(228, 175, "STATUS", C_WHITE);
  const char *gear = s.gearWear ? "GEAR DMG" : s.gear > 0.99f ? "GEAR DN" : s.gear < 0.01f ? "GEAR UP" : "GEAR TRANS";
  centre(228, 185, gear, s.gearWear ? C_RED : hud);
  char status[16];
  snprintf(status, sizeof status, "FLAPS %u%%", (unsigned)(s.flaps * 100));
  centre(228, 195, status, C_WHITE);
  snprintf(status, sizeof status, "FUEL %u%%", (unsigned)(fmaxf(0, s.fuel) * 100));
  centre(228, 205, status, s.fuel < 0.15f ? C_YELLOW : C_WHITE);
  if (s.noEngine || s.emerg == 1) centre(228, 215, "ENG FAIL", C_RED);
  else if (s.manualPower) {
    if (s.phase == P_ROLLOUT) snprintf(status, sizeof status, "BRAKE %u", s.brakeNotch + 1);
    else snprintf(status, sizeof status, "THR %u%%", s.thrustNotch * 25);
    centre(228, 215, status, C_WHITE);
  }

  attitude(273, 177, 32, 36);
  centre(289, 215, "ATT", C_WHITE);
  fillRect(st, 0, 228, W, H - 228, bezel);
  if (v.gate[0]) centre(CX, 231, v.gate, C_WHITE);
}
