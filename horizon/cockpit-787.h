static constexpr int DECK787_PANEL_TOP = 151;

// Forward view from the captain's seat. Displays use the live simulator state.
static void draw787FlightDeck(Strip &st, const View &v) {
  const Sim &s = *v.sim;
  constexpr uint16_t frame = RGB(51, 57, 60), trim = RGB(115, 112, 105);
  constexpr uint16_t bezel = RGB(27, 32, 36), screen = RGB(7, 15, 19);
  const uint16_t hud = s.deckDim ? RGB(68, 152, 104) : RGB(112, 255, 151);
  constexpr uint16_t magenta = RGB(255, 92, 218);
  constexpr int panelY = DECK787_PANEL_TOP, lcdY = 170, lcdH = 54;
  auto centre = [&](int x, int y, const char *label, uint16_t colour) {
    text(st, x - textW(label, 1) / 2, y, label, 1, colour);
  };
  auto value = [&](int x, int y, const char *label, uint16_t colour) {
    textO(st, x - textW(label, 1) / 2, y, label, 1, colour);
  };

  const uint16_t shadow = RGB(21, 25, 28), ledge = RGB(75, 76, 73);
  auto quad = [&](int ax, int ay, int bx, int by, int cx, int cy, int dx, int dy, uint16_t color) {
    fillTri(st, ax, ay, bx, by, cx, cy, color);
    fillTri(st, ax, ay, cx, cy, dx, dy, color);
  };

  // The side glazing recedes behind the thick windscreen posts.
  fillRect(st, 0, 0, W, 12, shadow);
  quad(0, 8, 64, 8, 31, 18, 0, 45, frame);
  quad(0, 31, 16, 22, 37, 153, 0, 164, shadow);
  quad(10, 29, 16, 22, 37, 153, 30, 151, trim);
  quad(237, 10, 255, 10, 291, 146, 270, 144, frame);
  quad(237, 10, 242, 10, 275, 145, 270, 144, trim);
  quad(249, 10, 255, 10, 291, 146, 284, 145, shadow);
  quad(272, 9, W, 9, W, 39, 306, 23, frame);
  line(st, 26, 20, 66, 11, trim);
  line(st, 258, 13, 306, 23, trim);

  if (!v.hood && st.y0 < panelY && st.y0 + STRIP > 58) {
    if (v.rain) {
      float phase = s.clockT * 0.9f - floorf(s.clockT * 0.9f);
      float travel = phase < 0.5f ? phase * 2 : (1 - phase) * 2;
      float sweep = -0.9f + 1.76f * travel;
      uint32_t seed = (uint32_t)(s.clockT * 2);
      for (int i = 0; i < 92; ++i) {
        uint32_t h = hash2(i, seed, 21);
        int x = 18 + h % 285, y = 15 + (h >> 13) % 118;
        if (y + 6 < st.y0 || y >= st.y0 + STRIP) continue;
        int pivot = x < 160 ? 79 : 237;
        int dx = x - pivot, dy = 138 - y;
        if (s.deckWipers && dx * dx + dy * dy < 108 * 108 && dy > 0 &&
            fabsf(atan2f(dx, dy)) < 0.9f && atan2f(dx, dy) < sweep) continue;
        line(st, x, y, x - 2, y + 5, RGB(150, 189, 208));
      }
      if (s.deckWipers) {
        for (int pivot : {79, 237}) {
          int x = pivot + sinf(sweep) * 95;
          int y = 138 - cosf(sweep) * 95;
          thickLine(st, pivot, 140, x, y, 3, RGB(21, 28, 33));
          line(st, pivot, 138, x, y - 1, RGB(65, 75, 78));
        }
      }
    }
    constexpr int hudY = 116;
    // Draw a compact HUD without a box around the runway sightline.
    for (int x : {CX - 52, CX + 52}) {
      line(st, x, 96, x, 101, hud);
      line(st, x - 4, 101, x + 4, 101, hud);
    }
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
  if (st.y0 + STRIP < 139) return;

  // Padded glareshield with a sloped top and a recessed display panel.
  fillRect(st, 0, panelY, W, H - panelY, frame);
  quad(0, 145, 36, 137, 266, 138, 320, 153, ledge);
  quad(0, 145, 320, 151, 320, 163, 0, 166, shadow);
  thickLine(st, 1, 144, 36, 138, 2, trim);
  line(st, 36, 138, 265, 139, trim);
  line(st, 266, 139, 318, 152, trim);
  quad(0, 165, 319, 163, 319, 227, 0, 230, RGB(62, 65, 64));
  fillRect(st, 111, 151, 134, 12, screen);
  char glareshield[27];
  int hdg = (360 + (int)lroundf(s.yaw * RAD)) % 360;
  const char *mode = s.deckAP == DECK_APP ? "APP" : s.deckAP == (DECK_HDG | DECK_ALT) ? "HDG+ALT" :
                     s.deckAP == DECK_HDG ? "HDG HOLD" : s.deckAP == DECK_ALT ? "ALT HOLD" :
                     s.apOn ? "CMD" : "MANUAL";
  snprintf(glareshield, sizeof glareshield, "HDG %03d  %s", hdg, mode);
  centre(178, 155, glareshield, s.apOn ? hud : RGB(190, 212, 215));
  for (int x : {24, 45, 65, 89, 268, 286, 301}) {
    fillCircle(st, x, 158, 3, trim);
    line(st, x, 156, x, 158, bezel);
  }

  auto lcd = [&](int x, int width) {
    fillRect(st, x - 3, lcdY - 3, width + 6, lcdH + 6, shadow);
    line(st, x - 2, lcdY - 2, x + width + 1, lcdY - 2, trim);
    line(st, x - 2, lcdY + lcdH + 1, x + width + 1, lcdY + lcdH + 1, bezel);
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

  // The inboard display uses the same map and mode as the external camera HUD.
  if (!v.hood) drawMinimap(st, v, 122, 171, 52);
  if (s.deckGoAround) {
    int cue = s.deckLeg == 0 ? 99 : 111;
    line(st, CX - 20, cue, CX - 5, cue, magenta);
    line(st, CX + 5, cue, CX + 20, cue, magenta);
    value(CX, 67, s.deckLeg == 0 ? "GO AROUND / CLIMB" : "RETURN TO FINAL", magenta);
  }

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

  if (s.deckTaxiCam && s.phase != P_AIR && st.y0 < 222 && st.y0 + STRIP > 180) {
    float fx = sinf(s.yaw), fy = cosf(s.yaw);
    for (int y = 181; y < 219; y += 3) {
      float ahead = 8 + 185.0f / (y - 176);
      for (int x = 269; x < 309; x += 3) {
        float across = (x - 289) * ahead / 34;
        float wx = s.x + ahead * fx + across * fy, wy = s.y + ahead * fy - across * fx;
        uint16_t c = pavedAt(s, wx, wy) ? RGB(81, 84, 85) : RGB(49, 81, 49);
        const auto &field = s.airports[s.ap];
        float lane = AIRPORT_LAYOUTS[s.ap].taxi;
        if (fabsf(wx - field.x - lane) < .6f) c = C_YELLOW;
        else if (fabsf(wx - field.x) < 1 && runwayAt(s, wx, wy)) c = C_WHITE;
        fillRect(st, x, y, 3, 3, c);
      }
    }
    fillRect(st, 285, 208, 8, 11, RGB(21, 23, 25));
    fillRect(st, 288, 207, 2, 9, RGB(139, 146, 150));
    centre(289, 173, "TAXI", hud);
  } else if (s.phase == P_AIR || !s.deckTaxiCam) {
    attitude(273, 177, 32, 36);
    centre(289, 215, "ATT", C_WHITE);
  }
  if (s.deckDim && st.y0 + STRIP > panelY) {
    int first = panelY > st.y0 ? panelY - st.y0 : 0;
    for (int y = first; y < STRIP && st.y0 + y < H; ++y)
      for (int x = 0; x < W; ++x)
        st.buf[y * W + x] = mix565(st.buf[y * W + x], RGB(2, 5, 7), 92);
  }
  fillRect(st, 0, 228, W, H - 228, bezel);
  // Only the top of the control wheel enters the captain's view.
  thickLine(st, 41, 229, 50, 234, 7, shadow);
  thickLine(st, 50, 234, 70, 234, 7, shadow);
  thickLine(st, 70, 234, 80, 229, 7, shadow);
  line(st, 43, 227, 52, 231, trim);
  line(st, 69, 231, 78, 227, trim);
  if (s.deckRunway) {
    float x, y;
    int dir;
    deckThreshold(s, x, y, dir);
    float distance = hypotf(x - s.x, y - s.y);
    int eta = (int)(distance / fmaxf(s.v, 10));
    int descent = (int)fmaxf(0, distance - s.h / 0.0524f + 300);
    char info[42];
    if (s.phase == P_AIR && descent < 300 && s.h > 60)
      snprintf(info, sizeof info, "RW%s %.1fKM %d:%02d DESCEND", dir > 0 ? "36" : "18", distance / 1000, eta / 60, eta % 60);
    else
      snprintf(info, sizeof info, "RW%s %.1fKM %d:%02d TOD %.1fKM", dir > 0 ? "36" : "18",
               distance / 1000, eta / 60, eta % 60, descent / 1000.0f);
    centre(203, 231, info, hud);
  } else if (v.gate[0]) centre(CX + 27, 231, v.gate, C_WHITE);
}
