// Flight decks for the aircraft other than the 787. Every needle, tape and lamp reads the live simulator.

struct DeckKit {
  Strip &st;
  const View &v;
  const Sim &s;
  uint16_t ink;  // display text colour

  // Outside light on the window frames: full by day, faint at night.
  static uint16_t lit(uint16_t color) { return PAL.night ? dim565(color, 96) : color; }
  bool seen(int y0, int y1) const { return y1 > st.y0 && y0 < st.y0 + STRIP; }
  void quad(int ax, int ay, int bx, int by, int cx, int cy, int dx, int dy, uint16_t color) const {
    fillTri(st, ax, ay, bx, by, cx, cy, color);
    fillTri(st, ax, ay, cx, cy, dx, dy, color);
  }
  void centre(int x, int y, const char *label, uint16_t color) const { text(st, x - textW(label, 1) / 2, y, label, 1, color); }
  void number(int x, int y, float value, uint16_t color) const {
    char b[10];
    snprintf(b, sizeof b, "%d", (int)value);
    centre(x, y, b, color);
  }
  // A reading in a small black window, over the needles.
  void window(int x, int y, float value, uint16_t color) const {
    char b[10];
    snprintf(b, sizeof b, "%d", (int)value);
    int w = textW(b, 1);
    fillRect(st, x - w / 2 - 1, y - 1, w + 2, 9, RGB(11, 13, 15));
    text(st, x - w / 2, y, b, 1, color);
  }
  void screen(int x, int y, int w, int h, uint16_t bezel = RGB(24, 28, 31)) const {
    fillRect(st, x - 3, y - 3, w + 6, h + 6, bezel);
    fillRect(st, x - 2, y - 3, w + 4, 1, RGB(112, 116, 118));
    fillRect(st, x, y, w, h, RGB(7, 13, 18));
  }
  void map(int x, int y, int size) const {
    if (v.hood || s.mapMode == 2) {
      fillRect(st, x, y, size, size, RGB(7, 13, 18));
      centre(x + size / 2, y + size / 2 - 3, "MAP OFF", RGB(120, 140, 142));
    } else drawMinimap(st, v, x, y, size);
  }

  // Round instrument: a bezel, a black face and a hand. Angles are degrees clockwise from the top.
  void face(int x, int y, int r) const {
    fillCircle(st, x, y, r + 2, RGB(88, 91, 92));
    fillCircle(st, x, y, r, RGB(11, 13, 15));
  }
  // Sine in whole degrees from a table: the dials need hundreds per frame and the chip has no FPU.
  static float sine(int degrees) {
    static float quarter[91];
    if (!quarter[90]) for (int i = 0; i <= 90; ++i) quarter[i] = sinf(i * DEG);
    degrees %= 360;
    if (degrees < 0) degrees += 360;
    int half = degrees % 180;
    float value = quarter[half > 90 ? 180 - half : half];
    return degrees < 180 ? value : -value;
  }
  void mark(int x, int y, int r0, int r1, float degrees, uint16_t color) const {
    int whole = lroundf(degrees);
    float dx = sine(whole), dy = -sine(whole + 90);
    line(st, x + r0 * dx, y + r0 * dy, x + r1 * dx, y + r1 * dy, color);
  }
  void hand(int x, int y, int r, float degrees, uint16_t color, int width = 2) const {
    int whole = lroundf(degrees);
    float dx = sine(whole), dy = -sine(whole + 90);
    thickLine(st, x - 3 * dx, y - 3 * dy, x + r * dx, y + r * dy, width, color);
    fillCircle(st, x, y, 2, RGB(150, 153, 154));
  }
  void dial(int x, int y, int r, float fraction, uint16_t color, int marks = 7) const {
    if (!seen(y - r - 2, y + r + 3)) return;
    face(x, y, r);
    for (int i = 0; i < marks; ++i) mark(x, y, r - (r > 11 ? 4 : 2), r - 1, -135 + 270.0f * i / (marks - 1), C_WHITE);
    hand(x, y, r - 4, -135 + 270 * fminf(1, fmaxf(0, fraction)), color, r > 11 ? 2 : 1);
  }
  // Airspeed: red below the stall, green for normal flight, amber above cruise.
  void airspeed(int x, int y, int r) const {
    if (!seen(y - r - 2, y + r + 3)) return;
    face(x, y, r);
    const Plane &plane = PLANES[s.plane];
    const float top = plane.cruise * 1.35f, stall = s.plane == HELICOPTER ? 0 : plane.rotate - 8 - 6 * s.gear;
    for (int i = 0; i <= 12; ++i) {
      float speed = top * i / 12;
      mark(x, y, r - (i % 3 ? 3 : 5), r - 1, -140 + 280.0f * i / 12,
           speed < stall ? C_RED : speed > plane.cruise * 1.1f ? C_YELLOW : C_GREEN);
    }
    hand(x, y, r - 5, -140 + 280 * fminf(1, shownSpeed(s) / top), C_WHITE);
    window(x, y + r / 2 - 2, deckSpeedValue(s), C_WHITE);
  }
  // Two-hand altimeter: the long hand turns once per 1000, the short one once per 10,000.
  void altimeter(int x, int y, int r) const {
    if (!seen(y - r - 2, y + r + 3)) return;
    face(x, y, r);
    for (int i = 0; i < 10; ++i) mark(x, y, r - (i % 5 ? 3 : 5), r - 1, i * 36, C_WHITE);
    float altitude = fmaxf(0, deckAltitudeValue(s));
    hand(x, y, r / 2, altitude * 0.036f, RGB(190, 194, 196), 3);
    hand(x, y, r - 4, fmodf(altitude, 1000) * 0.36f, C_WHITE);
    window(x, y + r / 2 - 2, altitude, ink);
  }
  // Vertical speed, or lift for the glider: zero at nine o'clock.
  void climb(int x, int y, int r, float rate, float full, uint16_t color) const {
    if (!seen(y - r - 2, y + r + 3)) return;
    face(x, y, r);
    for (int i = -4; i <= 4; ++i) mark(x, y, r - (i % 2 ? 3 : 5), r - 1, -90 + i * 36, i ? C_WHITE : C_YELLOW);
    hand(x, y, r - 4, -90 + 144 * fmaxf(-1, fminf(1, rate / full)), color);
  }
  void horizon(int x, int y, int r) const {
    if (!seen(y - r - 2, y + r + 3)) return;
    fillCircle(st, x, y, r + 2, RGB(88, 91, 92));
    if (displaysDead(s)) { face(x, y, r); line(st, x - r / 2, y - r / 2, x + r / 2, y + r / 2, C_RED); return; }
    const int32_t sb = lroundf(sinf(s.bank) * 256), cb = lroundf(cosf(s.bank) * 256);
    const int32_t level = lroundf(s.pitch * RAD * 256 * r / 25);
    for (int row = y - r; row <= y + r; ++row) {
      if (row < st.y0 || row >= st.y0 + STRIP) continue;
      int half = isqrt32(r * r - (row - y) * (row - y));
      int32_t d = -half * sb + (row - y) * cb;
      uint16_t *p = st.buf + (row - st.y0) * W;
      for (int col = x - half; col <= x + half; ++col, d += sb) p[col] = d < level ? RGB(52, 128, 190) : RGB(126, 78, 44);
    }
    line(st, x - r / 2, y, x - 3, y, C_YELLOW);
    line(st, x + 3, y, x + r / 2, y, C_YELLOW);
    if (v.ils) needles(x, y, r - 3);
  }
  void needles(int x, int y, int r) const {
    const uint16_t magenta = RGB(255, 92, 218);
    int dx = v.ilsLoc * r / 30, dy = v.ilsGs * r / 30;
    line(st, x + dx, y - r + 3, x + dx, y + r - 3, magenta);
    line(st, x - r + 3, y + dy, x + r - 3, y + dy, magenta);
  }
  // Compass card with a pointer to the runway in the flight computer, or the next gate, target or runway.
  void compass(int x, int y, int r) const {
    if (!seen(y - r - 2, y + r + 3)) return;
    face(x, y, r);
    const float heading = shownHeading(s) * RAD;
    for (int i = 0; i < 12; ++i) mark(x, y, r - (i % 3 ? 3 : 5), r - 1, i * 30 - heading, C_WHITE);
    const char *const points[] = {"N", "E", "S", "W"};
    if (r > 14)
      for (int i = 0; i < 4; ++i) {
        float a = (i * 90 - heading) * DEG;
        text(st, lroundf(x + (r - 9) * sinf(a)) - 2, lroundf(y - (r - 9) * cosf(a)) - 3, points[i], 1, i ? C_WHITE : C_YELLOW);
      }
    float tx, ty;
    int dir;
    if (s.deckRunway) deckThreshold(s, tx, ty, dir);
    else navTarget(s, tx, ty);
    float bearing = atan2f(tx - s.x, ty - s.y) * RAD - heading;
    mark(x, y, -r + 8, r - 6, bearing, RGB(255, 92, 218));
    fillTri(st, x, y - 3, x - 3, y + 3, x + 3, y + 3, C_WHITE);
  }
  void turn(int x, int y, int r) const {
    if (!seen(y - r - 2, y + r + 3)) return;
    face(x, y, r);
    float a = fmaxf(-35, fminf(35, s.bank * RAD)) * DEG, dx = cosf(a) * (r - 5), dy = sinf(a) * (r - 5);
    thickLine(st, x - dx, y - dy, x + dx, y + dy, 2, C_WHITE);
    fillRect(st, x - 1, y - 5, 2, 5, C_WHITE);
    fillRect(st, x - 7, y + r - 6, 15, 3, RGB(205, 208, 196));
    fillCircle(st, x, y + r - 5, 1, C_BLACK);
  }

  // Moving tape with the exact value boxed in the middle.
  void tape(int x, int y, int w, int h, float value, int step) const {
    if (!seen(y, y + h)) return;
    fillRect(st, x, y, w, h, RGB(37, 46, 53));
    int mid = y + h / 2;
    for (int n = (int)(value / step) - 3; n <= (int)(value / step) + 4; ++n) {
      int row = mid - lroundf((n * step - value) * 9 / step);
      if (n >= 0 && row > y && row < y + h - 1) fillRect(st, x, row, n % 2 ? 3 : 6, 1, C_WHITE);
    }
    fillRect(st, x, mid - 5, w, 11, C_BLACK);
    number(x + w / 2, mid - 3, value, ink);
  }
  void pfd(int x, int y, int w, int h) const {
    deckAttitude(st, v, x + 22, y, w - 50, h);
    tape(x, y, 21, h, deckSpeedValue(s), s.units ? 10 : 20);
    tape(x + w - 27, y, 27, h, fmaxf(0, deckAltitudeValue(s)), s.units ? 100 : 25);
    fillRect(st, x + w / 2 - 14, y + h - 9, 22, 9, C_BLACK);
    char b[5];
    snprintf(b, sizeof b, "%03d", deckHeading(shownHeading(s)));
    centre(x + w / 2 - 3, y + h - 8, b, ink);
  }
  void engines(int x, int y, int r, int count, int pitch, uint16_t color) const {
    for (int i = 0; i < count; ++i) {
      float power = deckEnginePower(s, i);
      dial(x + i * pitch, y, r, power, power < 0.05f ? C_RED : color, 5);
    }
  }
  uint16_t gearColor() const {
    return s.gearWear ? C_RED : s.plane == GLIDER || s.gear > 0.99f ? C_GREEN : s.gear < 0.01f ? RGB(120, 132, 138) : C_YELLOW;
  }
  const char *gearName() const {
    return s.gearWear ? "GEAR DMG" : s.plane == SEAPLANE && s.onWater ? "FLOATS" :
           s.gear > 0.99f ? "GEAR DN" : s.gear < 0.01f ? "GEAR UP" : "GEAR ...";
  }
  // Gear, flaps, fuel and thrust or brakes: four lines, ten pixels apart.
  void status(int x, int y) const {
    if (!seen(y, y + 38)) return;
    char b[16];
    centre(x, y, gearName(), gearColor() == RGB(120, 132, 138) ? C_WHITE : gearColor());
    snprintf(b, sizeof b, "FLAP %u%%", (unsigned)(s.flaps * 100));
    centre(x, y + 10, b, C_WHITE);
    snprintf(b, sizeof b, "FUEL %u%%", (unsigned)(fmaxf(0, s.fuel) * 100));
    centre(x, y + 20, b, s.fuel < 0.15f ? C_YELLOW : C_WHITE);
    if (s.noEngine || oneEngine(s)) { centre(x, y + 30, "ENG FAIL", C_RED); return; }
    if (s.phase == P_ROLLOUT && s.manualPower && manualPowerAvailable(s)) snprintf(b, sizeof b, "BRAKE %u", s.brakeNotch + 1);
    else snprintf(b, sizeof b, "PWR %u%%", (unsigned)(deckEnginePower(s) * 100));
    centre(x, y + 30, b, ink);
  }
  // Three gear lamps and a master warning.
  void lamps(int x, int y) const {
    for (int i = 0; i < 3; ++i) {
      fillRect(st, x + (i == 2 ? 5 : i * 10), y + (i == 2 ? 0 : 6), 7, 4, C_BLACK);
      fillRect(st, x + 1 + (i == 2 ? 5 : i * 10), y + 1 + (i == 2 ? 0 : 6), 5, 2, gearColor());
    }
    bool alarm = v.stall || s.noEngine || s.emerg || s.gearWear || (s.fuel < 0.15f && s.plane != GLIDER);
    fillRect(st, x + 22, y, 12, 10, C_BLACK);
    fillRect(st, x + 23, y + 1, 10, 8, alarm ? ((int)(s.clockT * 4) & 1 ? C_RED : RGB(120, 20, 16)) : RGB(48, 25, 24));
  }
  void modeWindow(int x, int y, int w) const {
    if (!seen(y, y + 12)) return;
    char b[28];
    snprintf(b, sizeof b, "HDG %03d  %s", deckHeading(shownHeading(s)), deckModeName(s));
    fillRect(st, x, y, w, 12, RGB(7, 13, 18));
    centre(x + w / 2, y + 3, b, s.apOn || s.deckAP ? ink : RGB(190, 205, 206));
  }
  void yoke(int x, uint16_t color) const {
    int tilt = lroundf(fmaxf(-1, fminf(1, s.bank)) * 4);
    thickLine(st, x - 20, 228 - tilt, x - 13, 235 - tilt / 2, 6, color);
    thickLine(st, x - 13, 235 - tilt / 2, x + 13, 235 + tilt / 2, 6, color);
    thickLine(st, x + 13, 235 + tilt / 2, x + 20, 228 + tilt, 6, color);
  }
};

// Saab 340B: warm grey panel, round airspeed and altimeter beside two stacked EFIS tubes, twin torque gauges.
static void drawSaabDeck(const DeckKit &k) {
  Strip &st = k.st;
  const uint16_t frame = k.lit(RGB(82, 77, 69)), panel = RGB(104, 98, 86), dark = RGB(31, 29, 27), edge = k.lit(RGB(148, 139, 122));
  fillRect(st, 0, 0, W, 9, dark);
  k.quad(0, 6, 46, 6, 14, 30, 0, 60, frame);
  k.quad(0, 44, 9, 34, 30, 151, 0, 160, dark);
  k.quad(9, 34, 14, 30, 37, 151, 30, 151, edge);
  k.quad(222, 8, 244, 8, 262, 146, 238, 146, frame);
  line(st, 222, 8, 238, 146, edge);
  k.quad(298, 8, W, 8, W, 40, 312, 26, frame);
  if (!k.seen(134, H)) return;
  fillRect(st, 0, 151, W, H - 151, panel);
  k.quad(0, 147, 24, 139, 290, 139, W, 148, dark);
  k.quad(0, 147, W, 148, W, 164, 0, 164, dark);
  line(st, 24, 139, 290, 139, edge);
  k.modeWindow(98, 150, 126);
  k.airspeed(27, 191, 20);
  k.screen(57, 168, 42, 27);
  deckAttitude(st, k.v, 57, 168, 42, 27);
  k.screen(57, 201, 42, 25);
  k.compass(78, 213, 11);
  k.altimeter(129, 191, 20);
  for (int i = 0; i < 2; ++i) {
    k.centre(166 + i * 24, 166, i ? "2" : "1", C_WHITE);
    float power = deckEnginePower(k.s, i);
    k.dial(166 + i * 24, 184, 9, power, power < 0.05f ? C_RED : C_WHITE, 5);          // torque
    k.dial(166 + i * 24, 208, 9, power * 0.75f + (power > 0) * 0.15f, C_YELLOW, 5);  // turbine temperature
  }
  k.centre(178, 221, "TRQ/ITT", dark);
  k.screen(207, 170, 50, 54);
  k.map(208, 171, 48);
  k.climb(27, 221, 5, k.s.vs, 8, C_WHITE);
  fillRect(st, 263, 180, 56, 43, dark);
  k.status(291, 184);
  k.lamps(278, 167);
  fillRect(st, 0, 229, W, 11, dark);
  k.yoke(78, RGB(20, 19, 18));
  deckComputer(st, k.v, 215, 231, k.ink);
}

// Airbus A380: slate-blue panel, four large displays, flight control unit and a sidestick instead of a yoke.
static void drawA380Deck(const DeckKit &k) {
  Strip &st = k.st;
  const Sim &s = k.s;
  const uint16_t frame = k.lit(RGB(88, 103, 115)), panel = RGB(74, 91, 105), dark = RGB(26, 33, 40), edge = k.lit(RGB(143, 160, 171));
  fillRect(st, 0, 0, W, 11, k.lit(RGB(119, 130, 137)));
  k.quad(0, 11, 40, 11, 22, 24, 0, 40, frame);
  k.quad(0, 28, 10, 24, 34, 150, 0, 160, frame);
  line(st, 10, 24, 34, 150, edge);
  k.quad(246, 11, 258, 11, 286, 143, 268, 143, frame);
  line(st, 246, 11, 268, 143, edge);
  if (!k.seen(134, H)) return;
  fillRect(st, 0, 148, W, H - 148, panel);
  k.quad(0, 150, 60, 138, 270, 138, W, 149, dark);
  line(st, 60, 138, 270, 138, edge);
  fillRect(st, 0, 148, W, 17, dark);
  // flight control unit: speed, heading and altitude windows, with the autopilot mode beside them
  fillRect(st, 76, 150, 180, 13, RGB(54, 66, 76));
  char b[32];
  if (k.seen(150, 163)) {
    snprintf(b, sizeof b, "SPD %3d HDG %03d ALT %4d", (int)deckSpeedValue(s),
             deckHeading(s.deckAP ? s.apHdg : shownHeading(s)), (int)(s.deckAP ? s.apAlt * (s.units ? 3.281f : 1) : deckAltitudeValue(s)));
    fillRect(st, 80, 152, 146, 9, RGB(7, 13, 18));
    k.centre(153, 153, b, RGB(255, 196, 92));
    fillRect(st, 230, 152, 22, 9, s.deckAP || s.apOn ? RGB(38, 130, 68) : RGB(7, 13, 18));
    k.centre(241, 153, "AP1", C_WHITE);
    k.centre(287, 153, deckModeName(s), k.ink);
  }
  k.screen(10, 171, 88, 53, dark);
  k.pfd(10, 171, 88, 53);
  k.screen(107, 171, 53, 53, dark);
  k.map(108, 172, 51);
  k.screen(169, 171, 74, 53, dark);
  k.engines(179, 183, 7, 4, 18, C_GREEN);
  if (k.seen(192, 224)) {
    const char *thrust = s.noEngine ? "ENG FAIL" : oneEngine(s) ? "ENG 2 FAIL" : s.phase == P_TAKEOFF ? "TOGA" : "THR";
    snprintf(b, sizeof b, "%s %d%%", thrust, (int)(deckEnginePower(s) * 100));
    k.centre(206, 195, s.noEngine || oneEngine(s) ? thrust : b, s.noEngine || oneEngine(s) ? C_RED : k.ink);
    snprintf(b, sizeof b, "FOB %d%%", (int)(fmaxf(0, s.fuel) * 100));
    k.centre(206, 205, b, s.fuel < 0.15f ? C_YELLOW : C_WHITE);
    snprintf(b, sizeof b, "FLAP %d%%", (int)(s.flaps * 100));
    k.centre(206, 215, b, C_WHITE);
  }
  k.screen(252, 171, 60, 53, dark);
  if (s.deckTaxiCam && s.phase != P_AIR && k.seen(171, 224)) {  // the camera in the tail fin
    deckGroundCamera(st, s, 262, 181);
    k.centre(282, 173, "TAIL CAM", k.ink);
    thickLine(st, 282, 203, 282, 219, 3, C_WHITE);
    thickLine(st, 272, 213, 292, 213, 2, C_WHITE);
  } else if (k.seen(171, 224)) {
    k.centre(282, 174, "WHEEL", C_WHITE);
    for (int i = 0; i < 5; ++i) {
      int x = 258 + i * 10, y = i == 2 ? 186 : i == 1 || i == 3 ? 200 : 193;
      fillRect(st, x, y, 8, 8, k.gearColor());
      fillRect(st, x + 2, y + 2, 4, 4, RGB(7, 13, 18));
    }
    k.centre(282, 214, k.gearName(), C_WHITE);
  }
  fillRect(st, 0, 228, W, 12, RGB(53, 65, 75));
  // sidestick follows your roll and pitch
  int sx = 30 + lroundf(fmaxf(-1, fminf(1, s.bank)) * 6), sy = 226 - lroundf(fmaxf(-1, fminf(1, s.pitch * 2)) * 2);
  fillCircle(st, 30, 239, 8, dark);
  thickLine(st, 30, 239, sx, sy, 6, RGB(17, 21, 25));
  fillRect(st, sx - 1, sy, 2, 2, C_RED);
  deckComputer(st, k.v, 203, 231, k.ink);
}

// Learjet 60: low black panel under a steeply raked windscreen, four square Pro Line tubes.
static void drawLearjetDeck(const DeckKit &k) {
  Strip &st = k.st;
  const Sim &s = k.s;
  const uint16_t frame = k.lit(RGB(47, 47, 52)), panel = RGB(58, 57, 63), dark = RGB(20, 20, 23), edge = k.lit(RGB(128, 124, 136));
  k.quad(0, 0, W, 0, W, 8, 0, 20, frame);
  k.quad(0, 18, 70, 8, 26, 56, 0, 112, frame);
  line(st, 70, 13, 26, 56, edge);
  line(st, 26, 56, 0, 112, edge);
  k.quad(190, 8, 202, 8, 222, 147, 204, 147, frame);
  line(st, 190, 8, 204, 147, edge);
  k.quad(296, 8, W, 6, W, 92, 312, 40, frame);
  if (!k.seen(136, H)) return;
  fillRect(st, 0, 153, W, H - 153, panel);
  k.quad(0, 160, 44, 142, 276, 142, W, 158, dark);
  fillRect(st, 0, 158, W, 8, dark);
  line(st, 44, 142, 276, 142, edge);
  k.modeWindow(104, 150, 126);
  const uint16_t tube = RGB(33, 33, 38);
  k.screen(9, 171, 86, 52, tube);
  k.pfd(9, 171, 86, 52);
  k.screen(104, 171, 52, 52, tube);
  k.map(105, 172, 50);
  k.screen(165, 171, 64, 52, tube);
  if (k.seen(171, 223)) {
    for (int i = 0; i < 2; ++i) {  // fan speed bars
      float power = deckEnginePower(s, i);
      int height = lroundf(38 * power);
      fillRect(st, 171 + i * 13, 175, 8, 38, RGB(36, 43, 48));
      fillRect(st, 171 + i * 13, 213 - height, 8, height, power > 0.95f ? C_YELLOW : C_GREEN);
      if (power < 0.05f) k.centre(175 + i * 13, 190, "X", C_RED);
    }
    k.centre(181, 215, "N1", C_WHITE);
    char b[8];
    snprintf(b, sizeof b, "%d%%", (int)(deckEnginePower(s) * 100));
    k.centre(211, 176, b, k.ink);
    k.centre(211, 188, "FUEL", C_WHITE);
    snprintf(b, sizeof b, "%d%%", (int)(fmaxf(0, s.fuel) * 100));
    k.centre(211, 197, b, s.fuel < 0.15f ? C_YELLOW : C_WHITE);
    snprintf(b, sizeof b, "FL%d", (int)(s.flaps * 40));
    k.centre(211, 210, b, C_WHITE);
  }
  k.screen(238, 171, 48, 52, tube);
  k.compass(262, 197, 23);
  k.climb(304, 182, 11, s.vs, 12, C_WHITE);
  k.centre(304, 197, "VS", C_WHITE);
  k.lamps(289, 209);
  fillRect(st, 0, 228, W, 12, dark);
  k.yoke(52, RGB(12, 12, 14));
  deckComputer(st, k.v, 203, 231, k.ink);
}

// BAe 146: grey-green British panel, round dials throughout and four columns of engine gauges.
static void drawBae146Deck(const DeckKit &k) {
  Strip &st = k.st;
  const uint16_t frame = k.lit(RGB(102, 110, 103)), panel = RGB(92, 101, 96), dark = RGB(30, 34, 33), edge = k.lit(RGB(154, 162, 151));
  fillRect(st, 0, 0, W, 14, frame);
  k.quad(0, 14, 34, 14, 18, 26, 0, 36, frame);
  k.quad(0, 26, 14, 22, 36, 152, 0, 160, frame);
  line(st, 14, 22, 36, 152, edge);
  k.quad(228, 14, 246, 14, 262, 148, 240, 148, frame);
  line(st, 228, 14, 240, 148, edge);
  k.quad(306, 14, W, 14, W, 152, 314, 152, frame);
  if (!k.seen(136, H)) return;
  fillRect(st, 0, 152, W, H - 152, panel);
  k.quad(0, 150, 30, 141, 296, 141, W, 150, dark);
  fillRect(st, 0, 150, W, 14, dark);
  line(st, 30, 141, 296, 141, edge);
  k.modeWindow(92, 151, 126);
  k.airspeed(22, 186, 18);
  k.horizon(62, 184, 16);
  k.altimeter(102, 186, 18);
  k.compass(62, 215, 11);
  k.climb(22, 217, 9, k.s.vs, 10, C_WHITE);
  k.turn(102, 217, 9);
  for (int row = 0; row < 3; ++row)  // fan speed, temperature, fuel flow
    for (int i = 0; i < 4; ++i) {
      float power = deckEnginePower(k.s, i);
      float reading = row == 0 ? power : row == 1 ? power * 0.7f + (power > 0) * 0.2f : power * 0.85f;
      k.dial(136 + i * 18, 175 + row * 19, 7, reading, power < 0.05f ? C_RED : row == 1 ? C_YELLOW : C_WHITE, 5);
    }
  k.screen(207, 171, 50, 52);
  k.map(208, 172, 49);
  fillRect(st, 263, 183, 56, 41, dark);
  k.status(291, 185);
  k.lamps(274, 169);
  fillRect(st, 0, 228, W, 12, dark);
  k.yoke(62, RGB(22, 24, 23));
  deckComputer(st, k.v, 215, 231, k.ink);
}

// DHC-6 Twin Otter on floats: the nose in view, a black six-pack and the power levers hanging from the roof.
static void drawTwinOtterDeck(const DeckKit &k) {
  Strip &st = k.st;
  const Sim &s = k.s;
  const uint16_t frame = k.lit(RGB(168, 164, 150)), panel = RGB(43, 43, 42), dark = RGB(22, 22, 21), edge = k.lit(RGB(204, 199, 181));
  fillRect(st, 0, 0, W, 8, frame);
  k.quad(0, 8, 30, 8, 12, 40, 0, 70, frame);
  k.quad(0, 60, 7, 48, 22, 158, 0, 166, frame);
  k.quad(206, 8, 217, 8, 226, 152, 213, 152, frame);
  line(st, 206, 8, 213, 152, edge);
  k.quad(309, 8, W, 8, W, 158, 315, 158, frame);
  if (k.seen(0, 40)) {  // overhead quadrant: two power levers (black), two propeller levers (blue)
    k.quad(228, 0, 300, 0, 292, 15, 236, 15, RGB(92, 91, 86));
    for (int i = 0; i < 4; ++i) {
      float setting = i < 2 ? deckEnginePower(s, i) : s.phase == P_AIR && s.v > PLANES[SEAPLANE].approach ? 0.7f : 1;
      int x = 243 + i * 14, y = 18 + lroundf(setting * 13);
      thickLine(st, x, 8, x, y, 2, edge);
      fillCircle(st, x, y, 3, i < 2 ? dark : RGB(45, 88, 178));
    }
  }
  if (!k.seen(138, H)) return;
  k.quad(96, 158, 128, 146, 212, 146, 246, 158, k.lit(RGB(230, 226, 210)));  // the long nose ahead of the windscreen
  k.quad(128, 146, 150, 143, 190, 143, 212, 146, k.lit(RGB(230, 226, 210)));
  fillRect(st, 0, 158, W, H - 158, panel);
  k.quad(0, 160, 20, 153, 306, 153, W, 160, dark);
  line(st, 20, 153, 306, 153, RGB(84, 83, 78));
  k.airspeed(21, 180, 15);
  k.horizon(57, 180, 15);
  k.altimeter(93, 180, 15);
  k.turn(21, 211, 11);
  k.compass(57, 211, 13);
  k.climb(93, 211, 11, s.vs, 8, C_WHITE);
  for (int i = 0; i < 2; ++i) {
    float power = deckEnginePower(s, i);
    k.dial(127 + i * 25, 177, 10, power, power < 0.05f ? C_RED : C_WHITE, 5);                  // torque
    k.dial(127 + i * 25, 202, 10, power > 0 ? 0.55f + power * 0.35f : 0.1f, C_GREEN, 5);  // propeller speed
  }
  k.centre(139, 217, "TRQ/NP", edge);
  k.screen(172, 167, 54, 55);
  k.map(173, 168, 52);
  // amphibious gear: blue lamps for water, green for a runway
  bool wheels = s.gear > 0.99f && !s.onWater;
  for (int i = 0; i < 4; ++i)
    fillCircle(st, 244 + i * 18, 169, 4, s.gearWear ? C_RED : wheels ? C_GREEN : s.gear < 0.01f || s.onWater ? RGB(60, 132, 235) : C_YELLOW);
  fillRect(st, 238, 178, 66, 43, dark);
  k.status(271, 181);
  fillRect(st, 0, 226, W, 14, dark);
  k.yoke(57, RGB(12, 12, 12));
  deckComputer(st, k.v, 215, 231, k.ink);
}

// Leonardo AW139: tall windows, a chin window by your feet, portrait displays and a hover page.
static void drawAw139Deck(const DeckKit &k) {
  Strip &st = k.st;
  const Sim &s = k.s;
  const uint16_t frame = k.lit(RGB(50, 54, 58)), panel = RGB(62, 66, 70), dark = RGB(22, 25, 28), edge = k.lit(RGB(126, 131, 134));
  constexpr int left = 62, top = 160;
  if (k.seen(0, 24)) {  // main rotor turning overhead
    float spin = s.clockT * (s.phase == P_AIR ? 23 : 9);
    for (int i = 0; i < 5; ++i) {
      float a = spin + i * 2 * (float)M_PI / 5;
      if (cosf(a) > 0) line(st, CX, -3, CX + sinf(a) * 300, 4 + cosf(a) * 14, RGB(70, 76, 82));
    }
    fillRect(st, 0, 0, W, 5, frame);
  }
  k.quad(0, 5, 14, 5, 5, 40, 0, 60, frame);
  k.quad(196, 5, 204, 5, 210, 156, 200, 156, frame);
  line(st, 196, 5, 200, 156, edge);
  // door sill and the frame round the chin window
  thickLine(st, 0, 152, left, 170, 7, frame);
  line(st, 0, 148, left, 166, edge);
  thickLine(st, 2, 152, 8, H, 6, frame);
  if (!k.seen(148, H)) return;
  fillRect(st, left, top, W - left, H - top, panel);
  k.quad(left - 6, 166, 84, 153, 300, 153, W, 164, dark);
  fillRect(st, left, 163, W - left, 4, dark);
  line(st, 84, 153, 300, 153, edge);
  k.lamps(80, 155);
  k.modeWindow(118, 155, 126);
  if (k.seen(155, 167)) {
    char fuel[12];
    snprintf(fuel, sizeof fuel, "FUEL %d%%", (int)(fmaxf(0, s.fuel) * 100));
    fillRect(st, 252, 155, 58, 12, RGB(7, 13, 18));
    k.centre(281, 158, fuel, s.fuel < 0.15f ? C_YELLOW : C_WHITE);
  }
  k.screen(70, 173, 80, 51, dark);
  k.pfd(70, 173, 80, 51);
  k.screen(158, 173, 52, 51, dark);
  k.map(159, 174, 49);
  k.screen(218, 173, 44, 51, dark);
  if (k.seen(173, 224)) {  // engine torques and rotor speed
    const float torque[] = {deckEnginePower(s, 0), deckEnginePower(s, 1), s.noEngine ? 0.4f : 0.82f};
    const char *const names[] = {"1", "2", "R"};
    for (int i = 0; i < 3; ++i) {
      int height = lroundf(34 * torque[i]);
      fillRect(st, 223 + i * 13, 177, 8, 34, RGB(36, 43, 48));
      fillRect(st, 223 + i * 13, 211 - height, 8, height, torque[i] < 0.05f ? C_RED : torque[i] > 0.9f ? C_YELLOW : C_GREEN);
      k.centre(227 + i * 13, 214, names[i], C_WHITE);
    }
  }
  k.screen(270, 173, 44, 51, dark);
  if (k.seen(173, 224)) {
    if (s.deckTaxiCam) {  // belly camera: the ground straight below
      float fx = sinf(s.yaw), fy = cosf(s.yaw), scale = fmaxf(8, s.h * 0.8f) / 20;
      for (int y = 173; y < 215; y += 3) {
        if (y + 3 <= st.y0 || y >= st.y0 + STRIP) continue;
        for (int x = 270; x < 314; x += 3) {
          float ahead = (194 - y) * scale, across = (x - 292) * scale;
          float wx = s.x + ahead * fx + across * fy, wy = s.y + ahead * fy - across * fx;
          uint16_t c = pavedAt(s, wx, wy) ? RGB(88, 91, 92) : lakeAt(s, wx, wy) >= 0 ? RGB(38, 92, 138) : RGB(54, 92, 52);
          for (int i = 0; i <= FINAL_PAD && missionIs(s, M_HELIPADS); ++i)
            if (hypotf(CIRCUIT_PADS[i].x - wx, CIRCUIT_PADS[i].y - wy) < 13) c = C_YELLOW;
          fillRect(st, x, y, x + 3 > 314 ? 314 - x : 3, 3, c);
        }
      }
      line(st, 287, 194, 297, 194, C_WHITE);
      line(st, 292, 189, 292, 199, C_WHITE);
      fillRect(st, 270, 215, 44, 9, dark);
    } else {  // hover page: drift vector and vertical speed
      line(st, 276, 192, 308, 192, RGB(70, 80, 84));
      line(st, 292, 176, 292, 208, RGB(70, 80, 84));
      float drift = fmaxf(-14, fminf(14, s.wind * 2)), speed = fminf(14, s.v * 1.2f);
      thickLine(st, 292, 192, 292 + drift, 192 - speed, 2, C_GREEN);
      fillCircle(st, 292 + drift, 192 - speed, 2, C_GREEN);
      int rate = lroundf(fmaxf(-16, fminf(16, s.vs * 3)));
      fillRect(st, 311, rate > 0 ? 192 - rate : 192, 3, abs(rate) + 1, C_YELLOW);
    }
    char b[12];
    if (s.phase == P_AIR && s.hoverT > 0 && s.h > 1) snprintf(b, sizeof b, s.hoverT > 2.5f ? "LANDING" : "HOVER");
    else snprintf(b, sizeof b, "%+.1fMS", s.vs);
    k.centre(292, 216, b, s.hoverT > 2.5f ? C_YELLOW : k.ink);
  }
  fillRect(st, left, 228, W - left, 12, dark);
  int tilt = lroundf(fmaxf(-1, fminf(1, s.bank * 2)) * 6);  // cyclic stick
  thickLine(st, 78, 244, 78 + tilt, 226, 6, RGB(12, 14, 16));
  fillRect(st, 77 + tilt, 225, 2, 2, C_RED);
  deckComputer(st, k.v, 215, 231, k.ink);
}

// Schleicher ASK 21: one-piece canopy, a small panel between your knees, yaw string and airbrake lever.
static void drawAsk21Deck(const DeckKit &k) {
  Strip &st = k.st;
  const Sim &s = k.s;
  const uint16_t shell = k.lit(RGB(222, 221, 212)), panel = RGB(36, 38, 40), dark = RGB(20, 21, 22), edge = k.lit(RGB(96, 99, 101));
  // yaw string taped to the canopy: it streams towards the raised side as you roll and trembles in the airflow
  float stream = fmaxf(-9, fminf(9, -s.bank * 9)) + sinf(s.clockT * 11) * 0.8f;
  line(st, CX, 132, CX + stream * 0.4f, 120, RGB(214, 48, 42));
  line(st, CX + stream * 0.4f, 120, CX + stream, 108, RGB(214, 48, 42));
  if (!k.seen(140, H)) return;
  // canopy rails, curving down towards the nose
  k.quad(0, 176, 58, 226, 58, H, 0, H, shell);
  k.quad(W, 176, 262, 226, 262, H, W, H, shell);
  thickLine(st, 0, 173, 60, 224, 4, dark);
  thickLine(st, W, 173, 260, 224, 4, dark);
  // compass on top of the panel hood
  fillCircle(st, CX, 157, 9, dark);
  if (k.seen(148, 167)) {
    char b[5];
    snprintf(b, sizeof b, "%03d", deckHeading(shownHeading(s)));
    fillRect(st, CX - 10, 153, 20, 9, C_BLACK);
    k.centre(CX, 154, b, C_WHITE);
  }
  k.quad(86, 178, 108, 164, 212, 164, 234, 178, dark);
  k.quad(86, 178, 234, 178, 222, H, 98, H, panel);
  line(st, 108, 164, 212, 164, edge);
  k.airspeed(114, 190, 18);
  float lift = thermalLift(s, s.x, s.y);
  k.climb(160, 190, 18, lift, 6, lift > 0.3f ? C_GREEN : C_WHITE);
  k.altimeter(206, 190, 18);
  if (k.seen(196, 240)) {
    char b[24];
    snprintf(b, sizeof b, "%+.1f", lift);
    k.centre(160, 199, b, lift > 0.3f ? C_GREEN : C_WHITE);
    k.centre(160, 214, lift > 1 ? "CIRCLE HERE" : lift > 0.3f ? "WEAK LIFT" : s.airbrakes ? "AIRBRAKES" : "SINK",
             lift > 0.3f ? C_GREEN : s.airbrakes ? C_YELLOW : RGB(170, 176, 178));
  }
  fillCircle(st, 108, 220, 4, C_YELLOW);  // tow release
  deckComputer(st, k.v, 160, 229, k.ink);
  // blue airbrake lever on the left wall: back when the brakes are open
  int lever = s.airbrakes ? 226 : 206;
  thickLine(st, 24, 200, 24, 232, 2, RGB(90, 92, 94));
  fillCircle(st, 24, lever, 5, RGB(40, 92, 196));
  if (s.mapMode != 2) {  // moving map on an arm
    thickLine(st, 250, 226, 262, 236, 4, dark);
    k.screen(252, 170, 52, 52, dark);
    k.map(252, 170, 52);
  }
}

// First row that the instrument panel covers from edge to edge; the scene behind it isn't drawn.
static int deckPanelTop(uint8_t plane) {
  constexpr uint8_t top[PLANE_COUNT] = {DECK787_PANEL_TOP, 164, 150, 166, 152, 160, H, H};
  return top[plane];
}

static void drawFlightDeck(Strip &st, const View &v) {
  const Sim &s = *v.sim;
  if (s.plane == TWINJET) { draw787FlightDeck(st, v); drawFailureLight(st, s); return; }
  constexpr uint16_t inks[PLANE_COUNT] = {0, RGB(255, 205, 106), RGB(112, 236, 160), RGB(198, 172, 255), RGB(255, 205, 106),
                                          RGB(140, 226, 236), RGB(112, 255, 151), RGB(160, 240, 180)};
  DeckKit k{st, v, s, inks[s.plane]};
  // wiper pivots, base and blade length
  constexpr int16_t wipers[PLANE_COUNT][4] = {{}, {74, 208, 138, 88}, {78, 226, 137, 96}, {84, 178, 141, 78}, {76, 210, 140, 90},
                                              {66, 186, 152, 92}, {70, 250, 152, 104}, {0, 0, 0, 0}};
  if (!v.hood && st.y0 < 150) {
    const int16_t *w = wipers[s.plane];
    deckRain(st, v, w[0], w[1], w[2], w[3]);
  }
  switch (s.plane) {
    case TURBOPROP: drawSaabDeck(k); break;
    case WIDEBODY: drawA380Deck(k); break;
    case BUSINESS_JET: drawLearjetDeck(k); break;
    case CARGO_JET: drawBae146Deck(k); break;
    case SEAPLANE: drawTwinOtterDeck(k); break;
    case HELICOPTER: drawAw139Deck(k); break;
    default: drawAsk21Deck(k); break;
  }
  deckGoAroundCue(st, s);
  drawFailureLight(st, s);
  if (s.plane != GLIDER) deckDimPanel(st, s, s.plane == HELICOPTER ? 62 : 0, s.plane == HELICOPTER ? 167 : deckPanelTop(s.plane));
}
