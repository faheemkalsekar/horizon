// Two-way radio and long haul flights: climb to a real cruising level, cross the sea, land in another country.

// ---------------- radio ----------------
// A conversation is a list of lines split by '|'. '<' starts a controller's line, '>' the pilot's. $ marks filled-in words:
// $C callsign  $F this airport  $D destination  $T aircraft  $G stand  $I information letter  $Q squawk  $R runway
// $H holding point  $W wind  $L cruising level  $N pressure  $S departure  $A arrival  $P present level
static constexpr const char *CALL_DELIVERY =
    ">$F DELIVERY, $C, STAND $G, $T, REQUESTING CLEARANCE TO $D, INFORMATION $I."
    "|<$C, $F DELIVERY, CLEARED TO $D VIA THE $S SEVEN DEPARTURE, FLIGHT PLANNED ROUTE. CLIMB VIA SID TO 5,000 FEET, SQUAWK $Q."
    "|>CLEARED TO $D VIA $S SEVEN DEPARTURE, FLIGHT PLANNED ROUTE, CLIMB VIA SID TO 5,000, SQUAWK $Q, $C."
    "|<$C, READBACK CORRECT, CONTACT GROUND ON 121.7 WHEN READY FOR PUSHBACK.";
static constexpr const char *CALL_PUSH =
    ">$F GROUND, $C, STAND $G, REQUEST PUSH AND START."
    "|<$C, $F GROUND, PUSHBACK APPROVED, FACE $K."
    "|>PUSHBACK APPROVED, FACE $K, $C.";
static constexpr const char *CALL_TAXI =
    ">$F GROUND, $C, READY TO TAXI."
    "|<$C, TAXI TO HOLDING POINT $H 1, RUNWAY $R, VIA TAXIWAYS CHARLIE AND $H."
    "|>TAXI HOLDING POINT $H 1, RUNWAY $R, VIA CHARLIE AND $H, $C.";
static constexpr const char *CALL_TOWER_OUT =
    "<$C, CONTACT $F TOWER ON 120.5."
    "|>120.5, $C."
    "|>$F TOWER, $C, APPROACHING $H 1, READY.";
static constexpr const char *CALL_HOLD =
    "<$C, $F TOWER, HOLD SHORT RUNWAY $R, TRAFFIC ON THE RUNWAY."
    "|>HOLDING SHORT RUNWAY $R, $C.";
static constexpr const char *CALL_LINE_UP =
    "<$C, $F TOWER, RUNWAY $R, LINE UP AND WAIT."
    "|>LINE UP AND WAIT, RUNWAY $R, $C.";
static constexpr const char *CALL_TAKEOFF =
    "<$C, $W, RUNWAY $R, CLEARED FOR TAKEOFF."
    "|>CLEARED FOR TAKEOFF, RUNWAY $R, $C.";
static constexpr const char *CALL_AIRBORNE =
    "<$C, CONTACT $F DEPARTURES ON 123.0."
    "|>123.0, $C, GOOD DAY.";
static constexpr const char *CALL_CLIMB =
    ">$F DEPARTURES, $C, PASSING $P, CLIMBING TO 5,000."
    "|<$C, $F DEPARTURES, IDENTIFIED. CLIMB TO $L, NO SPEED RESTRICTION."
    "|>CLIMB TO $L, NO SPEED RESTRICTION, $C.";
static constexpr const char *CALL_CENTRE =
    "<$C, CONTACT $F CENTRE ON 125.3."
    "|>125.3, $C."
    "|>$F CENTRE, $C, PASSING $P, CLIMBING $L."
    "|<$C, $F CENTRE, IDENTIFIED, TRACK DIRECT TO $D.";
static constexpr const char *CALL_LEVEL =
    ">$F CENTRE, $C, MAINTAINING $L."
    "|<$C, ROGER, REPORT OCEANIC BOUNDARY.";
static constexpr const char *CALL_CHOP =
    "<$C, RIDE REPORTS OF MODERATE CHOP AHEAD AT YOUR LEVEL FOR ABOUT 50 MILES."
    "|>ROGER, SEATBELT SIGN ON, $C.";
static constexpr const char *CALL_OCEAN =
    ">$C, OCEANIC BOUNDARY, MAINTAINING $L, ESTIMATING $D IN $E MINUTES."
    "|<$C, $D CENTRE, POSITION COPIED. NO REPORTED TRAFFIC.";
static constexpr const char *CALL_DESCENT =
    "<$C, $D CENTRE, WHEN READY DESCEND VIA THE $A SEVEN ARRIVAL TO 9,000 FEET."
    "|>DESCEND VIA $A SEVEN ARRIVAL TO 9,000, $C."
    "|<$C, CONTACT $D APPROACH ON 124.7."
    "|>124.7, $C.";
static constexpr const char *CALL_APPROACH =
    ">$F APPROACH, $C, PASSING $P DESCENDING TO 9,000, INFORMATION $I."
    "|<$C, $F APPROACH, IDENTIFIED. CLEARED ILS RUNWAY $R APPROACH VIA THE $A SEVEN ARRIVAL. DESCEND TO 4,000 FEET, QNH $N."
    "|>CLEARED ILS RUNWAY $R VIA $A SEVEN, DESCEND TO 4,000, QNH $N, $C.";
static constexpr const char *CALL_TOWER_IN =
    "<$C, 10 MILES FROM TOUCHDOWN, CONTACT $F TOWER ON 120.5."
    "|>120.5, $C."
    "|>$F TOWER, $C, ESTABLISHED ILS RUNWAY $R.";
static constexpr const char *CALL_FINAL = ">$F TOWER, $C, ON FINAL RUNWAY $R.";
static constexpr const char *CALL_CONTINUE =
    "<$C, $F TOWER, CONTINUE APPROACH, ONE AHEAD TO LAND."
    "|>CONTINUE APPROACH, $C.";
static constexpr const char *CALL_LAND =
    "<$C, $W, RUNWAY $R, CLEARED TO LAND."
    "|>CLEARED TO LAND, RUNWAY $R, $C.";
static constexpr const char *CALL_VACATE =
    "<$C, VACATE AT THE NEXT TAXIWAY, CONTACT GROUND ON 121.7 WHEN VACATED."
    "|>NEXT TAXIWAY, GROUND ON 121.7, $C."
    "|>$F GROUND, $C, VACATED RUNWAY $R."
    "|<$C, $F GROUND, TAXI TO BAY $G VIA TAXIWAY CHARLIE."
    "|>TAXI BAY $G VIA CHARLIE, $C.";

enum TalkStage : uint8_t { TALK_NONE, TALK_GATE, TALK_TAXI, TALK_TOWER, TALK_LINE_UP, TALK_TAKEOFF, TALK_AIRBORNE, TALK_CLIMB,
                           TALK_CENTRE, TALK_LEVEL, TALK_OCEAN, TALK_DESCENT, TALK_APPROACH, TALK_TOWER_IN, TALK_LANDED };

// Long haul countries, one per landscape.
struct HaulLand { const char *city, *departure, *arrival; };
static constexpr HaulLand HAUL_LANDS[LOC_COUNT] = {
    {"MELBOURNE", "DEENA", "BOREE"},  {"PERTH", "OTLED", "JULIM"},        {"QUEENSTOWN", "ANPOV", "SUNGU"},
    {"AUCKLAND", "LENGU", "BASIV"},   {"NADI", "VUNDA", "NAVUA"},         {"HONG KONG", "AROSO", "LAVAX"},
    {"SYDNEY", "KAMPI", "RIVET"},     {"SINGAPORE", "VMR", "LAVAX"},      {"KUALA LUMPUR", "PIBOS", "GUPTA"},
    {"SAN FRANCISCO", "OFFSH", "PIRAT"}};

static inline uint32_t hash2(int32_t a, int32_t b, uint32_t seed);
static int destAirport(const Sim &s);
static inline const char *airportName(const Sim &s, int ap);
static inline bool isPlace(Location l);
static void legDest(const Sim &s, float &tx, float &ty, int &dir);
static void worldInit(Sim &s);
static void flashMsg(Sim &s, const char *m, bool good);

static Location haulLocation(const Sim &s, int ap) { return ap ? s.awayLand : s.homeLand; }
// Everyday flights in fixed-wing powered aircraft hold proper conversations; missions keep their own short calls.
static bool radioTalks(const Sim &s) {
  return (s.mode == ROUTE || s.mode == FREEPLAY) && s.plane != HELICOPTER && s.plane != GLIDER;
}
static const char *phonetic(int n) {
  static constexpr const char *WORDS[] = {"ALPHA", "BRAVO", "CHARLIE", "DELTA", "ECHO", "FOXTROT", "GOLF", "HOTEL"};
  return WORDS[n & 7];
}
static void altitudeWords(float metres, char *out, size_t size) {
  int feet = (int)(metres * 3.281f);
  if (feet > 10000) snprintf(out, size, "FLIGHT LEVEL %d", (feet + 500) / 1000 * 10);
  else snprintf(out, size, "%d,%d00 FEET", feet / 1000, feet % 1000 / 100);
}
static float haulFinal(uint8_t plane);
// The airline is the one whose tail you're flying: the livery's colour, or the aircraft's own on CLASSIC.
static const char *airlineCallsign(const Sim &s) {
  int r, g, b;
  unpack565(s.livery ? LIVERIES[s.livery].tail : PLANES[s.plane].tail, r, g, b);
  const int hi = r > g ? (r > b ? r : b) : (g > b ? g : b), lo = r < g ? (r < b ? r : b) : (g < b ? g : b);
  if (hi < 90 || hi - lo < 40) return "NEW ZEALAND";  // black tail
  float hue = hi == r ? 60.0f * (g - b) / (hi - lo) : hi == g ? 120 + 60.0f * (b - r) / (hi - lo) : 240 + 60.0f * (r - g) / (hi - lo);
  if (hue < 0) hue += 360;
  static const struct { float upTo; const char *name; } BY_HUE[] = {
      {10, "QANTAS"},   {40, "JETSTAR"},  {62, "SINGAPORE"}, {100, "TOPEND"},    {150, "SHAMROCK"},
      {182, "PACIFIC"}, {212, "AIRCALIN"}, {245, "REX"},     {300, "VELOCITY"}, {335, "BONZA"}, {361, "QANTAS"}};  // red is Qantas
  for (const auto &a : BY_HUE)
    if (hue < a.upTo) return a.name;
  return "QANTAS";
}
// Turning back: how far out the return circuit turns round, to come down from 3,000 ft on a normal approach.
static float turnPoint(const Sim &s) { return haulFinal(s.plane) + 3500; }
static float haulToGo(const Sim &s) {  // metres to the destination threshold, along the approach
  float tx, ty;
  int dir;
  legDest(s, tx, ty, dir);
  const float straight = (ty - s.y) * dir;
  return s.turnBack == 1 ? 2 * turnPoint(s) - fminf(straight, turnPoint(s)) : straight;  // out to the turn, and back
}

static void radioWord(const Sim &s, char code, char *out, size_t size) {
  auto airport = [&](int ap) {  // "METRO INTL" is called "METRO" on the radio
    const char *name = s.longHaul ? HAUL_LANDS[haulLocation(s, ap)].city : airportName(s, ap < 0 ? 0 : ap);
    int length = (int)strcspn(name, " ");
    if (!s.longHaul && isPlace(s.location)) {  // real fields keep their name: "SAN FRANCISCO", "HALF MOON"
      length = (int)strlen(name);
      for (const char *tail : {" INTL", " COUNTY", " SMITH", " CREEK", " BAY"}) {
        const int cut = length - (int)strlen(tail);
        if (cut > 0 && !strcmp(name + cut, tail)) length = cut;
      }
    }
    snprintf(out, size, "%.*s", length, name);
  };
  const bool arriving = s.talk >= TALK_DESCENT;
  switch (code) {
    case 'C': snprintf(out, size, "%s %d", airlineCallsign(s), 401 + (int)(s.seed % 90)); break;
    case 'F': airport(s.talkAirport); break;
    case 'D': airport(destAirport(s)); break;
    case 'T': snprintf(out, size, "%s", PLANES[s.plane].name); break;
    case 'G': snprintf(out, size, "%d", FREE_GATE(s.talkAirport) + 1); break;
    case 'I': snprintf(out, size, "%s", phonetic(s.seed / 7 + s.talkAirport)); break;
    case 'Q': snprintf(out, size, "%d%d%d%d", 2 + (int)(s.seed % 4), (int)(s.seed / 5 % 8), (int)(s.seed / 41 % 8), (int)(s.seed / 331 % 8)); break;
    case 'R': snprintf(out, size, "%s", s.talkNorth ? "36" : "18"); break;
    case 'K': snprintf(out, size, "%s", s.wpy[0] > s.y ? "NORTH" : "SOUTH"); break;
    case 'H': snprintf(out, size, "%s", s.talkNorth ? "BRAVO" : "ALPHA"); break;
    case 'W':
      if (fabsf(s.wind) < 1) snprintf(out, size, "WIND CALM");
      else snprintf(out, size, "WIND %d DEGREES AT %d KNOTS", s.wind > 0 ? 270 : 90, (int)lroundf(fabsf(s.wind) * 1.944f));
      break;
    case 'L': altitudeWords(s.haulCruise, out, size); break;
    case 'P': altitudeWords(s.h, out, size); break;
    case 'N': snprintf(out, size, "%d", wxLayer(s.weather) ? 1004 + (int)(s.seed % 6) : 1014 + (int)(s.seed % 9)); break;
    case 'S': snprintf(out, size, "%s", HAUL_LANDS[haulLocation(s, s.talkAirport)].departure); break;
    case 'A': snprintf(out, size, "%s", HAUL_LANDS[haulLocation(s, arriving ? destAirport(s) : s.talkAirport)].arrival); break;
    case 'V': airport(s.divert); break;
    case 'E': snprintf(out, size, "%d", (int)fmaxf(1, lroundf(haulToGo(s) / (PLANES[s.plane].cruise * 1.6f) / 60))); break;
    default: out[0] = 0;
  }
}

// Conversations queue up; nothing is dropped or talked over.
static void radioSay(Sim &s, const char *script) {
  if (s.talkCount < (int)(sizeof s.talkQueue / sizeof s.talkQueue[0])) s.talkQueue[s.talkCount++] = script;
}
static void radioClear(Sim &s) {
  s.talkCount = 0;
  s.talkLeft = 0;
  s.talkText[0] = 0;
}
// Is the controller still to answer? The last line is always the pilot's readback, so you can act during it.
static bool radioPending(const Sim &s) {
  for (int i = 0; i < s.talkCount; i++)
    if (strchr(s.talkQueue[i], '<')) return true;
  return s.talkLeft > 0 && !s.talkPilot;
}
static void radioStep(Sim &s, float dt) {
  if (s.talkLeft > 0 && (s.talkLeft -= dt) > 0) return;
  s.talkText[0] = 0;
  if (!s.talkCount) return;
  const char *in = s.talkQueue[0];
  s.talkPilot = *in++ == '>';
  size_t used = 0;
  for (; *in && *in != '|'; in++) {
    if (*in == '$' && in[1]) {
      char word[40];
      radioWord(s, *++in, word, sizeof word);
      for (const char *w = word; *w && used + 1 < sizeof s.talkText; w++) s.talkText[used++] = *w;
    } else if (used + 1 < sizeof s.talkText) s.talkText[used++] = *in;
  }
  s.talkText[used] = 0;
  s.talkLeft = 1.4f + used * 0.04f;  // about the time it takes to read
  s.sound |= 1u << SND_RADIO;
  if (*in == '|') s.talkQueue[0] = in + 1;
  else {
    --s.talkCount;
    for (int i = 0; i < s.talkCount; i++) s.talkQueue[i] = s.talkQueue[i + 1];
  }
}
static void radioVacated(Sim &s) {
  if (!radioTalks(s)) { atcSay(s, "GROUND: TAXI TO GATE %d", FREE_GATE(s.ap) + 1); return; }
  s.talk = TALK_LANDED;
  s.talkAirport = s.ap;
  radioSay(s, CALL_VACATE);
}

// The call on screen, wrapped in a box: green for the controller, blue for you.
static void drawRadio(Strip &st, const Sim &s, int y) {
  constexpr int PER_LINE = 50;
  const char *line[4];
  int length[4], lines = 0, widest = 0;
  for (const char *p = s.talkText; *p && lines < 4;) {
    int n = strlen(p);
    if (n > PER_LINE) {
      n = PER_LINE;
      while (n > 1 && p[n] != ' ') n--;
    }
    line[lines] = p;
    length[lines++] = n;
    if (n > widest) widest = n;
    p += n;
    while (*p == ' ') p++;
  }
  const int w = widest * 6 + 9, h = lines * 10 + 3, x = (W - w) / 2;
  if (!lines || st.y0 >= y + h || st.y0 + STRIP <= y) return;
  fillRect(st, x, y, w, h, s.talkPilot ? RGB(10, 24, 48) : RGB(0, 32, 14));
  for (int i = 0; i < lines; i++) {
    char row[PER_LINE + 1];
    snprintf(row, sizeof row, "%.*s", length[i], line[i]);
    text(st, x + 5, y + 3 + i * 10, row, 1, s.talkPilot ? RGB(190, 220, 255) : RGB(130, 255, 165));
  }
}

// ---------------- the crossing ----------------
constexpr float COAST = 6000, HAUL_GLIDE = 0.0524f, HAUL_DESCENT = 0.23f, HAUL_CLIMB = 0.21f;
static inline float airspeedGain(float h) { return 1 + h / 9000; }  // thin air: the same indicated speed covers more ground

// Length of the straight-in final approach: about 70 seconds' flying.
static float haulFinal(uint8_t plane) { return fmaxf(3500, PLANES[plane].approach * 70); }

// Cruising level in hundreds of feet. Turboprops stay lower.
static float haulLevel(uint8_t plane) {
  static constexpr int LEVEL[PLANE_COUNT] = {310, 230, 320, 310, 290, 90, 0, 0};
  return LEVEL[plane] * 30.48f;
}
// How far apart the two airports must be for about ten or eleven minutes in the air.
static float haulDistance(uint8_t plane) {
  const float top = haulLevel(plane), v = PLANES[plane].cruise, mean = airspeedGain(top / 2);
  float climb = top / HAUL_CLIMB, descent = top / HAUL_DESCENT;
  float cruiseTime = (v < 60 ? 255 : 410) - (climb + descent) / (v * mean) - haulFinal(plane) / PLANES[plane].approach;
  return climb + descent + fmaxf(30, cruiseTime) * v * airspeedGain(top) + haulFinal(plane);
}

// The coastline wanders up to a kilometre either way. Coordinates in 1/64 m.
static int32_t coastOffset(int32_t x) {
  auto layer = [&](int shift, int size, uint32_t seed) {
    int32_t i = x >> shift, f = (x >> (shift - 8)) & 255;
    int32_t a = (int32_t)(hash2(i, 5, seed) % (2 * size)) - size, b = (int32_t)(hash2(i + 1, 5, seed) % (2 * size)) - size;
    return a + (b - a) * f / 256;
  };
  return layer(17, 750 * 64, 811) + layer(14, 110 * 64, 812);
}
static bool overSea(const Sim &s, float x, float y) {
  if (!s.longHaul) return false;
  float edge = coastOffset((int32_t)(x * 64)) / 64.0f;
  return y > COAST + edge && y < s.airports[1].y - COAST + edge;
}

// Smooth noise 0..255 for cloud seen from above; corners are kept while neighbouring pixels share a cell.
struct CloudNoise {
  int32_t cellX = INT32_MIN, cellY = INT32_MIN;
  int32_t corner[4];
  int at(int32_t x, int32_t y, int shift, uint32_t seed) {
    int32_t i = x >> shift, j = y >> shift;
    if (i != cellX || j != cellY) {
      cellX = i; cellY = j;
      for (int k = 0; k < 4; k++) corner[k] = hash2(i + (k & 1), j + (k >> 1), seed) & 255;
    }
    int32_t fx = (x >> (shift - 8)) & 255, fy = (y >> (shift - 8)) & 255;
    fx = fx * fx * (768 - 2 * fx) >> 16;
    fy = fy * fy * (768 - 2 * fy) >> 16;
    int32_t a = corner[0] * 256 + (corner[1] - corner[0]) * fx, b = corner[2] * 256 + (corner[3] - corner[2]) * fx;
    return (a * 256 + (b - a) * fy) >> 16;
  }
};

// Scenery is only built for the country you're over. It changes in mid-ocean, with no coast in sight.
static void haulWorld(Sim &s, uint8_t side) {
  s.landSide = side;
  s.location = side ? s.awayLand : s.homeLand;
  s.weather = side ? s.awayWeather : s.homeWeather;  // each country has its own weather
  s.wind = side ? s.awayWind : s.homeWind;
  refreshWeatherCells(s);
  uint32_t kept = s.rng;
  s.rng = s.seed ^ (side ? 0x51AB37u : 0x1C6E5u);
  worldInit(s);
  s.rng = kept;
}

// Weather for the far country, and the chop over the sea. Called once per trip.
static void haulWeather(Sim &s) {
  uint32_t r = s.seed * 2654435761u + 77;
  s.homeWeather = s.weather;
  s.homeWind = s.wind;
  static const uint8_t BAG[] = {WX_CLEAR, WX_CLEAR, WX_CLOUDY, WX_CLOUDY, WX_RAIN, WX_WINDY, WX_WINDY, WX_OVERCAST, WX_STORM};
  s.awayWeather = s.wxChoice ? s.weather : BAG[r % sizeof BAG];
  r = r * 1103515245u + 12345;
  const float side = (r >> 8 & 1) ? 1 : -1;
  s.awayWind = s.awayWeather == WX_WINDY ? side * (5 + (r >> 9) % 5) : s.awayWeather == WX_RAIN || s.awayWeather == WX_STORM ? side * (2 + (r >> 9) % 4) : 0;
  r = r * 1103515245u + 12345;
  const float span = s.airports[1].y;
  s.chop = (r >> 4) % 5 == 0 ? 0 : 0.5f + ((r >> 8) % 100) / 120.0f;  // most crossings have some
  s.chopStart = span * (0.3f + ((r >> 16) % 100) / 500.0f);
  s.chopEnd = s.chopStart + 7000 + ((r >> 20) % 8000);
  s.chopCalled = false;
}
static float haulChop(const Sim &s) {  // turbulence strength here
  if (!s.longHaul || !s.chop || s.h < 4000) return 0;
  const float y = s.leg ? s.airports[1].y - s.y : s.y, edge = 2500;
  if (y < s.chopStart - edge || y > s.chopEnd + edge) return 0;
  const float in = fminf(1, fminf(y - s.chopStart + edge, s.chopEnd + edge - y) / edge);
  return s.chop * in;
}

// Height the flight plan wants here, and how steeply it is falling.
static float haulProfile(const Sim &s, float toGo, float &slope) {
  slope = toGo > haulFinal(s.plane) ? HAUL_DESCENT : HAUL_GLIDE;
  float height = toGo > haulFinal(s.plane) ? haulFinal(s.plane) * HAUL_GLIDE + (toGo - haulFinal(s.plane)) * HAUL_DESCENT : fmaxf(0, toGo * HAUL_GLIDE);
  if (height > s.haulCleared) { height = s.haulCleared; slope = 0; }
  return height;
}

// Autopilot for the crossing: steers to the runway's extended centreline and flies the cleared levels.
static void haulSteer(const Sim &s, float &bank, float &pitch) {
  float tx, ty, slope;
  int dir;
  legDest(s, tx, ty, dir);
  float toGo = (ty - s.y) * dir, height = haulProfile(s, toGo, slope);
  float heading = wrapPi((dir > 0 ? 0 : (float)M_PI) + atan2f((tx - s.x) * dir, fmaxf(900, fminf(9000, toGo * 0.3f))));
  if (s.turnBack == 1) heading = wrapPi((dir > 0 ? (float)M_PI : 0) + atan2f((s.x - tx - 1500 * dir) * dir, 3000));  // out, offset for the turn
  bank = fmaxf(-0.4f, fminf(0.4f, wrapPi(heading - s.yaw) * 1.5f));
  pitch = fmaxf(-0.27f, fminf(HAUL_CLIMB, -slope + atan2f(height - s.h, 600)));
  if (s.emerg || s.noEngine)  // short of power: never climb faster than the speed allows
    pitch = fminf(pitch, fmaxf(-0.15f, (s.v - PLANES[s.plane].approach * 1.08f) * 0.02f));
}

// Calls and clearances along the way, for every flight that uses the radio.
static void radioFlight(Sim &s) {
  float tx_, ty_;
  int dir_;
  const bool quiet = !s.talkCount && s.talkLeft <= 0;
  if (s.talk == TALK_TAKEOFF && s.h > 120) {
    s.talk = TALK_AIRBORNE;
    radioSay(s, CALL_AIRBORNE);
  }
  if (!s.longHaul) return;
  const float toGo = haulToGo(s);
  if (s.turnBack == 1 && (legDest(s, tx_, ty_, dir_), (ty_ - s.y) * dir_ > turnPoint(s))) s.turnBack = 2;  // far enough out: turn round
  if (s.landSide != destAirport(s) && toGo < s.airports[1].y * 0.5f) haulWorld(s, destAirport(s));
  if (quiet && s.talk >= TALK_CLIMB && s.talk < TALK_DESCENT && toGo < haulFinal(s.plane) + (s.haulCruise - 300) / HAUL_DESCENT) {
    s.talk = TALK_DESCENT;
    radioSay(s, CALL_DESCENT);
  } else if (s.talk == TALK_AIRBORNE && quiet && s.h > 350) {
    s.talk = TALK_CLIMB;
    s.haulCleared = s.haulCruise;
    radioSay(s, CALL_CLIMB);
  } else if (s.talk == TALK_CLIMB && quiet && s.h > s.haulCruise * 0.5f) {
    s.talk = TALK_CENTRE;
    radioSay(s, CALL_CENTRE);
  } else if (s.talk == TALK_CENTRE && quiet && s.h > s.haulCruise - 120) {
    s.talk = TALK_LEVEL;
    radioSay(s, CALL_LEVEL);
  } else if (s.talk == TALK_LEVEL && quiet) {
    s.talk = TALK_OCEAN;
    radioSay(s, CALL_OCEAN);
  } else if (s.chop && !s.chopCalled && quiet && s.talk >= TALK_CENTRE && s.h > 4000 &&
             (s.leg ? s.airports[1].y - s.y : s.y) > s.chopStart - 15000) {
    s.chopCalled = true;
    radioSay(s, CALL_CHOP);
  } else if (s.talk == TALK_DESCENT && quiet && (s.h < 4300 || toGo < 30000)) {
    s.talk = TALK_APPROACH;
    s.talkAirport = destAirport(s);
    s.talkNorth = destAirport(s) == 1;
    radioSay(s, CALL_APPROACH);
  } else if (s.talk == TALK_APPROACH && s.turnBack != 1 && toGo < 18520) {
    s.talk = TALK_TOWER_IN;
    radioSay(s, CALL_TOWER_IN);
  }
}
