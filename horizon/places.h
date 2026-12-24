// Real places: hand-laid coastlines, airports, districts and landmarks for the maps named after real cities.
// Everything is in metres from the home runway's south threshold (x east, y north); runways still run north-south
// and distances are squeezed so a city fits the same 25 km square as the other maps.

static inline bool isPlace(Location l) { return l >= LOC_SYDNEY && l < LOC_COUNT; }

// A strip of water: for each position t along one axis, water lies between lo(t) and hi(t) on the other axis.
// Sixteen samples 2048 m apart, the end values carry on for ever. axis 0: t = x, water where lo < y < hi;
// axis 1: t = y, water where lo < x < hi. lo above hi means no water there.
struct Band { uint8_t axis; int16_t origin; int16_t lo[16], hi[16]; };
constexpr int16_t OPEN = 30000;

enum LandmarkKind : uint8_t { LM_TOWER, LM_ARCH_BRIDGE, LM_OPERA, LM_NEEDLE, LM_MBS, LM_WHEEL, LM_TWIN, LM_PYRAMID,
                              LM_SUSPENSION, LM_BAY_BRIDGE, LM_CAUSEWAY };
struct Landmark { LandmarkKind kind; int16_t x, y, a, b, c; };
struct District { int16_t x, y, r, h; };  // built-up area: centre, radius, how tall its ordinary buildings get
struct PlacePeak { int16_t x, y, h, r; };
struct PlaceLake { int16_t x, y, r; };
struct Place {
  const char *airports[MAX_AIRPORTS];
  int16_t apX[MAX_AIRPORTS], apY[MAX_AIRPORTS];  // the island field (ISLAND_AP) follows the bay
  int16_t bayX, bayY;
  uint8_t nbands, nlandmarks, ndistricts, npeaks, nlakes;
  const Band *bands;
  const Landmark *landmarks;
  const District *districts;
  const PlacePeak *peaks;
  const PlaceLake *lakes;
  const int16_t (*river)[2];  // 14 points, or null
};

// ---- Sydney: Kingsford Smith, Botany Bay to the south, the harbour and its bridge 9 km north, the Pacific to the east
static constexpr Band SYDNEY_BANDS[] = {
    {1, -12000,  // the Pacific; it opens into Botany Bay
     {6500, 6800, 6600, 4300, 4500, 7200, 8200, 8600, 8400, 8800, 8200, 7600, 8600, 9200, 9600, 10000},
     {OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN}},
    {0, -14000,  // Parramatta River widening into the harbour
     {9100, 9100, 8950, 8800, 8600, 8500, 8600, 8750, 8700, 8300, 8900, 9500, 9500, 9500, 9500, 9500},
     {8800, 8800, 9050, 9000, 8900, 9000, 9300, 9450, 9400, 9900, 10900, 11200, 11200, 11200, 11200, 11200}},
};
static constexpr Landmark SYDNEY_MARKS[] = {
    {LM_ARCH_BRIDGE, 1500, 9072, 330, 0, 0}, {LM_OPERA, 2050, 8608, 0, 0, 0},  {LM_NEEDLE, 1350, 7750, 0, 0, 309},
    {LM_TOWER, 1250, 8250, 40, 40, 230},     {LM_TOWER, 1500, 8300, 36, 44, 200}, {LM_TOWER, 1650, 8100, 44, 36, 240},
    {LM_TOWER, 1300, 7950, 38, 38, 180},     {LM_TOWER, 1550, 7900, 40, 46, 216}, {LM_TOWER, 1700, 7700, 36, 36, 160},
    {LM_TOWER, 1200, 7600, 42, 36, 190},     {LM_TOWER, 1450, 9750, 36, 36, 150}, {LM_TOWER, 1650, 9900, 32, 40, 120},
};
static constexpr District SYDNEY_DISTRICTS[] = {{1450, 7900, 900, 60}, {1500, 9900, 600, 40}, {-9500, 8100, 600, 50},
                                                {7000, 6000, 500, 25}, {-3000, 5000, 700, 22}};
static constexpr PlacePeak SYDNEY_PEAKS[] = {{-19500, 2000, 500, 3000}, {-20500, 7500, 650, 3300},
                                             {-19800, 13000, 600, 3200}, {-20500, 18500, 550, 3000}};

// ---- Singapore: Changi at the island's east end, the strait to the south, Johor across the water to the north
static constexpr Band SINGAPORE_BANDS[] = {
    {0, -26000,  // Singapore Strait
     {-OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN},
     {-3000, -4200, -5200, -5600, -5800, -6000, -6000, -6100, -5900, -5200, -4300, -3300, -2400, -1700, -1500, -1500}},
    {1, -10000,  // the sea east of Changi
     {1500, 1500, 1500, 1500, 1500, 1500, 1700, 1600, 2500, 4500, 5500, 6000, 6500, 7000, 7000, 7000},
     {OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN, OPEN}},
    {0, -26000,  // Johor Strait
     {-3200, -1500, 1500, 3800, 5200, 6000, 6400, 6300, 5900, 5400, 5000, 4600, 4300, 4000, 3800, 3800},
     {-1000, 0, 2600, 4700, 6000, 6700, 7000, 7000, 6700, 6400, 6200, 6200, 6300, 6500, 7000, 7000}},
};
static constexpr Landmark SINGAPORE_MARKS[] = {
    {LM_MBS, -8400, -5150, 0, 0, 0},         {LM_WHEEL, -7950, -4950, 0, 0, 165},   {LM_CAUSEWAY, -13000, 6682, 360, 0, 0},
    {LM_TOWER, -9350, -5350, 40, 40, 280},   {LM_TOWER, -9550, -5450, 44, 36, 254}, {LM_TOWER, -9700, -5250, 36, 36, 235},
    {LM_TOWER, -9450, -5100, 40, 44, 226},   {LM_TOWER, -9800, -5500, 36, 40, 200}, {LM_TOWER, -9200, -5550, 34, 34, 245},
    {LM_TOWER, -9650, -4950, 40, 36, 180},   {LM_TOWER, -13100, 7700, 36, 36, 160}, {LM_TOWER, -12850, 7900, 34, 40, 130},
};
static constexpr District SINGAPORE_DISTRICTS[] = {{-9500, -5200, 900, 70}, {-10500, -3800, 700, 50}, {-13000, 8000, 700, 45},
                                                   {-3500, 800, 700, 40},   {-19500, -4000, 700, 35}, {-15000, 5000, 600, 40}};

// ---- Kuala Lumpur: KLIA to the south, the city on the Klang, the Titiwangsa range east, the Strait of Malacca west
static constexpr Band KL_BANDS[] = {
    {1, -14000,
     {-OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN},
     {-11000, -11500, -12200, -12500, -12000, -12300, -13000, -13200, -12800, -12500, -12900, -13500, -13800, -13500, -13000, -13000}},
};
static constexpr Landmark KL_MARKS[] = {
    {LM_TWIN, 1200, 9600, 0, 0, 452},      {LM_NEEDLE, 500, 9350, 1, 0, 421},    {LM_TOWER, 400, 8700, 46, 46, 520},
    {LM_TOWER, 1900, 9000, 44, 44, 380},   {LM_TOWER, 1500, 9400, 40, 40, 280},  {LM_TOWER, 900, 9700, 36, 36, 210},
    {LM_TOWER, 1000, 9950, 38, 38, 190},   {LM_TOWER, 1600, 9850, 36, 40, 230},  {LM_TOWER, 650, 9650, 36, 36, 170},
};
static constexpr District KL_DISTRICTS[] = {{1200, 9500, 1000, 70}, {3600, 5200, 500, 35}, {-2500, 10500, 800, 40},
                                            {-7500, 9500, 700, 35}, {-11500, 8700, 500, 25}};
static constexpr PlacePeak KL_PEAKS[] = {{11000, -3000, 900, 2800},  {12500, 2500, 1200, 3000},  {11500, 8000, 1400, 3000},
                                         {12800, 13500, 1500, 3200}, {11500, 19000, 1100, 3000}, {13000, 24000, 900, 3000},
                                         {1800, 14800, 220, 600}};
static constexpr PlaceLake KL_LAKES[] = {{2600, 5200, 420}};
static constexpr int16_t KL_RIVER[14][2] = {{-13200, 8200}, {-10500, 8400}, {-8000, 8300}, {-6000, 8600}, {-4000, 8900},
                                            {-2000, 9000},  {0, 8950},      {1000, 9150},  {2000, 9000},  {3500, 9400},
                                            {5000, 10200},  {6500, 11000},  {8000, 11600}, {9300, 12200}};

// ---- San Francisco: SFO on the bay shore, the city at the tip of the peninsula, the Golden Gate beyond
static constexpr Band SF_BANDS[] = {
    {1, -12000,  // the Pacific
     {-OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN, -OPEN},
     {-7300, -7500, -7200, -7400, -7800, -8000, -8200, -8000, -7800, -7600, -7400, -7300, -7000, -8500, -9500, -10000}},
    {1, -12000,  // the bay
     {4200, 3800, 3000, 2200, 1500, 1150, 1100, 1250, 1700, 1500, 1300, 1000, -500, 0, 1500, 3700},
     {3800, 5200, 6300, 7000, 7400, 7600, 7600, 7500, 7200, 6600, 6000, 5600, 5800, 6500, 6000, 3300}},
    {0, -12000,  // the Golden Gate strait
     {12300, 12300, 12300, 12350, 12400, 12300, 11900, 11500, 12000, 13100, 13100, 13100, 13100, 13100, 13100, 13100},
     {13700, 13700, 13700, 13650, 13600, 13900, 14500, 14800, 14500, 12800, 12800, 12800, 12800, 12800, 12800, 12800}},
};
static constexpr Landmark SF_MARKS[] = {
    {LM_SUSPENSION, -4500, 13000, 640, 0, 227}, {LM_BAY_BRIDGE, 3340, 10300, 2330, 0, 160}, {LM_PYRAMID, 0, 10700, 52, 0, 260},
    {LM_TOWER, 350, 10350, 50, 50, 326},        {LM_TOWER, 150, 10500, 40, 40, 237},        {LM_TOWER, 500, 10550, 40, 36, 210},
    {LM_TOWER, 250, 10750, 38, 38, 190},        {LM_TOWER, -150, 10450, 40, 40, 180},       {LM_TOWER, 450, 10150, 36, 44, 200},
    {LM_TOWER, 0, 10250, 40, 38, 170},          {LM_TOWER, 6300, 10900, 36, 36, 120},       {LM_TOWER, 6450, 11100, 34, 34, 100},
};
static constexpr District SF_DISTRICTS[] = {{200, 10400, 900, 60}, {-1500, 8800, 800, 25},  {-5500, 9800, 900, 18},
                                            {6500, 11000, 800, 45}, {3200, -14000, 700, 40}, {1500, -8500, 600, 25}};
static constexpr PlacePeak SF_PEAKS[] = {{-2600, 4800, 400, 1500},   {-3200, 9200, 280, 900},   {-6000, 18000, 780, 2800},
                                         {-3900, -1500, 550, 2000},  {-3000, -11000, 650, 2200}, {10800, 4000, 450, 2400},
                                         {11000, 9500, 520, 2400},   {10500, 15000, 500, 2500},  {15500, 11000, 1170, 3500}};

#define COUNT_OF(a) (uint8_t)(sizeof(a) / sizeof(a)[0])
static constexpr Place PLACES[] = {
    {{"KINGSFORD SMITH", "RICHMOND", "BANKSTOWN", "BADGERYS CREEK", "BOTANY BAY", "NEWCASTLE"},
     {0, -2500, -9500, -14500, 0, 4500}, {0, 16500, 2500, 9500, 0, 23000}, 2000, -5000,
     COUNT_OF(SYDNEY_BANDS), COUNT_OF(SYDNEY_MARKS), COUNT_OF(SYDNEY_DISTRICTS), COUNT_OF(SYDNEY_PEAKS), 0,
     SYDNEY_BANDS, SYDNEY_MARKS, SYDNEY_DISTRICTS, SYDNEY_PEAKS, nullptr, nullptr},
    {{"CHANGI", "SENAI", "TENGAH", "SELETAR", "BATAM", "SEMBAWANG"},
     {0, -13500, -19000, -7500, 0, -13000}, {0, 13000, -1500, 2200, 0, 2900}, -2000, -10500,
     COUNT_OF(SINGAPORE_BANDS), COUNT_OF(SINGAPORE_MARKS), COUNT_OF(SINGAPORE_DISTRICTS), 0, 0,
     SINGAPORE_BANDS, SINGAPORE_MARKS, SINGAPORE_DISTRICTS, nullptr, nullptr, nullptr},
    {{"KLIA", "SUBANG", "MALACCA", "KUANTAN", "PANGKOR", "IPOH"},
     {0, -4000, 5000, 19500, 0, -3500}, {0, 12500, -12000, 7000, 0, 23500}, -16800, 14500,
     COUNT_OF(KL_BANDS), COUNT_OF(KL_MARKS), COUNT_OF(KL_DISTRICTS), COUNT_OF(KL_PEAKS), COUNT_OF(KL_LAKES),
     KL_BANDS, KL_MARKS, KL_DISTRICTS, KL_PEAKS, KL_LAKES, KL_RIVER},
    {{"SAN FRANCISCO INTL", "OAKLAND", "SAN JOSE", "HALF MOON BAY", "ALAMEDA", "NAPA COUNTY"},
     {0, 7800, 5000, -6300, 0, 3500}, {0, 10500, -15500, -6500, 0, 23000}, 4300, 3200,
     COUNT_OF(SF_BANDS), COUNT_OF(SF_MARKS), COUNT_OF(SF_DISTRICTS), COUNT_OF(SF_PEAKS), 0,
     SF_BANDS, SF_MARKS, SF_DISTRICTS, SF_PEAKS, nullptr, nullptr},
};
#undef COUNT_OF
static_assert(sizeof PLACES / sizeof PLACES[0] == LOC_COUNT - LOC_SYDNEY, "Each real place needs its data");

static inline const Place *placeAt(Location l) { return isPlace(l) ? &PLACES[l - LOC_SYDNEY] : nullptr; }
static inline const Place *placeOf(const Sim &s) { return placeAt(s.location); }
static inline const char *airportNameAt(Location l, int ap) {
  const Place *place = placeAt(l);
  return place ? place->airports[ap] : AIRPORT_LAYOUTS[ap].name;
}
static inline const char *airportName(const Sim &s, int ap) { return airportNameAt(s.location, ap); }

// How far (metres) a point lies inside the band's water; negative on land.
static inline int32_t bandDepth(const Band &b, int32_t x, int32_t y) {
  int32_t t = (b.axis ? y : x) - b.origin, u = b.axis ? x : y;
  if (t < 0) t = 0;
  else if (t > 15 * 2048 - 1) t = 15 * 2048 - 1;
  const int i = t >> 11, f = t & 2047;
  const int32_t lo = b.lo[i] + (((b.lo[i + 1] - b.lo[i]) * f) >> 11), hi = b.hi[i] + (((b.hi[i + 1] - b.hi[i]) * f) >> 11);
  const int32_t a = u - lo, c = hi - u;
  return a < c ? a : c;
}
// The same for a whole place, in metres from its home threshold.
static inline int32_t placeDepth(const Place &place, int32_t x, int32_t y) {
  int32_t depth = bandDepth(place.bands[0], x, y);
  for (int k = 1; k < place.nbands; k++) {
    const int32_t d = bandDepth(place.bands[k], x, y);
    if (d > depth) depth = d;
  }
  return depth;
}
// Sea, harbour or strait of a real place at a world position (or within margin metres of one)?
static inline bool placeWater(const Sim &s, float x, float y, float margin = 0) {
  const Place *place = placeOf(s);
  return place && placeDepth(*place, (int32_t)(x - s.placeX), (int32_t)(y - s.placeY)) > -(int32_t)margin;
}
// Inside a built-up district: returns how tall ordinary buildings get there, 0 outside.
static inline int placeDistrict(const Sim &s, float x, float y) {
  const Place *place = placeOf(s);
  if (!place) return 0;
  for (int k = 0; k < place->ndistricts; k++) {
    const District &d = place->districts[k];
    const float dx = x - s.placeX - d.x, dy = y - s.placeY - d.y;
    if (dx * dx + dy * dy < (float)d.r * d.r) return d.h;
  }
  return 0;
}
// Ground already taken by a landmark: ordinary buildings keep off it.
static inline bool placeBuilt(const Sim &s, float x, float y) {
  const Place *place = placeOf(s);
  if (!place) return false;
  for (int k = 0; k < place->nlandmarks; k++) {
    const Landmark &m = place->landmarks[k];
    const float reach = m.kind == LM_TOWER || m.kind == LM_NEEDLE || m.kind == LM_PYRAMID ? 60 : 230;
    if (fabsf(x - s.placeX - m.x) < reach && fabsf(y - s.placeY - m.y) < reach) return true;
  }
  return false;
}

// Draws one landmark at world position (x, y). box: axis-aligned box (x0, x1, y0, y1, z0, z1, west, east,
// north/south, top colours); quad and tri: flat polygons from world corners; ex, ey, ez: the eye.
template <class Box, class Quad, class Tri, class Beacon>
static void drawLandmark(const Landmark &m, float x, float y, float ex, float ey, float ez, Box &&box, Quad &&quad, Tri &&tri,
                         Beacon &&beacon) {
  const uint16_t GLASS = RGB(124, 159, 182), GLASS_S = RGB(69, 99, 128), GLASS_NS = RGB(96, 128, 153), ROOF = RGB(151, 167, 179);
  const uint16_t STEEL = RGB(96, 104, 112), STEEL_S = RGB(66, 72, 80), DECK = RGB(120, 120, 122), STONE = RGB(196, 186, 160);
  const uint16_t WHITE = RGB(238, 238, 230), WHITE_S = RGB(176, 182, 188);
  auto plain = [&](float x0, float x1, float y0, float y1, float z0, float z1, uint16_t lit, uint16_t shade) {
    box(x0, x1, y0, y1, z0, z1, lit, shade, mix565(lit, shade, 128), lit);
  };
  switch (m.kind) {
    case LM_TOWER: {
      const float w = m.a * 0.5f, d = m.b * 0.5f, h = m.c;
      const int style = (m.x + m.y) / 50 & 3;
      if (style == 0) box(x - w, x + w, y - d, y + d, 0, h, GLASS, GLASS_S, GLASS_NS, ROOF);
      else if (style == 1) box(x - w, x + w, y - d, y + d, 0, h, RGB(196, 190, 178), RGB(138, 134, 128), RGB(166, 160, 150), RGB(120, 118, 114));
      else if (style == 2) box(x - w, x + w, y - d, y + d, 0, h, RGB(84, 112, 138), RGB(44, 62, 84), RGB(62, 86, 110), RGB(110, 124, 136));
      else box(x - w, x + w, y - d, y + d, 0, h, RGB(214, 218, 220), RGB(150, 158, 166), RGB(182, 188, 194), RGB(132, 138, 142));
      if (h > 300) plain(x - w * 0.3f, x + w * 0.3f, y - d * 0.3f, y + d * 0.3f, h, h + h * 0.18f, WHITE, WHITE_S);
      beacon(x, y, h + (h > 300 ? h * 0.18f : 2));
      break;
    }
    case LM_NEEDLE: {
      const float h = m.c, pod = m.a ? 16 : 13, shaft = m.a ? 7 : 4;
      const uint16_t body = m.a ? RGB(206, 204, 196) : RGB(150, 150, 150), bodyS = m.a ? RGB(150, 150, 146) : RGB(104, 104, 106);
      const uint16_t ring = m.a ? RGB(190, 150, 160) : RGB(204, 170, 82), ringS = m.a ? RGB(140, 106, 118) : RGB(150, 120, 50);
      plain(x - shaft, x + shaft, y - shaft, y + shaft, 0, h * 0.76f, body, bodyS);
      plain(x - pod, x + pod, y - pod, y + pod, h * 0.76f, h * 0.86f, ring, ringS);
      plain(x - 2, x + 2, y - 2, y + 2, h * 0.86f, h, WHITE, WHITE_S);
      beacon(x, y, h);
      break;
    }
    case LM_ARCH_BRIDGE: {  // runs north-south; m.a = half the arch span
      const float a = m.a, top = 134, foot = 12;
      plain(x - 24, x + 24, y - a - 170, y + a + 170, 49, 53, DECK, STEEL_S);
      for (int end : {-1, 1}) plain(x - 30, x + 30, y + end * a - 14, y + end * a + 14, 0, 89, STONE, RGB(140, 132, 112));
      constexpr int N = 6;
      for (int k = 0; k < N; k++) {
        const float t0 = -1 + 2.0f * k / N, t1 = -1 + 2.0f * (k + 1) / N;
        const float y0 = y + t0 * a, y1 = y + t1 * a, z0 = top - (top - foot) * t0 * t0, z1 = top - (top - foot) * t1 * t1;
        if (ez > (z0 + z1) * 0.5f) quad(x - 22, y0, z0, x + 22, y0, z0, x + 22, y1, z1, x - 22, y1, z1, STEEL);
        const float side = ex > x ? x + 22 : x - 22;
        quad(side, y0, z0, side, y1, z1, side, y1, z1 - 9, side, y0, z0 - 9, STEEL_S);
      }
      beacon(x, y, top + 3);
      break;
    }
    case LM_OPERA: {  // podium pointing north into the harbour, two rows of white shells
      plain(x - 48, x + 48, y - 92, y + 92, 0, 8, RGB(190, 170, 140), RGB(140, 124, 100));
      static constexpr float SHELL[3][4] = {{-60, 30, 12, 34}, {-12, 44, 15, 50}, {46, 58, 19, 67}};  // y, length, half width, height
      for (int n = 0; n < 3; n++) {
        const float *sh = SHELL[ey > y ? n : 2 - n];
        for (int hall : {-1, 1}) {
          const float cx = x + hall * 23, y0 = y + sh[0], w = sh[2];
          const float px = cx, py = y0 + sh[1] * 0.25f, pz = 8 + sh[3];  // the peak leans north
          const float bx = cx, by = y0 - sh[1];
          if (ex < cx) {
            tri(cx + w, y0, 8, px, py, pz, bx, by, 8, WHITE_S);
            tri(cx - w, y0, 8, px, py, pz, bx, by, 8, WHITE);
          } else {
            tri(cx - w, y0, 8, px, py, pz, bx, by, 8, WHITE_S);
            tri(cx + w, y0, 8, px, py, pz, bx, by, 8, WHITE);
          }
          if (ey > y0) tri(cx - w, y0, 8, cx + w, y0, 8, px, py, pz, RGB(70, 84, 100));  // glass mouth
        }
      }
      break;
    }
    case LM_MBS: {  // three towers in a north-south line under one long roof deck
      for (int k = 0; k < 3; k++) {
        const float cy = y + ((ey > y ? k : 2 - k) - 1) * 112;
        box(x - 15, x + 15, cy - 44, cy + 44, 0, 191, GLASS, GLASS_S, GLASS_NS, ROOF);
      }
      box(x - 21, x + 21, y - 172, y + 205, 191, 200, WHITE, WHITE_S, WHITE_S, RGB(96, 160, 132));
      beacon(x, y + 205, 202);
      break;
    }
    case LM_WHEEL: {  // observation wheel in a north-south plane
      const float h = m.c, r = h * 0.455f, cz = h - r;
      quad(x - 3, y - r * 0.5f, 0, x + 3, y - r * 0.5f, 0, x + 3, y, cz, x - 3, y, cz, WHITE_S);
      quad(x - 3, y + r * 0.5f, 0, x + 3, y + r * 0.5f, 0, x + 3, y, cz, x - 3, y, cz, WHITE_S);
      constexpr int N = 10;
      for (int k = 0; k < N; k++) {
        const float a0 = k * 6.2832f / N, a1 = (k + 1) * 6.2832f / N;
        const float y0 = y + cosf(a0) * r, z0 = cz + sinf(a0) * r, y1 = y + cosf(a1) * r, z1 = cz + sinf(a1) * r;
        const float in = 1 - 7 / r;
        quad(x, y0, z0, x, y1, z1, x, y + (y1 - y) * in, cz + (z1 - cz) * in, x, y + (y0 - y) * in, cz + (z0 - cz) * in, WHITE);
        quad(x - 5, y0, z0, x + 5, y0, z0, x + 5, y1, z1, x - 5, y1, z1, WHITE_S);
      }
      beacon(x, y, h);
      break;
    }
    case LM_TWIN: {  // twin tapering towers joined by a skybridge
      const uint16_t lit = RGB(176, 190, 200), shade = RGB(112, 128, 142);
      const float h = m.c;
      plain(x - 20, x + 20, y - 3, y + 3, h * 0.375f, h * 0.395f, lit, shade);
      for (int side : {ex > x ? -1 : 1, ex > x ? 1 : -1}) {
        const float cx = x + side * 29;
        plain(cx - 23, cx + 23, y - 23, y + 23, 0, h * 0.66f, lit, shade);
        plain(cx - 17, cx + 17, y - 17, y + 17, h * 0.66f, h * 0.80f, lit, shade);
        plain(cx - 10, cx + 10, y - 10, y + 10, h * 0.80f, h * 0.88f, lit, shade);
        plain(cx - 2.5f, cx + 2.5f, y - 2.5f, y + 2.5f, h * 0.88f, h, WHITE, WHITE_S);
        beacon(cx, y, h);
      }
      break;
    }
    case LM_PYRAMID: {  // slender four-sided spire
      const float w = m.a * 0.5f, h = m.c;
      // a face shows when the eye is on its outer side: normal (+-h, 0, w) or (0, +-h, w)
      if ((x - w - ex) * h + ez * w > 0) tri(x - w, y - w, 0, x - w, y + w, 0, x, y, h, WHITE);
      if ((ex - x - w) * h + ez * w > 0) tri(x + w, y - w, 0, x + w, y + w, 0, x, y, h, WHITE_S);
      if ((y - w - ey) * h + ez * w > 0) tri(x - w, y - w, 0, x + w, y - w, 0, x, y, h, RGB(206, 208, 204));
      if ((ey - y - w) * h + ez * w > 0) tri(x - w, y + w, 0, x + w, y + w, 0, x, y, h, RGB(206, 208, 204));
      beacon(x, y, h);
      break;
    }
    case LM_SUSPENSION: {  // runs north-south; m.a = half the main span, m.c = tower height
      const uint16_t red = RGB(204, 78, 46), redS = RGB(150, 52, 34);
      const float a = m.a, h = m.c, deck = 67, reach = a + 340;
      plain(x - 14, x + 14, y - reach, y + reach, deck - 6, deck, red, redS);
      for (int end : {ey > y ? -1 : 1, ey > y ? 1 : -1}) {
        const float ty = y + end * a;
        for (int leg : {-1, 1}) plain(x + leg * 13 - 4, x + leg * 13 + 4, ty - 6, ty + 6, 0, h, red, redS);
        plain(x - 13, x + 13, ty - 5, ty + 5, h - 14, h - 4, red, redS);
        plain(x - 13, x + 13, ty - 5, ty + 5, deck + (h - deck) * 0.45f, deck + (h - deck) * 0.45f + 8, red, redS);
        beacon(x, ty, h);
      }
      const float side = ex > x ? x + 14 : x - 14;
      constexpr int N = 6;
      for (int k = 0; k < N; k++) {  // main cable
        const float t0 = -1 + 2.0f * k / N, t1 = -1 + 2.0f * (k + 1) / N;
        const float z0 = deck + 6 + (h - deck - 6) * t0 * t0, z1 = deck + 6 + (h - deck - 6) * t1 * t1;
        quad(side, y + t0 * a, z0, side, y + t1 * a, z1, side, y + t1 * a, z1 - 4, side, y + t0 * a, z0 - 4, red);
      }
      for (int end : {-1, 1})  // side spans down to the anchorages
        quad(side, y + end * a, h, side, y + end * reach, deck + 3, side, y + end * reach, deck - 1, side, y + end * a, h - 4, red);
      break;
    }
    case LM_BAY_BRIDGE: {  // runs east-west; m.a = half its length, m.c = tower height; towers on the western half
      const float a = m.a, h = m.c, deck = 60;
      plain(x - a, x + a, y - 13, y + 13, deck - 6, deck, RGB(168, 170, 172), RGB(110, 114, 120));
      const float span = a * 0.28f, first = x - a + span * 0.6f;
      for (int k = 0; k < 4; k++) {
        const float tx = first + (ex > x ? k : 3 - k) * span;
        plain(tx - 5, tx + 5, y - 14, y + 14, 0, h, RGB(200, 202, 204), RGB(132, 138, 146));
        beacon(tx, y, h);
      }
      for (int k = 0; k < 3; k++)
        for (int n = 0; n < 4; n++) {
          const float t0 = -1 + n * 0.5f, t1 = t0 + 0.5f, mid = first + (k + 0.5f) * span;
          const float z0 = deck + 5 + (h - deck - 5) * t0 * t0, z1 = deck + 5 + (h - deck - 5) * t1 * t1;
          quad(mid + t0 * span * 0.5f, y, z0, mid + t1 * span * 0.5f, y, z1, mid + t1 * span * 0.5f, y, z1 - 4,
               mid + t0 * span * 0.5f, y, z0 - 4, RGB(150, 154, 160));
        }
      break;
    }
    case LM_CAUSEWAY:
      plain(x - 13, x + 13, y - m.a, y + m.a, 0, 5, DECK, STEEL_S);
      break;
  }
}
