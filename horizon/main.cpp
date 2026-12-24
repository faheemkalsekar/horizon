// Artificial horizon + tilt-controlled flight sim: ESP32-C3 SuperMini + MPU6050 + 2.0" ST7789 (240x320)
// Pins: TFT SCL=5 SDA=6 RST=7 DC=8 CS=9 BL=10, MPU6050 SDA=20 SCL=21.
// BOOT button (GPIO9): open the sim menus, tap = next option, hold = select (a bar fills). In flight, tap changes
// the camera, double-tap locks the orbit, and hold pauses. BOOT shares GPIO9 with the open-drain TFT CS.
// (only ever pulled low) and the button is sampled between frames.
// Level = orientation at power-up calibration. Serial 'z' re-levels; r/p/s flip/swap axes.

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <sys/time.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"
#include "soc/spi_periph.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_heap_caps.h"
#include "esp_random.h"
#include <LittleFS.h>
#include "render.h"
#include "sound.h"

#define TFT_SCK  5
#define TFT_MOSI 6
#define TFT_RST  7
#define TFT_DC   8
#define TFT_CS   9   // also the BOOT button
#define TFT_BL   10
#define MPU_SDA  20
#define MPU_SCL  21
#define SPI_HZ   40000000  // 80 MHz needs the IOMUX pins (SCK=6, MOSI=7); 5/6 go via the GPIO matrix

Preferences prefs;

// ---------------- ST7789 via ESP-IDF esp_lcd (SPI DMA) ----------------
static esp_lcd_panel_io_handle_t lcdIo;
static esp_lcd_panel_handle_t panel;
static uint16_t *sbuf[2];

static void lcdInit() {
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  spi_bus_config_t bc = {};
  bc.mosi_io_num = TFT_MOSI;
  bc.miso_io_num = -1;
  bc.sclk_io_num = TFT_SCK;
  bc.quadwp_io_num = -1;
  bc.quadhd_io_num = -1;
  bc.data4_io_num = bc.data5_io_num = bc.data6_io_num = bc.data7_io_num = -1;
  bc.max_transfer_sz = W * STRIP * 2;
  ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bc, SPI_DMA_CH_AUTO));

  esp_lcd_panel_io_spi_config_t io = {};
  io.cs_gpio_num = TFT_CS;
  io.dc_gpio_num = TFT_DC;
  io.spi_mode = 0;
  io.pclk_hz = SPI_HZ;
  io.trans_queue_depth = 4;
  io.lcd_cmd_bits = 8;
  io.lcd_param_bits = 8;
  ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &io, &lcdIo));
  // CS doubles as the BOOT button: make it open-drain with pull-up so the SPI peripheral only ever
  // pulls it low (pressing BOOT can't short a driven-high pin) and we can read the button on it.
  gpio_set_direction((gpio_num_t)TFT_CS, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_pull_mode((gpio_num_t)TFT_CS, GPIO_PULLUP_ONLY);
  // gpio_set_direction routes the pin back to plain GPIO; hand it back to the SPI CS0 signal.
  esp_rom_gpio_connect_out_signal(TFT_CS, spi_periph_signal[SPI2_HOST].spics_out[0], false, false);

  esp_lcd_panel_dev_config_t pc = {};
  pc.reset_gpio_num = TFT_RST;
  pc.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
  pc.bits_per_pixel = 16;
  ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(lcdIo, &pc, &panel));

  for (auto &b : sbuf) b = (uint16_t *)heap_caps_malloc(W * STRIP * 2, MALLOC_CAP_DMA);

  ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
  ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
  esp_lcd_panel_invert_color(panel, true);
  esp_lcd_panel_swap_xy(panel, true);       // landscape
  esp_lcd_panel_mirror(panel, true, false);  // MADCTL MX|MV, same as Adafruit rotation 1
  esp_lcd_panel_disp_on_off(panel, true);
}

// Draw a full frame strip by strip. draw_bitmap's address commands wait for the previous strip's
// DMA to finish, so strip k+1 renders while strip k is still being sent.
static bool buttonDown = false;
template <class Fn> static void pushFrame(Fn draw) {
  for (int y0 = 0, k = 0; y0 < H; y0 += STRIP, k++) {
    Strip s{sbuf[k & 1], y0};
    uint32_t t0 = micros();
    draw(s);
    extern uint32_t tDraw; tDraw += micros() - t0;
    esp_lcd_panel_draw_bitmap(panel, 0, y0, W, y0 + STRIP, s.buf);
  }
  esp_lcd_panel_io_tx_param(lcdIo, 0x00, nullptr, 0);  // NOP: waits for the last strip to finish
  delayMicroseconds(5);  // let the pull-up bring idle CS high
  buttonDown = gpio_get_level((gpio_num_t)TFT_CS) == 0;
}

static void message(const char *l1, const char *l2) {
  pushFrame([&](Strip &s) { drawMessage(s, l1, l2); });
}

// ---------------- IMU ----------------
uint8_t mpuAddr = 0;
float gbx = 0, gby = 0, gbz = 0;  // gyro bias (deg/s)
float roll = 0, pitch = 0;        // fused attitude (deg)
// Mounting: rows are body axes (forward, right, up) expressed in sensor axes.
// Captured from gravity when you set level, so the MPU can sit in any orientation.
float M[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
bool flipRoll = false, flipPitch = false, swapAxes = false;
uint32_t lastUs = 0;

static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool mpuRead(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddr, (uint8_t)14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) v[i] = (Wire.read() << 8) | Wire.read();
  ax = v[0] / 16384.0f; ay = v[1] / 16384.0f; az = v[2] / 16384.0f;  // +-2 g
  gx = v[4] / 65.5f;    gy = v[5] / 65.5f;    gz = v[6] / 65.5f;     // +-500 dps
  return true;
}

static void toBody(float &x, float &y, float &z) {
  float a = M[0][0] * x + M[0][1] * y + M[0][2] * z;
  float b = M[1][0] * x + M[1][1] * y + M[1][2] * z;
  float c = M[2][0] * x + M[2][1] * y + M[2][2] * z;
  x = a; y = b; z = c;
}

static bool findMpu() {
  for (uint8_t a : {0x68, 0x69}) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { mpuAddr = a; return true; }
  }
  return false;
}

static void accelAngles(float ax, float ay, float az, float &r, float &p) {
  r = atan2f(ay, az) * RAD_TO_DEG;
  p = atan2f(ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;  // nose up = positive
}

static void updateCameraOrbit(float yawRate, float dt);

uint32_t tImu = 0, tDraw = 0;
static void updateImu() {
  float ax, ay, az, gx, gy, gz;
  uint32_t t0 = micros();
  bool ok = mpuRead(ax, ay, az, gx, gy, gz);
  tImu += micros() - t0;
  if (!ok) return;
  gx -= gbx; gy -= gby; gz -= gbz;
  toBody(ax, ay, az); toBody(gx, gy, gz);
  uint32_t now = micros();
  float dt = (now - lastUs) * 1e-6f;
  lastUs = now;
  if (dt > 0.1f) dt = 0.1f;
  float ar, ap;
  accelAngles(ax, ay, az, ar, ap);
  // Trust the accelerometer less while it reads far from 1 g (manoeuvring).
  float g = sqrtf(ax * ax + ay * ay + az * az);
  float k = fabsf(g - 1.0f) < 0.15f ? 0.02f : 0.002f;
  float rr = roll + gx * dt;
  float pp = pitch - gy * dt;  // matches accelAngles' nose-up-positive pitch
  float d = ar - rr;  // keep roll continuous across +-180
  if (d > 180) d -= 360; else if (d < -180) d += 360;
  roll = rr + k * d;
  if (roll > 180) roll -= 360; else if (roll < -180) roll += 360;
  pitch = pp + k * (ap - pp);
  // Project the gyro onto gravity to isolate rotation about the vertical axis.
  if (g > 0.85f && g < 1.15f) updateCameraOrbit((gx * ax + gy * ay + gz * az) / g, dt);
}

static void resetAttitude() {
  float ax, ay, az, gx, gy, gz;
  if (mpuRead(ax, ay, az, gx, gy, gz)) { toBody(ax, ay, az); accelAngles(ax, ay, az, roll, pitch); }
  lastUs = micros();
}

static void calibrateGyro() {
  float sx = 0, sy = 0, sz = 0, ax, ay, az, gx, gy, gz;
  int n = 0;
  for (int i = 0; i < 400; i++) {
    if (mpuRead(ax, ay, az, gx, gy, gz)) { sx += gx; sy += gy; sz += gz; n++; }
    delay(3);
  }
  if (n) { gbx = sx / n; gby = sy / n; gbz = sz / n; }
  resetAttitude();
}

// Average gravity now and build the body frame from it: up = gravity,
// right = the sensor axis most perpendicular to it, forward = right x up.
static void setLevel() {
  float sx = 0, sy = 0, sz = 0, ax, ay, az, gx, gy, gz;
  int n = 0;
  for (int i = 0; i < 100; i++) {
    if (mpuRead(ax, ay, az, gx, gy, gz)) { sx += ax; sy += ay; sz += az; n++; }
    delay(3);
  }
  float g = sqrtf(sx * sx + sy * sy + sz * sz);
  if (!n || g < 1e-3f) return;
  float up[3] = {sx / g, sy / g, sz / g};
  float cand[3] = {0, 1, 0};  // prefer sensor Y as the wing axis, X if Y is near vertical
  if (fabsf(up[1]) > 0.8f) { cand[0] = 1; cand[1] = 0; }
  float d = cand[0] * up[0] + cand[1] * up[1] + cand[2] * up[2];
  float rt[3] = {cand[0] - d * up[0], cand[1] - d * up[1], cand[2] - d * up[2]};
  float rn = sqrtf(rt[0] * rt[0] + rt[1] * rt[1] + rt[2] * rt[2]);
  for (int i = 0; i < 3; i++) rt[i] /= rn;
  float fw[3] = {rt[1] * up[2] - rt[2] * up[1], rt[2] * up[0] - rt[0] * up[2], rt[0] * up[1] - rt[1] * up[0]};
  for (int i = 0; i < 3; i++) { M[0][i] = fw[i]; M[1][i] = rt[i]; M[2][i] = up[i]; }
  resetAttitude();
  Serial.printf("level set: up=(%.2f %.2f %.2f)\n", up[0], up[1], up[2]);
}

static void saveFlags() {
  prefs.putBool("fr", flipRoll); prefs.putBool("fp", flipPitch); prefs.putBool("sw", swapAxes);
}

// ---------------- app ----------------
enum Screen : uint8_t { HORIZON, PLANE_MENU, MODE_MENU, MISSION_MENU, SETUP_MENU, LOG_MENU, FLIGHT, PAUSE_MENU, CONTEST_BOARD, DEBRIEF, SPOTTING, DIRECTOR, ROUTE_BUILDER, HANGAR, BLACK_BOX, FLIGHT_TOOLS, RADIO_MENU, DECK_MENU };
static int8_t pendingMission = -1;  // mission picked before the setup screen (-1: not a mission)
static Screen screen = HORIZON;
static uint8_t planeChoice = 0;
static FlightMode modeChoice = ROUTE;
static bool haulChoice;  // ROUTE flown as a long haul
static Menu menu;
struct CustomRoute {
  uint8_t from = 0, to = 1, plane = TURBOPROP, weather = WX_CLEAR;
};
static CustomRoute savedRoute, draftRoute;
enum RouteField : uint8_t { ROUTE_FROM, ROUTE_TO, ROUTE_PLANE, ROUTE_WEATHER, ROUTE_SAVE, ROUTE_FLY, ROUTE_CANCEL, ROUTE_FIELDS };
static uint8_t routeField;

struct FlightRecords {
  uint16_t soft[PLANE_COUNT], stop[PLANE_COUNT];  // centimetres/s and metres, plus one for an empty sentinel
  uint16_t streak, bestStreak;
  uint8_t passport[LOC_COUNT];  // one bit for each airport on that map
};
static FlightRecords flightRecords;
struct RecentFlight {
  uint16_t seconds;
  uint16_t score;
  uint8_t plane, mode, mission, result;
};
enum FlightResult : uint8_t { FLIGHT_LANDED = 1, FLIGHT_COMPLETE, FLIGHT_CRASHED };
static RecentFlight recentFlights[6];
static float recentFlightStart;
static uint8_t aircraftLiveries[PLANE_COUNT];
static uint8_t mapMode;
static bool navReadout;

static bool approachCoach;
static bool stopPending;
static float stopDistance;
static uint32_t recordsLandings, recordsCrashes;
struct TourMedal {
  uint32_t week;
  uint16_t points;
};
static TourMedal tourMedals[6];

static const char *tourMedalName(unsigned points) {
  return points >= 2300 ? "GOLD" : points >= 1600 ? "SILVER" : "BRONZE";
}

static MenuView menuFrame;
static Sim sim;
static View view;
static HView hview;
static int savedBest = 0;
static constexpr uint32_t MIN_DAILY_TIME = 1767225600;  // 2026-01-01 UTC
static uint32_t currentDailyDay, lastDailyWin;
static uint32_t storedClock;



enum PauseItem : uint8_t { PAUSE_RESUME, PAUSE_SKIP_TAXI, PAUSE_SENS, PAUSE_DEAD, PAUSE_POWER, PAUSE_AP, PAUSE_COACH, PAUSE_MAP, PAUSE_NAV, PAUSE_SOUND, PAUSE_LEVEL, PAUSE_TRIM, PAUSE_TOOLS, PAUSE_DEBRIEF, PAUSE_EXIT, PAUSE_COUNT };
static uint8_t pauseItem, deadZone;
static constexpr float DEAD_DEGREES[] = {0, 2, 4, 6};
struct LandingContest {
  bool active, result;
  uint8_t pilot, wins[2];
  int scores[2];
};
static LandingContest contest;
static bool contestSetup, spotSetup;
static bool manualPower, autopilotEnabled, storageReady;
constexpr int LEGACY_PHOTO_W = W / 2, LEGACY_PHOTO_H = H / 2;
constexpr int PHOTO_CROP = STRIP, PHOTO_H = H - 2 * PHOTO_CROP, PHOTO_SLOTS = 8;
constexpr size_t PHOTO_BYTES = W * PHOTO_H * sizeof(uint16_t);
enum PhotoEvent : uint8_t { PHOTO_NONE, PHOTO_LIFTOFF, PHOTO_TOUCHDOWN, PHOTO_MISSION, PHOTO_SPOTTING, PHOTO_SURVEY };
static uint16_t legacyPhotoPixels[LEGACY_PHOTO_W * LEGACY_PHOTO_H];
static bool nativePhoto;
struct PhotoCard {
  uint16_t speed;
  int16_t score;
  uint8_t plane;
  int8_t field;  // airport index or negative for grass, water, carrier
  uint8_t units;
  uint8_t version;
};
static PhotoCard photoCard;
static bool hasPhotoCard;
static uint32_t tourBestWeek;
static uint32_t tourBestScore;
static uint32_t photoSequence;
static uint8_t photoPage;
static PhotoEvent pendingPhoto, loadedPhoto;
static bool replayPhoto;
static Sim reelScene;
static Sim::Rec departure[34];
static int departureCount;
static float departureClock;
static bool recordDeparture, reelReady, reelDone;
static Screen directorBack = MODE_MENU;
static constexpr float SHOW_SAMPLE_INTERVAL = 0.63f;
static Sim::Rec showSamples[200];
static int showSampleCount;
static float nextShowSample;
static uint8_t spottingAirport;
static float spottingPhotoT;
static int spottingTarget = -1;
static float trimPitch;
static bool trimActive;
static bool spottingPhotoSaved;

struct FlightTrack {
  struct Point { float x, y; } points[240];
  Airport airports[MAX_AIRPORTS];
  uint16_t count;
  uint8_t fieldCount;
  bool touchdown;
  Point landing;
  Location location;
  uint8_t stripCount;
  Sim::Strip strips[3];
};
static FlightTrack flightTrack, loggedTrack;
static float trackTimer, trackInterval;

static void beginTrack() {
  flightTrack = {};
  flightTrack.location = sim.location;
  flightTrack.fieldCount = airportCount(sim);
  memcpy(flightTrack.airports, sim.airports, sizeof sim.airports);
  flightTrack.stripCount = sim.nstrips;
  memcpy(flightTrack.strips, sim.strips, sizeof sim.strips);
  trackInterval = 1;
  trackTimer = 0;
}

static void trackPoint() {
  if (flightTrack.count == sizeof flightTrack.points / sizeof flightTrack.points[0]) {
    for (int i = 0; i < flightTrack.count / 2; i++) flightTrack.points[i] = flightTrack.points[i * 2];
    flightTrack.count /= 2;
    trackInterval *= 2;
  }
  flightTrack.points[flightTrack.count++] = {sim.x, sim.y};
}

static void logTrack() {
  if (flightTrack.count < 2) return;
  loggedTrack = flightTrack;
  if (!storageReady) return;
  File f = LittleFS.open("/track.tmp", "w");
  if (!f) return;
  bool saved = f.write((const uint8_t *)&loggedTrack, sizeof loggedTrack) == sizeof loggedTrack;
  f.close();
  if (!saved || !LittleFS.rename("/track.tmp", "/track.bin")) LittleFS.remove("/track.tmp");
}

static void photoPath(char (&name)[16], uint32_t seq) {
  snprintf(name, sizeof name, "/photo%u.bin", (unsigned)(seq % PHOTO_SLOTS));
}

static bool storePhoto(PhotoEvent event, const View &scene) {
  File file = LittleFS.open("/photo.tmp", "w");
  if (!file) return false;
  bool ok = file.write(static_cast<uint8_t>(event)) == 1;
  constexpr size_t stripBytes = W * STRIP * sizeof(uint16_t);
  // pushFrame drains DMA before returning, so the capture can reuse one strip buffer.
  for (int y = PHOTO_CROP; ok && y < H - PHOTO_CROP; y += STRIP) {
    Strip strip{sbuf[0], y};
    drawSim(strip, scene, true);
    ok = file.write(reinterpret_cast<const uint8_t *>(strip.buf), stripBytes) == stripBytes;
  }
  if (ok && event == PHOTO_TOUCHDOWN) {
    float center = sim.tdWX;
    if (sim.ap < airportCount(sim)) {
      center -= sim.airports[sim.ap].x;
      if (!sim.ap && fabsf(center - RWY2_X) < fabsf(center)) center -= RWY2_X;
    }
    float downRunway = cosf(sim.yaw) >= 0 ? sim.tdY : RWY_LEN - sim.tdY;
    int score = touchdownPoints(sim.tdVs, fabsf(center), downRunway);
    int field = sim.onWater ? -2 : sim.onCarrier ? -3 : sim.onStrip ? -1 : sim.ap;
    if (field < 0) score = -1;
    PhotoCard card{static_cast<uint16_t>(lroundf(sim.tdSpeed * (sim.units ? 1.944f : 3.6f))),
                   static_cast<int16_t>(score), sim.plane, static_cast<int8_t>(field),
                   static_cast<uint8_t>(sim.units), 1};
    ok = file.write(reinterpret_cast<const uint8_t *>(&card), sizeof card) == sizeof card;
  } else if (ok && event == PHOTO_SURVEY) {
    PhotoCard card{0, static_cast<int16_t>(scene.surveyScore), sim.plane,
                   static_cast<int8_t>(sim.trainingStage), 0, 1};
    ok = file.write(reinterpret_cast<const uint8_t *>(&card), sizeof card) == sizeof card;
  }
  file.close();
  char path[16];
  photoPath(path, photoSequence + 1);
  if (ok && LittleFS.rename("/photo.tmp", path)) {
    prefs.putULong("photoSeq", ++photoSequence);
    return true;
  }
  LittleFS.remove("/photo.tmp");
  return false;
}

static void saveReel(bool touchdown) {
  if (sim.recN < 20) return;
  reelScene = sim;
  int count = sim.recN > 140 ? 140 : sim.recN;
  bool useDeparture = departureCount >= 10 && (touchdown || sim.recN == 200);
  int prefix = useDeparture ? departureCount : 0;
  memcpy(reelScene.rec, departure, prefix * sizeof departure[0]);
  float mark = -1;
  for (int i = 0; i < count; i++) {
    const Sim::Rec &r = sim.rec[(sim.recHead - count + i + 200) % 200];
    reelScene.rec[prefix + i] = r;
    if (touchdown && r.rollout && mark < 0) mark = (prefix + i) * 0.1f;
  }
  reelScene.recN = reelScene.recHead = prefix + count;
  reelScene.director = true;
  reelScene.directorHasTouch = mark >= 0;
  reelScene.directorCut = prefix * 0.1f;
  reelScene.replay = true;
  reelScene.replayLen = (reelScene.recN - 1) * 0.1f;
  reelScene.replayTouch = mark;
  reelReady = true;
}

static void updateAirshowRecording(Phase before) {
  if (before != P_AIR || !missionIs(sim, M_AIRSHOW)) return;
  if (showSampleCount < 200 && sim.mtime >= nextShowSample) {
    int last = (sim.recHead + 199) % 200;
    showSamples[showSampleCount++] = {sim.x, sim.y, sim.h, sim.yaw, sim.pitch, sim.bank, sim.gear, false,
                                     sim.rec[last].inputRoll, sim.rec[last].inputPitch};
    nextShowSample = showSampleCount * SHOW_SAMPLE_INTERVAL;
  }
  if ((sim.phase == P_PARKED || sim.phase == P_CRASHED) && showSampleCount > 1) {
    reelScene = sim;
    memcpy(reelScene.rec, showSamples, showSampleCount * sizeof showSamples[0]);
    reelScene.recN = reelScene.recHead = showSampleCount;
    reelScene.replay = reelScene.director = true;
    reelScene.directorHasTouch = false;
    reelScene.directorCut = 0;
    reelScene.replayTouch = -1;
    reelScene.replayLen = (showSampleCount - 1) * SHOW_SAMPLE_INTERVAL;
    reelReady = true;
    reelDone = false;
  }
}

static bool reelManualCamera;
static void updateReel(float dt) {
  if (reelDone) return;
  Sim &s = reelScene;
  float next = s.replayT + dt;
  if (s.directorHasTouch && s.replayT <= s.replayTouch && next >= s.replayTouch && s.directorFrozen < 1.1f) {
    s.replayT = s.replayTouch;
    s.directorFrozen += dt;
  } else {
    s.replayT = fminf(next, s.replayLen);
    reelDone = s.replayT >= s.replayLen;
  }
  if (reelManualCamera) return;
  if (s.replayT < s.directorCut) s.replayCam = s.replayT < s.directorCut / 2 ? 0 : 2;
  else if (!s.directorHasTouch) s.replayCam = (int)((s.replayT - s.directorCut) / 2.5f) % REPLAY_CAM_COUNT;
  else if (s.replayT < s.replayTouch - 3) s.replayCam = 1;
  else if (s.replayT < s.replayTouch - 0.8f) s.replayCam = 2;
  else s.replayCam = s.replayT < s.replayTouch + 1.8f ? 1 : 2;
}

static void startReel(Screen back = MODE_MENU) {
  directorBack = back;
  reelScene.replayT = reelScene.directorFrozen = 0;
  reelScene.replayCam = 0;
  reelManualCamera = false;
  reelDone = false;
  screen = DIRECTOR;
}

static void captureSurvey(const View &scene) {
  if (sim.phase != P_AIR || sim.trainingStage >= SURVEY_COUNT) return;
  if (!scene.surveyScore) {
    flashMsg(sim, scene.surveyInFrame ? "GET CLOSER OR BACK OFF" : "FRAME THE LANDMARK", false);
    return;
  }
  bool saved = storageReady && storePhoto(PHOTO_SURVEY, scene);
  sim.score += scene.surveyScore;
  atcSay(sim, saved ? "PHOTO SAVED: %d PTS" : "PHOTO SCORED: %d PTS - SAVE FAILED", scene.surveyScore);
  if (++sim.trainingStage < SURVEY_COUNT) return;
  char result[32];
  snprintf(result, sizeof result, "3 PHOTOS  %d / 300 PTS", sim.score);
  missionEnd(sim, true, sim.score >= 245 ? 3 : sim.score >= 195 ? 2 : 1, result);
}

static void loadPhoto() {
  hasPhotoCard = false;
  loadedPhoto = PHOTO_NONE;
  if (photoPage >= photoSequence || photoPage >= PHOTO_SLOTS || !storageReady) return;
  char name[16];
  photoPath(name, photoSequence - photoPage);
  File f = LittleFS.open(name, "r");
  if (!f) return;
  int event = f.read();
  if (event <= PHOTO_NONE || event > PHOTO_SURVEY) return;
  bool cardFile = (event == PHOTO_TOUCHDOWN || event == PHOTO_SURVEY) &&
                  f.size() == 1 + PHOTO_BYTES + sizeof photoCard;
  nativePhoto = f.size() == 1 + PHOTO_BYTES || cardFile;
  if (cardFile && f.seek(1 + PHOTO_BYTES) &&
      f.read(reinterpret_cast<uint8_t *>(&photoCard), sizeof photoCard) == sizeof photoCard) {
    hasPhotoCard = photoCard.version == 1 && photoCard.plane < PLANE_COUNT;
  }
  if (nativePhoto ||
      (f.size() == 1 + sizeof legacyPhotoPixels &&
       f.read(reinterpret_cast<uint8_t *>(legacyPhotoPixels), sizeof legacyPhotoPixels) == sizeof legacyPhotoPixels)) {
    loadedPhoto = static_cast<PhotoEvent>(event);
  }
}

static void drawGallery(Strip &s, File &photo) {
  menuBackground(s);
  int count = photoSequence > PHOTO_SLOTS ? PHOTO_SLOTS : photoSequence;
  char page[14];
  snprintf(page, sizeof page, "%u / %u", count ? photoPage + 1 : 0, count);
  menuHeader(s, "FLIGHT GALLERY", page, nullptr);
  const char *labels[] = {"NO PICTURES YET", "LIFTOFF", "TOUCHDOWN", "MISSION COMPLETE", "AIRPORT SPOTTING", "PHOTO SURVEY"};
  if (loadedPhoto) {
    constexpr int top = 32;
    if (nativePhoto && photo) {
      int first = max(s.y0, top);
      int last = min(s.y0 + STRIP, hasPhotoCard ? 199 : top + PHOTO_H);
      if (first < last) {
        constexpr size_t rowBytes = W * sizeof(uint16_t);
        if (photo.seek(1 + (first - top) * rowBytes)) {
          photo.read(reinterpret_cast<uint8_t *>(s.buf + (first - s.y0) * W), (last - first) * rowBytes);
        }
      }
    } else if (!nativePhoto) {
      constexpr int legacyTop = top + (PHOTO_H - LEGACY_PHOTO_H) / 2;
      int first = max(s.y0, legacyTop);
      int last = min(s.y0 + STRIP, legacyTop + LEGACY_PHOTO_H);
      for (int y = first; y < last; ++y) {
        memcpy(s.buf + (y - s.y0) * W + (W - LEGACY_PHOTO_W) / 2,
               legacyPhotoPixels + (y - legacyTop) * LEGACY_PHOTO_W,
               LEGACY_PHOTO_W * sizeof(uint16_t));
      }
    }
    if (hasPhotoCard && loadedPhoto == PHOTO_SURVEY) {
      fillRect(s, 0, 199, W, 25, MN_CARD);
      const char *name = photoCard.field >= 0 && photoCard.field < SURVEY_COUNT ?
                         SURVEY[photoCard.field].name : "SURVEY PHOTO";
      text(s, 6, 202, name, 1, C_YELLOW);
      text(s, 6, 213, PLANES[photoCard.plane].name, 1, C_WHITE);
      char score[18];
      snprintf(score, sizeof score, "%d / 100 PTS", photoCard.score);
      text(s, W - 6 - textW(score, 1), 213, score, 1, C_WHITE);
    } else if (hasPhotoCard) {
      char field[16], stats[32];
      if (photoCard.field < 0)
        snprintf(field, sizeof field, "%s", photoCard.field == -1 ? "GRASS STRIP" :
                 photoCard.field == -2 ? "WATER" : "CARRIER");
      else
        snprintf(field, sizeof field, "%s", photoCard.field < MAX_AIRPORTS ?
                 AIRPORT_LAYOUTS[photoCard.field].name : "AIRPORT");
      fillRect(s, 0, 199, W, 25, MN_CARD);
      text(s, 6, 202, PLANES[photoCard.plane].name, 1, C_YELLOW);
      text(s, W - 6 - textW(field, 1), 202, field, 1, C_WHITE);
      if (photoCard.score >= 0)
        snprintf(stats, sizeof stats, "TOUCHDOWN %u %s  |  %d PTS", (unsigned)photoCard.speed,
                 photoCard.units ? "KT" : "KM/H", photoCard.score);
      else
        snprintf(stats, sizeof stats, "TOUCHDOWN %u %s", (unsigned)photoCard.speed, photoCard.units ? "KT" : "KM/H");
      text(s, 6, 213, stats, 1, C_WHITE);
    } else {
      fillRect(s, 6, 204, textW(labels[loadedPhoto], 1) + 8, 15, MN_CARD);
      text(s, 10, 208, labels[loadedPhoto], 1, C_YELLOW);
    }
  } else textC(s, W / 2, 112, labels[0], 2, C_WHITE);
  textC(s, W / 2, 228, "TAP: NEXT   HOLD: BACK", 1, MN_DIM);
}

static void drawFlightTrack(Strip &s) {
  menuBackground(s);
  const FlightTrack &t = loggedTrack;
  menuHeader(s, "FLIGHT TRACK", t.count ? LOCATIONS[t.location].name : "", nullptr);
  if (t.count < 2) textC(s, W / 2, 110, "NO TRACK YET", 2, C_WHITE);
  else {
    float x0 = t.points[0].x, x1 = x0, y0 = t.points[0].y, y1 = y0;
    auto bounds = [&](FlightTrack::Point p) {
      x0 = fminf(x0, p.x); x1 = fmaxf(x1, p.x); y0 = fminf(y0, p.y); y1 = fmaxf(y1, p.y);
    };
    for (int i = 1; i < t.count; i++) bounds(t.points[i]);
    if (t.touchdown) bounds(t.landing);
    for (int ap = 0; ap < t.fieldCount; ++ap) {
      const Airport &a = t.airports[ap];
      bounds({a.x, a.y});
      bounds({a.x, a.y + RWY_LEN});
    }
    if (t.fieldCount) bounds({t.airports[0].x + RWY2_X, t.airports[0].y});
    for (int strip = 0; strip < t.stripCount; ++strip) {
      const auto &g = t.strips[strip];
      bounds({g.x, g.y});
      bounds({g.x, g.y + STRIP_LEN});
    }
    float k = fminf(255 / fmaxf(350, x1 - x0), 145 / fmaxf(350, y1 - y0));
    auto tx = [&](float x) { return CX + (x - (x0 + x1) / 2) * k; };
    auto ty = [&](float y) { return 121 - (y - (y0 + y1) / 2) * k; };
    fillRect(s, 12, 37, W - 24, 169, MN_CARD);
    for (int ap = 0; ap < t.fieldCount; ap++) {
      const Airport &a = t.airports[ap];
      float x = tx(a.x), y = ty(a.y), end = ty(a.y + RWY_LEN);
      thickLine(s, x, y, x, end, 2, C_WHITE);
      char label[] = {char('A' + ap), 0};
      text(s, x + 4, (y + end) * 0.5f - 3, label, 1, C_WHITE);
      if (!ap) {
        float west = tx(a.x + RWY2_X);
        thickLine(s, west, y, west, end, 1, C_WHITE);
      }
    }
    for (int i = 0; i < t.stripCount; ++i) {
      const auto &strip = t.strips[i];
      float x = tx(strip.x), y = ty(strip.y), end = ty(strip.y + STRIP_LEN);
      thickLine(s, x, y, x, fminf(y - 4, end), 2, C_GREEN);
      char label[] = {'G', char('1' + i), 0};
      text(s, x + 4, y - 5, label, 1, C_GREEN);
    }
    for (int i = 1; i < t.count; i++)
      line(s, tx(t.points[i-1].x), ty(t.points[i-1].y), tx(t.points[i].x), ty(t.points[i].y), RGB(69, 218, 240));
    fillCircle(s, tx(t.points[0].x), ty(t.points[0].y), 3, C_WHITE);
    if (t.touchdown) fillCircle(s, tx(t.landing.x), ty(t.landing.y), 4, C_YELLOW);
    text(s, 18, 211, t.touchdown ? "YELLOW TOUCHDOWN   GREEN GRASS STRIP" : "WHITE AIRPORT   GREEN GRASS STRIP", 1, MN_DIM);
  }
  textC(s, W / 2, 228, "TAP: RECORDS   HOLD: BACK", 1, MN_DIM);
}

static void drawCareerLog(Strip &s) {
  menuBackground(s);
  if (menu.logPage == 6) {
    menuHeader(s, "AIRCRAFT RECORDS", "", nullptr);
    text(s, 156, 37, "SINK M/S", 1, MN_DIM);
    text(s, 238, 37, "STOP M", 1, MN_DIM);
    for (int i = 0; i < PLANE_COUNT; i++) {
      int y = 49 + i * 19;
      fillRect(s, 12, y - 3, W - 24, 17, MN_CARD);
      text(s, 20, y, PLANES[i].name, 1, C_WHITE);
      char value[13];
      if (flightRecords.soft[i]) snprintf(value, sizeof value, "%.2f", (flightRecords.soft[i] - 1) / 100.0);
      else snprintf(value, sizeof value, "--");
      text(s, 156, y, value, 1, C_YELLOW);
      if (flightRecords.stop[i]) snprintf(value, sizeof value, "%u", unsigned(flightRecords.stop[i] - 1));
      else snprintf(value, sizeof value, "--");
      text(s, 238, y, value, 1, C_YELLOW);
    }
    char streak[40];
    snprintf(streak, sizeof streak, "LANDING STREAK %u  |  BEST %u", flightRecords.streak, flightRecords.bestStreak);
    textC(s, CX, 206, streak, 1, C_YELLOW);
    textC(s, CX, 228, "TAP: PASSPORT   HOLD: BACK", 1, MN_DIM);
  } else if (menu.logPage == 7) {
    menuHeader(s, "AIRPORT PASSPORT", "", nullptr);
    for (int i = 0; i < LOC_COUNT; i++) {
      int y = 35 + i * 19;
      fillRect(s, 12, y - 2, W - 24, 17, MN_CARD);
      text(s, 20, y + 3, LOCATIONS[i].name, 1, C_WHITE);
      for (int a = 0; a < MAX_AIRPORTS; a++) {
        int x = 154 + a * 23;
        bool visited = flightRecords.passport[i] & (1u << a);
        char label[] = {char('A' + a), 0};
        fillRect(s, x, y - 1, 18, 15, visited ? MN_CARD_ON : C_BLACK);
        textC(s, x + 9, y + 3, label, 1, visited ? C_YELLOW : MN_DIM);
      }
    }
    textC(s, CX, 228, "TAP: TOUR MEDALS   HOLD: BACK", 1, MN_DIM);
  } else if (menu.logPage == 8) {
    menuHeader(s, "TOUR MEDALS", "", nullptr);
    if (!tourMedals[0].points) textC(s, CX, 105, "FINISH A WEEKLY TOUR TO EARN A MEDAL", 1, MN_DIM);
    for (int i = 0; i < 6 && tourMedals[i].points; i++) {
      const TourMedal &r = tourMedals[i];
      int y = 42 + i * 28;
      fillRect(s, 12, y, W - 24, 23, MN_CARD);
      char route[28], points[12];
      snprintf(route, sizeof route, "A > %c > %c > %c", 'A' + tourAirport(r.week, 0),
               'A' + tourAirport(r.week, 1), 'A' + tourAirport(r.week, 2));
      snprintf(points, sizeof points, "%u PTS", r.points);
      text(s, 20, y + 3, route, 1, C_WHITE);
      char date[18];
      time_t monday = (int64_t(r.week) * 7 - 3) * 86400;
      struct tm weekDate;
      if (r.week && gmtime_r(&monday, &weekDate))
        strftime(date, sizeof date, "%d %b %Y", &weekDate);
      else snprintf(date, sizeof date, "PRACTICE");
      text(s, 20, y + 13, date, 1, MN_DIM);
      text(s, 151, y + 8, tourMedalName(r.points), 1, C_YELLOW);
      text(s, W - 20 - textW(points, 1), y + 8, points, 1, C_WHITE);
    }
    textC(s, CX, 228, "TAP: FLIGHT HISTORY   HOLD: BACK", 1, MN_DIM);
  } else {
    menuHeader(s, "RECENT FLIGHTS", "", nullptr);
    if (!recentFlights[0].result) textC(s, CX, 106, "YOUR NEXT FLIGHT WILL APPEAR HERE", 1, MN_DIM);
    const char *modes[] = {"ROUTE", "FREEPLAY", "MISSION", "LANDING"};
    for (int i = 0; i < 6 && recentFlights[i].result; ++i) {
      const RecentFlight &f = recentFlights[i];
      int y = 39 + i * 30;
      fillRect(s, 12, y, W - 24, 26, MN_CARD);
      text(s, 18, y + 4, PLANES[f.plane].name, 1, C_WHITE);
      const char *result = f.result == FLIGHT_CRASHED ? "CRASHED" : f.result == FLIGHT_COMPLETE ? "COMPLETE" : "LANDED";
      text(s, W - 18 - textW(result, 1), y + 4, result, 1, f.result == FLIGHT_CRASHED ? C_RED : C_GREEN);
      const char *label = f.mode == MISSION ? MISSIONS[f.mission].name : modes[f.mode];
      text(s, 18, y + 15, label, 1, MN_DIM);
      char stats[23];
      if (f.score) snprintf(stats, sizeof stats, "%u:%02u  %u PTS", f.seconds / 60, f.seconds % 60, f.score);
      else snprintf(stats, sizeof stats, "%u:%02u", f.seconds / 60, f.seconds % 60);
      text(s, W - 18 - textW(stats, 1), y + 15, stats, 1, C_YELLOW);
    }
    textC(s, CX, 228, "TAP: STATS   HOLD: BACK", 1, MN_DIM);
  }
}

static void drawRouteBuilder(Strip &s, float hold) {
  menuBackground(s);
  menuHeader(s, "CUSTOM ROUTE", "", nullptr);
  char from[24], to[24];
  snprintf(from, sizeof from, "%c  %s", 'A' + draftRoute.from, AIRPORT_LAYOUTS[draftRoute.from].name);
  snprintf(to, sizeof to, "%c  %s", 'A' + draftRoute.to, AIRPORT_LAYOUTS[draftRoute.to].name);
  const char *const labels[] = {"DEPARTURE", "DESTINATION", "AIRCRAFT", "WEATHER", "SAVE ROUTE", "FLY ROUTE", "BACK"};
  const char *const values[] = {from, to, PLANES[draftRoute.plane].name, WX_NAME[draftRoute.weather],
                                "", "", ""};
  for (int i = 0; i < ROUTE_FIELDS; i++) {
    int y = 38 + i * 24;
    bool active = routeField == i;
    fillRect(s, 12, y, W - 24, 21, active ? MN_CARD_ON : MN_CARD);
    outlineRect(s, 12, y, W - 24, 21, 1, active ? C_YELLOW : MN_EDGE);
    text(s, 20, y + 7, labels[i], 1, active ? C_WHITE : MN_DIM);
    text(s, W - 20 - textW(values[i], 1), y + 7, values[i], 1, C_YELLOW);
  }
  menuFooter(s, hold, routeField < ROUTE_SAVE ? "CHANGE" : "SELECT");
}

struct FlightCheckpoint {
  float x, y, h, yaw, pitch, bank, speed, sink, fuel, gear, tod, clock, air;
  float comfort, penalty, heliAlt, glideDist;
  const char *incident;
  float incidentSpeed, incidentBank, incidentHeight;
  uint32_t rng;
  float missionTime, aeroScore;
  uint8_t ap, emerg, power, brake, aeroMask;
  int8_t clearance;
  bool noEngine, gearWear;
};
static constexpr int CHECKPOINT_COUNT = 41;
static FlightCheckpoint checkpoints[CHECKPOINT_COUNT];
static int checkpointHead, checkpointCount;
static float checkpointClock;

static bool practiceRewind() {
  return !contest.active && (sim.mode == FREEPLAY || sim.mode == LANDING ||
         missionIs(sim, M_AERO) || missionIs(sim, M_AIRSHOW));
}

static void saveCheckpoint(float dt) {
  if (!practiceRewind() || sim.phase != P_AIR || sim.replay) return;
  checkpointClock += dt;
  if (checkpointCount && checkpointClock < 0.25f) return;
  checkpointClock = checkpointCount ? checkpointClock - 0.25f : 0;
  checkpoints[checkpointHead] = {sim.x, sim.y, sim.h, sim.yaw, sim.pitch, sim.bank, sim.v, sim.vs,
      sim.fuel, sim.gear, sim.tod, sim.clockT, sim.airT, sim.comfort, sim.handlingPenalty, sim.heliAlt,
      sim.glideDist, sim.incident, sim.incidentSpeed, sim.incidentBank, sim.incidentHeight,
      sim.rng, sim.mtime, sim.aeroScore, sim.ap, sim.emerg, sim.thrustNotch, sim.brakeNotch, sim.aeroMask,
      sim.landClr, sim.noEngine, sim.gearWear};
  checkpointHead = (checkpointHead + 1) % CHECKPOINT_COUNT;
  if (checkpointCount < CHECKPOINT_COUNT) ++checkpointCount;
}

static void rewindFlight() {
  const auto &r = checkpoints[(checkpointHead + CHECKPOINT_COUNT - checkpointCount) % CHECKPOINT_COUNT];
  sim.x = r.x; sim.y = r.y; sim.h = r.h;
  sim.yaw = r.yaw; sim.pitch = r.pitch; sim.bank = r.bank;
  sim.v = r.speed; sim.vs = r.sink;
  sim.fuel = r.fuel; sim.gear = r.gear; sim.tod = r.tod;
  sim.clockT = r.clock; sim.airT = r.air; sim.rng = r.rng;
  sim.comfort = r.comfort; sim.handlingPenalty = r.penalty;
  sim.heliAlt = r.heliAlt; sim.glideDist = r.glideDist;
  sim.ap = r.ap; sim.emerg = r.emerg; sim.emergT = 0; sim.landClr = r.clearance;
  sim.thrustNotch = r.power; sim.brakeNotch = r.brake;
  sim.noEngine = r.noEngine; sim.gearWear = r.gearWear;
  sim.incident = r.incident; sim.incidentSpeed = r.incidentSpeed;
  sim.incidentBank = r.incidentBank; sim.incidentHeight = r.incidentHeight;
  sim.phase = P_AIR;
  sim.done = sim.toMenu = sim.replay = sim.afterLanding = sim.apOn = false;
  sim.onStrip = sim.onWater = sim.onCarrier = 0;
  sim.deckAP = 0;
  sim.deckGoAround = false;
  sim.timer = sim.recAcc = sim.recRollout = sim.apStill = 0;
  sim.recHead = sim.recN = sim.trailHead = sim.trailCount = 0;
  sim.res1[0] = sim.res2[0] = sim.res3[0] = 0;
  sim.edgeT = sim.invT = sim.rollAcc = sim.turnAcc = 0;
  sim.lastBank = sim.bank; sim.lastYaw = sim.yaw;
  sim.mtime = r.missionTime; sim.aeroScore = r.aeroScore; sim.aeroMask = r.aeroMask;
  if (missionIs(sim, M_AIRSHOW)) {
    showSampleCount = min(showSampleCount, (int)(sim.mtime / SHOW_SAMPLE_INTERVAL) + 1);
    nextShowSample = showSampleCount * SHOW_SAMPLE_INTERVAL;
  }
  for (float &height : sim.aeroH0) height = sim.h;
  checkpointHead = checkpointCount = 0;
  checkpointClock = 0;
  flashMsg(sim, "REWOUND", true);
  screen = FLIGHT;
}

static void drawBlackBox(Strip &s, float hold) {
  menuBackground(s);
  menuHeader(s, "BLACK BOX", PLANES[sim.plane].name, nullptr);
  const char *cause = sim.incident ? sim.incident : "IMPACT";
  textC(s, CX, 67, cause, textW(cause, 2) < W - 12 ? 2 : 1, C_YELLOW);
  char reading[28];
  snprintf(reading, sizeof reading, "SPEED %.0f %s", sim.incidentSpeed * (sim.units ? 1.944f : 3.6f), sim.units ? "KT" : "KM/H");
  textC(s, CX, 101, reading, 2, C_WHITE);
  snprintf(reading, sizeof reading, "BANK %.0f DEG", sim.incidentBank / DEG);
  textC(s, CX, 128, reading, 2, C_WHITE);
  snprintf(reading, sizeof reading, "ALT %.0f M", sim.incidentHeight);
  textC(s, CX, 155, reading, 2, C_WHITE);
  textC(s, CX, 198, missionIs(sim, M_AIRSHOW) && reelReady && showSampleCount > 1 ?
                    "TAP REPLAY" : "TAP CONTINUE", 1, C_WHITE);
  if (practiceRewind() && checkpointCount) menuFooter(s, hold, "REWIND");
}

static void drawControlReplay(Strip &s, const Sim &flight) {
  int sample = min(flight.recN - 1, max(0, (int)(flight.replayT / flight.replayLen * (flight.recN - 1))));
  const auto &r = flight.rec[(flight.recHead + 200 - flight.recN + sample) % 200];
  char controls[32], attitude[34];
  snprintf(controls, sizeof controls, "BOARD R%+d P%+d", r.inputRoll, r.inputPitch);
  snprintf(attitude, sizeof attitude, "PLANE B%+.0f P%+.0f", r.bank / DEG, r.pitch / DEG);
  fillRect(s, 63, H - 50, W - 126, 24, MN_CARD);
  textC(s, CX, H - 47, controls, 1, RGB(100, 205, 255));
  textC(s, CX, H - 36, attitude, 1, C_YELLOW);
}

struct ApproachSample { float speed, sink; bool flare; };
static ApproachSample approachSamples[80];
static int approachHead, approachCount;
static float approachClock;
static bool approachReady, flareRecorded, flarePending;
static Screen debriefBack;

struct Wear { uint8_t tyres, brakes; };
static Wear fleetWear[PLANE_COUNT];
struct Parking { uint32_t seed; float x, y, yaw; uint8_t airport, valid; };
static Parking parking[PLANE_COUNT][LOC_COUNT];
constexpr int OLD_LOC_COUNT = 6;  // maps before the real places were added
struct QuickFlight { uint8_t plane, paint, location, airport; uint32_t seed; };
static QuickFlight quickFlight;
static bool quickReady;

struct ApproachBookmark {
  uint32_t seed;
  float x, y, altitude, yaw, speed, time;
  uint8_t plane, paint, map, runway, weather;
};
static ApproachBookmark bookmark;
static bool bookmarkReady;

enum FlightTool { TOOL_HOOD, TOOL_SAVE, TOOL_LOAD, TOOL_RADIO, TOOL_DECK, TOOL_BACK, TOOL_COUNT };
static uint8_t toolItem, radioItem, radioRunway, deckItem;
enum DeckItem { DECK_FAILURE, DECK_RUNWAY, DECK_TAXI, DECK_WIPERS, DECK_AUTOPILOT, DECK_GO_AROUND,
                DECK_LANDING_LIGHTS, DECK_PANEL_LIGHTS, DECK_RESUME, DECK_BACK, DECK_COUNT };

// The second deck control depends on the aircraft: a camera, the glider's airbrakes, or the map range.
static const char *deckExtraName() {
  return sim.plane == TWINJET ? "TAXI CAMERA" : sim.plane == WIDEBODY ? "TAIL CAMERA" :
         sim.plane == HELICOPTER ? "BELLY CAMERA" : sim.plane == GLIDER ? "AIRBRAKES" : "MAP RANGE";
}
static bool deckHasMapRange() {
  return sim.plane == TURBOPROP || sim.plane == BUSINESS_JET || sim.plane == CARGO_JET || sim.plane == SEAPLANE;
}
static const char *deckExtraValue() {
  if (deckHasMapRange()) return sim.mapMode == 2 ? "OFF" : sim.mapMode ? "5 KM" : "FULL";
  if (sim.plane == GLIDER) return sim.airbrakes ? "OPEN" : "CLOSED";
  return !sim.deckTaxiCam ? "OFF" : sim.plane == HELICOPTER ? "ON" : "AUTO";
}

static void drawDeckMenu(Strip &s, float hold) {
  const bool glider = sim.plane == GLIDER;
  menuBackground(s);
  char title[34];
  snprintf(title, sizeof title, "%s", PLANES[sim.plane].name);
  menuHeader(s, title, "FLIGHT DECK", nullptr);
  char runway[34];
  snprintf(runway, sizeof runway, "%s %s", sim.deckRunway ? airportName(sim, (sim.deckRunway - 1) / 2) : "SELECT RUNWAY",
           sim.deckRunway ? ((sim.deckRunway - 1) & 1 ? "18" : "36") : "");
  const char *labels[] = {failureControl(sim), "FLIGHT COMPUTER", deckExtraName(), "WINDSCREEN WIPERS", "AUTOPILOT",
                          "GO AROUND", "LANDING LIGHTS", "PANEL LIGHTS", "RESUME FLIGHT", "BACK"};
  const char *values[] = {failureLive(sim) ? sim.emerg == FAIL_DISPLAY ? "SWITCH ON" : "PULL" : sim.emerg ? "DONE" : "NORMAL", runway, deckExtraValue(), glider ? "NOT FITTED" : sim.deckWipers ? "ON" : "OFF",
                         glider ? "NOT FITTED" : sim.deckAP ? deckModeName(sim) : "OFF",
                         !deckPowered(sim) ? "NOT AVAILABLE" : sim.deckGoAround ? "CANCEL" : "EXECUTE",
                         glider ? "NOT FITTED" : sim.deckLights ? "ON" : "OFF",
                         glider ? "NOT FITTED" : sim.deckDim ? "DIM" : "BRIGHT", "", ""};
  for (int i = 0; i < DECK_COUNT; ++i) {
    int y = 35 + i * 18;
    bool selected = deckItem == i, alarm = i == DECK_FAILURE && failureLive(sim);
    fillRect(s, 12, y, W - 24, 16, alarm ? RGB(120, 20, 16) : selected ? MN_CARD_ON : MN_CARD);
    outlineRect(s, 12, y, W - 24, 16, 1, selected ? C_YELLOW : MN_EDGE);
    text(s, 20, y + 5, labels[i], 1, C_WHITE);
    text(s, W - 20 - textW(values[i], 1), y + 5, values[i], 1, C_YELLOW);
  }
  menuFooter(s, hold, "SELECT");
}

static void drawToolMenu(Strip &s, float hold) {
  menuBackground(s);
  const bool radio = screen == RADIO_MENU;
  menuHeader(s, radio ? "TOWER RADIO" : "FLIGHT TOOLS", "", nullptr);
  const char *tools[] = {sim.hood ? "INSTRUMENT HOOD ON" : "INSTRUMENT HOOD OFF",
                          "SAVE THIS APPROACH", bookmarkReady ? "LOAD SAVED APPROACH" : "NO SAVED APPROACH",
                          "TOWER RADIO", "FLIGHT DECK", "BACK"};
  char runway[44];
  snprintf(runway, sizeof runway, "%s  RWY %s", airportName(sim, radioRunway / 2),
           radioRunway & 1 ? "18" : "36");
  const char *radioLabels[] = {runway, "REQUEST DEPARTURE", "REQUEST LANDING", "BACK"};
  int count = radio ? 4 : TOOL_COUNT;
  for (int i = 0; i < count; ++i) {
    int y = 42 + i * 29;
    bool on = i == (radio ? radioItem : toolItem);
    fillRect(s, 12, y, W - 24, 25, on ? MN_CARD_ON : MN_CARD);
    outlineRect(s, 12, y, W - 24, 25, 1, on ? C_YELLOW : MN_EDGE);
    text(s, 21, y + 9, radio ? radioLabels[i] : tools[i], 1, on ? C_WHITE : MN_DIM);
  }
  menuFooter(s, hold, radio && !radioItem ? "CHANGE RUNWAY" : "SELECT");
}

static void drawHangar(Strip &s, float hold) {
  menuBackground(s);
  menuHeader(s, "HANGAR", PLANES[planeChoice].name, nullptr);
  const Wear &wear = fleetWear[planeChoice];
  const char *labels[] = {"TYRE WEAR", "BRAKE WEAR"};
  const uint8_t values[] = {wear.tyres, wear.brakes};
  for (int i = 0; i < 2; ++i) {
    int y = 49 + i * 31;
    char value[8];
    snprintf(value, sizeof value, "%u%%", values[i]);
    text(s, 20, y, labels[i], 2, C_WHITE);
    text(s, W - 20 - textW(value, 2), y, value, 2, C_WHITE);
    fillRect(s, 20, y + 18, W - 40, 8, MN_EDGE);
    fillRect(s, 20, y + 18, (W - 40) * values[i] / 100, 8, C_YELLOW);
  }
  static uint8_t testedPlane = PLANE_COUNT;
  static float rollDistance, glide;
  if (testedPlane != planeChoice) {
    testedPlane = planeChoice;
    rollDistance = testedPlane == HELICOPTER || testedPlane == GLIDER ? 0 : takeoffEstimate(testedPlane);
    glide = testedPlane == HELICOPTER ? 0 : glideEstimate(testedPlane);
  }
  char line[52];
  snprintf(line, sizeof line, "APPROACH %.0f %s", PLANES[planeChoice].approach * (menu.units ? 1.944f : 3.6f),
           menu.units ? "KT" : "KM/H");
  text(s, 20, 119, line, 1, C_WHITE);
  if (planeChoice == HELICOPTER) snprintf(line, sizeof line, "TAKEOFF VERTICAL");
  else if (planeChoice == GLIDER) snprintf(line, sizeof line, "TAKEOFF TOW RELEASE");
  else snprintf(line, sizeof line, "TAKEOFF ROLL APPROX %.0f M", rollDistance);
  text(s, 20, 136, line, 1, C_WHITE);
  if (glide > 0) {
    snprintf(line, sizeof line, "POWER-OFF GLIDE APPROX %.0f:1", glide);
    text(s, 20, 153, line, 1, C_WHITE);
  }
  textC(s, CX, 198, "TAP NEXT AIRCRAFT", 1, C_WHITE);
  menuFooter(s, hold, wear.tyres || wear.brakes ? "REPAIR" : "BACK");
}

static void drawDebrief(Strip &s, float hold) {
  menuBackground(s);
  menuHeader(s, "LANDING DEBRIEF", PLANES[sim.plane].name, nullptr);
  if (approachReady) {
    constexpr int left = 34, right = W - 28, top = 63, bottom = 183;
    const float units = sim.units ? 1.944f : 3.6f;
    float speedMax = 40, sinkMax = 2;
    for (int i = 0; i < approachCount; ++i) {
      const auto &point = approachSamples[(approachHead + 80 - approachCount + i) % 80];
      speedMax = fmaxf(speedMax, point.speed * units);
      sinkMax = fmaxf(sinkMax, fabsf(point.sink));
    }
    speedMax = ceilf(speedMax / 20) * 20;
    sinkMax = ceilf(sinkMax);
    uint16_t blue = RGB(100, 205, 255), orange = RGB(255, 156, 79);
    text(s, left, 42, sim.units ? "AIRSPEED KT" : "AIRSPEED KM/H", 1, blue);
    text(s, right - textW("SINK M/S", 1), 42, "SINK M/S", 1, orange);
    outlineRect(s, left, top, right - left + 1, bottom - top + 1, 1, MN_EDGE);
    char label[12];
    snprintf(label, sizeof label, "%.0f", speedMax);
    text(s, 4, top, label, 1, blue);
    snprintf(label, sizeof label, "%.0f", sinkMax);
    text(s, right + 5, top, label, 1, orange);
    text(s, 20, bottom, "0", 1, blue);
    text(s, right + 5, bottom, "0", 1, orange);
    text(s, left, 189, "-20S", 1, MN_DIM);
    text(s, right - textW("TOUCHDOWN", 1), 189, "TOUCHDOWN", 1, MN_DIM);
    int px = 0, pv = 0, ps = 0;
    int flareX = -1;
    for (int i = 0; i < approachCount; ++i) {
      const auto &point = approachSamples[(approachHead + 80 - approachCount + i) % 80];
      int x = right - (right - left) * (approachCount - 1 - i) / 80;
      int v = bottom - (int)((bottom - top) * point.speed * units / speedMax);
      int sink = bottom - (int)((bottom - top) * fmaxf(0, point.sink) / sinkMax);
      if (i) {
        thickLine(s, px, pv, x, v, 1, blue);
        thickLine(s, px, ps, x, sink, 1, orange);
      }
      if (point.flare) flareX = x;
      px = x; pv = v; ps = sink;
    }
    if (flareX >= 0) {
      fillRect(s, flareX, top, 1, bottom - top, C_YELLOW);
      text(s, min(flareX, right - textW("FLARE", 1)), top + 4, "FLARE", 1, C_YELLOW);
    }
    snprintf(label, sizeof label, "%d PTS", sim.score);
    textC(s, CX, 207, label, 1, C_WHITE);
    menuFooter(s, hold, "CONTINUE");
    return;
  }
  char value[36];
  float tx, ty; int dir;
  legDest(sim, tx, ty, dir);
  auto row = [&](int y, const char *label, const char *val) {
    fillRect(s, 12, y, W - 24, 18, MN_CARD);
    text(s, 20, y + 5, label, 1, MN_DIM);
    text(s, W - 20 - textW(val, 1), y + 5, val, 1, C_WHITE);
  };
  snprintf(value, sizeof value, "%.0f %s", sim.tdSpeed * (sim.units ? 1.944f : 3.6f), sim.units ? "KT" : "KM/H");
  row(44, "TOUCHDOWN SPEED", value);
  snprintf(value, sizeof value, "%.1f M/S   +%d", -sim.tdVs, sim.landSinkPoints);
  row(65, "SINK RATE", value);
  snprintf(value, sizeof value, "%.1f M   +%d", fabsf(sim.tdWX - tx), sim.landCenterPoints);
  row(86, "CENTRELINE OFFSET", value);
  snprintf(value, sizeof value, "+%d", sim.landZonePoints); row(107, "TOUCHDOWN ZONE", value);
  snprintf(value, sizeof value, "-%d", sim.landPenalties); row(128, "PENALTIES", value);
  snprintf(value, sizeof value, "%d POINTS", sim.score);
  textC(s, CX, 169, value, 3, C_YELLOW);
  if (hold > 0) menuFooter(s, hold, "CONTINUE");
  else textC(s, CX, 228, "HOLD TO CONTINUE", 1, C_YELLOW);
}


static float applyDeadZone(float angle) {
  return copysignf(fmaxf(0, fabsf(angle) - DEAD_DEGREES[deadZone]), angle);
}


static void updateCameraOrbit(float yawRate, float dt) {
  if (screen == FLIGHT) simOrbitCamera(sim, roll, pitch, yawRate, dt);
}

// ---- freeplay resume: where you were when you left (cleared by a crash)
struct ResumeData { uint32_t magic, seed; uint8_t plane, location; float x, y, h, yaw, v, tod; };
static const uint32_t RESUME_MAGIC_V1 = 0x52534D31;
static const uint32_t RESUME_MAGIC = 0x52534D32;
static void saveResume() {
  if (sim.mode != FREEPLAY || sim.phase != P_AIR) return;
  ResumeData r = {RESUME_MAGIC, sim.seed, sim.plane, sim.location, sim.x, sim.y, sim.h, sim.yaw, sim.v, sim.tod};
  prefs.putBytes("resume", &r, sizeof r);
}
static void clearResume() { prefs.remove("resume"); }

static void startFlight(uint8_t mission = 0, bool quick = false, bool loadApproach = false) {
  sim.plane = planeChoice;
  if (modeChoice == MISSION && mission >= M_BB_POWER && mission <= M_BB_REJECT &&
      (sim.plane == HELICOPTER || sim.plane == GLIDER)) sim.plane = TWINJET;
  sim.cam = CAM_CHASE;
  sim.camOrbit = 0;
  sim.mode = modeChoice;
  sim.longHaul = haulChoice && modeChoice == ROUTE && !quick;
  if (sim.longHaul && (sim.plane == HELICOPTER || sim.plane == GLIDER)) sim.plane = TWINJET;  // needs range
  sim.homeLand = menu.location;
  sim.mission = mission;
  sim.lvl = 0;  // landing practice starts at the first approach
  sim.skipPushback = menu.skipPushback;
  sim.emergOn = menu.emergOn;
  sim.wxChoice = menu.wxSel;
  sim.clockStop = menu.clockStop;
  sim.approachCoach = approachCoach;
  sim.mapMode = mapMode;
  sim.navReadout = navReadout;
  sim.season = menu.season;
  sim.approach = menu.approach;
  sim.manualPower = manualPower && !contest.active;
  sim.apEnabled = autopilotEnabled;
  sim.location = menu.location;
  sim.jobsOn = menu.jobs;
  sim.units = menu.units;
  sim.livery = 0;
  sim.tod = TIMES[menu.timeSel].hour / 24;  // simReset keeps it
  if (sim.mode == MISSION) sim.rng = esp_random();
  if (sim.mode == MISSION && mission == M_GATE_RUSH) sim.rng = 0x5EED1234;  // same course every time: race your ghost
  if (sim.mode == MISSION && mission == M_DAILY) {
    sim.day = currentDailyDay;
    sim.rng = 0xDA11 + sim.day * 7919;
  }
  if (sim.mode == MISSION && mission == M_WEEKLY) {
    sim.day = currentDailyDay ? (currentDailyDay + 3) / 7 : 0;
    sim.rng = 0x7A45u + sim.day * 7919u;
    if (sim.plane == HELICOPTER) sim.plane = TURBOPROP;
  }
  if (sim.mode == MISSION && (mission == M_LANDING_GHOST || mission == M_SHORT)) {
    if (sim.plane == HELICOPTER) sim.plane = TURBOPROP;
    if (mission == M_LANDING_GHOST) {
      sim.location = LOC_CLASSIC;
      sim.rng = 0x1A4Du;
      sim.wxChoice = WX_CLEAR + 1;
    }
  }
  if (sim.mode == MISSION && mission == M_CUSTOM) {
    sim.customFrom = savedRoute.from;
    sim.customTo = savedRoute.to;
    sim.plane = savedRoute.plane;
    sim.wxChoice = savedRoute.weather + 1;
    sim.location = LOC_CLASSIC;
    sim.rng = 0xC0570u;
  }
  if (missionIs(sim, M_BUSH)) {
    sim.plane = planeChoice == SEAPLANE ? SEAPLANE : TURBOPROP;
    sim.location = LOC_CLASSIC;
    sim.rng = 0xB057u;
    sim.wxChoice = WX_CLEAR + 1;
  }
  if ((missionIs(sim, M_GO_AROUND) || missionIs(sim, M_PRECISION) || missionIs(sim, M_FUEL)) &&
      sim.plane == HELICOPTER) sim.plane = TURBOPROP;
  if (missionIs(sim, M_FUEL) && sim.plane == GLIDER) sim.plane = TURBOPROP;
  if (missionIs(sim, M_TOUCH_GO) && (sim.plane == HELICOPTER || sim.plane == GLIDER))
    sim.plane = TURBOPROP;
  if (missionIs(sim, M_RIVER_RUN) && (sim.plane == HELICOPTER || sim.plane == GLIDER))
    sim.plane = TURBOPROP;
  if (missionIs(sim, M_PHOTO_SURVEY) || missionIs(sim, M_AIRSHOW)) {
    if (sim.plane == HELICOPTER || sim.plane == GLIDER)
      sim.plane = missionIs(sim, M_AIRSHOW) ? BUSINESS_JET : TURBOPROP;
    sim.apEnabled = false;
  }
  if (missionIs(sim, M_HELIPADS) || missionIs(sim, M_THERMAL) || missionIs(sim, M_ISLAND_SHUTTLE) ||
      missionIs(sim, M_THERMAL_XC) || missionIs(sim, M_AIRSHOW) || missionIs(sim, M_PHOTO_SURVEY)) {
    sim.location = LOC_CLASSIC;
    sim.wxChoice = WX_CLEAR + 1;
    sim.rng = 0xAA130u + mission;
  }
  if (sim.mode == MISSION && mission >= M_SLING && mission < MISSION_COUNT) {
    sim.manualPower = false;
    sim.apEnabled = false;
    sim.location = LOC_CLASSIC;
    if (mission != M_GAUGE && mission != M_CHECKLIST) sim.rng = 0x953E0u + mission;
  }
  if (sim.mode == FREEPLAY || sim.longHaul) sim.rng = esp_random();
  const Parking &stand = parking[sim.plane][sim.location];
  bool parked = !spotSetup && sim.mode == FREEPLAY && stand.valid && stand.airport < MAX_AIRPORTS;
  ResumeData rs;
  bool resume = !spotSetup && sim.mode == FREEPLAY && prefs.getBytes("resume", &rs, sizeof rs) == sizeof rs && rs.plane == sim.plane &&
                ((rs.magic == RESUME_MAGIC && rs.location == sim.location) ||
                 (rs.magic == RESUME_MAGIC_V1 && sim.location == LOC_CLASSIC));
  if (resume) sim.rng = rs.seed;  // the same map as last time
  else if (parked) sim.rng = stand.seed;
  else if (quick) sim.rng = quickFlight.seed;
  if (loadApproach) {
    sim.rng = bookmark.seed;
    sim.location = (Location)bookmark.map;
    sim.approach = bookmark.runway;
    sim.wxChoice = bookmark.weather + 1;
    sim.tod = bookmark.time;
  }
  sim.tyreWear = sim.brakeWear = 0;
  simReset(sim);
  if (loadApproach) {
    placeAir(sim, bookmark.x, bookmark.y, bookmark.altitude, bookmark.yaw, bookmark.speed);
  }
  if (sim.mode == FREEPLAY || sim.mode == ROUTE) {
    sim.tyreWear = fleetWear[sim.plane].tyres;
    sim.brakeWear = fleetWear[sim.plane].brakes;
  }
  uint8_t paint = loadApproach ? bookmark.paint : quick ? quickFlight.paint : aircraftLiveries[sim.plane];
  if (liveryUnlocked(menu, paint)) sim.livery = paint;
  recentFlightStart = sim.cntAir;
  trimActive = false;
  checkpointHead = checkpointCount = 0;
  checkpointClock = 0;
  recordsLandings = sim.cntLanding;
  recordsCrashes = sim.cntCrash;
  stopPending = false;
  if (resume) {  // carry on from where you left off
    placeAir(sim, rs.x, rs.y, rs.h, rs.yaw, rs.v);
    sim.tod = rs.tod;
    atcSay(sim, "RESUMED WHERE YOU LEFT OFF");
  }
  else if (parked && stand.airport < airportCount(sim)) {
    startPushback(sim, stand.airport, 0);  // from the gate, or lined up on the runway if pushback is skipped
  } else if (quick && quickFlight.airport < airportCount(sim)) {
    startPushback(sim, quickFlight.airport, 0);
  }
  if (!spotSetup && !contest.active && !sim.longHaul) {
    QuickFlight next = {sim.plane, sim.livery, (uint8_t)sim.location, sim.ap, sim.seed};
    if (!quickReady || next.plane != quickFlight.plane || next.paint != quickFlight.paint ||
        next.location != quickFlight.location || next.airport != quickFlight.airport || next.seed != quickFlight.seed) {
      quickFlight = next;
      quickReady = prefs.putBytes("quickFlight", &quickFlight, sizeof quickFlight) == sizeof quickFlight;
    }
  }
  approachHead = approachCount = 0;
  approachClock = 0;
  approachReady = flareRecorded = flarePending = false;
  beginTrack();
  pendingPhoto = PHOTO_NONE;
  replayPhoto = false;
  departureCount = 0;
  departureClock = 0;
  recordDeparture = false;
  showSampleCount = 0;
  nextShowSample = 0;
  if (sim.phase == P_AIR) trackPoint();
  screen = FLIGHT;
}

// Menus: tap = next option, hold = select. In flight: tap = camera, hold = back to the horizon.
static void startSpotting() {
  spottingAirport = menu.spotAirport;
  startFlight();
  sim.spotting = true;
  sim.ap = spottingAirport;
  sim.cam = CAM_FAR;
  sim.phase = P_TAXI;
  sim.x = sim.airports[spottingAirport].x;
  sim.y = sim.airports[spottingAirport].y + 304;
  sim.spotYaw = -1.0f;
  sim.spotPitch = -0.14f;
  spottingPhotoT = 0;
  spottingTarget = -1;
  screen = SPOTTING;
}

static void drawSpotting(Strip &s) {
  drawSim(s, view);
  char airport[25];
  snprintf(airport, sizeof airport, "%s TOWER", airportName(sim, spottingAirport));
  textO(s, 8, 8, airport, 2, C_WHITE);
  textO(s, 8, H - 16, "TAP TRACK   2X PHOTO   HOLD BACK", 1, C_WHITE);
  if (spottingTarget >= 0) {
    const auto &a = sim.ai[spottingTarget];
    const char *destination = a.state == AI_PARKED ? "PARKED" : airportName(sim, a.dap);
    char info[54];
    snprintf(info, sizeof info, "AIR %d  %s", aiCallsign(spottingTarget), PLANES[a.type].name);
    textO(s, 8, 46, info, 1, C_YELLOW);
    textO(s, 8, 57, destination, 1, C_WHITE);
  } else textO(s, 8, 46, "TILT TO PAN", 1, C_WHITE);
  if (spottingPhotoT > 0) textO(s, 8, 30, spottingPhotoSaved ? "SAVED TO LOGBOOK" : "PHOTO SAVE FAILED", 1, C_YELLOW);
}

static void startContestTurn() {
  sim.rng = 0x1A4D1234;  // the same scenery and starting conditions for both pilots
  sim.best = 0;
  startFlight();
}
static bool contestOver() {
  return contest.wins[0] == 3 || contest.wins[1] == 3;
}

static void drawPause(Strip &s, float hold) {
  menuBackground(s);
  menuHeader(s, "FLIGHT PAUSED", "", nullptr);
  char degrees[10];
  snprintf(degrees, sizeof degrees, "%d DEG", (int)DEAD_DEGREES[deadZone]);
  const char *labels[] = {"RESUME", "SKIP TAXI", "TILT SENSITIVITY", "DEAD ZONE", "POWER AND BRAKES", "AUTOPILOT",
                          "APPROACH COACH", "MAP VIEW", "NAV READOUT", "SOUND", "SET LEVEL", "PITCH TRIM", "FLIGHT TOOLS", "LANDING DEBRIEF", "EXIT TO HORIZON"};
  const char *values[] = {"", canSkipTaxi(sim) ? (sim.phase == P_PUSHBACK ? "TO RUNWAY" : "TO STAND") : "ON THE GROUND", CTRL_NAME[menu.ctrl], degrees, sim.manualPower ? "MANUAL" : "AUTO",
                          sim.apEnabled ? "AUTO HOLD" : "OFF", approachCoach ? "ON" : "OFF",
                          mapMode == 1 ? "LOCAL 5 KM" : mapMode == 2 ? "OFF" : "FULL MAP",
                          navReadout ? "ON" : "OFF", soundOn ? "ON" : "OFF", "KEEP STILL", trimActive ? "CLEAR" : sim.phase == P_AIR && sim.plane != HELICOPTER ? "SET AT CURRENT TILT" : "SET IN FLIGHT", "", approachReady ? "VIEW" : "NO DATA", ""};
  for (int i = 0; i < PAUSE_COUNT; i++) {
    int y = 30 + i * 12;
    bool on = pauseItem == i;
    fillRect(s, 12, y, W - 24, 11, on ? MN_CARD_ON : MN_CARD);
    outlineRect(s, 12, y, W - 24, 11, 1, on ? C_YELLOW : MN_EDGE);
    text(s, 20, y + 2, labels[i], 1, on ? C_WHITE : MN_DIM);
    text(s, W - 20 - textW(values[i], 1), y + 2, values[i], 1, on ? C_YELLOW : MN_DIM);
  }
  menuFooter(s, hold, (pauseItem >= PAUSE_SENS && pauseItem <= PAUSE_SOUND) ? "CHANGE" : "SELECT");
}

static void drawContest(Strip &s, float hold) {
  menuBackground(s);
  menuHeader(s, "LANDING CONTEST", "FIRST TO 3", nullptr);
  for (int i = 0; i < 2; i++) {
    int x = 12 + i * 152;
    fillRect(s, x, 56, 144, 88, MN_CARD);
    outlineRect(s, x, 56, 144, 88, 1, contest.pilot == i ? C_YELLOW : MN_EDGE);
    char label[20];
    snprintf(label, sizeof label, "PILOT %d", i + 1);
    textC(s, x + 72, 65, label, 2, C_WHITE);
    snprintf(label, sizeof label, "%d WINS", contest.wins[i]);
    textC(s, x + 72, 93, label, 2, C_YELLOW);
    snprintf(label, sizeof label, contest.scores[i] >= 0 ? "%d POINTS" : "AWAITING TURN", contest.scores[i]);
    textC(s, x + 72, 124, label, 1, MN_DIM);
  }
  char next[30];
  if (contestOver()) snprintf(next, sizeof next, "PILOT %d WINS!", contest.wins[0] == 3 ? 1 : 2);
  else if (contest.result) {
    int a = contest.scores[0], b = contest.scores[1];
    if (a == b) snprintf(next, sizeof next, "TIED ROUND");
    else snprintf(next, sizeof next, "PILOT %d WINS THE ROUND", a > b ? 1 : 2);
  } else snprintf(next, sizeof next, "PASS TO PILOT %d", contest.pilot + 1);
  textC(s, W / 2, 166, next, 2, C_WHITE);
  if (hold > 0) menuFooter(s, hold, contestOver() ? "EXIT" : "CONTINUE");
  else textC(s, W / 2, 228, contestOver() ? "HOLD TO EXIT" : "HOLD TO CONTINUE", 1, C_YELLOW);
}

static void requestRadio(bool landing) {
  int airport = radioRunway / 2;
  const char *runway = radioRunway & 1 ? "18" : "36";
  const auto &field = sim.airports[airport];
  sim.radioRunway = radioRunway + 1;
  if (landing) {
    if (sim.phase != P_AIR) atcSay(sim, "TOWER: LANDING REQUEST AIRBORNE ONLY");
    else if (hypotf(sim.x - field.x, sim.y - field.y - RWY_LEN / 2) > 8500)
      atcSay(sim, "TOWER: RWY %s REPORT WITHIN 8 KM", runway);
    else if (runwayBusy(sim, airport, -1)) atcSay(sim, "TOWER: RWY %s TRAFFIC, CONTINUE", runway);
    else {
      sim.landClr = airport;
      atcSay(sim, "TOWER: RWY %s CLEARED TO LAND", runway);
    }
  } else if (sim.phase != P_PUSHBACK && sim.phase != P_TAKEOFF && sim.phase != P_TAXI) {
    atcSay(sim, "TOWER: DEPARTURE REQUEST ON GROUND");
  } else if (airport != sim.ap) {
    atcSay(sim, "TOWER: REQUEST YOUR CURRENT AIRPORT");
  } else if (runwayBusy(sim, airport, -1)) {
    atcSay(sim, "TOWER: RWY %s HOLD SHORT", runway);
  } else if (sim.phase == P_PUSHBACK && sim.wi == 0 && sim.pb < 2) {
    sim.tyaw = radioRunway & 1 ? (float)M_PI : 0;
    const auto &layout = AIRPORT_LAYOUTS[airport];
    sim.wpy[0] = sim.wpy[1] = field.y + ((radioRunway & 1) ? layout.takeoffSouth : layout.takeoffNorth);
    atcSay(sim, "TOWER: TAXI TO RWY %s", runway);
  } else if ((cosf(sim.yaw) < 0) != bool(radioRunway & 1)) {
    atcSay(sim, "TOWER: TAXI TO RWY %s WHEN READY", runway);
  } else {
    atcSay(sim, "TOWER: RWY %s CLEARED TAKEOFF", runway);
  }
  screen = FLIGHT;
}

static void saveApproach() {
  if (sim.phase != P_AIR || (sim.mode != FREEPLAY && sim.mode != LANDING) || contest.active) {
    flashMsg(sim, "SAVE IN FREEPLAY OR LANDING PRACTICE", false);
    screen = FLIGHT;
    return;
  }
  uint8_t runway = sim.approach;
  if (sim.mode == FREEPLAY) {
    int nearest = 0;
    float best = INFINITY;
    for (int i = 0; i < airportCount(sim); ++i) {
      const auto &a = sim.airports[i];
      float distance = hypotf(sim.x - a.x, sim.y - a.y - RWY_LEN / 2);
      if (distance < best) { best = distance; nearest = i; }
    }
    runway = sim.radioRunway ? sim.radioRunway - 1 : nearest * 2 + (cosf(sim.yaw) < 0);
  }
  bookmark = {sim.seed, sim.x, sim.y, sim.h, sim.yaw, sim.v, sim.tod, sim.plane, sim.livery,
              (uint8_t)sim.location, runway, sim.weather};
  bookmarkReady = prefs.putBytes("approachSave", &bookmark, sizeof bookmark) == sizeof bookmark;
  flashMsg(sim, bookmarkReady ? "APPROACH SAVED" : "APPROACH SAVE FAILED", bookmarkReady);
  screen = FLIGHT;
}

static void bootAction(bool hold) {
  play(hold ? TUNE_SELECT : TUNE_TAP);
  switch (screen) {
    case HORIZON:
      if (hold && quickReady) {
        planeChoice = quickFlight.plane;
        menu.location = (Location)quickFlight.location;
        contest = {};
        contestSetup = spotSetup = false;
        modeChoice = FREEPLAY;
        startFlight(0, true);
      } else screen = PLANE_MENU;
      break;
    case PLANE_MENU:
      if (hold) {
        screen = MODE_MENU;
        menu.item = spotSetup ? ITEM_SPOT : contestSetup ? ITEM_CONTEST : modeChoice == FREEPLAY ? ITEM_FREEPLAY : modeChoice == MISSION ? ITEM_MISSION
                  : modeChoice == LANDING ? ITEM_LANDING : haulChoice ? ITEM_HAUL : ITEM_ROUTE;
      } else {
        planeChoice = (planeChoice + 1) % PLANE_COUNT;
        menu.livery = aircraftLiveries[planeChoice];
      }
      break;
    case MODE_MENU:
      if (!hold) {
        menu.item = (menu.item + 1) % ITEM_COUNT;
      } else if (menu.item == ITEM_BACK) {
        screen = PLANE_MENU;
      } else if (menu.item == ITEM_PUSHBACK) {  // toggle, stay on this screen
        menu.skipPushback = !menu.skipPushback;
        prefs.putBool("skippb", menu.skipPushback);
      } else if (menu.item == ITEM_EMERG) {  // freeplay emergencies on/off
        menu.emergOn = !menu.emergOn;
        prefs.putBool("emerg", menu.emergOn);
      } else if (menu.item == ITEM_LOG) {
        screen = LOG_MENU;
        menu.logPage = 0;
      } else if (menu.item == ITEM_HANGAR) {
        screen = HANGAR;
      } else if (menu.item == ITEM_REEL) {
        startReel();
      } else if (menu.item == ITEM_SPOT) {
        spotSetup = true;
        contestSetup = false;
        modeChoice = FREEPLAY;
        pendingMission = -1;
        menu.sitem = SET_START;
        screen = SETUP_MENU;
      } else if (menu.item == ITEM_CONTEST) {
        spotSetup = false;
        modeChoice = LANDING;
        contestSetup = true;
        pendingMission = -1;
        menu.sitem = SET_START;
        screen = SETUP_MENU;
      } else if (menu.item == ITEM_MISSION) {
        spotSetup = false;
        contestSetup = false;
        modeChoice = MISSION;
        screen = MISSION_MENU;
      } else {
        static const FlightMode MODES[] = {ROUTE, FREEPLAY, MISSION, LANDING};
        contestSetup = false;
        spotSetup = false;
        haulChoice = menu.item == ITEM_HAUL;
        modeChoice = haulChoice ? ROUTE : MODES[menu.item];
        pendingMission = -1;
        menu.sitem = SET_START;
        screen = SETUP_MENU;
      }
      break;
    case MISSION_MENU:
      if (!hold) {
        float bank = swapAxes ? pitch : roll;
        if (flipRoll) bank = -bank;
        int step = bank > 24 ? 5 : bank < -24 ? -5 : 1;
        menu.mitem = (menu.mitem + step + MISSION_ITEMS) % MISSION_ITEMS;
      }
      else if (menu.mitem == MISSION_COUNT) screen = MODE_MENU;
      else if (menu.mitem == M_CUSTOM) {
        draftRoute = savedRoute;
        routeField = ROUTE_FROM;
        screen = ROUTE_BUILDER;
      }
      else { pendingMission = menu.mitem; menu.sitem = SET_START; screen = SETUP_MENU; }
      break;
    case ROUTE_BUILDER:
      if (!hold) { routeField = (routeField + 1) % ROUTE_FIELDS; break; }
      switch (routeField) {
        case ROUTE_FROM:
          do draftRoute.from = (draftRoute.from + 1) % 4; while (draftRoute.from == draftRoute.to);
          break;
        case ROUTE_TO:
          do draftRoute.to = (draftRoute.to + 1) % 4; while (draftRoute.to == draftRoute.from);
          break;
        case ROUTE_PLANE:
          do draftRoute.plane = (draftRoute.plane + 1) % PLANE_COUNT; while (draftRoute.plane == HELICOPTER);
          break;
        case ROUTE_WEATHER: draftRoute.weather = (draftRoute.weather + 1) % WX_COUNT; break;
        case ROUTE_SAVE:
        case ROUTE_FLY:
          if (prefs.putBytes("customRoute", &draftRoute, sizeof draftRoute) == sizeof draftRoute) {
            savedRoute = draftRoute;
            if (routeField == ROUTE_FLY) startFlight(M_CUSTOM);
            else screen = MISSION_MENU;
          }
          break;
        case ROUTE_CANCEL: screen = MISSION_MENU; break;
      }
      break;
    case SETUP_MENU:  // tap = next row, hold = change it / start / back
      if (!hold) {
        menu.sitem = (menu.sitem + 1) % SET_COUNT;
        if (menu.sitem == SET_APPROACH && modeChoice != LANDING && !spotSetup) menu.sitem = SET_START;
        break;
      }
      switch (menu.sitem) {
        case SET_TIME: menu.timeSel = (menu.timeSel + 1) % TIME_COUNT; prefs.putUChar("tsel", menu.timeSel); break;
        case SET_WEATHER: menu.wxSel = (menu.wxSel + 1) % (WX_COUNT + 1); prefs.putUChar("wsel", menu.wxSel); break;
        case SET_CLOCK: menu.clockStop = !menu.clockStop; prefs.putBool("clk", menu.clockStop); break;
        case SET_LOCATION:
          menu.location = (Location)((menu.location + 1) % LOC_COUNT);
          prefs.putUChar("location", menu.location);
          break;
        case SET_SEASON: menu.season = (menu.season + 1) % 4; prefs.putUChar("seas", menu.season); break;
        case SET_CONTROLS: menu.ctrl = (menu.ctrl + 1) % 6; prefs.putUChar("ctrl", menu.ctrl); break;
        case SET_JOBS: menu.jobs = !menu.jobs; prefs.putBool("jobs", menu.jobs); break;
        case SET_UNITS: menu.units = !menu.units; prefs.putBool("units", menu.units); break;
        case SET_LIVERY:  // next livery you've unlocked
          do menu.livery = (menu.livery + 1) % LIVERY_COUNT; while (!liveryUnlocked(menu, menu.livery));
          aircraftLiveries[planeChoice] = menu.livery;
          prefs.putBytes("planeLiv", aircraftLiveries, sizeof aircraftLiveries);
          break;
        case SET_APPROACH:
          if (spotSetup) menu.spotAirport = (menu.spotAirport + 1) % MAX_AIRPORTS;
          else {
            menu.approach = (menu.approach + 1) % APPROACH_COUNT;
            prefs.putUChar("approach", menu.approach);
          }
          break;
        case SET_START:
          if (spotSetup) startSpotting();
          else if (contestSetup) {
            contest = {true, false, 0, {0, 0}, {-1, -1}};
            screen = CONTEST_BOARD;
          } else {
            startFlight(pendingMission < 0 ? 0 : pendingMission);
          }
          break;
        default: screen = pendingMission < 0 ? MODE_MENU : MISSION_MENU; break;
      }
      break;
    case LOG_MENU:
      if (hold) { screen = MODE_MENU; menu.logPage = 0; }
      else if (menu.logPage == 1) menu.logPage = 4;
      else if (menu.logPage == 4) menu.logPage = 5;
      else if (menu.logPage == 5) { menu.logPage = 2; photoPage = 0; loadPhoto(); }
      else if (menu.logPage == 2 && photoPage + 1 < PHOTO_SLOTS && photoPage + 1 < photoSequence) {
        photoPage++;
        loadPhoto();
      } else if (menu.logPage == 3) menu.logPage = 6;
      else if (menu.logPage >= 6 && menu.logPage < 9) ++menu.logPage;
      else if (menu.logPage == 9) menu.logPage = 0;
      else ++menu.logPage;
      break;
    case FLIGHT:
      if (sim.phase == P_CRASHED && !sim.replay && !contest.active &&
          (!hold || (practiceRewind() && checkpointCount))) {
        if (hold) rewindFlight();
        else screen = BLACK_BOX;
      } else if (sim.replay) {
        if (hold) sim.replayT = sim.replayLen;
        else sim.replayCam = (sim.replayCam + 1) % REPLAY_CAM_COUNT;
      } else if (hold && failureLive(sim) && sim.phase == P_AIR) {  // straight to the control that deals with it
        deckItem = DECK_FAILURE;
        screen = DECK_MENU;
      } else if (hold) {
        pauseItem = PAUSE_RESUME;
        screen = PAUSE_MENU;
      } else if (extraTap(sim)) {
        break;
      } else if (missionIs(sim, M_PHOTO_SURVEY) && sim.phase == P_AIR) {
        pendingPhoto = PHOTO_SURVEY;
      } else if (missionIs(sim, M_AIRSHOW) && (sim.phase == P_PARKED || sim.phase == P_CRASHED) &&
                 reelReady && showSampleCount > 1) {
        startReel(MISSION_MENU);
      } else if (sim.mode == MISSION && sim.mission == M_BB_REJECT && sim.phase == P_TAKEOFF) {
        if (sim.mtime >= 2) sim.rejectBraking = true;
      } else if (sim.manualPower && manualPowerAvailable(sim) &&
                 (sim.phase == P_AIR || sim.phase == P_TAKEOFF || sim.phase == P_ROLLOUT)) {
        if (sim.phase == P_ROLLOUT) sim.brakeNotch = (sim.brakeNotch + 1) % 3;
        else sim.thrustNotch = (sim.thrustNotch + 1) % 5;
      } else simNextCam(sim);
      break;
    case PAUSE_MENU:
      if (!hold) { pauseItem = (pauseItem + 1) % PAUSE_COUNT; break; }
      switch (pauseItem) {
        case PAUSE_RESUME: screen = FLIGHT; break;
        case PAUSE_SKIP_TAXI: if (!contest.active && skipTaxi(sim)) screen = FLIGHT; break;
        case PAUSE_SENS: menu.ctrl = (menu.ctrl + 1) % 6; prefs.putUChar("ctrl", menu.ctrl); break;
        case PAUSE_DEAD: deadZone = (deadZone + 1) % (sizeof DEAD_DEGREES / sizeof DEAD_DEGREES[0]);
                         prefs.putUChar("dead", deadZone); break;
        case PAUSE_POWER:
          if (!contest.active && manualPowerAvailable(sim)) {
            manualPower = !manualPower;
            sim.manualPower = manualPower;
            sim.thrustNotch = sim.phase == P_TAKEOFF ? 4 : 2;
            sim.brakeNotch = 2;
            prefs.putBool("manualPwr", manualPower);
          }
          break;
        case PAUSE_AP:
          autopilotEnabled = !autopilotEnabled;
          sim.apEnabled = autopilotEnabled;
          sim.apOn = false;
          sim.apStill = 0;
          prefs.putBool("apEnabled", autopilotEnabled);
          break;
        case PAUSE_COACH:
          approachCoach = !approachCoach;
          sim.approachCoach = approachCoach;
          prefs.putBool("coach", approachCoach);
          break;
        case PAUSE_MAP:
          mapMode = (mapMode + 1) % 3;
          sim.mapMode = mapMode;
          prefs.putUChar("mapMode", mapMode);
          break;
        case PAUSE_NAV:
          navReadout = !navReadout;
          sim.navReadout = navReadout;
          prefs.putBool("navReadout", navReadout);
          break;
        case PAUSE_SOUND:
          soundOn = !soundOn;
          if (!soundOn) soundOff();
          prefs.putBool("sound", soundOn);
          break;
        case PAUSE_TRIM:
          if (trimActive) trimActive = false;
          else if (sim.phase == P_AIR && sim.plane != HELICOPTER) {
            trimPitch = (swapAxes ? roll : pitch) * (flipPitch ? -1 : 1);
            trimPitch = fmaxf(-25, fminf(25, trimPitch));
            trimActive = true;
          }
          break;
        case PAUSE_LEVEL: message("Setting level", "Keep the sensor still"); setLevel(); break;
        case PAUSE_TOOLS: toolItem = TOOL_HOOD; screen = FLIGHT_TOOLS; break;
        case PAUSE_DEBRIEF:
          if (approachReady) { debriefBack = PAUSE_MENU; screen = DEBRIEF; }
          break;
        case PAUSE_EXIT: saveResume(); logTrack(); if (!sim.replay && !flightTrack.touchdown) saveReel(false); contest.active = false; screen = HORIZON; break;
      }
      break;
    case FLIGHT_TOOLS:
      if (!hold) { toolItem = (toolItem + 1) % TOOL_COUNT; break; }
      switch (toolItem) {
        case TOOL_HOOD:
          if (sim.mode == FREEPLAY || sim.mode == LANDING) {
            sim.hood = !sim.hood;
            if (sim.hood) sim.cam = CAM_COCKPIT;
            screen = FLIGHT;
          }
          break;
        case TOOL_SAVE: saveApproach(); break;
        case TOOL_LOAD:
          if (bookmarkReady && !contest.active) {
            planeChoice = bookmark.plane;
            modeChoice = LANDING;
            spotSetup = contestSetup = false;
            startFlight(0, false, true);
          }
          break;
        case TOOL_RADIO:
          if (sim.mode == FREEPLAY || sim.mode == ROUTE || sim.mode == LANDING) {
            radioItem = 0;
            radioRunway = sim.radioRunway ? sim.radioRunway - 1 :
                          sim.ap * 2 + (cosf(sim.yaw) < 0);
            screen = RADIO_MENU;
          }
          break;
        case TOOL_DECK:
          deckItem = DECK_RUNWAY;
          screen = DECK_MENU;
          break;
        case TOOL_BACK: screen = PAUSE_MENU; break;
      }
      break;
    case DECK_MENU:
      if (!hold) { deckItem = (deckItem + 1) % DECK_COUNT; break; }
      switch (deckItem) {
        case DECK_FAILURE: if (failureHandle(sim)) screen = FLIGHT; break;
        case DECK_RUNWAY:
          sim.deckRunway = (sim.deckRunway + 1) % (airportCount(sim) * 2 + 1);
          sim.deckGoAround = false;
          if (sim.deckAP == DECK_APP) sim.deckAP = 0;
          break;
        case DECK_TAXI:
          if (deckHasMapRange()) {
            mapMode = (mapMode + 1) % 3;
            sim.mapMode = mapMode;
            prefs.putUChar("mapMode", mapMode);
          } else if (sim.plane == GLIDER) sim.airbrakes = !sim.airbrakes;
          else sim.deckTaxiCam = !sim.deckTaxiCam;
          break;
        case DECK_WIPERS: if (sim.plane != GLIDER) sim.deckWipers = !sim.deckWipers; break;
        case DECK_AUTOPILOT:
          if (!contest.active) cycleDeckAutopilot(sim);
          break;
        case DECK_GO_AROUND:
          if (sim.deckGoAround) sim.deckGoAround = false;
          else if (!contest.active && startDeckGoAround(sim)) screen = FLIGHT;
          break;
        case DECK_LANDING_LIGHTS: if (sim.plane != GLIDER) sim.deckLights = !sim.deckLights; break;
        case DECK_PANEL_LIGHTS: if (sim.plane != GLIDER) sim.deckDim = !sim.deckDim; break;
        case DECK_RESUME: sim.cam = CAM_COCKPIT; screen = FLIGHT; break;
        case DECK_BACK: screen = FLIGHT_TOOLS; break;
      }
      break;
    case RADIO_MENU:
      if (!hold) radioItem = (radioItem + 1) % 4;
      else if (!radioItem) radioRunway = (radioRunway + 1) % (airportCount(sim) * 2);
      else if (radioItem == 3) screen = FLIGHT_TOOLS;
      else requestRadio(radioItem == 2);
      break;
    case SPOTTING:
      if (hold) { sim.spotting = false; screen = MODE_MENU; }
      else {
        int next = spottingTarget + 1;
        for (; next < sim.nai; ++next) {
          const auto &a = sim.ai[next];
          if (hypotf(a.x - sim.x, a.y - sim.y) < 4500) break;
        }
        spottingTarget = next < sim.nai ? next : -1;
      }
      break;
    case DIRECTOR:
      if (hold) screen = directorBack;
      else if (reelReady && reelDone) startReel(directorBack);
      else if (reelReady) {
        reelManualCamera = true;
        reelScene.replayCam = (reelScene.replayCam + 1) % REPLAY_CAM_COUNT;
      }
      break;
    case BLACK_BOX:
      if (hold && practiceRewind() && checkpointCount) rewindFlight();
      else if (!hold) {
        if (missionIs(sim, M_AIRSHOW) && reelReady && showSampleCount > 1) startReel(MISSION_MENU);
        else screen = FLIGHT;
      }
      break;
    case HANGAR:
      if (!hold) {
        planeChoice = (planeChoice + 1) % PLANE_COUNT;
        menu.livery = aircraftLiveries[planeChoice];
      } else if (fleetWear[planeChoice].tyres || fleetWear[planeChoice].brakes) {
        fleetWear[planeChoice] = {};
        prefs.putBytes("fleetWear", fleetWear, sizeof fleetWear);
      } else screen = MODE_MENU;
      break;
    case DEBRIEF:
      if (!hold) break;
      if (debriefBack == PAUSE_MENU) screen = PAUSE_MENU;
      else if (contest.active) screen = CONTEST_BOARD;
      else { sim.timer = 0; screen = FLIGHT; }
      break;
    case CONTEST_BOARD:
      if (!hold) break;
      if (contestOver()) { contest.active = false; screen = MODE_MENU; break; }
      if (contest.result) {
        contest.result = false;
        contest.pilot = 0;
        contest.scores[0] = contest.scores[1] = -1;
        break;
      }
      startContestTurn();
      break;
  }
}

static void setDailyClock(uint32_t seconds) {
  timeval now = {static_cast<time_t>(seconds), 0};
  settimeofday(&now, nullptr);
}

static void refreshDailyChallenge() {
  time_t now = time(nullptr);
  uint32_t day = now >= MIN_DAILY_TIME ? now / 86400 : 0;
  if (day != currentDailyDay) {
    currentDailyDay = day;
    if (day > storedClock / 86400) {
      if (prefs.putULong("dailyClock", now) == sizeof(uint32_t)) storedClock = now;
    }
    uint32_t week = day ? (day + 3) / 7 : 0;
    snprintf(menu.tourGoal, sizeof menu.tourGoal, "A > %c > %c > %c  |  %u PTS",
             'A' + tourAirport(week, 0), 'A' + tourAirport(week, 1),
             'A' + tourAirport(week, 2), (unsigned)(week == tourBestWeek ? tourBestScore : 0));
    DailyParams d = dailyParams(day);
    snprintf(menu.dailyGoal, sizeof menu.dailyGoal, "LAND AT %c - %s - %s",
             'A' + d.target, TIMES[d.timeSel].name, WX_NAME[d.wx]);
  }
  menu.dailyClaimed = day && lastDailyWin >= day;
}

void setup() {
  Serial.begin(115200);
  lcdInit();

  prefs.begin("horizon", false);
  soundOn = prefs.getBool("sound", true);
  soundBegin();
  bookmarkReady = prefs.getBytesLength("approachSave") == sizeof bookmark &&
                  prefs.getBytes("approachSave", &bookmark, sizeof bookmark) == sizeof bookmark &&
                  bookmark.plane < PLANE_COUNT && bookmark.paint < LIVERY_COUNT &&
                  bookmark.map < LOC_COUNT && bookmark.runway < APPROACH_COUNT && bookmark.weather < WX_COUNT;
  if (prefs.getBytesLength("parking") == sizeof parking) prefs.getBytes("parking", parking, sizeof parking);
  else if (prefs.getBytesLength("parking") == sizeof(Parking) * PLANE_COUNT * OLD_LOC_COUNT) {  // saved before the real places
    Parking old[PLANE_COUNT][OLD_LOC_COUNT];
    prefs.getBytes("parking", old, sizeof old);
    for (int plane = 0; plane < PLANE_COUNT; plane++) memcpy(parking[plane], old[plane], sizeof old[plane]);
  }
  if (prefs.getBytesLength("fleetWear") == sizeof fleetWear) prefs.getBytes("fleetWear", fleetWear, sizeof fleetWear);
  quickReady = prefs.getBytesLength("quickFlight") == sizeof quickFlight &&
               prefs.getBytes("quickFlight", &quickFlight, sizeof quickFlight) == sizeof quickFlight &&
               quickFlight.plane < PLANE_COUNT && quickFlight.paint < LIVERY_COUNT && quickFlight.location < LOC_COUNT;
  flipRoll = prefs.getBool("fr", false); flipPitch = prefs.getBool("fp", false);
  swapAxes = prefs.getBool("sw", false);

  Wire.begin(MPU_SDA, MPU_SCL, 400000);
  Wire.setTimeOut(5);
  message("Looking for MPU6050", "");
  while (!findMpu()) {
    message("MPU6050 not found", "Check VCC/GND/SDA/SCL wiring");
    Serial.println("MPU6050 not found, retrying");
    delay(1000);
  }
  Serial.printf("MPU6050 at 0x%02X\n", mpuAddr);
  mpuWrite(0x6B, 0x00);  // wake
  delay(50);
  mpuWrite(0x1A, 0x02);  // DLPF ~94 Hz (less latency)
  mpuWrite(0x1B, 0x08);  // gyro +-500 dps
  mpuWrite(0x1C, 0x00);  // accel +-2 g

  message("Calibrating gyro", "Keep the sensor still...");
  calibrateGyro();
  setLevel();  // whatever orientation it's in during calibration is level
  savedBest = prefs.getInt("best", 0);
  menu.skipPushback = prefs.getBool("skippb", false);
  menu.timeSel = prefs.getUChar("tsel", 1) % TIME_COUNT;
  menu.wxSel = prefs.getUChar("wsel", 0) % (WX_COUNT + 1);
  menu.location = (Location)(prefs.getUChar("location", LOC_CLASSIC) % LOC_COUNT);
  menu.clockStop = prefs.getBool("clk", false);
  menu.season = prefs.getUChar("seas", 0) % 4;
  menu.ctrl = prefs.getUChar("ctrl", 0) % 6;
  menu.approach = prefs.getUChar("approach", 0) % APPROACH_COUNT;
  manualPower = prefs.getBool("manualPwr", false);
  autopilotEnabled = prefs.getBool("apEnabled", false);
  deadZone = prefs.getUChar("dead", 0) % (sizeof DEAD_DEGREES / sizeof DEAD_DEGREES[0]);
  menu.jobs = prefs.getBool("jobs", false);
  menu.units = prefs.getBool("units", false);
  uint8_t previousLivery = prefs.getUChar("liv", 0) % LIVERY_COUNT;
  if (prefs.getBytes("planeLiv", aircraftLiveries, sizeof aircraftLiveries) != sizeof aircraftLiveries)
    for (auto &paint : aircraftLiveries) paint = previousLivery;
  for (auto &paint : aircraftLiveries) if (paint >= LIVERY_COUNT) paint = 0;
  menu.livery = aircraftLiveries[planeChoice];
  mapMode = prefs.getUChar("mapMode", 0) % 3;
  navReadout = prefs.getBool("navReadout", true);
  menu.log.flights = prefs.getULong("lgF", 0);
  menu.log.landings = prefs.getULong("lgL", 0);
  menu.log.crashes = prefs.getULong("lgC", 0);
  menu.log.airSec = prefs.getULong("lgA", 0);
  menu.log.bestLanding = prefs.getInt("lgB", 0);
  menu.deliveries = prefs.getInt("deliv", 0);
  menu.ach = prefs.getULong("ach", 0);
  menu.tourGold = prefs.getBool("tourGold", false);
  menu.bushGold = prefs.getBool("bushGold", false);
  approachCoach = prefs.getBool("coach", true);
  if (prefs.getBytes("customRoute", &savedRoute, sizeof savedRoute) != sizeof savedRoute ||
      savedRoute.from >= 4 || savedRoute.to >= 4 || savedRoute.from == savedRoute.to ||
      savedRoute.plane >= PLANE_COUNT || savedRoute.plane == HELICOPTER || savedRoute.weather >= WX_COUNT)
    savedRoute = {};
  {  // the passport grew with the real places: older, shorter records still load
    const size_t stored = prefs.getBytesLength("flightRecords");
    flightRecords = {};
    if (stored == sizeof flightRecords || stored == sizeof flightRecords - (LOC_COUNT - OLD_LOC_COUNT))
      prefs.getBytes("flightRecords", &flightRecords, stored);
  }
  if (prefs.getBytes("recentFlights", recentFlights, sizeof recentFlights) != sizeof recentFlights)
    for (auto &f : recentFlights) f = {};
  for (auto &f : recentFlights)
    if (f.plane >= PLANE_COUNT || f.mode > LANDING || f.mission >= MISSION_COUNT || f.result > FLIGHT_CRASHED)
      f = {};
  if (prefs.getBytes("tourMedals", tourMedals, sizeof tourMedals) != sizeof tourMedals)
    for (auto &r : tourMedals) r = {};
  uint64_t tourRecord = prefs.getULong64("tourBest", 0);
  tourBestWeek = tourRecord >> 32;
  tourBestScore = static_cast<uint32_t>(tourRecord);
  if (!tourMedals[0].points && tourBestScore && tourBestScore <= 3000)
    tourMedals[0] = {tourBestWeek, static_cast<uint16_t>(tourBestScore)};
  uint64_t dailyRecord = prefs.getULong64("dailyResult", 0);
  lastDailyWin = dailyRecord >> 32;
  menu.dailyWins = static_cast<uint32_t>(dailyRecord);
  storedClock = prefs.getULong("dailyClock", 0);
  if (storedClock >= MIN_DAILY_TIME) setDailyClock(storedClock);
  snprintf(menu.dailyGoal, sizeof menu.dailyGoal, "SYNC USB CLOCK FOR DAILY REWARDS");
  refreshDailyChallenge();
  // gate rush ghost from flash
  storageReady = LittleFS.begin(true);
  if (storageReady) {
    File landing = LittleFS.open("/landing-ghost.bin", "r");
    if (landing && (landing.read(reinterpret_cast<uint8_t *>(&landingGhost), sizeof landingGhost) != sizeof landingGhost ||
                    landingGhost.count > LANDING_GHOST_MAX || landingGhost.plane >= PLANE_COUNT))
      landingGhost = {};
    landing.close();
    photoSequence = prefs.getULong("photoSeq", 0);
    File track = LittleFS.open("/track.bin", "r");
    if (track) {
      const size_t size = track.size();
      // Legacy tracks ended after the location byte and alignment padding.
      const size_t legacySize = offsetof(FlightTrack, strips);
      if ((size != sizeof loggedTrack && size != legacySize) ||
          track.read(reinterpret_cast<uint8_t *>(&loggedTrack), size) != size ||
          loggedTrack.count > sizeof loggedTrack.points / sizeof loggedTrack.points[0] ||
          loggedTrack.fieldCount > MAX_AIRPORTS || loggedTrack.location >= LOC_COUNT ||
          (size == sizeof loggedTrack && loggedTrack.stripCount > 3)) {
        loggedTrack = {};
      } else if (size == legacySize) {
        loggedTrack.stripCount = 0;
      }
    }
    track.close();
    File f = LittleFS.open("/ghost.bin", "r");
    if (f) {
      int n = 0;
      if (f.read((uint8_t *)&n, sizeof n) == sizeof n && n > 0 && n <= GHOST_MAX &&
          f.read((uint8_t *)&ghostBestGates, sizeof ghostBestGates) == sizeof ghostBestGates &&
          f.read((uint8_t *)&ghostBestTime, sizeof ghostBestTime) == sizeof ghostBestTime &&
          f.read((uint8_t *)ghostGateT, sizeof ghostGateT) == sizeof ghostGateT &&
          f.read((uint8_t *)ghostPlay, sizeof(GhostSample) * n) == (int)(sizeof(GhostSample) * n))
        ghostPlayN = n;
      f.close();
    }
  }
  menu.emergOn = prefs.getBool("emerg", false);
  for (int i = 0; i < MISSION_COUNT; i++) {
    char k[8];
    snprintf(k, sizeof k, "ms%d", i);
    menu.stars[i] = prefs.getUChar(k, 0);
  }
  sim.best = savedBest;
}

static void updateFlightRecords(Phase before, float xBefore, float yBefore) {
  bool changed = false;
  if (recordsCrashes != static_cast<uint32_t>(sim.cntCrash)) {
    recordsCrashes = sim.cntCrash;
    changed = flightRecords.streak != 0;
    flightRecords.streak = 0;
    stopPending = false;
  }
  if (recordsLandings != static_cast<uint32_t>(sim.cntLanding)) {
    recordsLandings = sim.cntLanding;
    uint16_t sink = static_cast<uint16_t>(1 + lroundf(fmaxf(0, -sim.tdVs) * 100));
    uint16_t &best = flightRecords.soft[sim.plane];
    if (!best || sink < best) { best = sink; changed = true; }
    if (flightRecords.streak < UINT16_MAX) ++flightRecords.streak;
    if (flightRecords.streak > flightRecords.bestStreak) flightRecords.bestStreak = flightRecords.streak;
    changed = true;
    int runway = sim.plane == HELICOPTER ? runwayAt(sim, sim.x, sim.y) :
                  sim.onStrip || sim.onWater || sim.onCarrier ? 0 : runwayAt(sim, sim.tdWX, sim.tdWY);
    if (runway > 0 && runway <= airportCount(sim))
      flightRecords.passport[sim.location] |= 1u << (runway - 1);
    stopPending = sim.phase == P_ROLLOUT && !sim.onWater;
    stopDistance = 0;
  }
  if (stopPending && !sim.replay) {
    bool surface = runwayAt(sim, sim.x, sim.y) != 0;
    if (sim.phase == P_CRASHED || sim.phase == P_AIR || sim.phase == P_TAKEOFF ||
        !surface || (sim.phase != P_ROLLOUT && sim.phase != P_TAXI && sim.phase != P_PARKED)) {
      stopPending = false;
    } else {
      if (before == P_ROLLOUT || before == P_TAXI)
        stopDistance += hypotf(sim.x - xBefore, sim.y - yBefore);
      if (sim.v <= 1) {
        uint16_t distance = static_cast<uint16_t>(1 + lroundf(fminf(65534, stopDistance)));
        uint16_t &best = flightRecords.stop[sim.plane];
        if (!best || distance < best) { best = distance; changed = true; }
        stopPending = false;
      }
    }
  }
  if (changed) prefs.putBytes("flightRecords", &flightRecords, sizeof flightRecords);
}

static void recordRecentFlight(FlightResult result) {
  for (int i = 5; i > 0; --i) recentFlights[i] = recentFlights[i - 1];
  uint16_t seconds = (uint16_t)fminf(65535, fmaxf(0, sim.cntAir - recentFlightStart));
  uint16_t score = result == FLIGHT_CRASHED ? 0 : (uint16_t)fminf(65535, fmaxf(0, sim.score));
  recentFlights[0] = {seconds, score, sim.plane, sim.mode, sim.mission, result};
  recentFlightStart = sim.cntAir;
  trimActive = false;
  checkpointHead = checkpointCount = 0;
  checkpointClock = 0;
  prefs.putBytes("recentFlights", recentFlights, sizeof recentFlights);
}

static void recordTourMedal(uint32_t week, uint16_t points) {
  if (!points) return;
  int slot = 0;
  while (slot < 6 && tourMedals[slot].points && tourMedals[slot].week > week) ++slot;
  if (slot == 6) return;
  if (tourMedals[slot].points && tourMedals[slot].week == week) {
    if (tourMedals[slot].points >= points) return;
  } else {
    for (int i = 5; i > slot; --i) tourMedals[i] = tourMedals[i - 1];
  }
  tourMedals[slot] = {week, points};
  prefs.putBytes("tourMedals", tourMedals, sizeof tourMedals);
}

void loop() {
  refreshDailyChallenge();
  while (Serial.available()) {
    switch (Serial.read()) {
      case 'z': setLevel(); break;
      case 'r': flipRoll = !flipRoll; saveFlags(); break;
      case 'p': flipPitch = !flipPitch; saveFlags(); break;
      case 's': swapAxes = !swapAxes; saveFlags(); break;
      case 'm': contest.active = false; screen = screen == HORIZON ? PLANE_MENU : HORIZON; break;
      case 'c': bootAction(false); break;
      case 'e': bootAction(true); break;
      case 'f': {  // test: next failure
        static uint8_t next = 0;
        sim.emerg = FAIL_NONE;
        failureStart(sim, FAILURE_KINDS[next]);
        next = (next + 1) % sizeof FAILURE_KINDS;
        break;
      }
      case 'L': {
        unsigned owned = 0;
        for (int i = 0; i < LIVERY_COUNT; ++i) {
          if (liveryUnlocked(menu, i)) owned |= 1u << i;
        }
        Serial.printf("LIVERIES points=%d deliveries=%d daily=%lu tour=%d mask=%04x stars=",
                      totalStars(menu), menu.deliveries, (unsigned long)menu.dailyWins, menu.tourGold, owned);
        for (uint8_t stars : menu.stars) Serial.printf("%u,", (unsigned)stars);
        Serial.println();
        break;
      }
      case 'D': {
        Serial.setTimeout(250);
        long seconds = Serial.parseInt(SKIP_NONE);
        if (seconds >= static_cast<long>(MIN_DAILY_TIME) &&
            prefs.putULong("dailyClock", seconds) == sizeof(uint32_t)) {
          storedClock = seconds;
          setDailyClock(storedClock);
          refreshDailyChallenge();
          Serial.println("Daily clock synced");
        }
        break;
      }
      case 'C':
        if (prefs.putULong("lgC", 10) == sizeof(uint32_t)) {
          menu.log.crashes = 10;
          Serial.println("Logbook crashes set to 10");
        } else {
          Serial.println("Could not save logbook crash count");
        }
        break;
    }
  }

  // Sampled once per frame. A hold fires only once, until BOOT is released.
  static bool wasDown = false, holdFired = false;
  static uint32_t downAt = 0;
  static bool chaseTapPending = false;
  static uint32_t chaseTapAt = 0;
  const uint32_t HOLD_MS = 600;
  const uint32_t DOUBLE_TAP_MS = 350;
  if ((screen != FLIGHT && screen != SPOTTING) || sim.replay) chaseTapPending = false;
  if (chaseTapPending && !buttonDown && !wasDown && millis() - chaseTapAt >= DOUBLE_TAP_MS) {
    chaseTapPending = false;
    bootAction(false);
  }
  if (buttonDown && !wasDown) { downAt = millis(); holdFired = false; }
  if (buttonDown && !holdFired && millis() - downAt >= HOLD_MS) {
    holdFired = true;
    chaseTapPending = false;
    bootAction(true);
  }
  if (!buttonDown && wasDown && !holdFired) {
    if (screen == SPOTTING) {
      if (chaseTapPending && downAt - chaseTapAt < DOUBLE_TAP_MS) {
        chaseTapPending = false;
        if (storageReady) pendingPhoto = PHOTO_SPOTTING;
        else { spottingPhotoSaved = false; spottingPhotoT = 1.4f; }
      } else {
        if (chaseTapPending) bootAction(false);
        chaseTapPending = true;
        chaseTapAt = millis();
      }
    } else if (screen != FLIGHT || sim.replay || sim.phase == P_CRASHED || extraActionMission(sim) || missionIs(sim, M_PHOTO_SURVEY) ||
        (missionIs(sim, M_AIRSHOW) && (sim.phase == P_PARKED || sim.phase == P_CRASHED)) ||
        (sim.cam == CAM_COCKPIT && !sim.manualPower)) {
      bootAction(false);
    } else if (chaseTapPending && downAt - chaseTapAt < DOUBLE_TAP_MS) {
      chaseTapPending = false;
      if (sim.manualPower && manualPowerAvailable(sim)) simNextCam(sim);
      else {
        sim.camLocked = !sim.camLocked;
        if (sim.camLocked) sim.camOrbit = 0;
      }
    } else {
      if (chaseTapPending) bootAction(false);
      chaseTapPending = true;
      chaseTapAt = millis();
    }
  }
  wasDown = buttonDown;

  updateImu();
  float r = roll, p = pitch;
  if (swapAxes) { float t = r; r = p; p = t; }
  if (flipRoll) r = -r;
  if (flipPitch) p = -p;

  static uint32_t lastFrameUs = micros();
  uint32_t now = micros();
  float dt = (now - lastFrameUs) * 1e-6f;
  lastFrameUs = now;
  if (dt > 0.05f) dt = 0.05f;

  if (screen == FLIGHT) {
    static const float SENS[3] = {1.0f, 0.65f, 1.45f};  // normal, gentle, sharp
    float k = SENS[menu.ctrl % 3];
    const Phase before = sim.phase;
    float xBefore = sim.x, yBefore = sim.y;
    const bool wasReplay = sim.replay;
    int landingsBefore = sim.cntLanding;
    float pitchBefore = sim.pitch;
    if (before == P_AIR && sim.recN == 0 && !checkpointCount) saveCheckpoint(0);
    float pitchInput = p - (trimActive && before == P_AIR ? trimPitch : 0);
    int previousSample = sim.recHead;
    simStep(sim, applyDeadZone(r) * k, applyDeadZone(pitchInput) * k * (menu.ctrl >= 3 ? -1 : 1), dt);
    playSimSounds(sim.sound);
    if (!wasReplay && sim.recHead == (previousSample + 1) % 200) {
      sim.rec[previousSample].inputRoll = (int8_t)fmaxf(-90, fminf(90, r));
      sim.rec[previousSample].inputPitch = (int8_t)fmaxf(-90, fminf(90, p));
    }
    if (before != P_AIR && sim.phase == P_AIR) {
      checkpointHead = checkpointCount = 0;
      checkpointClock = 0;
      sim.incident = nullptr;
    }
    saveCheckpoint(dt);
    if (sim.hood && sim.phase == P_AIR && sim.h > 60 && !sim.replay) sim.cam = CAM_COCKPIT;
    bool landed = sim.cntLanding > landingsBefore;
    if (!wasReplay && sim.phase == P_AIR) {
      if (before != P_AIR) {
        approachCount = approachHead = 0;
        approachClock = 0.25f;
        approachReady = flareRecorded = flarePending = false;
      }
      bool flare = !flareRecorded && sim.vs < 0 && sim.h - terrainHeight(sim, sim.x, sim.y) < 22 &&
                   pitchBefore < -0.025f && sim.pitch >= -0.025f && sim.pitch > pitchBefore;
      flarePending |= flare;
      flareRecorded |= flare;
      if ((approachClock += dt) >= 0.25f) {
        approachClock -= 0.25f;
        approachSamples[approachHead] = {sim.v, -sim.vs, flarePending};
        flarePending = false;
        approachHead = (approachHead + 1) % 80;
        if (approachCount < 80) ++approachCount;
      }
    }
    if (!wasReplay && before == P_AIR && (landed || sim.phase == P_ROLLOUT)) {
      approachSamples[approachHead] = {sim.tdSpeed, -sim.tdVs, flarePending};
      approachHead = (approachHead + 1) % 80;
      if (approachCount < 80) ++approachCount;
      approachReady = approachCount > 1;
    }
    if (landed && !sim.onWater && !sim.onCarrier && sim.tdVs < -2.3f &&
        sim.plane != HELICOPTER && (sim.mode == FREEPLAY || sim.mode == ROUTE)) {
      Wear &wear = fleetWear[sim.plane];
      int impact = (int)((-sim.tdVs - 2.3f) * 20) + 4;
      wear.tyres = min(100, wear.tyres + impact);
      wear.brakes = min(100, wear.brakes + impact / 2);
      sim.tyreWear = wear.tyres;
      sim.brakeWear = wear.brakes;
      prefs.putBytes("fleetWear", fleetWear, sizeof fleetWear);
    }
    if (before == P_PARKING && sim.phase == P_PARKED && !sim.longHaul && (sim.mode == FREEPLAY || sim.mode == ROUTE)) {
      parking[sim.plane][sim.location] = {sim.seed, sim.x, sim.y, sim.yaw, sim.ap, 1};
      prefs.putBytes("parking", parking, sizeof parking);
      clearResume();
      quickFlight = {sim.plane, sim.livery, (uint8_t)sim.location, sim.ap, sim.seed};
      quickReady = prefs.putBytes("quickFlight", &quickFlight, sizeof quickFlight) == sizeof quickFlight;
    }
    updateFlightRecords(before, xBefore, yBefore);
    updateAirshowRecording(before);
    if (sim.phase == P_CRASHED && before != P_CRASHED) {
      if (!contest.active) sim.timer = fmaxf(sim.timer, 9);
      recordRecentFlight(FLIGHT_CRASHED);
    }
    else if (sim.mode == MISSION && before != P_PARKED && sim.phase == P_PARKED && sim.done)
      recordRecentFlight(FLIGHT_COMPLETE);
    else if (((sim.mode == LANDING || sim.mode == ROUTE) && before != P_PARKED && sim.phase == P_PARKED) ||
             (sim.mode == FREEPLAY && sim.cntLanding > landingsBefore))
      recordRecentFlight(FLIGHT_LANDED);
    if (!sim.replay && sim.phase == P_AIR) {
      if (before == P_TAKEOFF) {
        departureCount = 0;
        departureClock = 0.1f;
        recordDeparture = true;
      }
      if (recordDeparture && (departureClock += dt) >= 0.1f) {
        departureClock -= 0.1f;
        departure[departureCount++] = {sim.x, sim.y, sim.h, sim.yaw, sim.pitch, sim.bank, sim.gear, false,
          (int8_t)fmaxf(-90, fminf(90, r)), (int8_t)fmaxf(-90, fminf(90, p)),
          (uint8_t)(sim.flaps * 100), (uint8_t)(sim.spoilers * 100)};
        if (departureCount == sizeof departure / sizeof departure[0]) recordDeparture = false;
      }
      if (before != P_AIR) {
        beginTrack();
        trackPoint();
      }
      if ((trackTimer += dt) >= trackInterval) { trackTimer -= trackInterval; trackPoint(); }
      if (before == P_TAKEOFF && storageReady) pendingPhoto = PHOTO_LIFTOFF;
    }
    if (before == P_AIR && !wasReplay && (sim.phase == P_ROLLOUT || (sim.phase == P_PARKED && sim.h < 0.5f))) {
      trackPoint();
      flightTrack.touchdown = true;
      flightTrack.landing = {sim.tdWX, sim.tdWY};
      logTrack();
      saveReel(false);  // replace this with the touchdown cut if rollout starts a replay
      if (storageReady && (sim.phase == P_PARKED || sim.recN <= 30 || sim.onStrip || sim.onWater || missionIs(sim, M_SHORT)))
        pendingPhoto = PHOTO_TOUCHDOWN;
    } else if (before != P_CRASHED && sim.phase == P_CRASHED && !flightTrack.touchdown) {
      trackPoint();
      logTrack();
      if (!missionIs(sim, M_AIRSHOW)) saveReel(false);
    }
    if (!wasReplay && sim.replay) {
      replayPhoto = true;
      saveReel(true);
    }
    if (replayPhoto && sim.replay && sim.replayT >= sim.replayTouch) {
      if (storageReady) pendingPhoto = PHOTO_TOUCHDOWN;
      replayPhoto = false;
    }
    if (before != P_PARKED && sim.phase == P_PARKED && sim.done) {
      if (!wasReplay && !flightTrack.touchdown && !missionIs(sim, M_AIRSHOW)) saveReel(false);
      if (storageReady && pendingPhoto == PHOTO_NONE && !missionIs(sim, M_AIRSHOW)) pendingPhoto = PHOTO_MISSION;
    }
    debriefBack = FLIGHT;
    if (contest.active && (sim.phase == P_CRASHED || sim.phase == P_PARKED)) {
      contest.scores[contest.pilot] = sim.phase == P_CRASHED ? 0 : sim.score;
      if (contest.pilot == 0) contest.pilot = 1;
      else {
        contest.result = true;
        int a = contest.scores[0], b = contest.scores[1];
        if (a != b) contest.wins[a > b ? 0 : 1]++;
      }
      screen = sim.phase == P_PARKED && sim.res1[0] && !sim.onStrip && !sim.onWater ? DEBRIEF : CONTEST_BOARD;
    } else if (sim.mode == LANDING && before != P_PARKED && sim.phase == P_PARKED &&
               sim.res1[0] && !sim.onStrip && !sim.onWater) screen = DEBRIEF;
    if (sim.mode == ROUTE && sim.best > savedBest) { savedBest = sim.best; prefs.putInt("best", savedBest); }
    {  // logbook: count what happened since last frame; save counts at once, airtime every minute
      static int lastT = 0, lastL = 0, lastC = 0;
      static float lastA = 0, unsaved = 0;
      if (sim.cntTakeoff < lastT || sim.cntLanding < lastL) { lastT = sim.cntTakeoff; lastL = sim.cntLanding; lastC = sim.cntCrash; lastA = sim.cntAir; }
      bool changed = false;
      if (sim.cntTakeoff != lastT) { menu.log.flights += sim.cntTakeoff - lastT; lastT = sim.cntTakeoff; changed = true; }
      if (sim.cntLanding != lastL) { menu.log.landings += sim.cntLanding - lastL; lastL = sim.cntLanding; changed = true; }
      if (sim.cntCrash != lastC) { menu.log.crashes += sim.cntCrash - lastC; lastC = sim.cntCrash; changed = true; }
      static int lastD = 0;
      if (sim.cntDeliv < lastD) lastD = sim.cntDeliv;
      if (sim.cntDeliv != lastD) { menu.deliveries += sim.cntDeliv - lastD; lastD = sim.cntDeliv; prefs.putInt("deliv", menu.deliveries); }
      unsaved += sim.cntAir - lastA;
      lastA = sim.cntAir;
      if (unsaved >= 60) { menu.log.airSec += (uint32_t)unsaved; unsaved -= (uint32_t)unsaved; changed = true; }
      if (sim.mode == LANDING && sim.best > menu.log.bestLanding) { menu.log.bestLanding = sim.best; changed = true; }
      if (changed) {
        prefs.putULong("lgF", menu.log.flights); prefs.putULong("lgL", menu.log.landings);
        prefs.putULong("lgC", menu.log.crashes); prefs.putULong("lgA", menu.log.airSec);
        prefs.putInt("lgB", menu.log.bestLanding);
      }
    }
    if (sim.mode == MISSION && sim.mission == M_DAILY && sim.done &&
        sim.day && sim.day > lastDailyWin) {
      uint64_t record = (uint64_t(sim.day) << 32) | (menu.dailyWins + 1);
      if (prefs.putULong64("dailyResult", record) == sizeof(record)) {
        lastDailyWin = sim.day;
        ++menu.dailyWins;
        menu.dailyClaimed = lastDailyWin >= currentDailyDay;
        atcSay(sim, "DAILY COMPLETE: +1 LIVERY POINT");
      }
    }
    if (menu.deliveries >= 10) sim.achNew |= 1u << A_CARGO;
    if (menu.log.flights >= 25) sim.achNew |= 1u << A_25_FLIGHTS;
    if (menu.log.landings >= 25) sim.achNew |= 1u << A_25_LANDINGS;
    if (menu.log.airSec >= 3600) sim.achNew |= 1u << A_HOUR;
    if (menu.deliveries >= 25) sim.achNew |= 1u << A_25_CARGO;
    if (menu.dailyWins >= 5) sim.achNew |= 1u << A_5_DAILIES;
    if (menu.dailyWins >= 30) sim.achNew |= 1u << A_30_DAILIES;
    int points = totalStars(menu);
    if (points >= 30) sim.achNew |= 1u << A_30_POINTS;
    if (points >= 48) sim.achNew |= 1u << A_48_POINTS;
    if (sim.achNew) {  // new achievements: keep them, announce the first new one
      uint32_t fresh = sim.achNew & ~menu.ach;
      sim.achNew = 0;
      if (fresh) play(TUNE_AWARD);
      if (fresh) {
        menu.ach |= fresh;
        prefs.putULong("ach", menu.ach);
        for (int i = 0; i < ACH_COUNT; i++)
          if (fresh >> i & 1) { atcSay(sim, "ACHIEVEMENT: %s", ACH_NAME[i]); break; }
      }
    }
    {  // freeplay resume: save every 20 s in the air, forget it after a crash
      static uint32_t lastSave = 0;
      if (sim.mode == FREEPLAY && sim.phase == P_AIR && millis() - lastSave > 20000) { saveResume(); lastSave = millis(); }
      static bool wasCrashed = false;
      bool crashed = sim.mode == FREEPLAY && sim.phase == P_CRASHED;
      if (crashed && !wasCrashed) clearResume();
      wasCrashed = crashed;
    }
    if (ghostDirty) {  // a new best gate rush: keep it for next time
      ghostDirty = false;
      File f = LittleFS.open("/ghost.bin", "w");
      if (f) {
        f.write((const uint8_t *)&ghostPlayN, sizeof ghostPlayN);
        f.write((const uint8_t *)&ghostBestGates, sizeof ghostBestGates);
        f.write((const uint8_t *)&ghostBestTime, sizeof ghostBestTime);
        f.write((const uint8_t *)ghostGateT, sizeof ghostGateT);
        f.write((const uint8_t *)ghostPlay, sizeof(GhostSample) * ghostPlayN);
        f.close();
      }
    }
    if (missionIs(sim, M_BUSH) && sim.done && sim.nstrips == 3 &&
        sim.stars >= 3 && !menu.bushGold && prefs.putBool("bushGold", true)) {
      menu.bushGold = true;
      atcSay(sim, "BUSH RANGER LIVERY UNLOCKED");
    }
    if (missionIs(sim, M_WEEKLY) && sim.done) {
      recordTourMedal(sim.day, sim.tourScore);
      if (!menu.tourGold && prefs.putBool("tourGold", true)) {
        menu.tourGold = true;
        atcSay(sim, "TOUR GOLD LIVERY UNLOCKED");
      }
      if (sim.day > tourBestWeek || (sim.day == tourBestWeek && sim.tourScore > static_cast<int>(tourBestScore))) {
        uint64_t record = (uint64_t(sim.day) << 32) | uint32_t(sim.tourScore);
        if (prefs.putULong64("tourBest", record) == sizeof record) {
          tourBestWeek = sim.day;
          tourBestScore = sim.tourScore;
          uint32_t week = currentDailyDay ? (currentDailyDay + 3) / 7 : 0;
          if (sim.day == week)
            snprintf(menu.tourGoal, sizeof menu.tourGoal, "A > %c > %c > %c  |  %u PTS",
                     'A' + tourAirport(week, 0), 'A' + tourAirport(week, 1),
                     'A' + tourAirport(week, 2), (unsigned)tourBestScore);
        }
      }
    }
    if (landingGhostDirty && storageReady) {
      File file = LittleFS.open("/landing-ghost.tmp", "w");
      bool saved = file && file.write(reinterpret_cast<const uint8_t *>(&landingGhost), sizeof landingGhost) == sizeof landingGhost;
      file.close();
      if (saved && LittleFS.rename("/landing-ghost.tmp", "/landing-ghost.bin")) landingGhostDirty = false;
      else LittleFS.remove("/landing-ghost.tmp");
    }
    if (sim.toMenu) {  // mission over: keep the best stars, back to the mission list
      if (sim.done && sim.stars > menu.stars[sim.mission]) {
        char k[8];
        snprintf(k, sizeof k, "ms%d", sim.mission);
        menu.stars[sim.mission] = sim.stars;
        prefs.putUChar(k, sim.stars);
      }
      sim.toMenu = false;
      screen = MISSION_MENU;
    }
    if (screen == FLIGHT || pendingPhoto != PHOTO_NONE) {
      unsigned long tv = micros();
      const PhotoEvent photo = pendingPhoto;
      simView(sim, view);
      profView += micros() - tv;
      pushFrame([&](Strip &s) {
        if (s.y0 % (2 * STRIP) == 0) updateImu();
        drawSim(s, view);
        if (sim.replay && sim.recN > 1 && sim.replayLen > 0) drawControlReplay(s, sim);
        if (!contest.active && sim.phase == P_CRASHED && !sim.replay) {
          const char *actions = practiceRewind() && checkpointCount ? "TAP BLACK BOX   HOLD REWIND" : "TAP BLACK BOX";
          textO(s, CX - textW(actions, 1) / 2, H - 13, actions, 1, C_WHITE);
        }
        if (missionIs(sim, M_AIRSHOW) && reelReady && showSampleCount > 1 && sim.phase == P_PARKED)
          textO(s, CX - textW("TAP BOOT: REPLAY", 1) / 2, H - 29, "TAP BOOT: REPLAY", 1, C_YELLOW);
      });
      if (photo) {
        if (photo == PHOTO_TOUCHDOWN && !sim.replay && sim.cam == CAM_COCKPIT) {
          sim.cam = CAM_CHASE;
          simView(sim, view);
          sim.cam = CAM_COCKPIT;
        }
        if (photo == PHOTO_SURVEY) {
          captureSurvey(view);
          if (sim.done) recordRecentFlight(FLIGHT_COMPLETE);
        } else storePhoto(photo, view);
        pendingPhoto = PHOTO_NONE;
      }
    }
  } else if (screen == SPOTTING) {
    sim.clockT += dt;
    if (!sim.clockStop) sim.tod = fmodf(sim.tod + dt / DAY_LEN, 1);
    aiStep(sim, dt);
    if (spottingTarget >= 0) {
      const auto &a = sim.ai[spottingTarget];
      const auto &field = AIRPORT_LAYOUTS[spottingAirport];
      const auto &airport = sim.airports[spottingAirport];
      float dx = a.x - (airport.x + field.towerX - 7);
      float dy = a.y - (airport.y + field.towerY);
      sim.spotYaw = atan2f(dx, dy);
      sim.spotPitch = atan2f(a.h + 4 - (field.towerHeight + 4), hypotf(dx, dy));
    } else {
      sim.spotYaw = wrapPi(sim.spotYaw + applyDeadZone(r) * 0.032f * dt);
      sim.spotPitch = fmaxf(-1.15f, fminf(0.6f, sim.spotPitch + applyDeadZone(p) * 0.022f * dt));
    }
    spottingPhotoT -= dt;
    simView(sim, view);
    bool take = pendingPhoto == PHOTO_SPOTTING;
    pushFrame([&](Strip &st) {
      if (take) drawSim(st, view);
      else drawSpotting(st);
    });
    if (take) {
      spottingPhotoSaved = storePhoto(pendingPhoto, view);
      pendingPhoto = PHOTO_NONE;
      spottingPhotoT = 1.4f;
    }
  } else if (screen == DIRECTOR) {
    if (reelReady) {
      updateReel(dt);
      simView(reelScene, view);
      pushFrame([&](Strip &st) {
        drawSim(st, view);
        if (reelScene.recN > 1 && reelScene.replayLen > 0) drawControlReplay(st, reelScene);
        const char *action = reelDone ? "TAP REPLAY" : "TAP CAMERA";
        textO(st, CX - textW(action, 1) / 2, H - 18, action, 1, C_WHITE);
      });
    } else pushFrame([&](Strip &st) {
      menuBackground(st);
      menuHeader(st, "FLYBY DIRECTOR", "", nullptr);
      textC(st, CX, 103, "NO FLIGHT REEL YET", 2, C_WHITE);
      textC(st, CX, 228, "HOLD TO GO BACK", 1, C_YELLOW);
    });
  } else if (screen == PAUSE_MENU || screen == CONTEST_BOARD || screen == DEBRIEF || screen == HANGAR || screen == BLACK_BOX || screen == FLIGHT_TOOLS || screen == RADIO_MENU || screen == DECK_MENU) {
    float hold = buttonDown && !holdFired ? fminf(1, (millis() - downAt) / (float)HOLD_MS) : 0;
    if (screen == PAUSE_MENU) pushFrame([&](Strip &s) { drawPause(s, hold); });
    else if (screen == BLACK_BOX) pushFrame([&](Strip &s) { drawBlackBox(s, hold); });
    else if (screen == DECK_MENU) pushFrame([&](Strip &s) { drawDeckMenu(s, hold); });
    else if (screen == FLIGHT_TOOLS || screen == RADIO_MENU) pushFrame([&](Strip &s) { drawToolMenu(s, hold); });
    else if (screen == HANGAR) pushFrame([&](Strip &s) { drawHangar(s, hold); });
    else if (screen == DEBRIEF) pushFrame([&](Strip &s) { drawDebrief(s, hold); });
    else pushFrame([&](Strip &s) { drawContest(s, hold); });
  } else if (screen == ROUTE_BUILDER) {
    float hold = buttonDown && !holdFired ? fminf(1, (millis() - downAt) / (float)HOLD_MS) : 0;
    pushFrame([&](Strip &s) { drawRouteBuilder(s, hold); });
  } else if (screen == LOG_MENU && menu.logPage >= 6) {
    pushFrame(drawCareerLog);
  } else if (screen == LOG_MENU && (menu.logPage == 2 || menu.logPage == 3)) {
    if (menu.logPage == 2) {
      File photo;
      if (loadedPhoto && nativePhoto) {
        char name[16];
        photoPath(name, photoSequence - photoPage);
        photo = LittleFS.open(name, "r");
      }
      pushFrame([&](Strip &strip) { drawGallery(strip, photo); });
    } else pushFrame(drawFlightTrack);
  } else if (screen == PLANE_MENU || screen == MODE_MENU || screen == MISSION_MENU || screen == SETUP_MENU || screen == LOG_MENU) {
    menu.screen = screen == PLANE_MENU ? MENU_PLANE : screen == MODE_MENU ? MENU_MODE
                : screen == MISSION_MENU ? MENU_MISSION : screen == LOG_MENU ? MENU_LOG : MENU_SETUP;
    menu.plane = planeChoice;
    menu.chooseApproach = modeChoice == LANDING || spotSetup;
    menu.chooseSpot = spotSetup;
    menu.spin = fmodf(menu.spin + 0.6f * dt, 2 * (float)M_PI);
    menu.hold = buttonDown && !holdFired ? fminf(1, (millis() - downAt) / (float)HOLD_MS) : 0;
    menuView(menu, menuFrame);
    pushFrame([&](Strip &s) { drawMenu(s, menuFrame); });
  } else {
    horizonView(r, p, hview);
    pushFrame([&](Strip &s) { if (s.y0 % (2 * STRIP) == 0) updateImu(); drawHorizon(s, hview);
      if (quickReady) textO(s, 8, H - 12, "TAP MENU   HOLD QUICK FLIGHT", 1, C_WHITE);
    });
  }

  static uint32_t lastLog = 0, frames = 0;
  frames++;
  if (millis() - lastLog > 1000) {
    Serial.printf("%s roll=%6.1f pitch=%6.1f fps=%u imu=%uus draw=%uus btn=%d heap=%u\n", screen == FLIGHT ? "SIM" : screen == HORIZON ? "HZN" : "MENU", r, p, frames, tImu / frames, tDraw / frames, buttonDown, (unsigned)ESP.getMinFreeHeap());
    if (screen == FLIGHT) Serial.printf("  view=%lu ground=%lu spr=%lu hud=%lu us/frame\n", profView / frames, profGround / frames, profSpr / frames, profHud / frames);
    if (screen == FLIGHT) {
      Serial.printf("  sections:");
      for (int i = 0; i < 7; i++) { Serial.printf(" %lu", profSec[i] / frames); profSec[i] = 0; }
      Serial.printf("\n");
    }
    profView = profGround = profSpr = profHud = 0;
    tImu = tDraw = 0;
    frames = 0;
    lastLog = millis();
  }
}
