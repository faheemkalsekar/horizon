// Failures you deal with from the cockpit: each lights a warning, gets worse if ignored and has one control that handles it.
enum Failure : uint8_t {
  FAIL_NONE,
  FAIL_ENGINE,      // one engine gone: reduced power
  FAIL_WEAK_GEAR,   // gear only holds a soft landing (missions)
  FAIL_FIRE,        // engine fire: pull the handle or it takes out both engines
  FAIL_GEAR,        // gear won't come down until it's released by hand
  FAIL_DISPLAY,     // instruments and autopilot dead until switched to standby power
  FAIL_GEAR_FREE,   // gear released by hand: stays down
  FAIL_HYDRAULIC,   // flaps stuck up: fly the approach faster
  FAIL_HYD_ALT,     // alternate flaps: half flap
  FAIL_PRESSURE,    // cabin losing pressure above 3,000 m: masks on or the crew passes out
  FAIL_MASKS,       // masks on: get below 3,000 m
  FAIL_BIRD,        // bird strike in the climb: damaged engine, shut it down before it catches fire
};
constexpr float SAFE_CABIN = 3000, HYPOXIA = 25, PASSED_OUT = 70, BIRD_FIRE = 45;
static void endFlight(Sim &s, Phase p);
constexpr float FIRE_SPREADS = 75;  // seconds

static float frand(uint32_t &s);

static const char *failureControl(const Sim &s) {
  switch (s.emerg) {
    case FAIL_FIRE: return "FIRE HANDLE";
    case FAIL_GEAR: return "GEAR RELEASE";
    case FAIL_DISPLAY: return s.plane == GLIDER ? "ALTERNATE STATIC" : "STANDBY POWER";
    case FAIL_HYDRAULIC: return "ALTERNATE FLAPS";
    case FAIL_PRESSURE: return "OXYGEN MASKS";
    case FAIL_BIRD: return "ENGINE SHUTDOWN";
    default: return "EMERGENCY";
  }
}
// Still waiting for its control.
static bool failureLive(const Sim &s) {
  return s.emerg == FAIL_FIRE || s.emerg == FAIL_GEAR || s.emerg == FAIL_DISPLAY || s.emerg == FAIL_HYDRAULIC ||
         s.emerg == FAIL_PRESSURE || s.emerg == FAIL_BIRD;
}
static bool oneEngine(const Sim &s) { return s.emerg == FAIL_ENGINE || s.emerg == FAIL_BIRD; }
// 0..1: how far the picture has faded from lack of oxygen
static float hypoxia(const Sim &s) {
  return s.emerg == FAIL_PRESSURE && !s.replay ? fmaxf(0, fminf(1, (s.emergT - HYPOXIA) / (PASSED_OUT - HYPOXIA))) : 0;
}
// Extra speed needed on the approach without flaps.
static float flaplessMargin(const Sim &s) { return s.emerg == FAIL_HYDRAULIC ? 10 : s.emerg == FAIL_HYD_ALT ? 5 : 0; }
static bool displaysDead(const Sim &s) { return s.emerg == FAIL_DISPLAY && !s.replay; }

static bool failurePossible(const Sim &s, uint8_t kind) {
  switch (kind) {
    case FAIL_FIRE: return s.plane != GLIDER;
    case FAIL_GEAR: return s.plane != GLIDER && s.plane != HELICOPTER && s.plane != SEAPLANE;
    case FAIL_HYDRAULIC: return s.plane != GLIDER && s.plane != HELICOPTER;
    case FAIL_PRESSURE: return s.plane != GLIDER && s.plane != HELICOPTER && s.plane != SEAPLANE && s.h > SAFE_CABIN + 300;
    case FAIL_BIRD: return s.plane != GLIDER && s.h < 600;
    case FAIL_DISPLAY: return true;
    default: return false;
  }
}
static const uint8_t FAILURE_KINDS[] = {FAIL_FIRE, FAIL_GEAR, FAIL_DISPLAY, FAIL_HYDRAULIC, FAIL_PRESSURE, FAIL_BIRD};

static constexpr const char *CALL_MAYDAY =
    ">MAYDAY, MAYDAY, MAYDAY, $C, ENGINE FIRE."
    "|<$C, MAYDAY ACKNOWLEDGED. ALL RUNWAYS AT $V AVAILABLE, EMERGENCY SERVICES STANDING BY.";
static constexpr const char *CALL_PAN_GEAR =
    ">PAN PAN, PAN PAN, $C, LANDING GEAR FAILURE."
    "|<$C, PAN PAN ACKNOWLEDGED. RUNWAY AT $V IS YOURS, FIRE SERVICE STANDING BY.";
static constexpr const char *CALL_PAN_DISPLAY =
    ">PAN PAN, PAN PAN, $C, INSTRUMENT FAILURE."
    "|<$C, PAN PAN ACKNOWLEDGED. NEAREST AIRPORT IS $V.";
static constexpr const char *CALL_MAYDAY_PRESSURE =
    ">MAYDAY, MAYDAY, MAYDAY, $C, LOSS OF CABIN PRESSURE, EMERGENCY DESCENT."
    "|<$C, MAYDAY ACKNOWLEDGED. DESCEND AT YOUR DISCRETION, NO TRAFFIC BELOW YOU.";
static constexpr const char *CALL_MAYDAY_BIRD =
    ">MAYDAY, MAYDAY, MAYDAY, $C, BIRD STRIKE, ENGINE DAMAGE."
    "|<$C, MAYDAY ACKNOWLEDGED. RUNWAY AT $V AVAILABLE, EMERGENCY SERVICES STANDING BY.";
// Early in a long haul, the crew turns back to the field they just left.
static constexpr const char *CALL_TURN_BACK =
    ">$C, REQUEST IMMEDIATE RETURN TO $V."
    "|<$C, CLEARED TO RETURN, MAINTAIN 3,000 FEET, EXPECT ILS RUNWAY $R, EMERGENCY SERVICES STANDING BY."
    "|>MAINTAIN 3,000, ILS RUNWAY $R, $C.";
static constexpr const char *CALL_PAN_HYDRAULIC =
    ">PAN PAN, PAN PAN, $C, HYDRAULIC FAILURE, FLAPLESS APPROACH."
    "|<$C, PAN PAN ACKNOWLEDGED. FULL LENGTH OF THE RUNWAY AT $V AVAILABLE.";
static constexpr const char *CALL_MASKS = ">$C, MASKS ON, DESCENDING TO 9,000 FEET.|<$C, ROGER, DESCEND TO 9,000 FEET.";
static constexpr const char *CALL_SHUTDOWN = ">$C, ENGINE SHUT DOWN, CONTINUING ON ONE ENGINE.|<$C, ROGER.";
static constexpr const char *CALL_SHUTDOWN_BACK = ">$C, ENGINE SHUT DOWN, RETURNING TO $V ON ONE ENGINE.|<$C, ROGER.";
static constexpr const char *CALL_FIRE_OUT = ">$C, FIRE IS OUT, CONTINUING ON REDUCED POWER.|<$C, ROGER, NO DELAY EXPECTED.";
static constexpr const char *CALL_FIXED = ">$C, PROBLEM FIXED, OPERATIONS NORMAL.|<$C, ROGER, CANCELLING PAN PAN.";

static void failureStart(Sim &s, uint8_t kind) {
  if (s.phase != P_AIR || s.emerg || !failurePossible(s, kind)) return;
  s.emerg = kind;
  s.emergT = 0;
  s.emergAt = -1;
  float best = 1e9f;
  for (int ap = 0; ap < airportCount(s); ap++) {
    float d = hypotf(s.airports[ap].x - s.x, s.airports[ap].y + RWY_LEN / 2 - s.y);
    if (d < best) { best = d; s.divert = ap; }
  }
  // Long haul: early on, turn back to where you took off; further out, the crossing goes on.
  if (s.longHaul && !s.turnBack && s.talk < TALK_DESCENT && haulToGo(s) > s.airports[1].y * 0.8f) {
    s.turnBack = 1;
    s.haulCleared = 914;  // 3,000 ft circuit
    s.talk = TALK_APPROACH;
    s.talkAirport = destAirport(s);
    s.talkNorth = destAirport(s) == 1;
  }
  if (s.longHaul) s.divert = destAirport(s);
  if (kind == FAIL_DISPLAY) { s.apOn = false; s.deckAP = 0; }
  if (kind == FAIL_BIRD) {  // the flock goes past the windscreen
    s.birdX = s.x + sinf(s.yaw) * 30;
    s.birdY = s.y + cosf(s.yaw) * 30;
    s.birdZ = s.h + 2;
    s.birdVX = s.birdVY = 0;
    s.birdLife = 1.2f;
  }
  static const char *const NAME[] = {"", "", "", "ENGINE FIRE", "GEAR STUCK", "INSTRUMENTS DEAD", "", "HYDRAULIC FAILURE", "",
                                     "CABIN PRESSURE", "", "BIRD STRIKE"};
  flashMsg(s, NAME[kind], false);
  static const char *const CALL[] = {nullptr, nullptr, nullptr, CALL_MAYDAY, CALL_PAN_GEAR, CALL_PAN_DISPLAY, nullptr,
                                     CALL_PAN_HYDRAULIC, nullptr, CALL_MAYDAY_PRESSURE, nullptr, CALL_MAYDAY_BIRD};
  if (radioTalks(s)) {
    radioSay(s, CALL[kind]);
    if (s.turnBack == 1) radioSay(s, CALL_TURN_BACK);
  }
  else atcSay(s, "MAYDAY RECEIVED - DIVERT %c, %.1fKM", 'A' + s.divert, best / 1000);
}

// The control in the flight deck menu.
static bool failureHandle(Sim &s) {
  if (!failureLive(s)) return false;
  const uint8_t was = s.emerg;
  switch (was) {
    case FAIL_FIRE: s.emerg = FAIL_ENGINE; flashMsg(s, "FIRE OUT", true); break;
    case FAIL_GEAR: s.emerg = FAIL_GEAR_FREE; flashMsg(s, "GEAR RELEASED", true); break;
    case FAIL_HYDRAULIC: s.emerg = FAIL_HYD_ALT; flashMsg(s, "ALTERNATE FLAPS", true); break;
    case FAIL_PRESSURE:
      s.emerg = FAIL_MASKS;
      s.haulCleared = fminf(s.haulCleared, SAFE_CABIN - 250);  // the autopilot takes it down
      flashMsg(s, "MASKS ON - DESCEND", true);
      break;
    case FAIL_BIRD: s.emerg = FAIL_ENGINE; flashMsg(s, "ENGINE SHUT DOWN", true); break;
    default: s.emerg = FAIL_NONE; flashMsg(s, "INSTRUMENTS BACK", true); break;
  }
  if (radioTalks(s))
    radioSay(s, was == FAIL_FIRE ? CALL_FIRE_OUT : was == FAIL_PRESSURE ? CALL_MASKS : was == FAIL_BIRD ? (s.turnBack ? CALL_SHUTDOWN_BACK : CALL_SHUTDOWN) : CALL_FIXED);
  return true;
}

static void failureStep(Sim &s, float dt) {
  if ((s.mode != FREEPLAY && !s.longHaul) || s.replay) return;
  if (s.emergOn && !s.emerg && !s.emergAt) {  // decided once per flight
    s.emergNext = FAILURE_KINDS[(int)(frand(s.rng) * sizeof FAILURE_KINDS) % sizeof FAILURE_KINDS];
    const bool happens = frand(s.rng) < (s.longHaul ? 0.7f : 0.45f);
    s.emergAt = !happens ? -1 : s.emergNext == FAIL_BIRD ? s.airT + 4 + frand(s.rng) * 8
                                                         : s.airT + 40 + frand(s.rng) * (s.longHaul ? 400 : 100);
  }
  if (s.emergAt > 0 && !s.emerg && s.airT >= s.emergAt) {
    uint8_t kind = s.emergNext;
    for (int k = 0; !failurePossible(s, kind) && k < 12; k++)  // too high for birds, too low for the cabin...
      kind = FAILURE_KINDS[(int)(frand(s.rng) * sizeof FAILURE_KINDS) % sizeof FAILURE_KINDS];
    if (failurePossible(s, kind)) failureStart(s, kind);
    else s.emergAt = -1;
  }
  if (s.emerg == FAIL_MASKS && s.h < SAFE_CABIN) {
    s.emerg = FAIL_NONE;
    flashMsg(s, "CABIN ALTITUDE SAFE", true);
    atcSay(s, "MASKS OFF - CABIN ALTITUDE SAFE");
  }
  if (!failureLive(s)) return;
  const float before = s.emergT;
  s.emergT += dt;
  if (s.emerg == FAIL_FIRE && s.emergT >= FIRE_SPREADS) {
    s.emerg = FAIL_ENGINE;
    s.noEngine = true;
    flashMsg(s, "ENGINES LOST", false);
    atcSay(s, "MAYDAY - NO ENGINES, GLIDE IN");
  } else if (s.emerg == FAIL_BIRD && s.emergT >= BIRD_FIRE) {  // the damaged engine catches fire
    s.emerg = FAIL_FIRE;
    s.emergT = 0;
    flashMsg(s, "ENGINE FIRE", false);
    if (radioTalks(s)) radioSay(s, CALL_MAYDAY);
  } else if (s.emerg == FAIL_PRESSURE && s.h < SAFE_CABIN) {  // got down without masks
    s.emerg = FAIL_NONE;
    flashMsg(s, "CABIN ALTITUDE SAFE", true);
  } else if (s.emerg == FAIL_PRESSURE && s.emergT >= PASSED_OUT) {
    flashMsg(s, "CREW PASSED OUT", false);
    endFlight(s, P_CRASHED);
  } else if ((int)(before / 15) != (int)(s.emergT / 15)) {
    static const char *const NAG[] = {"", "", "", "FIRE SPREADING", "GEAR STUCK", "INSTRUMENTS DEAD", "", "NO FLAPS", "",
                                      "CABIN ALTITUDE HIGH", "", "ENGINE VIBRATION"};
    flashMsg(s, NAG[s.emerg], false);
  }
}

// Master warning on the glareshield of every flight deck.
static void drawFailureLight(Strip &st, const Sim &s) {
  if (!failureLive(s) || st.y0 >= 150 || st.y0 + STRIP <= 137) return;
  const bool lit = (int)(s.clockT * 4) & 1;
  const char *label = s.emerg == FAIL_FIRE ? "FIRE" : s.emerg == FAIL_GEAR ? "GEAR" : s.emerg == FAIL_HYDRAULIC ? "HYD" :
                      s.emerg == FAIL_PRESSURE ? "CABIN" : s.emerg == FAIL_BIRD ? "ENG" : "INSTR";
  fillRect(st, CX - 22, 137, 44, 13, C_BLACK);
  fillRect(st, CX - 20, 139, 40, 9, !lit ? RGB(90, 16, 12) : s.emerg == FAIL_FIRE ? C_RED : RGB(220, 120, 0));
  text(st, CX - textW(label, 1) / 2, 140, label, 1, C_WHITE);
}
