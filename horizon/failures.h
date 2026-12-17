// Failures you deal with from the cockpit: each lights a warning, gets worse if ignored and has one control that handles it.
enum Failure : uint8_t {
  FAIL_NONE,
  FAIL_ENGINE,      // one engine gone: reduced power
  FAIL_WEAK_GEAR,   // gear only holds a soft landing (missions)
  FAIL_FIRE,        // engine fire: pull the handle or it takes out both engines
  FAIL_GEAR,        // gear won't come down until it's released by hand
  FAIL_DISPLAY,     // instruments and autopilot dead until switched to standby power
  FAIL_GEAR_FREE,   // gear released by hand: stays down
};
constexpr float FIRE_SPREADS = 75;  // seconds

static float frand(uint32_t &s);

static const char *failureControl(const Sim &s) {
  return s.emerg == FAIL_FIRE ? "FIRE HANDLE" : s.emerg == FAIL_GEAR ? "GEAR RELEASE" :
         s.emerg != FAIL_DISPLAY ? "EMERGENCY" : s.plane == GLIDER ? "ALTERNATE STATIC" : "STANDBY POWER";
}
static bool failureLive(const Sim &s) { return s.emerg >= FAIL_FIRE && s.emerg <= FAIL_DISPLAY; }
static bool oneEngine(const Sim &s) { return s.emerg == FAIL_ENGINE; }
static bool displaysDead(const Sim &s) { return s.emerg == FAIL_DISPLAY && !s.replay; }

static bool failurePossible(const Sim &s, uint8_t kind) {
  if (kind == FAIL_FIRE) return s.plane != GLIDER;
  if (kind == FAIL_GEAR) return s.plane != GLIDER && s.plane != HELICOPTER && s.plane != SEAPLANE;
  return true;
}

static constexpr const char *CALL_MAYDAY =
    ">MAYDAY, MAYDAY, MAYDAY, $C, ENGINE FIRE."
    "|<$C, MAYDAY ACKNOWLEDGED. ALL RUNWAYS AT $V AVAILABLE, EMERGENCY SERVICES STANDING BY.";
static constexpr const char *CALL_PAN_GEAR =
    ">PAN PAN, PAN PAN, $C, LANDING GEAR FAILURE."
    "|<$C, PAN PAN ACKNOWLEDGED. RUNWAY AT $V IS YOURS, FIRE SERVICE STANDING BY.";
static constexpr const char *CALL_PAN_DISPLAY =
    ">PAN PAN, PAN PAN, $C, INSTRUMENT FAILURE."
    "|<$C, PAN PAN ACKNOWLEDGED. NEAREST AIRPORT IS $V.";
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
  if (s.longHaul) s.divert = destAirport(s);  // the crossing goes on
  if (kind == FAIL_DISPLAY) { s.apOn = false; s.deckAP = 0; }
  flashMsg(s, kind == FAIL_FIRE ? "ENGINE FIRE" : kind == FAIL_GEAR ? "GEAR STUCK" : "INSTRUMENTS DEAD", false);
  if (radioTalks(s)) radioSay(s, kind == FAIL_FIRE ? CALL_MAYDAY : kind == FAIL_GEAR ? CALL_PAN_GEAR : CALL_PAN_DISPLAY);
  else atcSay(s, "MAYDAY RECEIVED - DIVERT %c, %.1fKM", 'A' + s.divert, best / 1000);
}

// The control in the flight deck menu.
static bool failureHandle(Sim &s) {
  if (!failureLive(s)) return false;
  const uint8_t was = s.emerg;
  s.emerg = was == FAIL_FIRE ? FAIL_ENGINE : was == FAIL_GEAR ? FAIL_GEAR_FREE : FAIL_NONE;
  flashMsg(s, was == FAIL_FIRE ? "FIRE OUT" : was == FAIL_GEAR ? "GEAR RELEASED" : "INSTRUMENTS BACK", true);
  if (radioTalks(s)) radioSay(s, was == FAIL_FIRE ? CALL_FIRE_OUT : CALL_FIXED);
  return true;
}

static void failureStep(Sim &s, float dt) {
  if ((s.mode != FREEPLAY && !s.longHaul) || s.replay) return;
  if (s.emergOn && !s.emerg && !s.emergAt)  // decided once per flight
    s.emergAt = frand(s.rng) < (s.longHaul ? 0.7f : 0.45f) ? s.airT + 40 + frand(s.rng) * (s.longHaul ? 400 : 100) : -1;
  if (s.emergAt > 0 && !s.emerg && s.airT >= s.emergAt) {
    uint8_t kind;
    do kind = FAIL_FIRE + (int)(frand(s.rng) * 3); while (!failurePossible(s, kind));
    failureStart(s, kind);
  }
  if (!failureLive(s)) return;
  const float before = s.emergT;
  s.emergT += dt;
  if (s.emerg == FAIL_FIRE && s.emergT >= FIRE_SPREADS) {
    s.emerg = FAIL_ENGINE;
    s.noEngine = true;
    flashMsg(s, "ENGINES LOST", false);
    atcSay(s, "MAYDAY - NO ENGINES, GLIDE IN");
  } else if ((int)(before / 15) != (int)(s.emergT / 15)) {
    flashMsg(s, s.emerg == FAIL_FIRE ? "FIRE SPREADING" : s.emerg == FAIL_GEAR ? "GEAR STUCK" : "INSTRUMENTS DEAD", false);
  }
}

// Master warning on the glareshield of every flight deck.
static void drawFailureLight(Strip &st, const Sim &s) {
  if (!failureLive(s) || st.y0 >= 150 || st.y0 + STRIP <= 137) return;
  const bool lit = (int)(s.clockT * 4) & 1;
  const char *label = s.emerg == FAIL_FIRE ? "FIRE" : s.emerg == FAIL_GEAR ? "GEAR" : "INSTR";
  fillRect(st, CX - 22, 137, 44, 13, C_BLACK);
  fillRect(st, CX - 20, 139, 40, 9, !lit ? RGB(90, 16, 12) : s.emerg == FAIL_FIRE ? C_RED : RGB(220, 120, 0));
  text(st, CX - textW(label, 1) / 2, 140, label, 1, C_WHITE);
}
