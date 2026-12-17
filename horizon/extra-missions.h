#pragma once

// These missions share the normal aircraft physics. Only towing, docking and
// takeoff preparation intercept the controls before the usual flight step.
static void guideFrom(Sim &s, float x, float y, float z);
static void endFlight(Sim &s, Phase p);
static bool isExtraMission(const Sim &s) {
  return s.mode == MISSION && s.mission >= M_SLING && s.mission < MISSION_COUNT;
}

struct ExtraFix { float x, y, z; };
static constexpr ExtraFix RallyFixes[] = {{0,-1150,220},{850,1400,265},{-950,3850,240}};
static constexpr ExtraFix RidgeFixes[] = {{-880,-3600,180},{-155,-1470,185},{527,540,195},{1262,2700,200}};
static constexpr ExtraFix FlapFixes[] = {{0,-1700,123},{0,-200,117},{0,1300,115}};
static constexpr const char *BrakeSurface[] = {"DRY", "WET", "ICE"};
static constexpr const char *GaugeName[] = {"AIRSPEED", "ALTITUDE", "HEADING"};

static ExtraFix eclipseCenter(const Sim &s) { return {-1750 + s.mtime * 58, -2600 + s.mtime * 23, 500}; }
static ExtraFix flockCenter(const Sim &s) {
  return {570 * sinf(s.mtime * 0.031f), -2750 + s.mtime * 56, 205 + 28 * sinf(s.mtime * 0.047f)};
}
static ExtraFix towPlane(const Sim &s) { return {0, -4100 + 36 * s.mtime, 27 + 4.15f * s.mtime}; }
static ExtraFix dockPoint(const Sim &s) { return {s.bayX + 300, s.bayY + 270, 0}; }
static ExtraFix roofPad(const Sim &s) {
  constexpr float x = -255, y = 1330;
  return {x, y, terrainHeight(s, x, y) + 38};
}
static ExtraFix slingPad(const Sim &s, bool destination) {
  float x = destination ? -440 : -535, y = destination ? -652 : -1240;
  return {x, y, terrainHeight(s, x, y) + 0.6f};
}

static bool extraTarget(const Sim &s, float &x, float &y, float &z) {
  if (!isExtraMission(s)) return false;
  const ExtraFlight &m = s.extra;
  ExtraFix target{};
  switch (s.mission) {
    case M_SLING: target = slingPad(s, m.stage != 0); break;
    case M_ECLIPSE: target = eclipseCenter(s); break;
    case M_RALLY:
      if (m.stage >= 3) return false;
      target = RallyFixes[m.stage]; break;
    case M_RIDGE:
      if (m.stage >= 4) return false;
      target = RidgeFixes[m.stage]; break;
    case M_FLAPS:
      if (m.stage >= 3) return false;
      target = FlapFixes[m.stage]; break;
    case M_FLOCK: target = flockCenter(s); break;
    case M_AEROTOW:
      if (m.stage) return false;
      target = towPlane(s); break;
    case M_DOCK: target = dockPoint(s); break;
    case M_ROOFTOP: target = roofPad(s); break;
    case M_NVG: target = {-200, 800, 0}; break;
    case M_HISTORY:
      if (m.stage) return false;
      target = {0,-1050,150}; break;
    case M_FRONT:
      target = {2650,2550,155}; break;
    case M_QUEUE:
      if (m.stage == 0) target = {1050,-4600,330};
      else if (m.stage == 1) target = {1050,-4600,330};
      else return false;
      break;
    default: return false;
  }
  x = target.x; y = target.y; z = target.z;
  return true;
}

static void extraApproach(Sim &s, float distance = 3100) {
  placeAir(s, 0, -distance, distance * .0524f, 0, PLANES[s.plane].approach);
  guideFrom(s, 0, -distance, s.h);
  s.gear = 1;
  s.replay = false;
  s.recN = s.recHead = 0;
  s.recRollout = s.recAcc = 0;
  s.gearWear = false;
  s.afterLanding = false;
  s.landClr = -1;
}

static bool extraStart(Sim &s) {
  if (!isExtraMission(s)) return false;
  ExtraFlight &m = s.extra;
  s.wind = 0;
  s.weather = WX_CLEAR;
  if (s.plane >= HELICOPTER) s.plane = TURBOPROP;
  switch (s.mission) {
    case M_SLING:
      s.plane = HELICOPTER;
      placeAir(s, -535, -1240, 15, .16f, 0);
      break;
    case M_SKYWRITE:
      placeAir(s, -750, -800, 310, .8f, PLANES[s.plane].approach);
      m.toggled = true;
      break;
    case M_SHIFT:
      extraApproach(s, 4000);
      break;
    case M_ECLIPSE:
      placeAir(s, -2200,-2800,500,1.19f,PLANES[s.plane].approach);
      s.tod = .51f;
      break;
    case M_RALLY:
      placeAir(s, 0,-3150,220,0,PLANES[s.plane].approach);
      break;
    case M_NVG:
      s.plane = HELICOPTER;
      s.tod = .96f;
      s.clockStop = true;
      placeAir(s, -230,570,27,0,0);
      break;
    case M_HISTORY:
      placeAir(s, 0,-2350,175,0,PLANES[s.plane].approach);
      break;
    case M_COMFORT:
      extraApproach(s, 5800);
      s.comfort = 100;
      s.weather = WX_STORM;
      break;
    case M_FRONT:
      placeAir(s, 2100,-2600,145,.06f,PLANES[s.plane].approach);
      s.weather = WX_STORM;
      break;
    case M_RIDGE:
      s.plane = GLIDER;
      placeAir(s,-1000,-3950,200,.327f,29);
      s.gear = 1;
      break;
    case M_AEROTOW:
      s.plane = GLIDER;
      placeAir(s,0,-4180,20,0,36);
      break;
    case M_DOCK: {
      s.plane = SEAPLANE;
      s.onWater = s.nlakes;
      s.phase = P_TAXI;
      auto d = dockPoint(s);
      s.x = d.x - 160; s.y = d.y - 145;
      s.yaw = .78f;
      s.wind = .8f;
      break;
    }
    case M_DENSITY:
      s.plane = TURBOPROP;
      s.phase = P_TAKEOFF;
      s.y = 30;
      break;
    case M_GAUGE:
      s.cam = CAM_COCKPIT;
      m.fault = uint8_t(s.rng % 3);
      placeAir(s,-150,-2600,340,.12f,PLANES[s.plane].approach);
      break;
    case M_BRAKING:
      s.plane = TURBOPROP;
      extraApproach(s, 2400);
      break;
    case M_FLOCK:
      s.plane = TURBOPROP;
      placeAir(s,0,-3050,205,0,53);
      break;
    case M_ROOFTOP: {
      s.plane = HELICOPTER;
      auto pad = roofPad(s);
      placeAir(s,pad.x - 75,pad.y - 140,pad.z + 23,0,0);
      break;
    }
    case M_FLAPS:
      s.plane = TURBOPROP;
      s.cam = CAM_COCKPIT;
      placeAir(s,0,-2550,123,0,50);
      break;
    case M_PARABOLA:
      s.plane = BUSINESS_JET;
      placeAir(s,0,-2200,630,0,105);
      break;
    case M_QUEUE:
      placeAir(s,1000,-5500,330,0,PLANES[s.plane].approach);
      if (s.nai) {
        auto &traffic = s.ai[0];
        traffic.x = 0; traffic.y = -3450; traffic.h = 182;
        traffic.yaw = 0; traffic.v = PLANES[traffic.type].approach; traffic.dap = 0;
        traffic.dgate = 0; traffic.state = AI_FINAL;
      }
      break;
    case M_CHECKLIST:
      s.cam = CAM_COCKPIT;
      extraApproach(s,5200);
      m.fault = (uint8_t)(s.rng % 2);
      s.emerg = m.fault ? FAIL_WEAK_GEAR : FAIL_ENGINE;
      atcSay(s, m.fault ? "GEAR HYDRAULIC WARNING" : "LEFT ENGINE THRUST LOW");
      break;
    default: return false;
  }
  return true;
}

static void extraResult(Sim &s, bool ok, float points, const char *label,
                        float silver = 60, float gold = 85) {
  // Keep specific score metrics, including metres and seconds, visible in results and history.
  s.score = (int)lroundf(fmaxf(0, points));
  char message[40];
  snprintf(message, sizeof message, "%s %d", label, s.score);
  missionEnd(s, ok, points >= gold ? 3 : points >= silver ? 2 : 1, message);
}

static bool extraTap(Sim &s) {
  if (!isExtraMission(s) || s.phase == P_PARKED || s.phase == P_CRASHED) return false;
  ExtraFlight &m = s.extra;
  switch (s.mission) {
    case M_SKYWRITE:
      m.toggled = !m.toggled;
      m.hold = 0;
      flashMsg(s, m.toggled ? "SMOKE ON" : "SMOKE OFF", true);
      return true;
    case M_NVG:
      m.toggled = !m.toggled;
      if (m.toggled) m.choices = 1;
      return true;
    case M_AEROTOW:
      if (m.stage) return false;
      if (s.h < 175 || m.metric < 16) flashMsg(s, "TOW HIGHER BEFORE RELEASE", false);
      else {
        m.stage = 1;
        m.hold = s.mtime;
        flashMsg(s, "RELEASED - GLIDE 30 S", true);
      }
      return true;
    case M_DENSITY:
      if (m.stage) return false;
      m.setting = (m.setting + 1) % 3;
      return true;
    case M_GAUGE:
      if (!m.stage) { flashMsg(s, "WAIT FOR THE GAUGE FAULT", false); return true; }
      if (m.hold <= 0) return true;
      if (++m.choices >= 3 && m.setting != m.fault) {
        missionEnd(s, false, 0, "THREE WRONG GAUGES");
      } else if (m.setting == m.fault) {
        extraResult(s, true, 120 - m.choices * 20, "DIAGNOSIS SCORE");
      } else {
        m.setting = (m.setting + 1) % 3;
        m.hold = 0;
        flashMsg(s, "WRONG GAUGE - TRY AGAIN", false);
      }
      return true;
    case M_FLAPS:
      m.setting = (m.setting + 1) % 3;
      return true;
    case M_FLOCK:
      m.setting = !m.setting;
      return true;
    case M_CHECKLIST: {
      if (m.stage >= 3) return false;
      bool ready = m.stage == 0 ? m.setting == m.fault :
                   m.stage == 1 ? fabsf(s.bank) < 8*DEG && s.v > 56 && s.gear > .95f && fabsf(s.vs) < 5 :
                   s.y < -180 && fabsf(s.x) < 160 && fabsf(wrapPi(s.yaw)) < .35f;
      if (ready) { ++m.stage; flashMsg(s, "CHECK CONFIRMED", true); }
      else flashMsg(s, "HOLD THE REQUIRED CONDITION", false);
      return true;
    }
    default: return false;
  }
}

static bool extraActionMission(const Sim &s) {
  return isExtraMission(s) && (s.mission == M_SKYWRITE || s.mission == M_NVG ||
         s.mission == M_AEROTOW || s.mission == M_DENSITY || s.mission == M_GAUGE ||
         s.mission == M_FLAPS || s.mission == M_FLOCK || s.mission == M_CHECKLIST);
}

static bool extraTick(Sim &s, float dt) {
  if (!isExtraMission(s)) return false;
  ExtraFlight &m = s.extra;
  if (s.phase != P_AIR || s.replay) return true;
  if (s.mtime > 350) { missionEnd(s, false, 0, "OUT OF TIME"); return true; }
  auto gap = [&](ExtraFix p) { return hypotf(s.x - p.x, s.y - p.y); };
  switch (s.mission) {
    case M_SKYWRITE:
      if (m.sampleCount < 100 && s.mtime >= m.sampleAt) {
        m.sampleAt = s.mtime + .9f;
        m.smoke[m.sampleCount++] = {s.x, s.y, s.h, m.toggled};
        if (m.toggled) m.metric += .9f;
      }
      m.hold = m.toggled ? 0 : m.hold + dt;
      if ((m.hold > 7 && m.metric >= 6) || m.sampleCount == 100)
        extraResult(s, m.metric >= 6, m.metric, "SMOKE SECONDS", 15, 27);
      break;
    case M_SHIFT:
      if (fabsf(s.bank) > 37 * DEG) {
        float target = s.bank > 0 ? 1 : -1;
        m.offset += (target - m.offset) * dt * 1.7f;
        if (!m.stage && fabsf(m.offset) > .4f) {
          m.stage = 1;
          atcSay(s, "LOAD SHIFTED - COUNTER THE ROLL");
        }
      }
      break;
    case M_ECLIPSE:
      m.toggled = gap(eclipseCenter(s)) < 770;
      if (m.toggled) m.metric += dt;
      if (s.mtime >= 68) extraResult(s, m.metric >= 15, m.metric, "TOTALITY SECONDS", 32, 52);
      break;
    case M_RALLY: {
      static constexpr float ETA[] = {26, 60, 102};
      const auto fix = RallyFixes[m.stage];
      if (gap(fix) < 260 && fabsf(s.h - fix.z) < 105) {
        m.metric += fabsf(s.mtime - ETA[m.stage]);
        if (++m.stage >= 3) extraResult(s, true, 100 - m.metric, "TIMING SCORE");
        else atcSay(s, "CHECKPOINT %d - ETA %d SEC", m.stage + 1, (int)ETA[m.stage]);
      }
      break;
    }
    case M_HISTORY:
      if (!m.stage && gap({0,-1050,150}) < 180 && fabsf(s.h - 150) < 80) {
        m.stage = 1;
        s.tod = .31f;
        flashMsg(s, "TIME GATE - 1930 AIRFIELD", true);
      }
      break;
    case M_COMFORT:
      if (s.mtime >= m.sampleAt && m.sampleCount < sizeof m.comfort) {
        m.sampleAt = s.mtime + 2.4f;
        float roughness = fabsf(s.bank) * 22 + fabsf(s.vs) * 4 + weatherTurbulence(s) * 12;
        m.comfort[m.sampleCount++] = (uint8_t)fminf(100, roughness);
        m.metric += roughness;
      }
      break;
    case M_FRONT:
      if (s.h < s.cloudTop) m.metric += weatherEcho(s, s.x, s.y) * dt;
      if (gap({2650,2550,155}) < 420) extraResult(s, true, 100 - m.metric * 4, "SMOOTH AIR SCORE");
      break;
    case M_RIDGE: {
      const auto fix = RidgeFixes[m.stage];
      if (gap(fix) < 330 && s.h > 35 && s.h < 820) {
        if (++m.stage == 4) extraResult(s, true, 325 - s.mtime, "RIDGE SCORE", 65, 110);
        else flashMsg(s, "RIDGE CHECKPOINT", true);
      }
      break;
    }
    case M_AEROTOW:
      if (m.stage && s.mtime - m.hold >= 30)
        extraResult(s, s.h > 30, m.metric * 1.9f, "TOW CONTROL SCORE");
      break;
    case M_DENSITY:
      if (s.h > 22 && s.y < RWY_LEN + 180)
        extraResult(s, true, 50 + m.setting * 25, "LOAD SCORE");
      break;
    case M_GAUGE: {
      if (!m.stage && s.mtime > 7) {
        m.stage = 1;
        m.lastAirspeed = s.v; m.lastAltitude = s.h;
        m.lastHeading = wrapPi(s.yaw);
        flashMsg(s, "ONE GAUGE HAS FROZEN", false);
      }
      if (m.stage) {
        m.hold += dt;
        m.setting = ((int)(m.hold / 3) + m.choices) % 3;
      }
      break;
    }
    case M_FLOCK: {
      const auto flock = flockCenter(s);
      float distance = gap(flock);
      if (distance < 55 || (distance < 95 && fabsf(s.h - flock.z) < 35)) {
        missionEnd(s, false, 0, "FLOCK SCATTERED");
      } else if (distance < 310 && fabsf(s.h - flock.z) < 85) {
        m.metric += dt;
        if (m.metric >= 28) extraResult(s, true, 140 - s.mtime, "ESCORT SCORE");
      }
      break;
    }
    case M_FLAPS: {
      auto fix = FlapFixes[m.stage];
      if (gap(fix) < 245 && fabsf(s.h - fix.z) < 65 && s.v < 55 && m.setting) {
        m.metric += fmaxf(0, 60 - s.v);
        if (++m.stage == 3) extraResult(s, true, 32 + m.metric, "SLOW FLIGHT SCORE");
        else flashMsg(s, "SLOW CHECKPOINT", true);
      }
      break;
    }
    case M_PARABOLA:
      if (m.stage == 0 && s.pitch > 16*DEG && s.vs > 6) {
        m.stage = 1;
        m.hold = 0;
        flashMsg(s, "PUSH FOR ZERO G", true);
      } else if (m.stage == 1) {
        if (fabsf(m.metric) < .22f && fabsf(s.bank) < 18*DEG && s.h > 280) {
          m.hold += dt;
          m.elapsed += dt;
        }
        if (s.pitch < -19*DEG) {
          if (m.hold >= 1.1f) ++m.choices;
          m.stage = 0;
          if (m.choices >= 3) extraResult(s, true, m.elapsed, "ZERO G SECONDS", 6, 10);
          else flashMsg(s, "PULL UP FOR NEXT ARC", true);
        }
      }
      break;
    case M_CHECKLIST:
      if (!m.stage) m.setting = ((int)(s.mtime / 3)) % 2;
      break;
    case M_QUEUE: {
      float radius = gap({1050,-4600,330});
      if (!m.stage && radius < 1000) {
        m.stage = 1;
        m.navTime = s.mtime;
        m.lastHeading = s.yaw;
        atcSay(s, "HOLD EAST OF FINAL - TRAFFIC AHEAD");
      } else if (m.stage == 1) {
        if (radius > 1450) { m.navTime = s.mtime; m.offset = 0; }
        else m.offset += fabsf(wrapPi(s.yaw - m.lastHeading));
        m.lastHeading = s.yaw;
        if (s.mtime - m.navTime > 24 && m.offset > .85f && !runwayBusy(s, 0, -1)) {
          m.stage = 2;
          atcSay(s, "TRAFFIC CLEAR - CLEARED TO LAND");
        }
      }
      break;
    }
    default: break;
  }
  return true;
}

static bool extraControls(Sim &s, float r, float p, float dt) {
  if (!isExtraMission(s) || s.replay || s.phase == P_PARKED || s.phase == P_CRASHED) return false;
  ExtraFlight &m = s.extra;
  if (s.mission == M_DENSITY && !m.stage && s.phase == P_TAKEOFF) {
    if (p > 10) { m.stage = 1; flashMsg(s, "TAKEOFF ROLL", true); }
    else return true;
  }
  if (s.mission == M_DOCK && s.phase == P_TAXI) {
    ExtraFix d = dockPoint(s);
    float throttle = fminf(1, fmaxf(0, (12 - p) / 34));
    s.v += (throttle * 6 - s.v) * fminf(1, dt * 2.2f);
    s.yaw = wrapPi(s.yaw + fminf(.65f,fmaxf(-.65f,r / 48)) * dt);
    s.x += (s.v * sinf(s.yaw) + s.wind) * dt;
    s.y += s.v * cosf(s.yaw) * dt;
    s.mtime += dt;
    float distance = hypotf(s.x - d.x, s.y - d.y);
    if (distance < 14 && s.v < 1.8f) extraResult(s, true, 100 - distance * 3, "DOCK SCORE");
    else if (distance < 6 || lakeAt(s, s.x, s.y) < 0 || s.mtime > 180)
      missionEnd(s, false, 0, "DOCK APPROACH FAILED");
    return true;
  }
  if (s.mission == M_AEROTOW && !m.stage && s.phase == P_AIR) {
    auto tug = towPlane(s);
    s.v = 36;
    s.x += r * .20f * dt;
    s.y = tug.y - 80;
    s.h += (tug.z - 6 - s.h) * dt * .8f + p * .10f * dt;
    s.bank = r * .57f * DEG;
    s.pitch = .085f + p * .11f * DEG;
    s.mtime += dt;
    s.cntAir += dt;
    if (fabsf(s.x - tug.x) < 23 && fabsf(s.h - tug.z) < 18) m.metric += dt;
    if (fabsf(s.x - tug.x) > 65 || fabsf(s.h - tug.z) > 46 || s.mtime > 95)
      missionEnd(s, false, 0, "TOW LINE BROKE");
    return true;
  }
  return false;
}

static bool extraHeli(Sim &s, float dt, float ground) {
  ExtraFlight &m = s.extra;
  if (missionIs(s, M_SLING)) {
    auto pickup = slingPad(s, false), drop = slingPad(s, true);
    if (!m.stage) {
      bool near = hypotf(s.x-pickup.x,s.y-pickup.y) < 12 && s.h-pickup.z > 10 &&
                  s.h-pickup.z < 24 && s.v < 3;
      m.hold = near ? m.hold + dt : 0;
      if (m.hold > 1.5f) {
        m.stage = 1; m.hold = 0; s.heliAlt = 27;
        flashMsg(s, "CRATE ATTACHED", true);
      }
    } else {
      float vx = s.v * sinf(s.yaw), vy = s.v * cosf(s.yaw);
      m.swingVX += (-m.loadX * 1.7f - m.swingVX * .95f) * dt - (vx - m.lastVX) * 1.35f;
      m.swingVY += (-m.loadY * 1.7f - m.swingVY * .95f) * dt - (vy - m.lastVY) * 1.35f;
      m.loadX += m.swingVX * dt; m.loadY += m.swingVY * dt;
      m.lastVX = vx; m.lastVY = vy;
      float gap = hypotf(s.x + m.loadX - drop.x, s.y + m.loadY - drop.y);
      if (gap < 10 && s.v < 2 && s.h - drop.z < 17 && hypotf(m.swingVX,m.swingVY) < 3)
        extraResult(s, true, 100 - gap * 4, "SLING SCORE");
      else if (s.h < ground + 6 || hypotf(m.loadX,m.loadY) > 22)
        missionEnd(s, false, 0, "LOAD LOST");
    }
    return s.phase != P_AIR;
  }
  if (missionIs(s, M_ROOFTOP)) {
    auto pad = roofPad(s);
    float gap = hypotf(s.x - pad.x, s.y - pad.y);
    // Simulated gust across the roof edge.
    if (gap < 72 && s.h < pad.z + 27) s.x += sinf(s.mtime * 1.3f) * 2.0f * dt;
    if (gap < 24 && s.h <= pad.z) {
      bool safe = gap <= 13 && s.v < 3 && s.vs > -4.7f;
      extraResult(s, safe, 100 - gap * 4, "PAD SCORE");
      if (safe) { s.h = pad.z; ++s.cntLanding; }
      return true;
    }
  }
  if (missionIs(s, M_NVG) && s.h <= ground + 0.1f) {
    float gap = hypotf(s.x + 200, s.y - 800);
    bool safe = gap < 18 && s.v < 3 && m.choices;
    extraResult(s, safe, 100 - gap * 3, "NIGHT LANDING SCORE");
    if (safe) ++s.cntLanding;
    return true;
  }
  return false;
}

static bool extraLanding(Sim &s) {
  if (!isExtraMission(s)) return false;
  ExtraFlight &m = s.extra;
  switch (s.mission) {
    case M_SHIFT: {
      float score = 98 - fabsf(s.tdVs) * 13 - fabsf(s.tdWX) * 1.9f;
      extraResult(s, m.stage && score > 10, score, "CARGO LANDING SCORE");
      return true;
    }
    case M_COMFORT: {
      float rough = m.sampleCount ? m.metric / m.sampleCount : 0;
      extraResult(s, true, fmaxf(0, 100 - rough * 1.8f - fabsf(s.tdVs) * 8), "COMFORT SCORE");
      return true;
    }
    case M_BRAKING: {
      m.priorScore[m.stage] = fmaxf(0, s.y - s.tdWY);
      if (++m.stage < 3) {
        s.weather = m.stage == 1 ? WX_RAIN : WX_SNOW;
        refreshWeatherCells(s);
        extraApproach(s, 2400);
        atcSay(s, "STOP LOGGED - NEXT: %s", BrakeSurface[m.stage]);
      } else {
        s.score = (int)m.priorScore[2];
        char result[40];
        snprintf(result, sizeof result, "DRY %d  WET %d  ICE %d M", (int)m.priorScore[0],
                 (int)m.priorScore[1], (int)m.priorScore[2]);
        missionEnd(s, true, s.score < 790 ? 3 : s.score < 1040 ? 2 : 1, result);
      }
      return true;
    }
    case M_QUEUE:
    case M_HISTORY:
    case M_CHECKLIST: {
      bool done = s.mission == M_QUEUE ? m.stage == 2 : s.mission == M_CHECKLIST ? m.stage == 3 : m.stage == 1;
      extraResult(s, done, 100 - fabsf(s.tdVs) * 12 - fabsf(s.tdWX) * 1.3f, "LANDING SCORE");
      return true;
    }
    default: return false;
  }
}

static bool extraHint(const Sim &s, char *out, size_t n) {
  if (!isExtraMission(s)) return false;
  const ExtraFlight &m = s.extra;
  // These prompts double as the control reference for each challenge.
  switch (s.mission) {
    case M_SLING: snprintf(out,n,m.stage ? "LOWER CRATE AT TARGET" : "HOVER AT 15 M TO HOOK"); break;
    case M_SKYWRITE: snprintf(out,n,"SMOKE %s  TAP TO TOGGLE",m.toggled ? "ON" : "OFF"); break;
    case M_SHIFT: snprintf(out,n,m.stage ? "COUNTER BIAS %+.1f" : "BANK 37 DEG TO SHIFT LOAD",m.offset); break;
    case M_ECLIPSE: snprintf(out,n,"%s  %d S",m.toggled ? "TOTALITY" : "FOLLOW SHADOW",(int)m.metric); break;
    case M_RALLY: {
      static constexpr unsigned times[] = {26,60,102};
      unsigned target = m.stage < 3 ? m.stage : 2;
      const auto &fix = RallyFixes[target];
      int bearing = (360 + (int)lroundf(atan2f(fix.x-s.x,fix.y-s.y)*RAD)) % 360;
      snprintf(out,n,"%03d / %uS   CLOCK %d",bearing,times[target],(int)s.mtime); break;
    }
    case M_NVG: snprintf(out,n,"TAP NVG  %s",m.toggled ? "LAND AT PAD" : "NORMAL VIEW"); break;
    case M_HISTORY: snprintf(out,n,m.stage ? "1930  LAND AT METRO" : "AIM THROUGH TIME GATE"); break;
    case M_COMFORT: snprintf(out,n,"COMFORT %d%%",(int)s.comfort); break;
    case M_FRONT: snprintf(out,n,"USE RADAR - FIND THE GAP"); break;
    case M_RIDGE: snprintf(out,n,"RIDGE %u/4   LIFT %.1f",m.stage+1,thermalLift(s,s.x,s.y)); break;
    case M_AEROTOW: snprintf(out,n,m.stage ? "GLIDE 30 S AFTER RELEASE" : "CENTRE ON TUG  TAP RELEASE"); break;
    case M_DOCK: snprintf(out,n,"TILT BACK TO STOP AT DOCK"); break;
    case M_DENSITY: {
      constexpr const char *loads[] = {"LIGHT","MEDIUM","HEAVY"};
      if (m.stage) snprintf(out,n,"ROTATE AT %d KM/H",int((PLANES[s.plane].rotate+2.5f*m.setting)*3.6f));
      else snprintf(out,n,"%s  TAP LOAD / TILT BACK",loads[m.setting]);
      break;
    }
    case M_GAUGE: snprintf(out,n,m.stage ? "TAP: %s" : "WATCH THE THREE GAUGES",GaugeName[m.setting]); break;
    case M_BRAKING: snprintf(out,n,"%s RUNWAY  STOP STRAIGHT",BrakeSurface[m.stage < 3 ? m.stage : 2]); break;
    case M_FLOCK: snprintf(out,n,"%s  ESCORT %d/28 S",m.setting ? "FAST" : "SLOW",(int)m.metric); break;
    case M_ROOFTOP: snprintf(out,n,"HOVER, THEN LOWER ONTO H"); break;
    case M_FLAPS: snprintf(out,n,"FLAPS %u  GATE %u/3",m.setting,m.stage+1); break;
    case M_PARABOLA: snprintf(out,n,"%+.1f G  %u/3  %s",m.metric,m.choices,m.stage ? "PUSH" : "PULL"); break;
    case M_QUEUE: snprintf(out,n,m.stage == 2 ? "CLEARED TO LAND" : "HOLD EAST OF FINAL"); break;
    case M_CHECKLIST: {
      constexpr const char *check[] = {"","2 LEVEL / GEAR DOWN / TAP","3 ALIGN FINAL / TAP","CHECKLIST DONE - LAND"};
      if (!m.stage) snprintf(out,n,"1 TAP IF %s FAULT",m.setting ? "GEAR" : "ENGINE");
      else snprintf(out,n,"%s",check[m.stage]);
      break;
    }
    default: return false;
  }
  return true;
}

static bool frozenInstrument(const Sim &s, int gauge) {
  return missionIs(s, M_GAUGE) && s.extra.stage && s.extra.fault == gauge;
}
static float shownSpeed(const Sim &s) { return displaysDead(s) ? 0 : frozenInstrument(s, 0) ? s.extra.lastAirspeed : s.longHaul ? s.v * airspeedGain(s.h) : s.v; }
static float shownAltitude(const Sim &s) { return displaysDead(s) ? 0 : frozenInstrument(s, 1) ? s.extra.lastAltitude : s.h; }
static float shownHeading(const Sim &s) { return frozenInstrument(s, 2) ? s.extra.lastHeading : s.yaw; }
