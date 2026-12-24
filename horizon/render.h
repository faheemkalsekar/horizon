// Pure rendering + flight-sim logic (no Arduino deps) so it also builds on the host for previews.
// The screen is drawn in horizontal strips of W x STRIP pixels; colours are RGB565 stored
// byte-swapped so a strip buffer can be DMA'd to the ST7789 as-is.
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <initializer_list>
#include <stdarg.h>
#include "font.h"

#ifdef ARDUINO  // optional on-device profiling of drawSim
extern "C" unsigned long micros(void);
#define PROF_T() micros()
#else
#define PROF_T() 0UL
#endif
static unsigned long profGround, profSpr, profHud, profView;
#ifndef ARDUINO
static int hostBuildings, hostWetBuildings;
#endif
// fine-grained simView profile: time spent from each mark to the next
static unsigned long profSec[8], profLast;
static int profCur = -1;
static inline void profMark(int i) {
  unsigned long t = PROF_T();
  if (profCur >= 0) profSec[profCur] += t - profLast;
  profCur = i;
  profLast = t;
}

#define W 320
#define H 240
#define STRIP 24
#define CX 160
#define CY 120
#define PPD 4.0f  // horizon: pixels per degree of pitch
#define DEG 0.017453293f
#define RAD 57.29578f

static constexpr uint16_t RGB(int r, int g, int b) {
  return (uint16_t)((((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)) >> 8 |
                    (((((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)) & 0xFF) << 8));
}

static constexpr uint16_t C_SKY = RGB(40, 170, 250);
static constexpr uint16_t C_GROUND = RGB(140, 70, 20);
static constexpr uint16_t C_WHITE = RGB(255, 255, 255);
static constexpr uint16_t C_BLACK = RGB(0, 0, 0);
static constexpr uint16_t C_YELLOW = RGB(255, 205, 0);
static constexpr uint16_t C_GREEN = RGB(60, 255, 90);
static constexpr uint16_t C_RED = RGB(255, 60, 40);

// RGB565 colours are stored byte-swapped; these unpack, blend and repack them at run time.
static inline void unpack565(uint16_t c, int &r, int &g, int &b) {
  c = (uint16_t)(c >> 8 | c << 8);
  r = (c >> 11) << 3; g = ((c >> 5) & 63) << 2; b = (c & 31) << 3;
}
static inline uint16_t mix565(uint16_t a, uint16_t b, int t) {  // t: 0 = a .. 256 = b
  int r0, g0, b0, r1, g1, b1;
  unpack565(a, r0, g0, b0);
  unpack565(b, r1, g1, b1);
  return RGB(r0 + ((r1 - r0) * t >> 8), g0 + ((g1 - g0) * t >> 8), b0 + ((b1 - b0) * t >> 8));
}
static inline uint16_t dim565(uint16_t c, int l) {  // l: 0 = black .. 256 = unchanged
  int r, g, b;
  unpack565(c, r, g, b);
  return RGB(r * l >> 8, g * l >> 8, b * l >> 8);
}

// Cheap blend for edges and fades. t: 0 = a .. 32 = b
static inline uint16_t blend565(uint16_t a, uint16_t b, uint32_t t) {
  uint32_t x = (uint16_t)(a >> 8 | a << 8), y = (uint16_t)(b >> 8 | b << 8);
  x = (x | x << 16) & 0x07E0F81F;
  y = (y | y << 16) & 0x07E0F81F;
  x = (x + ((y - x) * t >> 5)) & 0x07E0F81F;
  x |= x >> 16;
  return (uint16_t)((x & 0xFFFF) >> 8 | x << 8);
}

// Colours of the world for the current time of day (computed once per frame).
struct Palette {
  uint16_t sky[10], fine[80], g1, g2, field, flat, haze, asph, stripe, taxi, taxiY, cloudG, cloudW, trunk, leaf;
  int light;   // 0..256 overall brightness for buildings and aircraft
  float clock; // animation clock (seconds) for sprites
  bool night;  // lights on
};
static Palette PAL;

struct Strip {
  uint16_t *buf;
  int y0;
};

// ---------------- primitives (all clip to the current strip) ----------------
static inline void hspan(Strip &s, int y, int x0, int x1, uint16_t c) {
  y -= s.y0;
  if (y < 0 || y >= STRIP) return;
  if (x0 < 0) x0 = 0;
  if (x1 > W) x1 = W;
  uint16_t *p = s.buf + y * W;
  if (x0 >= x1) return;
  if (x0 & 1) p[x0++] = c;
  if (x1 > x0 && (x1 & 1)) p[--x1] = c;
  uint32_t *q = (uint32_t *)(void *)(p + x0), *end = (uint32_t *)(void *)(p + x1);  // two pixels at a time
  for (const uint32_t two = (uint32_t)c << 16 | c; q < end; q++) *q = two;
}

static inline void fillRect(Strip &s, int x, int y, int w, int h, uint16_t c) {
  int ya = y > s.y0 ? y : s.y0, yb = y + h < s.y0 + STRIP ? y + h : s.y0 + STRIP;
  for (int yy = ya; yy < yb; yy++) hspan(s, yy, x, x + w, c);
}

static inline void pset(Strip &s, int x, int y, uint16_t c) {
  y -= s.y0;
  if ((unsigned)x < W && (unsigned)y < STRIP) s.buf[y * W + x] = c;
}

// Liang-Barsky clip of a segment to a rectangle.
static bool clipLine(float &x0, float &y0, float &x1, float &y1, float xmin, float ymin, float xmax,
                     float ymax) {
  float t0 = 0, t1 = 1, dx = x1 - x0, dy = y1 - y0;
  float p[4] = {-dx, dx, -dy, dy}, q[4] = {x0 - xmin, xmax - x0, y0 - ymin, ymax - y0};
  for (int i = 0; i < 4; i++) {
    if (p[i] == 0) {
      if (q[i] < 0) return false;
    } else {
      float r = q[i] / p[i];
      if (p[i] < 0) {
        if (r > t1) return false;
        if (r > t0) t0 = r;
      } else {
        if (r < t0) return false;
        if (r < t1) t1 = r;
      }
    }
  }
  float ax = x0 + t0 * dx, ay = y0 + t0 * dy;
  x1 = x0 + t1 * dx;
  y1 = y0 + t1 * dy;
  x0 = ax;
  y0 = ay;
  return true;
}

// Fixed-point helpers: screen coordinates in 1/16 px (floats are slow on the FPU-less C3).
static inline int32_t fx16(float v) {
  if (v > 60000) v = 60000;
  if (v < -60000) v = -60000;
  return (int32_t)(v * 16 + (v >= 0 ? 0.5f : -0.5f));
}

// Line clipped to the strip: only the rows / columns inside the strip are visited.
static void line(Strip &s, float fx0, float fy0, float fx1, float fy1, uint16_t c) {
  int32_t x0 = fx16(fx0), y0 = fx16(fy0), x1 = fx16(fx1), y1 = fx16(fy1);
  const int32_t top = s.y0 * 16 - 8, bot = (s.y0 + STRIP) * 16 - 8;
  if ((y0 < top && y1 < top) || (y0 >= bot && y1 >= bot)) return;
  int32_t dx = x1 - x0, dy = y1 - y0;
  if (abs(dx) >= abs(dy)) {  // shallow: one pixel per column
    if (dx < 0) { int32_t t = x0; x0 = x1; x1 = t; t = y0; y0 = y1; y1 = t; dx = -dx; dy = -dy; }
    int32_t xa = (x0 + 8) >> 4, xb = (x1 + 8) >> 4;
    if (xa < 0) xa = 0;
    if (xb > W - 1) xb = W - 1;
    if (xa > xb) return;
    int64_t yF = ((int64_t)y0 * 4096), step = dx ? ((int64_t)dy * 65536) / dx : 0;
    if (dx) yF += ((int64_t)(xa * 16 - x0) * dy * 4096) / dx;
    for (int32_t x = xa; x <= xb; x++, yF += step) {
      int32_t y = (int32_t)((yF + 0x8000) >> 16) - s.y0;
      if ((uint32_t)y < STRIP) s.buf[y * W + x] = c;
    }
  } else {  // steep: one pixel per row, rows of this strip only
    if (dy < 0) { int32_t t = x0; x0 = x1; x1 = t; t = y0; y0 = y1; y1 = t; dx = -dx; dy = -dy; }
    int32_t ya = (y0 + 8) >> 4, yb = (y1 + 8) >> 4;
    if (ya < s.y0) ya = s.y0;
    if (yb > s.y0 + STRIP - 1) yb = s.y0 + STRIP - 1;
    if (ya > yb) return;
    int64_t xF = ((int64_t)x0 * 4096) + ((int64_t)(ya * 16 - y0) * dx * 4096) / dy, step = ((int64_t)dx * 65536) / dy;
    for (int32_t y = ya; y <= yb; y++, xF += step) {
      int32_t x = (int32_t)((xF + 0x8000) >> 16);
      if ((uint32_t)x < W) s.buf[(y - s.y0) * W + x] = c;
    }
  }
}

static void thickLine(Strip &s, float x0, float y0, float x1, float y1, int t, uint16_t c) {
  if (t <= 1) { line(s, x0, y0, x1, y1, c); return; }
  bool steep = fabsf(y1 - y0) > fabsf(x1 - x0);
  for (int i = -(t / 2); i < t - t / 2; i++) {
    if (steep) line(s, x0 + i, y0, x1 + i, y1, c);
    else line(s, x0, y0 + i, x1, y1 + i, c);
  }
}

// Filled triangle, corners in 1/16 px, pixel centres at +0.5. With smooth set, the pixels just outside the left and
// right edges are blended by how much the triangle covers them, so silhouettes have no staircase. Pixels inside are
// always solid, so neighbouring triangles never let the background through.
static void fillTriI(Strip &s, const int32_t (*P)[2], uint16_t c, bool smooth) {
  int32_t ymin = P[0][1], ymax = P[0][1], left = P[0][0], right = P[0][0];
  for (int i = 1; i < 3; i++) {
    if (P[i][1] < ymin) ymin = P[i][1];
    if (P[i][1] > ymax) ymax = P[i][1];
    if (P[i][0] < left) left = P[i][0];
    if (P[i][0] > right) right = P[i][0];
  }
  int32_t ya = (ymin + 7) >> 4, yb = (ymax - 8) >> 4;  // ceil(ymin - .5), floor(ymax - .5)
  if (ya < s.y0) ya = s.y0;
  if (yb > s.y0 + STRIP - 1) yb = s.y0 + STRIP - 1;
  if (ya > yb) return;
  struct E { int32_t ylo, yhi, wide; int64_t x, step; } e[3];  // x: 1/16 px in 16.16 on this row
  int ne = 0;
  for (int i = 0; i < 3; i++) {
    const int32_t *a = P[i], *b = P[(i + 1) % 3];
    if (a[1] == b[1]) continue;
    int32_t dx = b[0] - a[0], dy = b[1] - a[1];
    int64_t k = abs(dx) < 32768 ? (int32_t)(dx * 65536) / dy : ((int64_t)dx * 65536) / dy;
    int32_t run = k < 0 ? (int32_t)(-k >> 12) : (int32_t)(k >> 12);  // sideways run per row, 1/16 px
    e[ne++] = {a[1] < b[1] ? a[1] : b[1], a[1] < b[1] ? b[1] : a[1], run < 16 ? 16 : run > 256 ? 256 : run,
               (int64_t)a[0] * 65536 + (ya * 16 + 8 - a[1]) * k, k * 16};
  }
  for (int32_t y = ya; y <= yb; y++) {
    int32_t yc = y * 16 + 8, xl = INT32_MAX, xr = INT32_MIN, wl = 16, wr = 16;
    for (int i = 0; i < ne; i++) {
      if (yc >= e[i].ylo && yc < e[i].yhi) {
        int32_t x = (int32_t)(e[i].x >> 16);
        if (x < xl) { xl = x; wl = e[i].wide; }
        if (x > xr) { xr = x; wr = e[i].wide; }
      }
      e[i].x += e[i].step;
    }
    if (xl > xr) continue;
    int32_t x0 = (xl + 7) >> 4, x1 = ((xr - 8) >> 4) + 1;
    hspan(s, y, x0, x1, c);
    if (!smooth) continue;
    uint16_t *p = s.buf + (y - s.y0) * W;
    if (x0 > 0 && x0 <= W) {
      int32_t stop = (left - 8) >> 4, d = xl - (x0 * 16 - 8), drop = wl == 16 ? 0 : 512 / wl;
      int32_t cover = 32 - d * 32 / wl;
      for (int32_t x = x0 - 1; x >= 0 && x >= stop && cover > 1; x--, cover -= drop) {
        if (p[x] != c) p[x] = blend565(p[x], c, cover);
        if (!drop) break;
      }
    }
    if (x1 < x0) x1 = x0;
    if (x1 >= 0 && x1 < W) {
      int32_t stop = (right + 8) >> 4, d = x1 * 16 + 8 - xr, drop = wr == 16 ? 0 : 512 / wr;
      int32_t cover = 32 - d * 32 / wr;
      for (int32_t x = x1; x < W && x <= stop && cover > 1; x++, cover -= drop) {
        if (p[x] != c) p[x] = blend565(p[x], c, cover > 32 ? 32 : cover);
        if (!drop) break;
      }
    }
  }
}
static void fillTri(Strip &s, float fx0, float fy0, float fx1, float fy1, float fx2, float fy2, uint16_t c) {
  const int32_t P[3][2] = {{fx16(fx0), fx16(fy0)}, {fx16(fx1), fx16(fy1)}, {fx16(fx2), fx16(fy2)}};
  fillTriI(s, P, c, false);
}

static void text(Strip &s, int x, int y, const char *str, int sc, uint16_t c) {
  if (y >= s.y0 + STRIP || y + 8 * sc <= s.y0) return;
  for (; *str && x < W; str++, x += 6 * sc) {
    if (x + 5 * sc <= 0 || *str == ' ') continue;
    const uint8_t *g = FONT5X7 + ((uint8_t)*str & 0x7F) * 5;
    for (int row = 0; row < 8; row++) {
      int top = y + row * sc;
      if (top + sc <= s.y0 || top >= s.y0 + STRIP) continue;
      int bits = 0;
      for (int col = 0; col < 5; col++) bits |= (g[col] >> row & 1) << col;
      for (int col = 0; bits >> col; col++) {
        if (!(bits >> col & 1)) continue;
        int first = col;
        while (bits >> (col + 1) & 1) col++;
        fillRect(s, x + first * sc, top, (col + 1 - first) * sc, sc, c);
      }
    }
  }
}

static inline int textW(const char *str, int sc) { return (int)strlen(str) * 6 * sc - sc; }

// Text with a 1px dark outline so it reads over sky and ground.
static void textO(Strip &s, int x, int y, const char *str, int sc, uint16_t c) {
  if (y > s.y0 + STRIP || y + 8 * sc + 1 < s.y0) return;
  if (sc == 1) {  // glyph rows as bit masks: outline and letter in one pass
    for (; *str && x < W; str++, x += 6) {
      if (x < -6 || *str == ' ') continue;
      const uint8_t *g = FONT5X7 + ((uint8_t)*str & 0x7F) * 5;
      uint32_t ink[10] = {};
      for (int col = 0; col < 5; col++)
        for (int row = 0; row < 8; row++) ink[row + 1] |= (uint32_t)(g[col] >> row & 1) << (col + 1);
      for (int row = 0; row < 10; row++) {
        int yy = y - 1 + row - s.y0;
        if ((unsigned)yy >= STRIP) continue;
        uint32_t edge = ink[row] << 1 | ink[row] >> 1 | (row ? ink[row - 1] : 0) | (row < 9 ? ink[row + 1] : 0);
        uint16_t *p = s.buf + yy * W + x - 1;
        for (int col = 0; (edge | ink[row]) >> col; col++)
          if ((unsigned)(x - 1 + col) < W) {
            if (ink[row] >> col & 1) p[col] = c;
            else if ((edge >> col & 1) && !(col == 0 && p[col] == c)) p[col] = C_BLACK;
          }
      }
    }
    return;
  }
  text(s, x - 1, y, str, sc, C_BLACK);  // outline from the 4 neighbours (half the cost of 8)
  text(s, x + 1, y, str, sc, C_BLACK);
  text(s, x, y - 1, str, sc, C_BLACK);
  text(s, x, y + 1, str, sc, C_BLACK);
  text(s, x, y, str, sc, c);
}

static void drawMessage(Strip &s, const char *l1, const char *l2) {
  fillRect(s, 0, s.y0, W, STRIP, C_BLACK);
  text(s, (W - textW(l1, 2)) / 2, 96, l1, 2, C_WHITE);
  text(s, (W - textW(l2, 1)) / 2, 124, l2, 1, C_WHITE);
}

// Fixed yellow aircraft symbol at screen centre.
static void drawAircraft(Strip &s) {
  fillRect(s, CX - 92, CY - 3, 58, 7, C_BLACK);
  fillRect(s, CX - 91, CY - 2, 56, 5, C_YELLOW);
  fillRect(s, CX - 38, CY - 2, 5, 16, C_BLACK);
  fillRect(s, CX - 37, CY - 1, 3, 14, C_YELLOW);
  fillRect(s, CX + 34, CY - 3, 58, 7, C_BLACK);
  fillRect(s, CX + 35, CY - 2, 56, 5, C_YELLOW);
  fillRect(s, CX + 33, CY - 2, 5, 16, C_BLACK);
  fillRect(s, CX + 34, CY - 1, 3, 14, C_YELLOW);
  fillRect(s, CX - 4, CY - 4, 9, 9, C_BLACK);
  fillRect(s, CX - 3, CY - 3, 7, 7, C_YELLOW);
}

// ---------------- artificial horizon ----------------
// Geometry is computed once per frame (soft-float is slow on the C3); strips only rasterise it.
struct HLine { float x0, y0, x1, y1; int16_t ya, yb; };
struct HLabel { int16_t x, y; char t[4]; };
struct HView {
  float s, c, off;
  HLine ln[48];
  int nl;
  HLabel lb[24];
  int nlb;
  float ptr[6];  // roll pointer triangle
};

static void horizonView(float r, float p, HView &v) {
  float s = sinf(r * DEG), c = cosf(r * DEG), off = p * PPD;
  v.s = s; v.c = c; v.off = off; v.nl = 0; v.nlb = 0;
  auto X = [&](float u, float w) { return CX + u * c + w * s; };
  auto Y = [&](float u, float w) { return CY - u * s + w * c; };
  auto add = [&](float x0, float y0, float x1, float y1) {
    HLine &l = v.ln[v.nl++];
    l.x0 = x0; l.y0 = y0; l.x1 = x1; l.y1 = y1;
    l.ya = (int16_t)floorf(fminf(y0, y1)) - 1;
    l.yb = (int16_t)ceilf(fmaxf(y0, y1)) + 1;
  };
  for (int t = -1; t <= 0; t++) add(X(-400, off + t), Y(-400, off + t), X(400, off + t), Y(400, off + t));
  for (int a = -90; a <= 90; a += 5) {
    if (a == 0) continue;
    float w = off - a * PPD;
    if (fabsf(w) > 150) continue;
    float half = (a % 10 == 0) ? 36 : 16;
    add(X(-half, w), Y(-half, w), X(half, w), Y(half, w));
    if (a % 10 == 0)
      for (int side = -1; side <= 1; side += 2) {
        HLabel &L = v.lb[v.nlb++];
        snprintf(L.t, sizeof L.t, "%d", abs(a));
        L.x = lroundf(X(side * (half + 12), w)) - textW(L.t, 1) / 2;
        L.y = lroundf(Y(side * (half + 12), w)) - 4;
      }
  }
  const float R = 104;
  static float tick[11][4];
  static bool tickInit = false;
  if (!tickInit) {
    const int A[11] = {-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60};
    for (int i = 0; i < 11; i++) {
      float ra = A[i] * DEG, len = (A[i] % 30 == 0) ? 12 : 7, ux = sinf(ra), uy = -cosf(ra);
      tick[i][0] = CX + ux * R; tick[i][1] = CY + uy * R;
      tick[i][2] = CX + ux * (R + len); tick[i][3] = CY + uy * (R + len);
    }
    tickInit = true;
  }
  for (auto &t : tick) add(t[0], t[1], t[2], t[3]);
  float ux = -s, uy = -c, nx = c * 7, ny = -s * 7;
  float px = CX + ux * (R - 2), py = CY + uy * (R - 2), bx = CX + ux * (R - 14), by = CY + uy * (R - 14);
  float tri[6] = {px, py, bx + nx, by + ny, bx - nx, by - ny};
  memcpy(v.ptr, tri, sizeof tri);
}

static void drawHorizon(Strip &st, const HView &v) {
  float s = v.s, c = v.c, off = v.off;
  for (int row = 0; row < STRIP; row++) {
    float dy = st.y0 + row - CY;
    uint16_t *line_ = st.buf + row * W;
    if (fabsf(s) < 1e-4f) {
      uint16_t col = (dy * c > off) ? C_GROUND : C_SKY;
      for (int x = 0; x < W; x++) line_[x] = col;
      continue;
    }
    float xb = CX + (off - dy * c) / s;
    int xi = xb < 0 ? 0 : xb > W ? W : (int)xb;
    uint16_t left = s > 0 ? C_SKY : C_GROUND, right = s > 0 ? C_GROUND : C_SKY;
    for (int x = 0; x < xi; x++) line_[x] = left;
    for (int x = xi; x < W; x++) line_[x] = right;
  }
  int y1 = st.y0 + STRIP;
  for (int i = 0; i < v.nl; i++) {
    const HLine &l = v.ln[i];
    if (l.yb < st.y0 || l.ya >= y1) continue;
    line(st, l.x0, l.y0, l.x1, l.y1, C_WHITE);
  }
  for (int i = 0; i < v.nlb; i++) text(st, v.lb[i].x, v.lb[i].y, v.lb[i].t, 1, C_WHITE);
  fillTri(st, CX, CY - 104 - 1, CX - 6, CY - 104 - 11, CX + 6, CY - 104 - 11, C_WHITE);
  fillTri(st, v.ptr[0], v.ptr[1], v.ptr[2], v.ptr[3], v.ptr[4], v.ptr[5], C_YELLOW);
  if (st.y0 <= CY + 16 && y1 >= CY - 4) drawAircraft(st);
}

// ---------------- flight sim ----------------
// World: X east, Y north, Z up (metres). yaw clockwise from north, pitch nose-up, bank right-wing-down (radians).
// A flight: take off from the runway at the origin, fly the gates, land on the destination runway.
// Both runways run north from their threshold.
#define NG 8           // gates per route (last two line you up on final)
#define GATE_HW 30.0f  // gate half width
#define GATE_HH 22.0f  // gate half height
#define FOCAL 160      // pixels (90 deg horizontal FOV)
#define RWY_HW 40.0f   // runway half width
#define RWY_LEN 1800.0f
// Metres relative to the northbound runway threshold. Every airport has the same terminal: a concourse
// along the stands, a round hub at its south end and a second pier running south-east from the hub.
constexpr float CONN_HW = 12.5f, TAXI_HALF = 11, APRON_CHAMFER = 110;  // half widths; cut-off north-east corner
struct AirportLayout {
  const char *name;
  float taxi = 73, apronSouth = 560, apronNorth = 1240, apronEast = 430;
  float terminal = 205, terminalSouth = 830, standPitch = 62;  // west face and south end of the concourse
  float terminalDepth = 50, terminalHeight = 15;
  float hubX = 232, hubY = 802, hubRadius = 36;
  float pierX = 0.742f, pierY = -0.670f, pierLength = 190, pierWidth = 46;  // direction and size of the angled pier
  float towerX = 455, towerY = 930, towerHeight = 49;
  float takeoffNorth = 612, takeoffSouth = 1188;
  constexpr float gateY(int gate) const { return terminalSouth + (gate + 0.5f) * standPitch; }
  constexpr float terminalNorth() const { return terminalSouth + 4 * standPitch; }
  constexpr float parkX() const { return terminal - 44; }
  constexpr float pushLane() const { return terminal - 77; }
  constexpr float eastEdge() const { return towerX + 25; }
  constexpr float link(int n) const {
    return n == 0 ? CONN_HW : n == 1 ? takeoffNorth : n == 2 ? takeoffSouth : RWY_LEN - CONN_HW;
  }
  bool insideTerminal(float x, float y) const {
    if (x > terminal - 2 && x < terminal + terminalDepth + 2 && y > terminalSouth && y < terminalNorth() + 2) return true;
    float dx = x - hubX, dy = y - hubY, along = dx * pierX + dy * pierY;
    if (dx * dx + dy * dy < (hubRadius + 2) * (hubRadius + 2)) return true;
    return along > 0 && along < pierLength + 36 && fabsf(dx * pierY - dy * pierX) < pierWidth * 0.5f + 2;
  }
};
static constexpr AirportLayout AIRPORT_LAYOUTS[] = {{"METRO INTL"}, {"PINE REGIONAL"}, {"IRONWORKS CARGO"},
                                                    {"RED MESA"},   {"CORAL ISLAND"},  {"SKYLINE INTL"}};
// Airliners parked around the terminal for scenery: position and heading, nose to the building.
struct ParkedJet { float x, y, fx, fy; };
static constexpr ParkedJet PARKED_JETS[] = {
    {299, 861, -1, 0}, {299, 985, -1, 0}, {299, 1047, -1, 0},  // east side of the concourse
    {203, 1123, 0.19f, -0.982f},  {257, 1123, -0.19f, -0.982f},  // its north end
    {333, 795, -0.67f, -0.742f},  {378, 755, -0.67f, -0.742f},   // either side of the angled pier
    {260, 691, 0.67f, 0.742f},    {305, 651, 0.67f, 0.742f}};
constexpr int PARKED_JET_COUNT = sizeof PARKED_JETS / sizeof PARKED_JETS[0];
// Jet bridges from the building (x0, y0) to an aircraft door: the four working stands, then three empty ones.
struct JetBridge { float x0, y0, x1, y1; };
static constexpr JetBridge JET_BRIDGES[] = {{205, 878, 174, 864.7f},  {205, 940, 174, 926.7f},  {205, 1002, 174, 988.7f},
                                            {205, 1064, 174, 1050.7f}, {199, 815, 163, 826},    {203, 780, 176, 758},
                                            {255, 940, 284, 921}};
constexpr int JET_BRIDGE_COUNT = sizeof JET_BRIDGES / sizeof JET_BRIDGES[0];
#define FREE_GATE(ap) ((ap) ? 1 : 2)  // the gate left empty for you at each airport
#define EYE 3.0f       // cockpit height above the wheels
constexpr float FLIGHT_CEILING = 6000.0f;  // metres
constexpr int MAX_AIRPORTS = 6;  // freeplay: home, four mainland fields and the island in the bay
static_assert(sizeof AIRPORT_LAYOUTS / sizeof AIRPORT_LAYOUTS[0] == MAX_AIRPORTS, "Each airport needs a layout");

struct Plane {
  const char *name;
  float length, span, height;
  float rotate, cruise, approach, rollRate;
  uint16_t tail, tailShade;
};
enum Aircraft : uint8_t { TWINJET, TURBOPROP, WIDEBODY, BUSINESS_JET, CARGO_JET, SEAPLANE, HELICOPTER, GLIDER };
#define AI_TYPES 5  // AI traffic and racers use the airliners only
// Nominal speeds in m/s: rotation, low-altitude cruise, and final approach.
static constexpr Plane PLANES[] = {
    {"BOEING 787-9",     1.00f, 1.00f, 1.00f, 72, 118, 69, 3.0f, RGB(215, 12, 22), RGB(175, 8, 16)},
    {"SAAB 340B",    0.78f, 0.72f, 0.80f, 57, 100, 61, 3.5f, RGB(20, 100, 215), RGB(12, 65, 160)},
    {"AIRBUS A380",    1.44f, 1.45f, 1.30f, 78, 126, 71, 2.2f, RGB(20, 145, 110), RGB(12, 95, 78)},
    {"LEARJET 60",0.65f, 0.58f, 0.63f, 60, 115, 59, 4.2f, RGB(130, 68, 195), RGB(89, 40, 140)},
    {"BAE 146",   1.16f, 1.30f, 1.48f, 75, 119, 72, 2.5f, RGB(218, 110, 15), RGB(155, 72, 8)},
    {"DHC-6 TWIN OTTER",    0.74f, 0.72f, 0.80f, 28, 45, 33, 3.6f, RGB(20, 160, 170), RGB(10, 110, 120)},
    {"LEONARDO AW139",  1.00f, 1.00f, 1.00f, 20, 40, 20, 3.0f, RGB(215, 50, 35), RGB(160, 35, 25)},
    {"SCHLEICHER ASK 21",      1.00f, 1.00f, 1.00f, 30, 27, 24, 2.6f, RGB(220, 40, 40), RGB(170, 25, 25)},
};
constexpr int PLANE_COUNT = sizeof PLANES / sizeof PLANES[0];
// Aircraft-local locations and wheel layouts for the simplified 3D models.
// Wheels are paired across each axle unless a single wheel is specified.
struct GearUnit {
  float forward, right, mount, wheel, radius, axlePitch;
  uint8_t axles, tiresPerAxle;
};
struct GearLayout {
  GearUnit units[5];
  uint8_t count;
};
static constexpr GearLayout GEAR_LAYOUTS[PLANE_COUNT] = {
    {{{11, 0, 1.8f, 0.57f, 0.55f, 0, 1, 2},
      {-2, -4.0f, 2.05f, 0.8f, 0.77f, 1.85f, 2, 2},
      {-2,  4.0f, 2.05f, 0.8f, 0.77f, 1.85f, 2, 2}}, 3},
    {{{11.5f, 0, 1.8f, 0.59f, 0.56f, 0, 1, 2},
      {1.5f, -6.2f, 2.9f, 0.74f, 0.71f, 0, 1, 2},
      {1.5f,  6.2f, 2.9f, 0.74f, 0.71f, 0, 1, 2}}, 3},
    {{{11.8f, 0, 1.83f, 0.64f, 0.6f, 0, 1, 2},
      {-2, -6.0f, 2.3f, 0.83f, 0.8f, 1.9f, 2, 2},
      {-2,  6.0f, 2.3f, 0.83f, 0.8f, 1.9f, 2, 2},
      {-5.0f, -2.45f, 1.74f, 0.83f, 0.8f, 1.9f, 3, 2},
      {-5.0f,  2.45f, 1.74f, 0.83f, 0.8f, 1.9f, 3, 2}}, 5},
    {{{12.5f, 0, 2.02f, 0.56f, 0.53f, 0, 1, 1},
      {-2.1f, -3.1f, 2.0f, 0.75f, 0.72f, 0, 1, 2},
      {-2.1f,  3.1f, 2.0f, 0.75f, 0.72f, 0, 1, 2}}, 3},
    {{{11, 0, 1.8f, 0.57f, 0.54f, 0, 1, 2},
      {-1.3f, -3.05f, 2.1f, 0.77f, 0.74f, 0, 1, 2},
      {-1.3f,  3.05f, 2.1f, 0.77f, 0.74f, 0, 1, 2}}, 3},
    {{{7.6f, -3.6f, -0.09f, -0.47f, 0.36f, 0, 1, 1},
      {7.6f,  3.6f, -0.09f, -0.47f, 0.36f, 0, 1, 1},
      {-1.9f, -3.6f, -0.13f, -0.57f, 0.48f, 0, 1, 2},
      {-1.9f,  3.6f, -0.13f, -0.57f, 0.48f, 0, 1, 2}}, 4},
    {{{2.65f, 0, 0.87f, 0.29f, 0.26f, 0, 1, 2},
      {-1.35f, -1.45f, 0.9f, 0.36f, 0.33f, 0, 1, 1},
      {-1.35f,  1.45f, 0.9f, 0.36f, 0.33f, 0, 1, 1}}, 3},
    {{{1.95f, 0, 0.65f, 0.24f, 0.22f, 0, 1, 1},
      {-0.1f, 0, 0.62f, 0.34f, 0.32f, 0, 1, 1},
      {-5.65f, 0, 1.0f, 0.67f, 0.17f, 0, 1, 1}}, 3},
};

// Emit inboard struts and raised hubs with a tire profile visible from either axis.
template <typename Draw>
static void drawGearModel(uint8_t plane, float extension, bool detail, float viewerSide, Draw draw) {
  if (plane == GLIDER) extension = 1;
  if (extension <= 0.06f) return;
  auto side = [&](float f, float r, float u, float halfF, float halfU, uint16_t color) {
    const float q[4][3] = {{f - halfF, r, u - halfU}, {f + halfF, r, u - halfU},
                           {f + halfF, r, u + halfU}, {f - halfF, r, u + halfU}};
    draw(q, color);
  };
  auto front = [&](float f, float r, float u, float halfR, float halfU, uint16_t color) {
    const float q[4][3] = {{f, r - halfR, u - halfU}, {f, r + halfR, u - halfU},
                           {f, r + halfR, u + halfU}, {f, r - halfR, u + halfU}};
    draw(q, color);
  };
  const GearLayout &layout = GEAR_LAYOUTS[plane];
  const uint16_t tire = RGB(18, 20, 24), tread = RGB(38, 43, 50), hub = RGB(185, 194, 201);
  for (int i = 0; i < layout.count; ++i) {
    const GearUnit &g = layout.units[i];
    float radius = g.radius;
    float u = g.mount + (g.wheel - g.mount) * extension;
    if (plane == SEAPLANE && extension < 0.55f) continue;
    if (plane != GLIDER) {
      float stretch = (g.mount - u) * 0.5f;
      side(g.forward, g.right, u + stretch, radius * 0.21f, stretch, RGB(232, 235, 240));
      front(g.forward, g.right, u + stretch, radius * 0.23f, stretch, hub);
    }
    if (g.axles > 1)
      side(g.forward, g.right, u + radius * 0.38f, g.axlePitch * (g.axles - 1) * 0.5f, radius * 0.16f, hub);
    for (int a = 0; a < g.axles; ++a) {
      float f = g.forward + (a - (g.axles - 1) * 0.5f) * g.axlePitch;
      for (int w = 0; w < g.tiresPerAxle; ++w) {
        float r = g.right + (g.tiresPerAxle == 1 ? 0 : w == 0 ? -0.56f : 0.56f) * radius;
        float face = r + (viewerSide >= r ? 0.42f : -0.42f) * radius;
        front(f, r, u, radius * 0.43f, radius * 0.86f, tread);
        side(f, face, u, radius, radius * 0.62f, tire);
        if (detail) {
          side(f, face, u, radius * 0.68f, radius, tire);
          side(f, face, u, radius * 0.32f, radius * 0.33f, hub);
        }
      }
    }
  }
}

// tail liveries, unlocked by total mission stars
struct Livery { const char *name; uint8_t stars; uint16_t tail, shade; };
static const Livery LIVERIES[] = {{"CLASSIC", 0, 0, 0}, {"GOLD", 4, RGB(235, 180, 30), RGB(185, 135, 15)},
                                  {"ARCTIC", 8, RGB(120, 200, 255), RGB(70, 150, 220)}, {"MIDNIGHT", 12, RGB(45, 45, 62), RGB(25, 25, 36)},
                                  {"SUNSET", 16, RGB(255, 105, 60), RGB(165, 40, 40)},
                                  {"JADE", 55, RGB(64, 220, 140), RGB(14, 120, 85)},
                                  {"ORCHID", 60, RGB(205, 95, 255), RGB(105, 45, 160)},
                                  {"SKYLINE", 66, RGB(50, 180, 255), RGB(20, 90, 170)},
                                  {"RUBY", 72, RGB(245, 40, 92), RGB(140, 16, 55)},
                                  {"COPPER", 80, RGB(210, 135, 76), RGB(122, 67, 36)},
                                  {"LIME", 90, RGB(180, 240, 55), RGB(86, 135, 20)},
                                  {"AURORA", 100, RGB(70, 250, 215), RGB(74, 66, 175)},
                                  {"TOUR GOLD", 0, RGB(245, 190, 45), RGB(72, 38, 118)},
                                  {"BUSH RANGER", 0, RGB(150, 210, 78), RGB(43, 77, 30)}};
#define LIVERY_COUNT (int)(sizeof LIVERIES / sizeof LIVERIES[0])
constexpr int TOUR_LIVERY = LIVERY_COUNT - 2;
constexpr int BUSH_LIVERY = LIVERY_COUNT - 1;

struct Airport { float x, y; };
// Things worth a beep from a buzzer. The sim only raises the bits; main.cpp turns them into tones.
enum Sound : uint8_t { SND_GOOD, SND_WARN, SND_RADIO, SND_STALL, SND_ALARM, SND_GEAR, SND_TOUCHDOWN, SND_HARD, SND_CRASH,
                       SND_CALL_50, SND_CALL_30, SND_CALL_10, SND_COUNT };
enum FlightMode : uint8_t { ROUTE, FREEPLAY, MISSION, LANDING };
// The real places come last: saved settings and passport stamps store these numbers.
enum Location : uint8_t { LOC_CLASSIC, LOC_DESERT, LOC_ALPINE, LOC_LAKES, LOC_COAST, LOC_CITY,
                          LOC_SYDNEY, LOC_SINGAPORE, LOC_KL, LOC_SF, LOC_COUNT };
constexpr int CITY_BLOCK_SHIFT = 7;  // 128 m city blocks
static inline bool cityPark(int x, int y) {
  return ((uint32_t(x) * 13 + uint32_t(y) * 7) & 31) == 5;
}
struct Landscape {
  const char *name;
  float peakDistance, peakHeight, peakRadius, lakeMin, lakeRange, riverWidth;
  uint8_t treeMask;
  uint16_t ground, lightGround, field, trees, water;
};
static constexpr Landscape LOCATIONS[LOC_COUNT] = {
    {"CLASSIC",          10000, 1.0f, 1.0f,  300,  500,  70,  7, RGB(70, 140, 55), RGB(95, 165, 70), RGB(165, 140, 80), RGB(30, 95, 40), RGB(25, 70, 120)},
    {"RED ROCK DESERT",   6200, 0.7f, 0.7f,  180,  220,   0, 63, RGB(181, 112, 62), RGB(192, 125, 72), RGB(210, 150, 92), RGB(95, 97, 50), RGB(36, 105, 126)},
    {"ALPINE VALLEY",     7300, 1.5f, 1.25f, 500,  500,  95,  3, RGB(95, 135, 88), RGB(111, 151, 104), RGB(141, 151, 116), RGB(26, 67, 44), RGB(30, 100, 140)},
    {"LAKE COUNTRY",     10000, 0.3f, 1.2f, 1250, 1000, 180,  3, RGB(65, 133, 72), RGB(86, 151, 84), RGB(137, 155, 81), RGB(30, 100, 54), RGB(24, 86, 151)},
    {"TROPICAL COAST",    9000, 0.5f, 0.9f, 1650, 1050,   0,  3, RGB(77, 156, 67), RGB(96, 171, 74), RGB(205, 178, 108), RGB(32, 111, 52), RGB(16, 146, 152)},
    {"METRO CITY",        10000, 0.0f, 1.0f,    0,    0,   0,  3, RGB(147, 148, 153), RGB(165, 166, 168), RGB(66, 104, 68), RGB(35, 90, 48), RGB(37, 91, 120)},
    // real places (places.h lays out their coasts, hills and rivers by hand)
    {"SYDNEY",            10000, 0.0f, 1.0f,    0,    0,   0,  3, RGB(86, 128, 72), RGB(104, 142, 84), RGB(176, 128, 98), RGB(40, 92, 48), RGB(22, 84, 140)},
    {"SINGAPORE",         10000, 0.0f, 1.0f,    0,    0,   0,  3, RGB(62, 140, 70), RGB(80, 156, 80), RGB(190, 186, 170), RGB(24, 104, 50), RGB(20, 120, 140)},
    {"KUALA LUMPUR",      10000, 0.0f, 1.0f,    0,    0,  70,  3, RGB(56, 132, 58), RGB(72, 148, 66), RGB(150, 160, 84), RGB(20, 96, 40), RGB(60, 110, 110)},
    {"SAN FRANCISCO",     10000, 0.0f, 1.0f,    0,    0,   0,  7, RGB(138, 140, 92), RGB(156, 154, 104), RGB(176, 170, 150), RGB(58, 96, 56), RGB(38, 88, 120)},
};

// MISSION mode challenges, each scored 0-3 stars.
enum MissionId : uint8_t { M_GATE_RUSH, M_ENGINE_OUT, M_AIRPORT_HOP, M_LOW_PASS, M_FORMATION, M_NIGHT, M_XWIND, M_MOVING,
                           M_TIMED, M_DAILY, M_AERO, M_RACE, M_CARRIER, M_L1, M_L2, M_L3, M_FIRE, M_RESCUE, M_IFR, M_REFUEL,
                           M_SKYDIVE, M_BB_POWER, M_BB_DIVERT, M_BB_REJECT, M_WEEKLY, M_LANDING_GHOST, M_SHORT,
                           M_BUSH, M_GO_AROUND, M_CUSTOM, M_PRECISION, M_FUEL,
                           M_TOUCH_GO, M_HELIPADS, M_THERMAL, M_ISLAND_SHUTTLE, M_RIVER_RUN,
                           M_THERMAL_XC, M_PHOTO_SURVEY, M_AIRSHOW,
                           M_SLING, M_SKYWRITE, M_SHIFT, M_ECLIPSE, M_RALLY, M_NVG, M_HISTORY, M_COMFORT,
                           M_FRONT, M_RIDGE, M_AEROTOW, M_DOCK, M_DENSITY, M_GAUGE, M_BRAKING, M_FLOCK,
                           M_ROOFTOP, M_FLAPS, M_PARABOLA, M_QUEUE, M_CHECKLIST, MISSION_COUNT };
struct MissionInfo { const char *name, *goal; };
static const MissionInfo MISSIONS[MISSION_COUNT] = {
    {"GATE RUSH", "FLY ALL 8 GATES AS FAST AS YOU CAN"},
    {"ENGINE OUT", "NO POWER: GLIDE IN AND LAND"},
    {"AIRPORT HOP", "FLY TO ANOTHER FIELD AND PARK"},
    {"LOW PASS", "BUZZ THE RUNWAY UNDER 30 M, THEN LAND"},
    {"FORMATION", "JOIN AN AI JET, HOLD 60 S WITHIN 150 M"},
    {"NIGHT LANDING", "NO CORRIDOR: FIND THE RUNWAY LIGHTS"},
    {"CROSSWIND", "9 M/S WIND ACROSS THE RUNWAY"},
    {"MOVING GATES", "THE GATES SLIDE SIDEWAYS - CATCH THEM"},
    {"TIMED EMERGENCY", "ONE ENGINE OUT: LAND WITHIN 3 MINUTES"},
    {"DAILY CHALLENGE", "LAND FOR DAILY REWARDS"},
    {"AEROBATICS", "ROLL, KNIFE EDGE, INVERTED, 360 TURN, LOOP"},
    {"AIR RACE", "RACE 3 AI PLANES ROUND THE GATES"},
    {"CARRIER LANDING", "CATCH THE WIRE ON A MOVING SHIP"},
    {"LESSON 1: TAKEOFF", "FLIGHT SCHOOL: TAKE OFF AND CLIMB"},
    {"LESSON 2: TURNS", "FLIGHT SCHOOL: BANK, TURN, LEVEL"},
    {"LESSON 3: LANDING", "FLIGHT SCHOOL: APPROACH AND LAND"},
    {"WATER BOMBER", "SEAPLANE: SCOOP A LAKE, PUT OUT 3 FIRES"},
    {"MOUNTAIN RESCUE", "FIND AND WINCH A HIKER, THEN HOSPITAL"},
    {"INSTRUMENT LANDING", "THICK FOG: FLY THE NEEDLES DOWN"},
    {"AIR REFUELLING", "HOLD BEHIND THE TANKER FOR 30 S"},
    {"SKYDIVE DROP", "DROP 4 JUMPERS UPWIND OF THE TARGET"},
    {"BLACK BOX: POWER LOSS", "BOTH ENGINES LOST: GLIDE TO HOME"},
    {"BLACK BOX: DIVERT", "RUNWAY CLOSED: LAND AT THE ALTERNATE"},
    {"BLACK BOX: REJECT", "WAIT FOR THE ALERT, THEN TAP TO BRAKE"},
    {"WEEKLY FLIGHT TOUR", "THREE LANDINGS TO EARN TOUR GOLD"},
    {"LANDING GHOST", "BEAT YOUR BEST FINAL APPROACH"},
    {"SHORT RUNWAY", "STOP BEFORE THE RED RUNWAY MARKER"},
    {"BUSH PILOT CAREER", "SUPPLIES AND PASSENGERS AT GRASS STRIPS"},
    {"GO-AROUND", "TRAFFIC ON RUNWAY: CLIMB AND TRY AGAIN"},
    {"CUSTOM ROUTE", "BUILD AND REFLY A SAVED AIRPORT ROUTE"},
    {"PRECISION LANDING", "SOFT TOUCHDOWN IN THE 180-300 M ZONE"},
    {"FUEL RESERVE", "LAND WITH AS MUCH FUEL AS YOU CAN"},
    {"TOUCH AND GO", "TOUCH DOWN, LIFT OFF, THEN RETURN TO LAND"},
    {"HELIPAD CIRCUIT", "AW139: HOVER AT TWO PADS, LAND AT THIRD"},
    {"THERMAL CLIMB", "ASK 21: CIRCLE IN LIFT AND REACH 510 M"},
    {"ISLAND SHUTTLE", "SAAB 340B: LAND ON THE ISLAND AND RETURN"},
    {"RIVER RUN", "FOLLOW EIGHT LOW GATES ALONG THE RIVER"},
    {"THERMAL CROSS-COUNTRY", "CLIMB AT THREE THERMALS IN THE ASK 21"},
    {"AERIAL PHOTO SURVEY", "TAP BOOT TO SHOOT THREE LANDMARKS"},
    {"AIRSHOW", "ROLL, INVERT, KNIFE EDGE AND TURN"},
    {"SLING LOAD", "AW139: CARRY A SWINGING CRATE TO A PAD"},
    {"SKYWRITING", "TAP FOR SMOKE, DRAW AND VIEW FROM ABOVE"},
    {"CARGO SHIFT", "MANAGE A SHIFTING LOAD AND LAND"},
    {"ECLIPSE CHASE", "STAY INSIDE THE MOVING SHADOW"},
    {"NAV RALLY", "FOLLOW THE ROUTE CARD AND MATCH TIMES"},
    {"NIGHT VISION", "AW139: TAP TO USE NVG AND LAND"},
    {"TIME GATE", "FLY THROUGH THE GATE INTO AN OLDER MAP"},
    {"CABIN COMFORT", "KEEP IT SMOOTH AND REVIEW THE G GRAPH"},
    {"MOVING STORM", "FIND A GAP IN A MOVING WEATHER FRONT"},
    {"RIDGE RACE", "ASK 21: FOLLOW THE RIDGE FOR LIFT"},
    {"AEROTOW", "FOLLOW THE TUG, THEN TAP TO RELEASE"},
    {"WATER DOCK", "TWIN OTTER: TAXI TO THE MARKED DOCK"},
    {"HOT AND HIGH", "CHOOSE LOAD, THEN ROTATE BEFORE THE END"},
    {"INSTRUMENT FAIL", "FIND THE FROZEN GAUGE AND TAP TO SELECT"},
    {"BRAKING TRIAL", "COMPARE STOPS ON DRY, WET AND ICE"},
    {"BIRD ESCORT", "MATCH THE FLOCK WITHOUT CROWDING IT"},
    {"ROOFTOP LANDING", "AW139: TOUCH DOWN ON THE TOWER PAD"},
    {"FLAP TRIAL", "TAP FOR FLAPS AND FLY THE SLOW COURSE"},
    {"PARABOLIC FLIGHT", "FLY ARCS AND HOLD NEAR ZERO G"},
    {"ARRIVAL QUEUE", "HOLD UNTIL TRAFFIC CLEARS, THEN LAND"},
    {"EMERGENCY CHECKLIST", "DIAGNOSE, RUN THE CHECKLIST AND LAND"},
};

struct Gate { float x, y, z, yaw; };
// PUSHBACK: automatic pushback + taxi from the gate to the runway. ROLLOUT: braking after touchdown.
// TAXI: you steer on the ground. PARKING: automatic final roll to the jetbridge. PARKED: at the gate.
enum Phase : uint8_t { P_TAKEOFF, P_AIR, P_ROLLOUT, P_TAXI, P_PARKING, P_PARKED, P_PUSHBACK, P_CRASHED };

struct ExtraFlight {
  float hold, elapsed, metric, offset, loadX, loadY, swingVX, swingVY, lastVX, lastVY;
  float sampleAt, priorScore[3], navTime, lastAirspeed, lastAltitude, lastHeading;
  uint8_t stage, setting, fault, choices;
  bool toggled;
  struct Point { float x, y, z; bool pen; } smoke[100];
  uint8_t sampleCount;
  uint8_t comfort[70];
};
struct Sim {
  float x, y, h, yaw, pitch, bank, v, vs;
  int gate;  // index of the next gate; NG = all flown, land now
  int gatesHit, bonus, score, best;
  float tdVs, timer, flashT;
  const char *flash;
  bool flashGood;
  Phase phase;
  Gate g[NG];
  Airport airports[MAX_AIRPORTS];  // runway thresholds, home first and route destination second
  FlightMode mode;
  uint8_t plane;
  Location location;
  uint8_t approach;  // 2 directions per airport, plus both ends of the second home runway
  bool manualPower;
  uint8_t thrustNotch, brakeNotch;
  float tdSpeed;
  int landSinkPoints, landCenterPoints, landZonePoints, landPenalties;
  float rox, roy;  // where this leg's route starts (departure runway end)
  float mapX0, mapY0, mapK;
  uint32_t rng, seed;
  uint8_t leg;   // 0 = outbound to the destination, 1 = return flight home
  int score0;    // score carried over from the outbound leg
  uint8_t cam;  // camera view (CAM_*), kept across flights
  float camT;   // seconds left to show the camera name
  bool camLocked;
  float camOrbit;  // chase camera angle relative to directly behind the aircraft
  uint8_t ap;   // airport for ground ops: 0 = home, 1 = destination
  uint8_t pb;   // pushback stage
  uint8_t wi;   // pushback waypoint
  float wpx[2], wpy[2], tyaw;  // pushback taxi route + takeoff heading
  float roz;     // altitude at the route start (guidance corridor)
  float wind;    // crosswind drift, m/s east (LANDING mode)
  uint8_t mission, lvl, target;  // MISSION id / LANDING approach number / AIRPORT HOP destination
  bool noEngine;                 // ENGINE OUT: no thrust, glider drag
  uint32_t sound;  // what just happened, one bit per Sound: whoever plays (or tests) them clears the bits
  bool passDone, done, toMenu;   // LOW PASS flown / mission succeeded / finished, back to the menu
  uint8_t stars;
  float mtime, passDist, minH, tdY;
  char res1[20], res2[44], res3[28];  // result panel for MISSION / LANDING
  bool skipPushback;  // option: start flights lined up on the runway instead of at the gate
  bool emergOn;       // option: random emergencies in freeplay
  float tod;          // time of day 0..1 (0.5 = noon); a full day takes DAY_LEN seconds
  // AI traffic: one airliner per occupied gate, flying between the airports
  struct Ai {
    float x, y, h, yaw, pitch, bank, v, timer, alt;
    float wx[4], wy[4];
    uint8_t state, type, ap, gate, dap, dgate, nw, wi;
  } ai[MAX_AIRPORTS * 2];
  int nai;
  int8_t gateOcc[MAX_AIRPORTS][4];  // AI index at each gate, -1 free, -2 kept free for the player
  int8_t lead;      // AI aircraft you're flying formation with (-1 none)
  float leadDist;   // distance to it along your heading
  char atc[40];     // last radio call shown on the HUD
  float atcT;       // seconds left to show it
  int8_t landClr;   // airport you're cleared to land at (-1 none)
  uint8_t weather;  // WX_*
  uint8_t emerg;    // what has failed, see Failure
  float emergT;     // seconds since it did
  int8_t divert;    // nearest airport when the emergency started
  float emergAt, airT;  // airborne time when it happens / airborne time so far
  float formSum;    // FORMATION: summed gap while in formation
  // landing replay: last 20 s of the flight, 10 samples/s, played from beside the runway
  struct Rec { float x, y, h, yaw, pitch, bank, gear; bool rollout; int8_t inputRoll, inputPitch; uint8_t flaps, spoilers; } rec[200];
  int recN, recHead;
  float recAcc, recRollout;
  uint8_t replayCam;
  bool director, directorHasTouch, rejectBraking, spotting;
  float directorCut, directorFrozen, spotYaw, spotPitch;
  bool replay, afterLanding;  // replay playing / run the landing result after it
  float replayT, replayLen, replayTouch, tdWX, tdWY;
  const char *incident = nullptr;
  float incidentSpeed, incidentBank, incidentHeight;
  bool wakeActive;
  bool hood;
  uint8_t deckRunway, deckAP;
  bool deckTaxiCam, deckWipers, deckLights, deckDim;
  bool airbrakes;   // glider: open in flight
  float deckSpeed;  // helicopter autopilot: speed to hold
  bool deckGoAround, deckRightPattern;
  uint8_t deckLeg;
  float deckClimbAltitude;
  uint8_t radioRunway;  // encoded approach plus one, zero selects the nearest beam
  float flaps, spoilers;
  bool gearWear;
  uint8_t tyreWear, brakeWear;
  struct TrailPoint { float x, y; uint16_t altitude; } trail[96];
  uint8_t trailHead, trailCount;
  float trailClock;
  float handlingPenalty;
  float cloudBase, cloudTop;  // overcast layer
  uint8_t wxChoice;  // setup: 0 random / by mode, else WX_* + 1
  bool clockStop;    // setup: freeze the time of day
  float gustT;       // turbulence clock
  struct WeatherCell { float x, y, radius, strength; } weatherCells[3];
  uint8_t weatherCellCount;
  // terrain: mountain ranges round the map, lakes, a river
  struct Peak { float x, y, h, r; } peaks[24];
  int npeaks;
  struct Lake { float x, y, r; } lakes[7];  // the last one is the bay
  int nlakes;
  float riverX[14], riverY[14];
  float placeX, placeY;  // real places: where the hand-laid map is anchored (the home threshold)
  uint8_t season;    // 0 summer, 1 autumn, 2 winter, 3 spring (setup)
  uint8_t livery;    // own aircraft tail livery (setup)
  float gbx[NG], gby[NG];  // MOVING GATES: where each gate swings about
  float gateT[NG];   // mission time at each gate (ghost race splits)
  int cntTakeoff, cntLanding, cntCrash;  // logbook counters (the app saves them)
  float cntAir;      // seconds airborne
  uint32_t day;      // calendar seed for daily and weekly missions
  uint8_t tourLeg;
  uint8_t customFrom, customTo;
  uint8_t bushLeg, goAroundStage, trainingStage;
  ExtraFlight extra;
  uint8_t mapMode;
  bool navReadout;
  bool approachCoach;
  int tourScore;
  float rescueX, rescueY;
  bool hikerFound;
  // AEROBATICS: figures done (bit 0 roll, 1 knife edge, 2 inverted, 3 360 turn), progress, height at the start
  uint8_t aeroMask;
  float rollAcc, turnAcc, edgeT, invT, aeroH0[5], aeroScore, lastBank, lastYaw;
  float loopAcc, pullRate;  // pitch pulled through so far (a loop is 360 degrees) and the current pull, rad/s
  bool viewFlip;            // chase camera: past vertical, so it follows over the top instead of snapping round
  float viewRoll;           // chase camera: roll still to unwind after a half loop or split-S
  // AIR RACE: three AI racers along the gate path (distance travelled, speed, type)
  float racerD[3], racerV[3];
  uint8_t racerType[3];
  float pathX[NG + 1], pathY[NG + 1], pathZ[NG + 1], pathCum[NG + 1];
  float fuel;        // 1 = full; route and freeplay only
  float comfort;     // passenger comfort on PAX jobs, 0..100
  uint32_t achNew;   // achievements earned this frame (the app keeps them)
  bool jobsOn;       // setup: delivery jobs in freeplay
  bool units;        // setup: knots / feet instead of km/h / metres
  int8_t jobTo;      // freeplay delivery job: airport to fly the load to (-1 none)
  uint8_t jobKind;   // 0 cargo, 1 passengers
  int cntDeliv;      // deliveries made (the app saves them)
  struct Road { float x[10], y[10], cum[10]; int n; } roads[3];  // polylines that go round the airports
  int nroads;
  struct Strip { float x, y; } strips[3];  // grass airstrips (600 m, north-south)
  int nstrips;
  uint8_t onStrip, onWater, onCarrier;      // landed on a strip / lake (seaplane) / the carrier
  float bayX, bayY;                         // the bay the aircraft carrier sails in
  float heliAlt, hoverT;                    // helicopter: height it holds, time held in a still hover
  uint8_t lstep;                            // flight school step
  float lsT;                                // flight school: time the current condition has held
  float glideDist;   // glider: distance flown
  float tank;        // WATER BOMBER: 0 empty .. 1 full
  float fireX[3], fireY[3];
  uint8_t fireMask;  // fires still burning
  uint8_t rstage;    // RESCUE: 0 going to the hiker, 1 to the hospital
  float hikerX, hikerY, hikerZ, hospX, hospY, holdT;
  bool ifr;          // INSTRUMENT LANDING: thick fog down to 60 m
  float tkX, tkY, tkH, tkV;  // AIR REFUELLING: the tanker (flying north)
  bool jumped;       // SKYDIVE
  float jumpT, dropX, dropY, dropH, targX, targY, relX, relY;
  float gear;        // landing gear 0 up .. 1 down (automatic, takes ~3 s)
  float clockT;      // seconds since the flight started (animations; runs even when the time of day is frozen)
  float birdT;       // seconds until the next flock of birds
  float birdX, birdY, birdZ, birdVX, birdVY, birdLife;  // the current flock
  bool apEnabled, apOn;  // opt-in hands-off heading and altitude hold
  float apStill, apHdg, apAlt;  // seconds the board has been held level / held heading / altitude
  bool holdMsg;     // "hold short" already said for this taxi
  // radio conversation: queued scripts, the line on screen and how far the flight's calls have got
  const char *talkQueue[6];
  int talkCount;
  float talkLeft;
  bool talkPilot, talkNorth;  // who is speaking / runway 36 in use, else 18
  uint8_t talk, talkAirport;
  char talkText[150];
  // long haul: two countries with a sea between them
  bool longHaul;
  Location homeLand, awayLand;
  uint8_t landSide;                // country whose scenery is loaded
  float haulCruise, haulCleared;   // cruising level and the level you're cleared to, metres
  float haulTime;
  // weather on a long haul: each country its own, and a patch of chop over the sea (metres along the crossing)
  uint8_t homeWeather, awayWeather;
  float homeWind, awayWind, chopStart, chopEnd, chop;
  bool chopCalled;
  // passengers and the flight report
  uint16_t pax;
  uint8_t fromAp, emergNext;
  uint8_t turnBack;  // long haul: 1 flying out for a return circuit, 2 back towards the departure runway
  float fuelStart, boardT;
};
static void placeAir(Sim &s, float x, float y, float h, float yaw, float v);
static float terrainHeight(const Sim &s, float x, float y);
// Weather. Layer types have an overcast cloud layer (grey sky, fog inside, white deck above).
enum Weather : uint8_t { WX_CLEAR, WX_OVERCAST, WX_RAIN, WX_STORM, WX_FOG, WX_SNOW, WX_CLOUDY, WX_WINDY, WX_COUNT };
static const char *const WX_NAME[WX_COUNT] = {"CLEAR", "OVERCAST", "RAIN", "THUNDERSTORM", "FOG", "SNOW", "CLOUDY", "WINDY"};
static inline bool wxLayer(uint8_t w) { return w == WX_OVERCAST || w == WX_RAIN || w == WX_STORM || w == WX_SNOW; }
static void refreshWeatherCells(Sim &s) {
  s.weatherCellCount = 0;
  if (s.weather == WX_RAIN || s.weather == WX_STORM || s.weather == WX_SNOW) {
    s.weatherCellCount = 3;
    float x = s.airports[1].x, y = s.airports[1].y;
    bool storm = s.weather == WX_STORM;
    s.weatherCells[0] = {x * 0.38f + 950, y * 0.47f, 2250, storm ? 1.0f : 0.67f};
    s.weatherCells[1] = {-2300, y * 0.31f + 2500, 1700, storm ? 0.78f : 0.5f};
    s.weatherCells[2] = {x * 0.8f - 900, y * 0.82f, 1800, storm ? 0.9f : 0.58f};
    if (s.longHaul) {  // one over each coast, one at sea
      s.weatherCells[1] = {950, 5200, 2250, storm ? 0.78f : 0.5f};
      s.weatherCells[2] = {x - 900, y - 4800, 2100, storm ? 0.9f : 0.58f};
    }
    if (s.mode == MISSION && s.mission == M_COMFORT)
      s.weatherCells[0] = {-80,-3100,1500,1};
    if (s.mode == MISSION && s.mission == M_FRONT) {
      s.weatherCells[0] = {-3250, 2550, 2450, .86f};
      s.weatherCells[1] = {600, 2850, 1780, 1};
      s.weatherCells[2] = {5080, 3200, 2190, .92f};
    }
  }
}
static Sim::WeatherCell weatherCellAt(const Sim &s, int i) {
  auto cell = s.weatherCells[i];
  if (s.mode == MISSION && s.mission == M_FRONT) {
    cell.y -= 34 * s.mtime;
    cell.x += 9 * s.mtime;
  }
  return cell;
}
static float weatherEcho(const Sim &s, float x, float y) {
  float strongest = 0;
  for (int i = 0; i < s.weatherCellCount; ++i) {
    const auto cell = weatherCellAt(s, i);
    float dx = x - cell.x, dy = y - cell.y;
    float strength = cell.strength * (1 - (dx*dx + dy*dy) / (cell.radius * cell.radius));
    strongest = fmaxf(strongest, strength);
  }
  return strongest;
}
static float haulChop(const Sim &s);
static float weatherTurbulence(const Sim &s) {
  if (const float chop = haulChop(s)) return chop;
  if (s.weather == WX_WINDY && s.h < 2500) return 1.4f;
  if (!s.weatherCellCount || s.h >= s.cloudTop) return 0;
  float echo = weatherEcho(s, s.x, s.y);
  // Ease out in the last 70 m of cloud and resume on descent.
  float taper = fminf(1, (s.cloudTop - s.h) / 70);
  if (s.weather == WX_STORM) return taper * (0.28f + 2.7f * echo);
  if (s.weather == WX_RAIN) return taper * (0.13f + 1.25f * echo);
  if (s.weather == WX_SNOW) return taper * (0.15f + 0.55f * echo);
  return 0;
}
enum AiState : uint8_t { AI_PARKED, AI_PUSH, AI_PIVOT, AI_TAXI_OUT, AI_LINEUP, AI_TAKEOFF, AI_CRUISE, AI_FINAL,
                         AI_ROLLOUT, AI_TAXI_IN };
#define DAY_LEN 480.0f

static inline float wrapPi(float a) {
  while (a > (float)M_PI) a -= 2 * (float)M_PI;
  while (a < -(float)M_PI) a += 2 * (float)M_PI;
  return a;
}
static inline bool fullMap(const Sim &s) {
  return s.mode == FREEPLAY || s.mode == LANDING || (s.mode == MISSION && s.mission == M_ISLAND_SHUTTLE);
}
static inline int airportCount(const Sim &s) { return fullMap(s) ? MAX_AIRPORTS : s.mode == MISSION ? 4 : 2; }
constexpr int APPROACH_COUNT = (MAX_AIRPORTS + 1) * 2;
#define ISLAND_AP 4  // freeplay: the island airport in the bay
static inline void airportOrigin(const Sim &s, int ap, float &ox, float &oy) {
  ox = s.airports[ap].x;
  oy = s.airports[ap].y;
}
static inline void parkPoint(const Sim &s, int ap, float &x, float &y) {
  airportOrigin(s, ap, x, y);
  const AirportLayout &field = AIRPORT_LAYOUTS[ap];
  x += field.parkX();
  y += field.gateY(FREE_GATE(ap));
}

// ---- radio calls and runway sequencing
static void atcSay(Sim &s, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void atcSay(Sim &s, const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(s.atc, sizeof s.atc, fmt, ap);
  va_end(ap);
  s.atcT = 4.5f;
  s.sound |= 1u << SND_RADIO;
}
static inline const char *rwyName(float yaw) { return fabsf(wrapPi(yaw)) < 1.6f ? "36" : "18"; }
static inline int aiCallsign(int i) { return 100 + (i * 137 + 41) % 900; }
#include "long-haul.h"
#include "failures.h"
#include "places.h"

// Is (x, y) water, or within margin metres of it? Sea, lakes, the bay (an oval, the last lake) and the river.
// Nothing built or planted goes there.
static bool waterAt(const Sim &s, float x, float y, float margin = 0) {
  if (overSea(s, x, y) || (margin > 0 && (overSea(s, x, y - margin) || overSea(s, x, y + margin)))) return true;
  if (placeWater(s, x, y, margin)) return true;
  for (int k = 0; k < s.nlakes; k++) {
    const Sim::Lake &lake = s.lakes[k];
    const float rx = lake.r + margin, ry = lake.r * 0.8f + margin;
    if (fabsf(x - lake.x) > rx || fabsf(y - lake.y) > ry) continue;  // cheap reject
    const float lx = (x - lake.x) / rx, ly = (y - lake.y) / ry;
    if (lx * lx + ly * ly < 1.05f) return true;
  }
  const float half = LOCATIONS[s.location].riverWidth / 2 + margin;
  for (int k = 0; LOCATIONS[s.location].riverWidth > 0 && k < 13; k++) {
    const float ax = s.riverX[k], ay = s.riverY[k], dx = s.riverX[k + 1] - ax, dy = s.riverY[k + 1] - ay;
    if (x < fminf(ax, ax + dx) - half || x > fmaxf(ax, ax + dx) + half || y < fminf(ay, ay + dy) - half || y > fmaxf(ay, ay + dy) + half) continue;
    const float L2 = dx * dx + dy * dy, t = L2 > 0 ? fmaxf(0, fminf(1, ((x - ax) * dx + (y - ay) * dy) / L2)) : 0;
    const float ox = x - ax - dx * t, oy = y - ay - dy * t;
    if (ox * ox + oy * oy < half * half) return true;
  }
  return false;
}

// Is airport ap's runway in use by anyone other than AI `self` (-1: ask for the player)?
// Taking off, lined up, rolling out, about to land (final within 3 km) or the player cleared to land.
static bool runwayBusy(const Sim &s, int ap, int self) {
  float ox = s.airports[ap].x, oy = s.airports[ap].y;
  if (self >= 0 && s.phase == P_PUSHBACK && s.ap == ap && s.talk >= TALK_LINE_UP && radioTalks(s)) return true;  // you're lined up
  for (int i = 0; i < s.nai; i++) {
    if (i == self) continue;
    const Sim::Ai &a = s.ai[i];
    switch (a.state) {
      case AI_LINEUP: if (a.ap == ap) return true; break;
      case AI_TAKEOFF: if (a.ap == ap && a.h < 60) return true; break;
      case AI_FINAL: if (a.dap == ap && oy + 300 - a.y < 3000) return true; break;
      case AI_ROLLOUT: if (a.dap == ap) return true; break;
      case AI_TAXI_IN: if (a.dap == ap && a.wi == 0) return true; break;
      default: break;
    }
  }
  if (self >= 0) {  // the player counts too
    bool onRwy = (s.phase == P_TAKEOFF || s.phase == P_ROLLOUT) && fabsf(s.x - ox) < RWY_HW + 20 &&
                 s.y > oy - 60 && s.y < oy + RWY_LEN + 60;
    if (onRwy || (s.phase == P_AIR && s.landClr == ap)) return true;
  }
  return false;
}


// achievements (bit numbers)
enum Ach : uint8_t { A_FIRST_FLIGHT, A_FIRST_LANDING, A_NIGHT, A_STORM, A_GREASER, A_CARGO, A_PERFECT, A_GHOST, A_3STARS,
                     A_SMOOTH, A_BIRD, A_WATER, A_CARRIER, A_HELI, A_GRASS, A_GRADUATE,
                     A_25_FLIGHTS, A_25_LANDINGS, A_HOUR, A_25_CARGO, A_5_DAILIES, A_30_DAILIES,
                     A_30_POINTS, A_48_POINTS, ACH_COUNT };
static const char *const ACH_NAME[ACH_COUNT] = {"FIRST FLIGHT", "FIRST LANDING", "NIGHT LANDING", "STORM PILOT", "GREASER",
                                               "CARGO KING", "PERFECT ROUTE", "BEAT THE GHOST", "THREE STARS", "SMOOTH OPERATOR",
                                               "BIRD BRAIN", "WATER LANDING", "CARRIER TRAP", "HELI PILOT", "GRASS STRIP", "GRADUATE",
                                               "25 TAKEOFFS", "25 LANDINGS", "ONE HOUR FLOWN", "25 DELIVERIES",
                                               "5 DAILY WINS", "30 DAILY WINS", "30 LIVERY PTS", "AURORA UNLOCKED"};
static_assert(ACH_COUNT <= 32, "Achievements must fit the saved bitmask");
enum Cam : uint8_t { CAM_COCKPIT, CAM_CHASE, CAM_FAR, CAM_PHOTO, CAM_COUNT };
static const char *const CAM_NAME[CAM_COUNT] = {"COCKPIT", "CHASE CAM", "FAR CHASE", "PHOTO MODE"};
static void simNextCam(Sim &s) {
  s.cam = (s.cam + 1) % CAM_COUNT;
  s.camT = 1.5f;
  if (s.cam == CAM_CHASE && !s.camLocked) s.camOrbit = 0;
}

// Positive gyro Z turns the board counterclockwise. A positive orbit position
// puts the chase camera to the left of the aircraft as seen from behind.
static void simOrbitCamera(Sim &s, float roll, float pitch, float yawRate, float dt) {
  if (s.camLocked || s.cam == CAM_COCKPIT || fabsf(roll) > 12 || fabsf(pitch) > 12 || fabsf(yawRate) < 4) return;
  s.camOrbit = wrapPi(s.camOrbit + yawRate * DEG * 1.8f * dt);
}

static float frand(uint32_t &s) {
  s = s * 1664525u + 1013904223u;
  return (s >> 8) * (1.0f / 16777216.0f);
}

static inline uint32_t hash2(int32_t a, int32_t b, uint32_t seed) {
  uint32_t h = (uint32_t)a * 0x8da6b343u ^ (uint32_t)b * 0xd8163841u ^ seed * 0xcb1ab31fu;
  h ^= h >> 13;
  h *= 0x5bd1e995u;
  h ^= h >> 15;
  return h;
}

// 0 = not at an airfield, 1 = departure, 2 = destination. The grass strip either side of the
// asphalt (out to `hw`) still counts, so a slightly wide touchdown is a landing, not a crash.
#define FIELD_HW 60.0f
#define RWY2_X (-320.0f)  // the home airport's second, parallel runway (west of the main one)
#define STRIP_LEN 600.0f
#define STRIP_HW 15.0f
static inline int runwayAt(const Sim &s, float x, float y, float hw = FIELD_HW) {
  for (int ap = 0; ap < airportCount(s); ap++) {
    const Airport &a = s.airports[ap];
    if (y > a.y - 60 && y < a.y + RWY_LEN + 60 && (fabsf(x - a.x) < hw || (ap == 0 && fabsf(x - a.x - RWY2_X) < hw))) return ap + 1;
  }
  for (int i = 0; i < s.nstrips; i++)  // grass strips: 100 + index
    if (fabsf(x - s.strips[i].x) < STRIP_HW + 10 && y > s.strips[i].y - 40 && y < s.strips[i].y + STRIP_LEN + 40) return 100 + i;
  return 0;
}
static inline bool onIsland(const Sim &s, float x, float y);
static inline int lakeAt(const Sim &s, float x, float y) {
  if (onIsland(s, x, y)) return -1;
  for (int k = 0; k < s.nlakes; k++) {
    float lx = (x - s.lakes[k].x) / s.lakes[k].r, ly = (y - s.lakes[k].y) / (s.lakes[k].r * 0.8f);
    if (lx * lx + ly * ly < 0.85f) return k;
  }
  return -1;
}
// Runway, taxiways, links or apron (anything you can taxi on).
static inline bool pavedAt(const Sim &s, float x, float y) {
  for (int ap = 0; ap < airportCount(s); ap++) {
    float lx = x - s.airports[ap].x, ly = y - s.airports[ap].y;
    if (ly < 0 || ly > RWY_LEN) continue;
    if (fabsf(lx) < RWY_HW) return true;
    if (ap == 0 && (fabsf(lx - RWY2_X) < RWY_HW || (lx > RWY2_X && lx < 0 && fabsf(ly - 900) < CONN_HW))) return true;
    const AirportLayout &field = AIRPORT_LAYOUTS[ap];
    if (lx >= RWY_HW && lx < field.taxi - TAXI_HALF) {
      for (int i = 0; i < 4; ++i) if (fabsf(ly - field.link(i)) < CONN_HW) return true;
    } else if (lx >= field.taxi - TAXI_HALF && lx < field.taxi + TAXI_HALF) {
      return true;
    } else if (lx >= field.taxi + TAXI_HALF && lx < field.apronEast && ly > field.apronSouth && ly < field.apronNorth &&
               lx + ly < field.apronEast + field.apronNorth - APRON_CHAMFER) {
      return !field.insideTerminal(lx, ly);
    }
  }
  for (int i = 0; i < s.nstrips; i++)
    if (fabsf(x - s.strips[i].x) < STRIP_HW && y > s.strips[i].y && y < s.strips[i].y + STRIP_LEN) return true;
  return false;
}

// Gates from departure runway end (ox, oy) to the destination threshold (tx, ty).
// dir = +1: land northbound (threshold at the south end), -1: land southbound.
static void makeRoute(Sim &s, float ox, float oy, float tx, float ty, int dir) {
  s.rox = ox;
  s.roy = oy;
  s.roz = 60;
  // wandering gates from the departure end toward the approach, then two on final (3 deg glide)
  const int nw = NG - 2;
  float sx = ox, sy = oy + dir * 800, ex = tx, ey = ty - dir * 3300;
  float dx = ex - sx, dy = ey - sy, dl = hypotf(dx, dy), nx = -dy / dl, ny = dx / dl;
  for (int i = 0; i < nw; i++) {
    float t = i / (float)(nw - 1);
    float off = (frand(s.rng) - 0.5f) * (i == 0 || i == nw - 1 ? 400 : 1400);
    s.g[i].x = sx + dx * t + nx * off;
    s.g[i].y = sy + dy * t + ny * off;
    s.g[i].z = i == 0 ? 70 : 80 + frand(s.rng) * 150;
  }
  float fy = dir > 0 ? 0 : (float)M_PI;
  s.g[NG - 2] = {tx, ty - dir * 2200, 115, fy};
  s.g[NG - 1] = {tx, ty - dir * 1100, 58, fy};
  for (int i = 0; i < nw; i++) {
    float px = i ? s.g[i - 1].x : ox, py = i ? s.g[i - 1].y : oy;
    s.g[i].yaw = atan2f(s.g[i + 1].x - px, s.g[i + 1].y - py);
  }
}

// Where this leg lands: threshold position and landing direction.
static void newJob(Sim &s, int from) {  // freeplay: a load for another airport
  int n = airportCount(s);
  s.jobTo = (from + 1 + s.rng % (n - 1)) % n;
  frand(s.rng);
  s.jobKind = frand(s.rng) < 0.5f ? 0 : 1;
}
constexpr float SHORT_END = 1100;
static bool missionIs(const Sim &s, MissionId mission) {
  return s.mode == MISSION && s.mission == mission;
}
static int tourAirport(uint32_t week, int leg) {
  static constexpr uint8_t routes[][3] = {{1,2,3}, {2,3,1}, {3,1,2}, {1,3,2}, {2,1,3}, {3,2,1}};
  return routes[week % 6][leg];
}
static int tourDirection(const Sim &s) {
  int from = s.tourLeg ? tourAirport(s.day, s.tourLeg - 1) : 0;
  return s.airports[s.target].y >= s.airports[from].y ? 1 : -1;
}
static bool finishesOnRunway(const Sim &s) {
  return missionIs(s, M_WEEKLY) || missionIs(s, M_LANDING_GHOST) || missionIs(s, M_SHORT) ||
         missionIs(s, M_GO_AROUND) || missionIs(s, M_CUSTOM) || missionIs(s, M_PRECISION) || missionIs(s, M_FUEL) || missionIs(s, M_TOUCH_GO) ||
         missionIs(s, M_ISLAND_SHUTTLE) || missionIs(s, M_SHIFT) || missionIs(s, M_COMFORT) ||
         missionIs(s, M_BRAKING) || missionIs(s, M_QUEUE) || missionIs(s, M_HISTORY) ||
         missionIs(s, M_CHECKLIST);
}

static void legDest(const Sim &s, float &tx, float &ty, int &dir) {
  dir = 1;
  if (s.mode == ROUTE) {
    if (!(s.leg ^ (s.turnBack != 0))) { tx = s.airports[1].x; ty = s.airports[1].y; }  // landing north at the far field
    else { tx = 0; ty = RWY_LEN; dir = -1; }                                               // landing south at home
  } else if (missionIs(s, M_BUSH) && s.nstrips) {
    const Sim::Strip &strip = s.strips[s.bushLeg];
    tx = strip.x; ty = strip.y;
  } else if (missionIs(s, M_CUSTOM)) {
    const Airport &from = s.airports[s.customFrom], &to = s.airports[s.customTo];
    dir = to.y >= from.y ? 1 : -1;
    tx = to.x; ty = to.y + (dir < 0 ? RWY_LEN : 0);
  } else if (missionIs(s, M_ISLAND_SHUTTLE)) {
    const Airport &a = s.airports[s.trainingStage ? 0 : ISLAND_AP];
    dir = s.trainingStage ? 1 : -1;
    tx = a.x; ty = a.y + (dir < 0 ? RWY_LEN : 0);
  } else if (missionIs(s, M_WEEKLY)) {
    dir = tourDirection(s);
    tx = s.airports[s.target].x;
    ty = s.airports[s.target].y + (dir < 0 ? RWY_LEN : 0);
  } else if (s.mode == MISSION && (s.mission == M_AIRPORT_HOP || s.mission == M_DAILY || s.mission == M_BB_DIVERT)) {
    tx = s.airports[s.target].x; ty = s.airports[s.target].y;
  } else if (s.mode == LANDING) {
    int ap = s.approach / 2;
    bool west = ap == MAX_AIRPORTS;
    const Airport &a = s.airports[west ? 0 : ap];
    dir = (s.approach & 1) ? -1 : 1;
    tx = a.x + (west ? RWY2_X : 0);
    ty = a.y + (dir < 0 ? RWY_LEN : 0);
  } else if (s.mode == FREEPLAY && s.jobTo >= 0) {
    tx = s.airports[s.jobTo].x; ty = s.airports[s.jobTo].y;
  } else {  // landing practice and the other missions: the home runway, landing north
    tx = s.airports[0].x; ty = s.airports[0].y;
  }
}
// The airport this flight is heading for, or -1 (freeplay: anywhere).
static int destAirport(const Sim &s) {
  if (s.mode == ROUTE) return (s.leg ^ (s.turnBack != 0)) ? 0 : 1;  // a turn-back lands where it took off
  if (missionIs(s, M_BUSH)) return -1;
  if (missionIs(s, M_CUSTOM)) return s.customTo;
  if (missionIs(s, M_ISLAND_SHUTTLE)) return s.trainingStage ? 0 : ISLAND_AP;
  if (s.mode == MISSION && (s.mission == M_AIRPORT_HOP || s.mission == M_DAILY || s.mission == M_BB_DIVERT || s.mission == M_WEEKLY)) return s.target;
  if (s.mode == FREEPLAY) return s.jobTo;
  if (s.mode == LANDING) return (s.approach / 2) % MAX_AIRPORTS;
  return 0;
}

// Sit at airport ap's free gate, then push back and taxi automatically to the middle runway link,
// line up on heading tyaw and hand over for the takeoff roll.
static void startPushback(Sim &s, int ap, float tyaw) {
  float ox, oy;
  airportOrigin(s, ap, ox, oy);
  parkPoint(s, ap, s.x, s.y);
  s.yaw = (float)M_PI / 2;  // parked nose east, into the terminal
  s.v = s.vs = s.h = s.pitch = s.bank = 0;
  s.ap = ap;
  if (s.mode == FREEPLAY) {
    for (int i = 0; i < s.nai; ++i)
      if (s.ai[i].ap == ap && s.ai[i].state == AI_PARKED)
        s.ai[i].timer = fminf(s.ai[i].timer, 5 + i % 3 * 4);
  }
  s.phase = P_PUSHBACK;
  s.pb = 0;
  s.wi = 0;
  const AirportLayout &field = AIRPORT_LAYOUTS[ap];
  float runwayLink = fabsf(wrapPi(tyaw)) < 1.6f ? field.takeoffNorth : field.takeoffSouth;
  s.wpx[0] = ox + field.pushLane(); s.wpy[0] = oy + runwayLink;
  s.wpx[1] = ox;                     s.wpy[1] = oy + runwayLink;
  s.tyaw = tyaw;
  s.holdMsg = false;
  s.talkAirport = ap;
  s.talkNorth = fabsf(wrapPi(tyaw)) < 1.6f;
  s.fromAp = ap;
  s.haulTime = 0;
  s.boardT = 0;
  s.comfort = 100;
  s.turnBack = 0;
  s.fuelStart = s.fuel;
  {  // seats and how full the flight is
    static constexpr uint16_t SEATS[PLANE_COUNT] = {296, 34, 516, 8, 100, 19, 12, 1};
    s.pax = SEATS[s.plane] * (70 + s.seed % 31) / 100;
  }
  const bool talks = radioTalks(s);
  if (talks) {
    radioClear(s);
    s.talk = TALK_GATE;
    s.haulCleared = 1524;
    s.haulTime = 0;
    if (s.longHaul && !s.skipPushback) radioSay(s, CALL_DELIVERY);
    if (!s.skipPushback) radioSay(s, CALL_PUSH);
  } else atcSay(s, "GROUND: PUSHBACK APPROVED");
  if (s.plane == GLIDER) {  // released from a tow 500 m past the runway, 600 m up
    placeAir(s, ox, oy + RWY_LEN + 500, 600, 0, 30);
    s.gear = 1;
    atcSay(s, "TOW RELEASED AT 600 M");
    return;
  }
  if (s.plane == SEAPLANE && s.nlakes > 0 && !s.longHaul) {  // seaplanes start afloat on a big lake near the airport
    int best = 0;
    float bestScore = 1e18f;
    for (int k = 0; k < s.nlakes; k++) {
      float d = hypotf(s.lakes[k].x - ox, s.lakes[k].y - (oy + RWY_LEN / 2));
      float score = d - s.lakes[k].r * 3;  // prefer close, but a long run on the water matters too
      if (score < bestScore) { bestScore = score; best = k; }
    }
    const Sim::Lake &L = s.lakes[best];
    s.x = L.x - L.r * 0.7f;  // west end, facing east along the lake's long axis
    s.y = L.y;
    s.yaw = (float)M_PI / 2;
    s.v = s.h = s.vs = s.pitch = s.bank = 0;
    s.onWater = best + 1;
    s.phase = P_TAKEOFF;
    radioClear(s);
    s.talk = TALK_TAKEOFF;
    atcSay(s, "CLEARED FOR TAKEOFF ON THE WATER");
    return;
  }
  if (s.skipPushback || s.plane == HELICOPTER) {  // helicopters just lift off
    if (talks) {
      s.talk = TALK_TAKEOFF;
      radioSay(s, CALL_TAKEOFF);
    } else atcSay(s, "TOWER: RWY %s CLEARED FOR TAKEOFF", rwyName(tyaw));  // straight onto the runway, full length ahead
    s.x = ox;
    s.y = oy + (fabsf(wrapPi(tyaw)) < 1.6f ? 30 : RWY_LEN - 30);
    s.yaw = tyaw;
    s.phase = P_TAKEOFF;
  }
}

// Pause menu: jump past the taxi. Out to the runway, lined up and cleared, or in to the stand and parked.
static bool canSkipTaxi(const Sim &s) {
  if (s.replay || s.onStrip || s.onWater || s.onCarrier || (s.mode != ROUTE && s.mode != FREEPLAY)) return false;
  return (s.phase == P_PUSHBACK && s.plane != GLIDER) || s.phase == P_TAXI || s.phase == P_PARKING ||
         (s.phase == P_ROLLOUT && s.v < 30);
}
static bool skipTaxi(Sim &s) {
  if (!canSkipTaxi(s)) return false;
  s.v = s.vs = s.h = s.pitch = s.bank = 0;
  if (s.phase == P_PUSHBACK) {
    float ox, oy;
    airportOrigin(s, s.ap, ox, oy);
    const bool north = fabsf(wrapPi(s.tyaw)) < 1.6f;
    s.x = ox;
    s.y = oy + (north ? 30 : RWY_LEN - 30);
    s.yaw = s.tyaw;
    s.phase = P_TAKEOFF;
    if (radioTalks(s)) {
      radioClear(s);
      s.talk = TALK_TAKEOFF;
      radioSay(s, CALL_TAKEOFF);
    } else atcSay(s, "TOWER: RWY %s CLEARED FOR TAKEOFF", rwyName(s.tyaw));
    return true;
  }
  float px, py;  // just short of the stop line: the next step parks, refuels and scores as usual
  parkPoint(s, s.ap, px, py);
  s.x = px - 0.1f;
  s.y = py;
  s.yaw = (float)M_PI / 2;
  s.phase = P_PARKING;
  radioClear(s);
  return true;
}

static void clearLeg(Sim &s) {
  s.incident = nullptr;
  s.handlingPenalty = 0;
  s.gate = s.gatesHit = s.bonus = 0;
  s.tdVs = 0;
  s.flash = nullptr;
  s.flashT = 0;
}

// Parked at the destination: the return flight starts with a pushback from that gate.
static void startReturn(Sim &s) {
  s.score0 = s.score;
  s.leg = 1;
  s.emerg = FAIL_NONE;
  s.emergAt = 0;
  clearLeg(s);
  if (s.longHaul) {
    s.gate = NG;
    if (s.landSide != 1) haulWorld(s, 1);
  } else makeRoute(s, s.airports[1].x, s.airports[1].y, 0, RWY_LEN, -1);
  startPushback(s, 1, (float)M_PI);
}

static void startTourLeg(Sim &s) {
  int from = s.tourLeg ? tourAirport(s.day, s.tourLeg - 1) : 0;
  s.target = tourAirport(s.day, s.tourLeg);
  clearLeg(s);
  s.gate = NG;
  s.gearWear = false;
  s.handlingPenalty = 0;
  s.recN = s.recHead = 0;
  s.recAcc = s.recRollout = 0;
  s.res1[0] = s.res2[0] = s.res3[0] = 0;
  s.flash = nullptr;
  s.flashT = 0;
  s.landClr = -1;
  float tx, ty; int dir;
  legDest(s, tx, ty, dir);
  s.rox = tx; s.roy = ty - dir * 5000; s.roz = 260;
  startPushback(s, from, dir > 0 ? 0 : (float)M_PI);
}

static const float TIME_HOURS[6] = {6.0f, 9.0f, 12.0f, 15.5f, 18.0f, 22.5f};  // same as the setup presets
// ---- daily challenge: everything follows from the day number
struct DailyParams { uint8_t target, timeSel, wx; };
static DailyParams dailyParams(uint32_t day) {
  uint32_t h = day * 2654435761u + 12345;
  static const uint8_t WXS[] = {0, 1, 2, 4, 5, 6, 7};  // no thunderstorms
  return {(uint8_t)(1 + h % 3), (uint8_t)((h >> 8) % 6), WXS[(h >> 16) % 7]};
}

// ---- ghost race (GATE RUSH): your best run, 5 samples a second, saved by the app
struct GhostSample { int16_t x, y, h; int8_t yaw, pitch, bank; uint8_t pad; };
#define GHOST_MAX 1500
constexpr int LANDING_GHOST_MAX = 160;
constexpr float LANDING_GHOST_STEP = 0.25f;
struct LandingGhost {
  uint16_t count;
  uint8_t plane;
  int score;
  float touchdownX, touchdownY;
  GhostSample samples[LANDING_GHOST_MAX];
};
static LandingGhost landingGhost;
static GhostSample landingAttempt[LANDING_GHOST_MAX];
static int landingAttemptCount;
static float landingAttemptTime;
static bool landingGhostDirty;

static GhostSample ghostRec[GHOST_MAX], ghostPlay[GHOST_MAX];
static int ghostRecN, ghostPlayN;
static float ghostRecAcc, ghostGateT[NG], ghostBestTime = 1e9f;
static int ghostBestGates = -1;
static bool ghostDirty;  // a new best: the app saves ghostPlay
static inline GhostSample ghostPack(float x, float y, float h, float yaw, float pitch, float bank) {
  GhostSample g;
  g.x = (int16_t)fmaxf(-32000, fminf(32000, x * 2)); g.y = (int16_t)fmaxf(-32000, fminf(32000, y * 2));
  g.h = (int16_t)fminf(32000, h * 10);
  g.yaw = (int8_t)(wrapPi(yaw) * 40); g.pitch = (int8_t)fmaxf(-127, fminf(127, pitch * 80)); g.bank = (int8_t)(wrapPi(bank) * 40);
  g.pad = 0;
  return g;
}

// rising air for the glider: about half of the 1.8 km cells have a thermal (200 m wide, 2-4 m/s)
static constexpr float THERMAL_X = -2100, THERMAL_Y = -1900, THERMAL_GOAL = 510;
struct ThermalStation { float x, y, altitude; };
static constexpr ThermalStation CROSS_COUNTRY[] = {
    {-2400, -1800, 455}, {420, -2350, 535}, {3390, -1070, 620},
};
constexpr int XC_COUNT = sizeof CROSS_COUNTRY / sizeof CROSS_COUNTRY[0];
struct SurveyLandmark { const char *name; float x, y, height; };
static constexpr SurveyLandmark SURVEY[] = {
    {"BEACON", -2550, 2250, 64}, {"MONUMENT", 1500, 2450, 55}, {"OBSERVATORY", 5740, 1850, 46},
};
constexpr int SURVEY_COUNT = sizeof SURVEY / sizeof SURVEY[0];
constexpr float SHOW_X = -1950, SHOW_Y = 3400, SHOW_RADIUS = 1700, SHOW_LIMIT = 120;
struct HeliPad { float x, y; };
static constexpr HeliPad CIRCUIT_PADS[] = {{-450, 210}, {-690, 590}, {-395, 960}};
static constexpr uint8_t FINAL_PAD = 2;

static float thermalLift(const Sim &s, float x, float y) {
  if (missionIs(s, M_RIDGE)) {
    float distance = fabsf(x - (-880 + (y + 3600) * 0.34f));
    return fmaxf(-0.8f, 3.35f - distance / 115);
  }
  if (missionIs(s, M_THERMAL_XC)) {
    float best = -0.32f;
    for (const auto &station : CROSS_COUNTRY) {
      float dx = x - station.x, dy = y - station.y;
      best = fmaxf(best, 5.7f - (dx * dx + dy * dy) / 26300.0f);
    }
    return best;
  }
  if (missionIs(s, M_THERMAL)) {
    float dx = x - THERMAL_X, dy = y - THERMAL_Y;
    return fmaxf(-0.35f, 5.2f - (dx * dx + dy * dy) / 23040.0f);
  }
  const float CELL = 1800;
  int ci = (int)floorf(x / CELL), cj = (int)floorf(y / CELL);
  float lift = 0;
  for (int j = cj - 1; j <= cj + 1; j++)
    for (int i = ci - 1; i <= ci + 1; i++) {
      uint32_t h = hash2(i, j, 707);
      if (h & 1) continue;
      float tx = (i + 0.25f + ((h >> 4) & 255) / 512.0f) * CELL, ty = (j + 0.25f + ((h >> 12) & 255) / 512.0f) * CELL;
      float d2 = ((x - tx) * (x - tx) + (y - ty) * (y - ty)) / (200.0f * 200.0f);
      if (d2 < 1) lift += (2 + (h >> 20) % 3) * (1 - d2);
    }
  return lift;
}
static void thermalAt(int i, int j, bool &on, float &tx, float &ty) {
  uint32_t h = hash2(i, j, 707);
  on = !(h & 1);
  tx = (i + 0.25f + ((h >> 4) & 255) / 512.0f) * 1800;
  ty = (j + 0.25f + ((h >> 12) & 255) / 512.0f) * 1800;
}

static bool extraTarget(const Sim &s, float &x, float &y, float &z);
static bool isExtraMission(const Sim &s);

// Where the current mission wants you to go (for the arrow), if it has such a place.
static bool missionTarget(const Sim &s, float &x, float &y, float &z) {
  if (s.mode != MISSION) return false;
  if (extraTarget(s, x, y, z)) return true;
  switch (s.mission) {
    case M_THERMAL: x = THERMAL_X; y = THERMAL_Y; z = s.h; return true;
    case M_THERMAL_XC: {
      const auto &station = CROSS_COUNTRY[s.trainingStage < XC_COUNT ? s.trainingStage : XC_COUNT - 1];
      x = station.x; y = station.y; z = s.h; return true;
    }
    case M_PHOTO_SURVEY: {
      const auto &target = SURVEY[s.trainingStage < SURVEY_COUNT ? s.trainingStage : SURVEY_COUNT - 1];
      x = target.x; y = target.y;
      z = terrainHeight(s, x, y) + target.height * 0.57f;
      return true;
    }
    case M_AIRSHOW: x = SHOW_X; y = SHOW_Y; z = s.h; return true;
    case M_HELIPADS:
      x = CIRCUIT_PADS[s.trainingStage].x; y = CIRCUIT_PADS[s.trainingStage].y; z = 2;
      return true;
    case M_FIRE: {
      float best = 1e18f;
      if (s.tank < 1) {  // the nearest lake to scoop from
        for (int k = 0; k < s.nlakes; k++) {
          float d = hypotf(s.lakes[k].x - s.x, s.lakes[k].y - s.y);
          if (d < best) { best = d; x = s.lakes[k].x; y = s.lakes[k].y; z = 0; }
        }
      } else {
        for (int k = 0; k < 3; k++) {
          if (!(s.fireMask >> k & 1)) continue;
          float d = hypotf(s.fireX[k] - s.x, s.fireY[k] - s.y);
          if (d < best) { best = d; x = s.fireX[k]; y = s.fireY[k]; z = 0; }
        }
      }
      return best < 1e17f;
    }
    case M_RESCUE:
      if (s.rstage == 0) {
        x = s.hikerFound ? s.hikerX : s.rescueX;
        y = s.hikerFound ? s.hikerY : s.rescueY;
        z = terrainHeight(s, x, y);
      }
      else { x = s.hospX; y = s.hospY; z = 22; }
      return true;
    case M_REFUEL: x = s.tkX; y = s.tkY; z = s.tkH; return true;
    case M_SKYDIVE:
      if (!s.jumped) { x = s.relX; y = s.relY; z = 1000; }
      else { x = s.targX; y = s.targY; z = 0; }
      return true;
    default: return false;
  }
}

static float dropSpeedLimit(const Sim &s) {
  return s.plane < AI_TYPES ? PLANES[s.plane].approach + 8.0f : 50.0f;
}

static void missionEnd(Sim &s, bool ok, int stars, const char *why);
static void flashMsg(Sim &s, const char *m, bool good);
// per-step mission logic that has to run whatever the aircraft (the helicopter skips the aeroplane code)
static void rescuePickup(Sim &s) {
  s.rstage = 1;
  s.holdT = s.hoverT = 0;
  s.heliAlt = s.h + 40;
  flashMsg(s, "HIKER ABOARD", true);
}

#include "extra-missions.h"

static void missionTick(Sim &s, float dt) {
  if (s.mode != MISSION || s.phase == P_PARKED || s.phase == P_CRASHED) return;
  if (extraTick(s, dt)) return;
  char b[44];
  switch (s.mission) {
    case M_HELIPADS: {
      if (s.phase != P_AIR || s.trainingStage >= FINAL_PAD) break;
      const HeliPad &p = CIRCUIT_PADS[s.trainingStage];
      bool stable = hypotf(s.x - p.x, s.y - p.y) <= 14 && s.v < 3 && s.h > 4 && s.h < 16;
      s.holdT = stable ? s.holdT + dt : 0;
      if (s.holdT >= 2) {
        ++s.trainingStage;
        s.holdT = s.hoverT = 0;
        s.heliAlt = 22;
        atcSay(s, s.trainingStage == FINAL_PAD ? "NEXT PAD: SET DOWN" : "HOVER CONFIRMED: NEXT PAD");
      }
      break;
    }
    case M_THERMAL_XC: {
      const auto &station = CROSS_COUNTRY[s.trainingStage];
      if (s.phase == P_AIR && s.h >= station.altitude && hypotf(s.x - station.x, s.y - station.y) < 300) {
        ++s.trainingStage;
        s.score = s.trainingStage * 100;
        if (s.trainingStage == XC_COUNT) {
          snprintf(b, sizeof b, "ALL %d THERMALS IN %d S", XC_COUNT, (int)s.mtime);
          missionEnd(s, true, s.mtime < 240 ? 3 : s.mtime < 360 ? 2 : 1, b);
        } else flashMsg(s, "CHECKPOINT - GLIDE TO NEXT", true);
      } else if (s.h < 35 || s.mtime > 480) missionEnd(s, false, 0, "OUT OF HEIGHT OR TIME");
      break;
    }
    case M_PHOTO_SURVEY:
      if (s.mtime > 420) missionEnd(s, false, 0, "SURVEY TIME EXPIRED");
      break;
    case M_THERMAL:
      if (s.phase == P_AIR && s.h >= THERMAL_GOAL && hypotf(s.x - THERMAL_X, s.y - THERMAL_Y) < 340) {
        s.score = (int)lroundf(s.h);
        snprintf(b, sizeof b, "REACHED %d M IN %d S", s.score, (int)s.mtime);
        missionEnd(s, true, s.mtime < 85 ? 3 : s.mtime < 145 ? 2 : 1, b);
      } else if (s.mtime > 240 || s.h < 25) {
        missionEnd(s, false, 0, "LOST THE THERMAL");
      }
      break;
    case M_FIRE:
      if (s.phase != P_AIR) break;
      if (s.tank >= 1)
        for (int k = 0; k < 3; k++)
          if ((s.fireMask >> k & 1) && hypotf(s.fireX[k] - s.x, s.fireY[k] - s.y) < 110 && s.h < 160) {
            s.fireMask &= ~(1 << k);
            s.tank = 0;
            flashMsg(s, "FIRE OUT!", true);
          }
      if (!s.fireMask) {
        snprintf(b, sizeof b, "ALL FIRES OUT IN %d:%02d", (int)s.mtime / 60, (int)s.mtime % 60);
        missionEnd(s, true, s.mtime < 300 ? 3 : s.mtime < 450 ? 2 : 1, b);
      } else if (s.mtime > 600) {
        missionEnd(s, false, 0, "THE FIRES SPREAD");
      }
      break;
    case M_RESCUE: {
      if (!s.rstage && !s.hikerFound && hypotf(s.x - s.hikerX, s.y - s.hikerY) < 160 &&
          fabsf(s.h - s.hikerZ) < 140) {
        s.hikerFound = true;
        flashMsg(s, "HIKER FOUND", true);
      }
      float tx = s.rstage ? s.hospX : s.hikerX, ty = s.rstage ? s.hospY : s.hikerY, tz = s.rstage ? 22 : s.hikerZ;
      bool over = (s.rstage || s.hikerFound) && hypotf(tx - s.x, ty - s.y) < (s.rstage ? 14 : 18) &&
                  s.h - tz >= 3 && s.h - tz < 45 && s.v < 4 && s.phase == P_AIR;
      s.holdT = over ? s.holdT + dt : 0;
      if (s.holdT > 3) {
        s.holdT = 0;
        if (s.rstage == 0) {
          rescuePickup(s);
        } else {
          snprintf(b, sizeof b, "HIKER SAFE IN %d:%02d", (int)s.mtime / 60, (int)s.mtime % 60);
          missionEnd(s, true, s.mtime < 240 ? 3 : s.mtime < 360 ? 2 : 1, b);
        }
      }
      if (s.mtime > 900) missionEnd(s, false, 0, "TOO LATE");
      break;
    }
    case M_REFUEL: {
      s.tkY += s.tkV * dt;
      float along = s.y - s.tkY, lat = s.x - s.tkX;  // tanker flies north
      bool contact = along < -25 && along > -60 && fabsf(lat) < 12 && fabsf(s.h - (s.tkH - 10)) < 10 && s.phase == P_AIR;
      if (contact) { s.passDist += dt; if (s.flashT <= 0) flashMsg(s, "CONTACT", true); }
      s.fuel = fminf(1, s.passDist / 30);
      if (s.passDist >= 30) {
        snprintf(b, sizeof b, "TANKS FULL IN %d:%02d", (int)s.mtime / 60, (int)s.mtime % 60);
        missionEnd(s, true, s.mtime < 90 ? 3 : s.mtime < 150 ? 2 : 1, b);
      } else if (s.mtime > 240 || hypotf(s.x - s.tkX, s.y - s.tkY) > 5000) {
        missionEnd(s, false, 0, "LOST THE TANKER");
      }
      break;
    }
    case M_SKYDIVE:
      if (!s.jumped) {
        if (s.phase == P_AIR && hypotf(s.relX - s.x, s.relY - s.y) < 150) {
          if (s.h >= 800 && s.h <= 1300 && s.v < dropSpeedLimit(s)) {
            s.jumped = true;
            s.jumpT = 0;
            s.dropX = s.x; s.dropY = s.y; s.dropH = s.h;
            flashMsg(s, "JUMPERS AWAY", true);
          } else if (s.flashT <= 0) {
            flashMsg(s, s.v >= dropSpeedLimit(s) ? "TOO FAST TO DROP" : "800-1300 M TO DROP", false);
          }
        }
        if (s.mtime > 300) missionEnd(s, false, 0, "MISSED THE DROP");
      } else {
        s.jumpT += dt;
        float T = s.dropH / 12;  // they come down at 12 m/s
        if (s.jumpT >= T) {
          float sum = 0;
          for (int k = 0; k < 4; k++) {
            float lx = s.dropX + s.wind * T + (k - 1.5f) * 12, ly = s.dropY + ((k & 1) ? 10 : -10);
            sum += hypotf(lx - s.targX, ly - s.targY);
          }
          float avg = sum / 4;
          snprintf(b, sizeof b, "AVERAGE %d M FROM THE TARGET", (int)avg);
          missionEnd(s, avg < 300, avg < 60 ? 3 : avg < 150 ? 2 : 1, b);
        }
      }
      break;
    default: break;
  }
}

// ---- flight school: advance the lesson when its current step is done
static void endFlight(Sim &s, Phase p);
static void flashMsg(Sim &s, const char *m, bool good);
static void missionEnd(Sim &s, bool ok, int stars, const char *why);
static void lessonStep(Sim &s, float dt) {
  if (s.mode != MISSION || (s.mission != M_L1 && s.mission != M_L2 && s.mission != M_L3)) return;
  if (s.phase == P_CRASHED || s.phase == P_PARKED) return;
  auto next = [&]() { s.lstep++; s.lsT = 0; flashMsg(s, "GOOD", true); };
  auto hold = [&](bool c, float t) { s.lsT = c ? s.lsT + dt : 0; return s.lsT > t; };
  float ab = fabsf(s.bank);
  switch (s.mission) {
    case M_L1:
      if (s.lstep == 0 && s.v >= PLANES[s.plane].rotate - 2) next();
      else if (s.lstep == 1 && s.phase == P_AIR) next();
      else if (s.lstep == 2 && s.h >= 150) next();
      else if (s.lstep == 3 && hold(fabsf(s.vs) < 1.5f, 2)) missionEnd(s, true, 3, "TAKEOFF LESSON DONE");
      break;
    case M_L2:
      if (s.lstep == 0 && s.bank < -25 * DEG) next();
      else if (s.lstep == 1 && fabsf(wrapPi(s.yaw + (float)M_PI / 2)) < 0.26f) next();
      else if (s.lstep == 2 && hold(ab < 5 * DEG, 1.5f)) next();
      else if (s.lstep == 3 && fabsf(wrapPi(s.yaw)) < 0.26f) next();
      else if (s.lstep == 4 && hold(ab < 5 * DEG, 1.5f)) missionEnd(s, true, 3, "TURNS LESSON DONE");
      break;
    default:  // M_L3 (it finishes when you've stopped on the runway)
      if (s.lstep == 0 && s.y > -2000) next();
      else if (s.lstep == 1 && s.y > -1200) next();
      else if (s.lstep == 2 && s.phase == P_AIR && s.h < 15) next();
      else if (s.lstep == 3 && s.phase == P_ROLLOUT) next();
      break;
  }
}

// ---- MISSION and LANDING setups
static void placeAir(Sim &s, float x, float y, float h, float yaw, float v) {
  radioClear(s);  // starting in the air: nothing left over from the gate
  s.talk = TALK_AIRBORNE;
  s.gear = h < 150 ? 1 : 0;
  s.heliAlt = h;
  s.x = x; s.y = y; s.h = h; s.yaw = yaw; s.v = v;
  s.pitch = s.bank = s.vs = 0;
  s.phase = P_AIR;
}
static void guideFrom(Sim &s, float x, float y, float z) { s.rox = x; s.roy = y; s.roz = z; }

#define ISLAND_EAST 440
#define BAY_R 2600.0f  // the bay: an oval 2600 x 2080 m, always the last lake
// the island in the middle of the bay (freeplay), relative to the bay's centre
static inline bool onIsland(const Sim &s, float x, float y) {
  return fullMap(s) && x > s.bayX - 260 && x < s.bayX + ISLAND_EAST && y > s.bayY - 1080 && y < s.bayY + 1080;
}
// the aircraft carrier: an oval course round the bay at 12 m/s
static void carrierAt(const Sim &s, float &x, float &y, float &yaw) {
  float a = s.clockT * 12 / 1500;  // wide enough to sail round the island
  x = s.bayX + cosf(a) * 1650;
  y = s.bayY + sinf(a) * 1350;
  yaw = atan2f(-sinf(a) * 1650, cosf(a) * 1350);
}
static const char *lessonText(const Sim &s) {
  static const char *const L1[] = {"WAIT FOR TAKEOFF SPEED", "TILT BACK TO LIFT OFF", "CLIMB TO 150 M", "LEVEL OFF AND HOLD IT"};
  static const char *const L2[] = {"BANK LEFT ABOUT 30 DEG", "TURN TO HEADING 270", "LEVEL THE WINGS", "BANK RIGHT TO HEADING 360",
                                   "LEVEL THE WINGS"};
  static const char *const L3[] = {"FOLLOW THE CORRIDOR", "PAPI: 2 RED 2 WHITE", "FLARE: TILT BACK A BIT", "TOUCH DOWN GENTLY",
                                   "BRAKING..."};
  if (s.mission == M_L1) return L1[s.lstep < 4 ? s.lstep : 3];
  if (s.mission == M_L2) return L2[s.lstep < 5 ? s.lstep : 4];
  return L3[s.lstep < 5 ? s.lstep : 4];
}

static void startBushLeg(Sim &s) {
  const Sim::Strip &strip = s.strips[s.bushLeg];
  constexpr float distances[] = {1800, 2200, 2500};
  constexpr float offsets[] = {0, 160, -240};
  constexpr float winds[] = {0, 2, -4};
  float d = distances[s.bushLeg];
  s.wind = winds[s.bushLeg];
  s.onStrip = 0;
  s.gearWear = false;
  s.recN = s.recHead = 0;
  s.recAcc = s.recRollout = 0;
  s.res1[0] = s.res2[0] = s.res3[0] = 0;
  s.flash = nullptr;
  s.flashT = 0;
  s.gear = 1;
  if (s.bushLeg == 0) {
    placeAir(s, strip.x + offsets[0], strip.y - d, d * 0.0524f, 0, PLANES[s.plane].approach);
  } else {
    const Sim::Strip &from = s.strips[s.bushLeg - 1];
    float x = from.x, y = from.y + STRIP_LEN / 2;
    float heading = atan2f(strip.x - x, strip.y - d - y);
    placeAir(s, x, y, 220, heading, PLANES[s.plane].cruise);
  }
  guideFrom(s, strip.x + offsets[s.bushLeg], strip.y - d, d * 0.0524f);
}

static void startIslandLeg(Sim &s) {
  s.gate = NG;
  s.landClr = -1;
  s.recN = s.recHead = 0;
  s.recAcc = s.recRollout = 0;
  s.res1[0] = s.res2[0] = s.res3[0] = 0;
  s.flash = nullptr;
  s.flashT = 0;
  float x, y; int dir;
  legDest(s, x, y, dir);
  guideFrom(s, x, y - dir * 4300, 225);
  startPushback(s, s.trainingStage ? ISLAND_AP : 0, dir > 0 ? 0 : (float)M_PI);
}

static void missionStart(Sim &s) {
  ghostRecN = 0;
  ghostRecAcc = 0;
  const Plane &pl = PLANES[s.plane];
  s.gate = NG;
  s.minH = 1e9f;
  if (extraStart(s)) return;
  switch (s.mission) {
    case M_GATE_RUSH:  // airborne off the home runway, straight into the gates
      makeRoute(s, 0, RWY_LEN, s.airports[1].x, s.airports[1].y, 1);
      s.gate = 0;
      placeAir(s, 0, RWY_LEN + 100, 80, 0, pl.cruise);
      break;
    case M_ENGINE_OUT:  // 5 km out at 600 m, dead engine: enough height to make it, with some to spare
      placeAir(s, 0, -5000, 600, 0, pl.approach + 8);
      guideFrom(s, 0, -5000, 600);
      s.noEngine = true;
      break;
    case M_BB_POWER:
      placeAir(s, 350, -6500, 720, -0.12f, pl.approach + 10);
      guideFrom(s, 350, -6500, 720);
      s.noEngine = true;
      atcSay(s, "MAYDAY: BOTH ENGINES OUT");
      break;
    case M_BB_DIVERT: {
      s.target = 1;
      const Airport &a = s.airports[s.target];
      placeAir(s, a.x - 550, a.y - 6500, 360, 0.12f, pl.approach + 12);
      guideFrom(s, a.x - 550, a.y - 6500, 360);
      atcSay(s, "HOME CLOSED: DIVERT TO AIRPORT B");
      break;
    }
    case M_BB_REJECT:
      s.phase = P_TAKEOFF;
      s.y = 610;
      s.v = fmaxf(52, pl.rotate - 9);
      s.cam = CAM_COCKPIT;
      break;
    case M_AIRPORT_HOP:  // lined up at home, fly to one of the other three fields
      s.target = 1 + s.rng % 3;
      s.phase = P_TAKEOFF;
      s.y = 30;
      break;
    case M_FORMATION: {  // behind an AI jet a long way from its destination
      int best = -1;
      for (int i = 0; i < s.nai; i++) if (s.ai[i].state == AI_CRUISE) { best = i; break; }
      if (best < 0) best = 0;
      Sim::Ai &a = s.ai[best];
      if (a.state != AI_CRUISE) {  // make sure it's flying
        a.state = AI_CRUISE;
        a.dap = (a.ap + 1) % airportCount(s);
        a.alt = a.h = 250;
        a.v = PLANES[a.type].cruise * 0.92f;
      }
      // put it 10 km out from its approach fix, heading there
      float fx = s.airports[a.dap].x, fy = s.airports[a.dap].y - 6000;
      float ang = frand(s.rng) * 6.2832f;
      a.x = fx + sinf(ang) * 10000;
      a.y = fy + cosf(ang) * 10000;
      a.yaw = atan2f(fx - a.x, fy - a.y);
      a.h = a.alt;
      s.target = best;
      placeAir(s, a.x - sinf(a.yaw) * 1500, a.y - cosf(a.yaw) * 1500, a.h, a.yaw, pl.cruise);
      break;
    }
    case M_NIGHT:  // 23:00, 6 km out, no corridor: runway and approach lights only
      s.tod = 23.0f / 24;
      placeAir(s, 0, -6000, 315, 0, pl.approach);
      break;
    case M_XWIND:  // 9 m/s straight across the runway, with gusts
      s.weather = WX_WINDY;
      s.wind = (frand(s.rng) < 0.5f ? -1 : 1) * 9;
      placeAir(s, 0, -5000, 262, 0, pl.approach);
      guideFrom(s, 0, -5000, 262);
      break;
    case M_MOVING:  // gate rush, but every gate slides from side to side
      makeRoute(s, 0, RWY_LEN, s.airports[1].x, s.airports[1].y, 1);
      for (int i = 0; i < NG; i++) { s.gbx[i] = s.g[i].x; s.gby[i] = s.g[i].y; }
      s.gate = 0;
      placeAir(s, 0, RWY_LEN + 100, 80, 0, pl.cruise);
      break;
    case M_TIMED:  // 4 km out flying away, one engine gone: turn back and land anywhere within 3 minutes
      placeAir(s, 400, -4000, 350, (float)M_PI, pl.cruise);
      s.emerg = 1;
      s.divert = 0;
      break;
    case M_DAILY: {  // the day's airport, time and weather; 8 km out on the approach
      DailyParams d = dailyParams(s.day);
      s.target = d.target;
      s.tod = TIME_HOURS[d.timeSel] / 24;
      s.weather = d.wx;
      if (s.weather == WX_WINDY) s.wind = 6;
      const Airport &a = s.airports[s.target];
      placeAir(s, a.x, a.y - 8000, 420, 0, pl.approach + 5);
      guideFrom(s, a.x, a.y - 8000, 420);
      break;
    }
    case M_AERO: {  // 600 m up, well away from the airports
      s.aeroMask = 0;
      s.rollAcc = s.turnAcc = s.edgeT = s.invT = s.aeroScore = 0;
      placeAir(s, 4000, -6000, 600, 0.3f, pl.cruise);
      s.lastBank = s.bank;
      s.lastYaw = s.yaw;
      for (float &alt : s.aeroH0) alt = s.h;
      break;
    }
    case M_RACE: {  // the gate course, three racers alongside
      makeRoute(s, 0, RWY_LEN, s.airports[1].x, s.airports[1].y, 1);
      s.gate = 0;
      placeAir(s, 0, RWY_LEN + 100, 80, 0, pl.cruise);
      s.pathX[0] = 0; s.pathY[0] = RWY_LEN + 100; s.pathZ[0] = 80; s.pathCum[0] = 0;
      for (int i = 0; i < NG; i++) {
        s.pathX[i + 1] = s.g[i].x; s.pathY[i + 1] = s.g[i].y; s.pathZ[i + 1] = s.g[i].z;
        s.pathCum[i + 1] = s.pathCum[i] + hypotf(s.pathX[i + 1] - s.pathX[i], s.pathY[i + 1] - s.pathY[i]);
      }
      const float SPD[3] = {0.85f, 0.90f, 0.95f};  // a clean line beats all three
      for (int k = 0; k < 3; k++) {
        s.racerD[k] = -20.0f * (k + 1);
        s.racerV[k] = pl.cruise * SPD[k];
        s.racerType[k] = (s.plane + 1 + k) % AI_TYPES;
      }
      break;
    }
    case M_FIRE: {  // seaplane; three fires out in the fields, a lake to scoop from
      s.plane = SEAPLANE;
      s.fireMask = 7;
      s.tank = 0;
      for (int k = 0, tries = 0; k < 3 && tries < 200; tries++) {
        float a = frand(s.rng) * 6.2832f, d = 2500 + frand(s.rng) * 3500, fx = cosf(a) * d, fy = sinf(a) * d;
        bool ok = lakeAt(s, fx, fy) < 0 && terrainHeight(s, fx, fy) <= 0;
        for (int ap = 0; ap < airportCount(s) && ok; ap++)
          ok = !(fabsf(fx - s.airports[ap].x) < 700 && fy > s.airports[ap].y - 1500 && fy < s.airports[ap].y + RWY_LEN + 1500);
        if (ok) { s.fireX[k] = fx; s.fireY[k] = fy; k++; }
      }
      const Sim::Lake &L = s.lakes[0];
      placeAir(s, L.x, L.y - 2500, 250, 0, PLANES[SEAPLANE].cruise);
      break;
    }
    case M_RESCUE: {  // helicopter; a hiker on the nearest mountain, the hospital in town
      s.plane = HELICOPTER;
      int best = 0;
      for (int i = 1; i < s.npeaks; i++) if (hypotf(s.peaks[i].x, s.peaks[i].y) < hypotf(s.peaks[best].x, s.peaks[best].y)) best = i;
      const Sim::Peak &P = s.peaks[best];
      float bearing = atan2f(-P.y, -P.x) + (frand(s.rng) - 0.5f) * 1.4f;
      float dx = cosf(bearing), dy = sinf(bearing);
      s.rescueX = P.x + dx * P.r * 0.85f;
      s.rescueY = P.y + dy * P.r * 0.85f;
      s.hikerX = P.x + dx * P.r * 0.65f;  // on the slope facing home, a third of the way up
      s.hikerY = P.y + dy * P.r * 0.65f;
      s.hikerZ = terrainHeight(s, s.hikerX, s.hikerY);
      s.hospX = 1500; s.hospY = 600;
      s.rstage = 0;
      s.holdT = 0;
      s.phase = P_TAKEOFF;
      s.x = 0; s.y = 30; s.yaw = 0;
      break;
    }
    case M_WEEKLY:
      startTourLeg(s);
      break;
    case M_LANDING_GHOST:
      landingAttemptCount = 0;
      landingAttemptTime = 0;
      placeAir(s, 0, -1750, 92, 0, pl.approach);
      guideFrom(s, 0, -1750, 92);
      break;
    case M_SHORT:
      placeAir(s, 0, -2200, 115, 0, pl.approach);
      guideFrom(s, 0, -2200, 115);
      break;
    case M_BUSH:
      if (!s.nstrips) {
        missionEnd(s, false, 0, "NO GRASS STRIPS IN THIS MAP");
        break;
      }
      startBushLeg(s);
      break;
    case M_CUSTOM: {
      float x, y; int dir;
      legDest(s, x, y, dir);
      guideFrom(s, x, y - dir * 5000, 262);
      startPushback(s, s.customFrom, dir > 0 ? 0 : (float)M_PI);
      break;
    }
    case M_GO_AROUND:
      placeAir(s, 0, -3600, 188, 0, pl.approach);
      guideFrom(s, 0, -4000, 210);
      break;
    case M_PRECISION:
      placeAir(s, 0, -2300, 120, 0, pl.approach);
      guideFrom(s, 0, -2300, 120);
      break;
    case M_FUEL:
      s.fuel = 0.26f;
      placeAir(s, 0, -4800, 252, 0, pl.approach);
      guideFrom(s, 0, -4800, 252);
      break;
    case M_TOUCH_GO:
      placeAir(s, 0, -2600, 136, 0, pl.approach);
      guideFrom(s, 0, -2600, 136);
      break;
    case M_HELIPADS:
      s.plane = HELICOPTER;
      s.wind = 0;
      placeAir(s, CIRCUIT_PADS[0].x, CIRCUIT_PADS[0].y - 90, 12, 0, 0);
      s.gear = 1;
      break;
    case M_THERMAL:
      s.plane = GLIDER;
      s.wind = 0;
      placeAir(s, THERMAL_X - 220, THERMAL_Y, 340, (float)M_PI * 0.5f, PLANES[GLIDER].cruise);
      s.gear = 1;
      break;
    case M_THERMAL_XC:
      s.plane = GLIDER;
      s.wind = 0;
      placeAir(s, CROSS_COUNTRY[0].x - 265, CROSS_COUNTRY[0].y, 335, (float)M_PI * 0.5f, PLANES[GLIDER].cruise);
      s.gear = 1;
      break;
    case M_PHOTO_SURVEY: {
      const auto &target = SURVEY[0];
      float z = fmaxf(105, terrainHeight(s, target.x, target.y) + 95);
      s.wind = 0;
      placeAir(s, target.x - 1080, target.y, z, (float)M_PI * 0.5f, pl.approach);
      s.cam = CAM_COCKPIT;
      break;
    }
    case M_AIRSHOW:
      s.wind = 0;
      placeAir(s, SHOW_X - 780, SHOW_Y + 75, 400, (float)M_PI * 0.5f, pl.approach);
      s.lastBank = s.bank;
      s.lastYaw = s.yaw;
      for (float &alt : s.aeroH0) alt = s.h;
      break;
    case M_ISLAND_SHUTTLE:
      s.plane = TURBOPROP;
      startIslandLeg(s);
      break;
    case M_RIVER_RUN: {
      for (int i = 0; i < NG; ++i) {
        int k = i + 2;
        float x = s.riverX[k], y = s.riverY[k];
        float heading = atan2f(s.riverX[k + 1] - s.riverX[k - 1], s.riverY[k + 1] - s.riverY[k - 1]);
        s.g[i] = {x, y, terrainHeight(s, x, y) + 42, heading};
      }
      const Gate &g = s.g[0];
      float x = g.x - 600 * sinf(g.yaw), y = g.y - 600 * cosf(g.yaw);
      float altitude = fmaxf(g.z, terrainHeight(s, x, y) + 48);
      placeAir(s, x, y, altitude, g.yaw, pl.approach);
      guideFrom(s, x, y, altitude);
      s.gate = 0;
      break;
    }
    case M_IFR:  // fog all the way down to 60 m: ILS needles only
      s.ifr = true;
      s.weather = WX_FOG;
      s.cam = CAM_COCKPIT;
      placeAir(s, 0, -8000, 419, 0, pl.approach);
      break;
    case M_REFUEL:  // tanker 1.5 km ahead, flying north
      s.tkX = 0; s.tkY = -2000; s.tkH = 500; s.tkV = fmaxf(50, pl.approach + 5);
      s.passDist = 0;
      placeAir(s, 0, -3500, 470, 0, pl.cruise);
      break;
    case M_SKYDIVE: {  // a target in the fields; drop upwind so the wind carries them onto it
      s.targX = 1500; s.targY = 3000;
      s.wind = (frand(s.rng) < 0.5f ? -1 : 1) * 4;
      float T = 1000.0f / 12;
      s.relX = s.targX - s.wind * T;
      s.relY = s.targY;
      s.jumped = false;
      placeAir(s, s.relX, s.relY - 4000, 1000, 0, fminf(dropSpeedLimit(s) - 5, pl.cruise));
      break;
    }
    case M_CARRIER: {  // 6 km behind the ship, lined up with it
      float cx, cy, cyaw;
      carrierAt(s, cx, cy, cyaw);
      placeAir(s, cx - sinf(cyaw) * 6000, cy - cosf(cyaw) * 6000, 300, cyaw, pl.approach + 5);
      break;
    }
    case M_L1:  // lined up on the runway
      s.phase = P_TAKEOFF;
      s.y = 30;
      s.lstep = 0;
      break;
    case M_L2:
      placeAir(s, 3000, -3000, 300, 0, pl.cruise);
      s.lstep = 0;
      break;
    case M_L3:
      placeAir(s, 0, -3000, 157, 0, pl.approach);
      guideFrom(s, 0, -3000, 157);
      s.lstep = 0;
      break;
    case M_LOW_PASS:  // on a long final, buzz the runway first
      placeAir(s, 0, -4000, 180, 0, pl.approach + 5);
      guideFrom(s, 0, -4000, 180);
      break;
  }
}

// Each approach is harder: further out, then offset from the centreline, then crosswind, then high.
static void landingStart(Sim &s) {
  s.handlingPenalty = 0;
  s.gearWear = false;
  s.recN = s.recHead = 0;
  s.recAcc = s.recRollout = 0;
  const Plane &pl = PLANES[s.plane];
  int L = s.lvl;
  float D = 3000 + 500 * (L < 4 ? L : 4), glide = D * 0.0524f;  // 3 degree glide path
  float off = L >= 1 ? ((L & 1) ? 1 : -1) * fminf(60 + 40 * L, 250) : 0;
  s.wind = L >= 2 ? ((L & 1) ? -1 : 1) * fminf(1.5f * (L - 1), 6) : 0;
  if (s.weather == WX_WINDY && L < 2) s.wind = 6;
  if (!s.wxChoice) s.weather = L >= 4 ? WX_RAIN : WX_CLEAR;  // from approach 5: rain, gusts, low cloud
  s.cloudBase = 190;
  s.cloudTop = 420;
  refreshWeatherCells(s);
  float tx, ty; int dir;
  legDest(s, tx, ty, dir);
  placeAir(s, tx + off, ty - dir * D, glide + (L >= 3 ? 40 : 0), dir > 0 ? 0 : (float)M_PI, pl.approach);
  guideFrom(s, tx, ty - dir * D, glide);
  s.gate = NG;
  s.ap = destAirport(s);
  s.thrustNotch = 1;
  s.brakeNotch = 2;
  s.flash = nullptr;
  s.flashT = 0;
  s.bonus = 0;
}

static void endFlight(Sim &s, Phase p);
static void fmtTime(char *b, int n, float t) { snprintf(b, n, "%d:%02d", (int)t / 60, (int)t % 60); }

// Finish the current mission: result panel + stars, then back to the mission list.
static void missionEnd(Sim &s, bool ok, int stars, const char *why) {
  if (ok && stars >= 3) s.achNew |= 1u << A_3STARS;
  s.done = ok && stars > 0;
  s.stars = s.done ? stars : 0;
  snprintf(s.res1, sizeof s.res1, "%s", s.done ? "COMPLETE" : "FAILED");
  snprintf(s.res2, sizeof s.res2, "%s", why);
  endFlight(s, s.done ? P_PARKED : P_CRASHED);
  s.timer = 6;
}

static int touchdownPoints(float sink, float center, float distance) {
  float soft = fmaxf(0, 1 + sink / 3.5f);
  float alignment = fmaxf(0, 1 - center / RWY_HW);
  return static_cast<int>(450 * soft + 300 * alignment) + (distance > 150 && distance < 600 ? 250 : 0);
}

// Touchdown-to-taxi-speed finish for ENGINE OUT, LOW PASS and LANDING practice.
static void landingFinished(Sim &s) {
  if (extraLanding(s)) return;
  float cl = fabsf(s.tdWX - s.airports[s.ap].x), sink = s.tdVs;
  char b[44];
  if (finishesOnRunway(s)) {
    float tx, ty; int dir;
    legDest(s, tx, ty, dir);
    float distance = (s.tdWY - ty) * dir;
    float heading = dir > 0 ? 0 : (float)M_PI;
    bool valid = s.ap == destAirport(s) && fabsf(s.tdWX - tx) < RWY_HW &&
                 distance >= 0 && distance <= RWY_LEN && fabsf(wrapPi(s.yaw - heading)) < 1.0f;
    if (missionIs(s, M_ISLAND_SHUTTLE) && !s.trainingStage) {
      if (!valid) { missionEnd(s, false, 0, "LAND ON THE ISLAND RUNWAY"); return; }
      s.score = touchdownPoints(sink, fabsf(s.tdWX - tx), distance);
      snprintf(s.res1, sizeof s.res1, "ISLAND ARRIVAL");
      snprintf(s.res2, sizeof s.res2, "PASSENGERS ABOARD  +%d PTS", s.score);
      endFlight(s, P_PARKED);
      return;
    }
    if (missionIs(s, M_TOUCH_GO) && s.trainingStage != 3) {
      missionEnd(s, false, 0, "CLIMB TO 100 M BEFORE LANDING AGAIN");
      return;
    }
    if (missionIs(s, M_PRECISION)) {
      float center = fabsf(s.tdWX - tx), descent = -sink;
      bool hit = valid && distance >= 180 && distance <= 300 && center <= 8 && descent <= 1.6f;
      s.score = hit ? touchdownPoints(sink, center, distance) : 0;
      snprintf(b, sizeof b, "%.0f M DOWN  %0.1f M/S  %0.1f M OFF", distance, descent, center);
      missionEnd(s, hit, descent <= 0.6f && center <= 3 ? 3 : descent <= 1.1f ? 2 : 1, b);
      return;
    }
    if (missionIs(s, M_GO_AROUND) && s.goAroundStage < 2) {
      missionEnd(s, false, 0, "RUNWAY BLOCKED: GO AROUND");
      return;
    }
    if (missionIs(s, M_FUEL)) {
      int reserve = (int)lroundf(s.fuel * 100);
      s.score = reserve;
      snprintf(b, sizeof b, "%d%% FUEL AT STOP", reserve);
      missionEnd(s, valid && reserve > 0, reserve >= 14 ? 3 : reserve >= 8 ? 2 : 1, b);
      return;
    }
    if (missionIs(s, M_SHORT)) {
      int margin = static_cast<int>(SHORT_END - s.y);
      if (!valid || margin < 0 || fabsf(s.x) >= RWY_HW) {
        missionEnd(s, false, 0, "MISSED THE SHORT RUNWAY");
        return;
      }
      s.score = margin;
      snprintf(b, sizeof b, "%d M OF RUNWAY LEFT", margin);
      missionEnd(s, true, margin >= 300 ? 3 : margin >= 150 ? 2 : 1, b);
      return;
    }
    if (!valid) { missionEnd(s, false, 0, "WRONG RUNWAY OR DIRECTION"); return; }
    int points = touchdownPoints(sink, fabsf(s.tdWX - tx), distance);
    if (missionIs(s, M_ISLAND_SHUTTLE)) {
      s.score += points;
      snprintf(b, sizeof b, "ROUND TRIP  %d PTS", s.score);
      missionEnd(s, true, s.score >= 1550 ? 3 : s.score >= 1000 ? 2 : 1, b);
      return;
    }
    s.score = points;
    if (missionIs(s, M_WEEKLY)) {
      s.tourScore += s.score;
      snprintf(b, sizeof b, "LEG %d/3  +%d  TOUR %d", s.tourLeg + 1, s.score, s.tourScore);
      if (s.tourLeg < 2) {
        snprintf(s.res1, sizeof s.res1, "LEG COMPLETE");
        snprintf(s.res2, sizeof s.res2, "%s", b);
        endFlight(s, P_PARKED);
        s.timer = 6;
        return;
      }
      missionEnd(s, true, s.tourScore >= 2300 ? 3 : s.tourScore >= 1600 ? 2 : 1, b);
      return;
    }
    if (!missionIs(s, M_LANDING_GHOST)) {
      snprintf(b, sizeof b, "LANDING SCORE %d", s.score);
      missionEnd(s, true, s.score >= 800 ? 3 : s.score >= 550 ? 2 : 1, b);
      return;
    }
    bool best = landingAttemptCount > 1 && (!landingGhost.count || s.score > landingGhost.score);
    if (best) {
      landingGhost.count = landingAttemptCount;
      landingGhost.plane = s.plane;
      landingGhost.score = s.score;
      landingGhost.touchdownX = s.tdWX;
      landingGhost.touchdownY = s.tdWY;
      memcpy(landingGhost.samples, landingAttempt, landingAttemptCount * sizeof(GhostSample));
      landingGhostDirty = true;
    }
    snprintf(b, sizeof b, "%d PTS / BEST %d%s", s.score, landingGhost.score, best ? " NEW BEST" : "");
    missionEnd(s, true, s.score >= 800 ? 3 : s.score >= 550 ? 2 : 1, b);
    return;
  }
  if (s.mode == LANDING) {
    float tx, ty; int dir;
    legDest(s, tx, ty, dir);
    cl = fabsf(s.tdWX - tx);
    float ly = (s.tdWY - ty) * dir;
    bool tdz = ly > 150 && ly < 600;
    float soft = fmaxf(0, 1 + sink / 3.5f), centre = fmaxf(0, 1 - cl / RWY_HW);
    s.landSinkPoints = (int)(450 * soft);
    s.landCenterPoints = (int)(300 * centre);
    s.landZonePoints = tdz ? 250 : 0;
    int raw = s.landSinkPoints + s.landCenterPoints + s.landZonePoints;
    bool wrong = s.ap != destAirport(s) || cl > RWY_HW || fabsf(wrapPi(s.yaw - (dir > 0 ? 0 : (float)M_PI))) > 1.57f;
    s.landPenalties = (wrong ? raw - raw / 2 : 0) + (int)s.handlingPenalty;
    int score = (int)fmaxf(0, raw - s.landPenalties);
    s.score = score;
    if (score > s.best) s.best = score;
    snprintf(s.res1, sizeof s.res1, "%s", score >= 800 ? "GREAT LANDING" : score >= 550 ? "GOOD LANDING" : "FIRM LANDING");
    snprintf(s.res2, sizeof s.res2, "SINK %.1f M/S  CENTRE %dM  %s", -sink, (int)cl, tdz ? "IN TDZ" : "MISSED TDZ");
    snprintf(s.res3, sizeof s.res3, "SCORE %d  BEST %d", score, s.best);
    endFlight(s, P_PARKED);
    s.timer = 5;
    return;
  }
  if (s.mission == M_DAILY) {  // graded like landing practice, at the day's airport
    float rcl = fabsf(s.x - s.airports[s.ap].x);
    bool tdz = s.tdY > 150 && s.tdY < 600;
    int score = (int)(450 * fmaxf(0, 1 + sink / 3.5f) + 300 * fmaxf(0, 1 - rcl / RWY_HW)) + (tdz ? 250 : 0);
    if (score > s.best) s.best = score;
    snprintf(b, sizeof b, "SCORE %d  SINK %.1f  CENTRE %dM", score, -sink, (int)rcl);
    missionEnd(s, s.ap == s.target, score >= 800 ? 3 : score >= 550 ? 2 : 1, b);
    return;
  }
  if (s.mission == M_BB_POWER || s.mission == M_BB_DIVERT) {
    bool correct = s.ap == (s.mission == M_BB_DIVERT ? s.target : 0);
    snprintf(b, sizeof b, "SINK %.1f M/S  CENTRE %.0f M", -sink, cl);
    missionEnd(s, correct, 1 + (sink > -2) + (cl < 8), correct ? b : "WRONG AIRPORT");
    return;
  }
  if (s.mission == M_ENGINE_OUT || s.mission == M_NIGHT || s.mission == M_XWIND || s.mission == M_IFR) {
    snprintf(b, sizeof b, "SINK %.1f M/S  CENTRE %d M", -sink, (int)cl);
    missionEnd(s, s.ap == 0, 1 + (sink > -2) + (cl < 8), b);
  } else if (s.mission == M_L3) {
    s.achNew |= 1u << A_GRADUATE;
    snprintf(b, sizeof b, "SINK %.1f M/S - YOU GRADUATED!", -sink);
    missionEnd(s, true, 3, b);
  } else if (s.mission == M_TIMED) {  // any airport, faster = more stars
    char t[8];
    fmtTime(t, sizeof t, s.mtime);
    snprintf(b, sizeof b, "DOWN IN %s  SINK %.1f M/S", t, -sink);
    missionEnd(s, s.mtime <= 180, s.mtime < 130 ? 3 : s.mtime < 155 ? 2 : 1, b);
  } else {  // LOW PASS
    snprintf(b, sizeof b, "LOWEST %d M  SINK %.1f M/S", (int)s.minH, -sink);
    missionEnd(s, true, 1 + (s.minH < 12) + (sink > -2), b);
  }
}

// ---- terrain: mountain ranges west, east and north of the airports, lakes and a river in between
static float terrainHeight(const Sim &s, float x, float y) {
  if (missionIs(s, M_SLING) && y > -1500 && y < -460) {
    float centre = -535 + (y + 1240)*.16f;
    float offset = fabsf(x-centre);
    if (offset < 70) return 0;
    float ridge = fmaxf(0,1-fabsf(offset-145)/75);
    float taper = fminf(1,fminf((y+1500)/140,(-460-y)/140));
    return 57 * ridge * taper;
  }
  if (missionIs(s, M_RIDGE) && y > -4350 && y < 3550) {
    float crest = -1210 + (y + 3600) * .34f;
    float height = 115 * fmaxf(0, 1 - fabsf(x - crest) / 290);
    float ends = fminf(1, fminf((y + 4350) / 600, (3550 - y) / 600));
    if (height > 0) return height * ends;
  }

  float h = 0;
  for (int i = 0; i < s.npeaks; i++) {
    const Sim::Peak &p = s.peaks[i];
    float dx = x - p.x, dy = y - p.y;
    if (fabsf(dx) > p.r || fabsf(dy) > p.r) continue;
    float d = sqrtf(dx * dx + dy * dy);
    if (d < p.r) h = fmaxf(h, p.h * (1 - d / p.r));
  }
  return h;
}
static void worldInit(Sim &s) {
  float x0 = 0, x1 = 0, y0 = 0, y1 = RWY_LEN;
  if (s.longHaul) {  // just the country round one airport
    const Airport &a = s.airports[s.landSide];
    x0 = x1 = a.x; y0 = a.y; y1 = a.y + RWY_LEN;
  } else for (int ap = 0; ap < airportCount(s); ap++) {
    x0 = fminf(x0, s.airports[ap].x); x1 = fmaxf(x1, s.airports[ap].x);
    y0 = fminf(y0, s.airports[ap].y); y1 = fmaxf(y1, s.airports[ap].y + RWY_LEN);
  }
  const float homeX = s.longHaul ? x0 : 0, homeY = s.longHaul ? y0 : 0;
  // is (x, y) and everything within r of it dry land?
  auto inland = [&](float x, float y, float r) {
    return !s.longHaul || (s.landSide ? y - r > s.airports[1].y - COAST + 900 : y + r < COAST - 900);
  };
  const Landscape &land = LOCATIONS[s.location];
  s.npeaks = 0;
  s.placeX = homeX;
  s.placeY = homeY;
  if (const Place *place = placeOf(s)) {  // a real place: everything is laid out by hand, nothing rolled
    for (int k = 0; k < place->npeaks; k++) {
      const PlacePeak &p = place->peaks[k];
      if (inland(homeX + p.x, homeY + p.y, p.r)) s.peaks[s.npeaks++] = {homeX + p.x, homeY + p.y, (float)p.h, (float)p.r};
    }
    s.nlakes = 0;
    for (int k = 0; k < place->nlakes; k++) {
      const PlaceLake &lake = place->lakes[k];
      if (inland(homeX + lake.x, homeY + lake.y, lake.r)) s.lakes[s.nlakes++] = {homeX + lake.x, homeY + lake.y, (float)lake.r};
    }
    s.bayX = s.longHaul ? (x0 + x1) / 2 : (float)place->bayX;
    s.bayY = s.longHaul ? (s.landSide ? y1 + 8500 : y0 - 8500) : (float)place->bayY;
    s.lakes[s.nlakes++] = {s.bayX, s.bayY, BAY_R};
    s.nstrips = 0;
    for (int tries = 0; tries < 60 && s.nstrips < 3; tries++) {
      float gx = x0 - 4000 + frand(s.rng) * (x1 - x0 + 8000), gy = y0 - 2000 + frand(s.rng) * (y1 - y0 + 4000);
      bool ok = inland(gx, gy, 700) && terrainHeight(s, gx, gy) <= 0 && terrainHeight(s, gx, gy + 600) <= 0 &&
                !placeWater(s, gx, gy, 300) && !placeWater(s, gx, gy + 600, 300) && !placeDistrict(s, gx, gy + 300);
      for (int ap = 0; ap < airportCount(s) && ok; ap++)
        if (fabsf(gx - s.airports[ap].x) < 2500 && gy > s.airports[ap].y - 2500 && gy < s.airports[ap].y + RWY_LEN + 2500) ok = false;
      for (int k = 0; k < s.nlakes && ok; k++)
        if (hypotf(gx - s.lakes[k].x, gy + 300 - s.lakes[k].y) < s.lakes[k].r + 500) ok = false;
      if (ok) s.strips[s.nstrips++] = {gx, gy};
    }
    for (int k = 0; k < 14; k++) {
      s.riverX[k] = homeX + (place->river ? place->river[k][0] : 0);
      s.riverY[k] = homeY + (place->river ? place->river[k][1] : 0);
    }
    return;
  }
  auto peak = [&](float x, float y) {
    if (land.peakHeight == 0 || s.npeaks >= 24 || !inland(x, y, 4000 * land.peakRadius)) return;
    Sim::Peak &p = s.peaks[s.npeaks++];
    p.x = x + (frand(s.rng) - 0.5f) * 1600;
    p.y = y + (frand(s.rng) - 0.5f) * 1600;
    p.h = (500 + frand(s.rng) * 900) * land.peakHeight;
    p.r = (2000 + frand(s.rng) * 1200) * land.peakRadius;
  };
  for (float y = y0 - 6000; y <= y1 + 6000; y += 2800) { peak(x0 - land.peakDistance, y); peak(x1 + land.peakDistance, y); }
  for (float x = x0 - 6000; x <= x1 + 6000; x += 3200) peak(x, y1 + land.peakDistance);
  // lakes away from the airports
  s.nlakes = 0;
  const int lakeCount = s.location == LOC_CITY ? 0 : s.location == LOC_DESERT ? 1 : 6;
  auto clearOfAirports = [&](float x, float y, float buffer) {
    for (int ap = 0; ap < airportCount(s); ap++)
      if (hypotf(x - s.airports[ap].x, y - s.airports[ap].y - RWY_LEN / 2) < buffer) return false;
    return true;
  };
  if (s.location == LOC_LAKES || s.location == LOC_COAST) {
    const bool coast = s.location == LOC_COAST;
    const Sim::Lake nearHome[] = {
        {coast ? -3650.0f : -2950.0f, 1900, coast ? 2350.0f : 1650.0f},
        {coast ? -4050.0f : 3650.0f, coast ? -850.0f : 5500.0f, coast ? 2600.0f : 1800.0f},
    };
    for (const Sim::Lake &lake : nearHome) {
      const Sim::Lake placed = {homeX + lake.x, homeY + lake.y, lake.r};
      if (clearOfAirports(placed.x, placed.y, placed.r + 1000) && inland(placed.x, placed.y, placed.r)) s.lakes[s.nlakes++] = placed;
    }
  }
  for (int tries = 0; tries < (s.location == LOC_CLASSIC ? 40 : 80) && s.nlakes < lakeCount; tries++) {
    float lx = x0 - 3000 + frand(s.rng) * (x1 - x0 + 6000), ly = y0 - 3000 + frand(s.rng) * (y1 - y0 + 6000);
    if (s.location == LOC_COAST) {
      lx = x0 - 2100 - frand(s.rng) * 3500;
      ly = y0 - 1800 + frand(s.rng) * (y1 - y0 + 3600);
    }
    float buffer = s.location == LOC_CLASSIC ? 2600 : fmaxf(2600, land.lakeMin + land.lakeRange + 1100);
    if (!clearOfAirports(lx, ly, buffer)) continue;
    const float radius = land.lakeMin + frand(s.rng) * land.lakeRange;
    if (inland(lx, ly, radius)) s.lakes[s.nlakes++] = {lx, ly, radius};
  }
  // the bay for the aircraft carrier, well south of home
  s.bayX = (x0 + x1) / 2;
  s.bayY = s.longHaul && s.landSide ? y1 + 8500 : y0 - 8500;
  s.lakes[s.nlakes++] = {s.bayX, s.bayY, BAY_R};
  // grass airstrips out in the countryside
  s.nstrips = 0;
  for (int tries = 0; tries < 60 && s.nstrips < 3; tries++) {
    float gx = x0 - 4000 + frand(s.rng) * (x1 - x0 + 8000), gy = y0 - 2000 + frand(s.rng) * (y1 - y0 + 4000);
    bool ok = inland(gx, gy, 700) && terrainHeight(s, gx, gy) <= 0 && terrainHeight(s, gx, gy + 600) <= 0;
    for (int ap = 0; ap < airportCount(s) && ok; ap++)
      if (fabsf(gx - s.airports[ap].x) < 2500 && gy > s.airports[ap].y - 2500 && gy < s.airports[ap].y + RWY_LEN + 2500) ok = false;
    for (int k = 0; k < s.nlakes && ok; k++)
      if (hypotf(gx - s.lakes[k].x, gy + 300 - s.lakes[k].y) < s.lakes[k].r + 500) ok = false;
    if (ok) s.strips[s.nstrips++] = {gx, gy};
  }
  // a river winding west to east between the airports
  float ry = (y0 + y1) / 2 + (frand(s.rng) - 0.5f) * 2000;
  if (s.longHaul) ry = s.landSide ? y1 + 3600 : y0 - 3600;
  for (int k = 0; k < 14; k++) {
    s.riverX[k] = x0 - 8000 + (x1 - x0 + 16000) * k / 13;
    s.riverY[k] = ry + sinf(k * 0.9f + frand(s.rng)) * 900;
  }
}

// ---- AI traffic
static void aiInit(Sim &s) {
  s.nai = 0;
  for (int ap = 0; ap < MAX_AIRPORTS; ap++)
    for (int g = 0; g < 4; g++) s.gateOcc[ap][g] = -1;
  // two airliners per airport: one gate stays free for you, one for arriving traffic
  for (int ap = 0; ap < airportCount(s); ap++)
    for (int g = 0, placed = 0; g < 4; g++) {
      if (g == FREE_GATE(ap)) { s.gateOcc[ap][g] = -2; continue; }
      if (placed++ == 2) continue;
      Sim::Ai &a = s.ai[s.nai];
      memset(&a, 0, sizeof a);
      a.ap = ap;
      a.gate = g;
      a.type = s.rng % AI_TYPES;
      frand(s.rng);
      a.x = s.airports[ap].x + AIRPORT_LAYOUTS[ap].parkX();
      a.y = s.airports[ap].y + AIRPORT_LAYOUTS[ap].gateY(g);
      a.yaw = (float)M_PI / 2;
      a.timer = 4 + frand(s.rng) * 50;  // staggered departures
      a.state = AI_PARKED;
      s.gateOcc[ap][g] = s.nai++;
    }
  // half the traffic is already in the air somewhere between the airports
  for (int i = 1; i < s.nai; i += 2) {
    Sim::Ai &a = s.ai[i];
    int n = airportCount(s), d = (a.ap + 1 + s.rng % (n - 1)) % n;
    frand(s.rng);
    int g = -1;
    for (int k = 0; k < 4 && g < 0; k++) if (s.gateOcc[d][k] == -1) g = k;
    if (g < 0) continue;
    s.gateOcc[d][g] = i;
    s.gateOcc[a.ap][a.gate] = -1;
    a.dap = d;
    a.dgate = g;
    float sx = s.airports[a.ap].x, sy = s.airports[a.ap].y + RWY_LEN;
    float fx = s.airports[d].x, fy = s.airports[d].y - 6000, t = 0.2f + frand(s.rng) * 0.6f;
    a.x = sx + (fx - sx) * t;
    a.y = sy + (fy - sy) * t;
    a.alt = a.h = 150 + frand(s.rng) * 250;
    a.yaw = atan2f(fx - a.x, fy - a.y);
    a.v = PLANES[a.type].cruise * 0.92f;
    a.state = AI_CRUISE;
  }
}

// Drive an AI aircraft towards (tx, ty) on the ground; returns the distance left.
static float aiSteer(Sim::Ai &a, float tx, float ty, float vmax, float dt) {
  float dx = tx - a.x, dy = ty - a.y, err = wrapPi(atan2f(dx, dy) - a.yaw);
  float vt = fabsf(err) > 0.6f ? 4 : vmax;
  a.v += fmaxf(-4 * dt, fminf(2 * dt, vt - a.v));
  float rate = fmaxf(a.v, 2) / 15;
  a.yaw = wrapPi(a.yaw + fmaxf(-rate, fminf(rate, err * 2)) * dt);
  return hypotf(dx, dy);
}

static void aiStep(Sim &s, float dt) {
  const float G = 9.81f;
  for (int i = 0; i < s.nai; i++) {
    Sim::Ai &a = s.ai[i];
    const Plane &pl = PLANES[a.type];
    float ox = s.airports[a.ap].x, oy = s.airports[a.ap].y;
    float dx = s.airports[a.dap].x, dy = s.airports[a.dap].y;
    const AirportLayout &field = AIRPORT_LAYOUTS[a.ap], &destination = AIRPORT_LAYOUTS[a.dap];
    bool fly = false;
    switch (a.state) {
      case AI_PARKED:
        a.v = 0;
        if ((a.timer -= dt) > 0) break;
        {  // pick a free gate at another airport
          int n = airportCount(s), start = s.rng % n;
          frand(s.rng);
          bool found = false;
          for (int k = 0; k < n && !found; k++) {
            int d = (start + k) % n;
            if (d == a.ap) continue;
            for (int g = 0; g < 4 && !found; g++)
              if (s.gateOcc[d][g] == -1) { a.dap = d; a.dgate = g; s.gateOcc[d][g] = i; found = true; }
          }
          if (!found) { a.timer = 20; break; }
          a.state = AI_PUSH;
        }
        break;
      case AI_PUSH:  // pushed straight back onto the apron lane
        a.v = -3;
        if (a.x <= ox + field.pushLane()) {
          a.x = ox + field.pushLane();
          a.v = 0;
          s.gateOcc[a.ap][a.gate] = -1;
          a.wx[0] = ox + field.pushLane(); a.wy[0] = oy + field.takeoffNorth;
          a.wx[1] = ox;                    a.wy[1] = oy + field.takeoffNorth;
          a.nw = 2; a.wi = 0;
          a.state = AI_PIVOT;
        }
        break;
      case AI_PIVOT:
      case AI_LINEUP: {  // turn on the spot: towards the first taxi point / onto the runway heading north
        float want = a.state == AI_PIVOT ? atan2f(a.wx[0] - a.x, a.wy[0] - a.y) : 0;
        float err = wrapPi(want - a.yaw), st = 0.6f * dt;
        a.v = 0;
        if (fabsf(err) <= st) {
          a.yaw = want;
          if (a.state == AI_LINEUP && s.atcT <= 0 && hypotf(a.x - s.x, a.y - s.y) < 6000)
            if (!s.talkText[0] && !s.talkCount) atcSay(s, "TOWER: AIR %d RWY 36 CLEARED TAKEOFF", aiCallsign(i));
          a.state = a.state == AI_PIVOT ? AI_TAXI_OUT : AI_TAKEOFF;
        }
        else a.yaw = wrapPi(a.yaw + (err > 0 ? st : -st));
        break;
      }
      case AI_TAXI_OUT:
        // hold short of the runway while it's in use
        if (a.wi == a.nw - 1 && fabsf(a.x - ox) <= RWY_HW + 25 && runwayBusy(s, a.ap, i)) {
          if (a.v > 0 && s.mode == FREEPLAY && hypotf(a.x - s.x, a.y - s.y) < 6000)
            if (!s.talkText[0] && !s.talkCount) atcSay(s, "TOWER: AIR %d HOLD SHORT", aiCallsign(i));
          a.v = 0;
          break;
        }
        if (aiSteer(a, a.wx[a.wi], a.wy[a.wi], 10, dt) < (a.wi + 1 < a.nw ? 8 : 3) && ++a.wi >= a.nw) {
          a.v = 0;
          a.x = ox;
          a.state = AI_LINEUP;
        }
        break;
      case AI_TAKEOFF:
        a.v += 3 * dt;
        if (a.v >= pl.rotate) {
          a.pitch = fminf(8 * DEG, a.pitch + 3 * DEG * dt);
          a.h += a.v * sinf(a.pitch) * dt;
        }
        if (a.h > 60) { a.state = AI_CRUISE; a.alt = 150 + frand(s.rng) * 250; }
        fly = a.h > 0;
        break;
      case AI_CRUISE: {  // to a fix 6 km south of the destination runway, then down the 3 deg glide path
        float fx = dx, fy = dy - 6000, dist = hypotf(fx - a.x, fy - a.y);
        // long haul traffic: once out of sight on the way out, it reappears inbound at the other end
        if (s.longHaul && dist > 20000 && hypotf(a.x - s.airports[a.ap].x, a.y - s.airports[a.ap].y) > 9000 &&
            hypotf(a.x - s.x, a.y - s.y) > 5000 && hypotf(fx - s.x, fy - 8000 - s.y) > 5000) {
          a.x = fx + (i & 1 ? 1500 : -1500);
          a.y = fy - 8000;
          a.yaw = 0;
          break;
        }
        float err = wrapPi(atan2f(fx - a.x, fy - a.y) - a.yaw);
        float rate = fmaxf(-0.12f, fminf(0.12f, err));
        a.yaw = wrapPi(a.yaw + rate * dt);
        a.bank += (atanf(a.v * rate / G) - a.bank) * fminf(1, 2 * dt);
        a.v += fmaxf(-2 * dt, fminf(2 * dt, pl.cruise * 0.92f - a.v));
        float want = 315 + (a.alt - 315) * fminf(1, fmaxf(0, (dist - 1500) / 7500));
        float vs = fmaxf(-6, fminf(6, (want - a.h) * 0.2f));
        a.h += vs * dt;
        a.pitch = atan2f(vs, a.v);
        if (dist < 400) {
          a.state = AI_FINAL;
          if (!s.talkText[0] && !s.talkCount && s.atcT <= 0 && hypotf(a.x - s.x, a.y - s.y) < 6000) atcSay(s, "TOWER: AIR %d CLEARED TO LAND", aiCallsign(i));
        }
        fly = true;
        break;
      }
      case AI_FINAL: {
        float err = wrapPi(atan2f(dx - a.x, 600) - a.yaw);
        float rate = fmaxf(-0.1f, fminf(0.1f, err));
        a.yaw = wrapPi(a.yaw + rate * dt);
        a.bank += (atanf(a.v * rate / G) - a.bank) * fminf(1, 2 * dt);
        a.v += fmaxf(-1.5f * dt, fminf(1.5f * dt, pl.approach - a.v));
        float target = fmaxf(0, (dy + 300 - a.y) * 0.0524f);
        // runway blocked close in (the player sitting on it, say): go around and come back
        if (dy + 300 - a.y < 900 && a.h > 15 && runwayBusy(s, a.dap, i)) {
          a.state = AI_CRUISE;
          a.alt = 250;
          if (!s.talkText[0] && !s.talkCount && hypotf(a.x - s.x, a.y - s.y) < 6000) atcSay(s, "TOWER: AIR %d GO AROUND", aiCallsign(i));
          break;
        }
        a.h += fmaxf(-6, fminf(6, (target - a.h) * 0.5f)) * dt;
        a.pitch = -3 * DEG;
        if (a.h <= 0.05f || a.y >= dy + 300) { a.h = 0; a.pitch = a.bank = 0; a.state = AI_ROLLOUT; }
        fly = a.h > 0;
        break;
      }
      case AI_ROLLOUT:
        a.v -= 3 * dt;
        a.yaw = wrapPi(a.yaw * (1 - dt));
        a.x += (dx - a.x) * fminf(1, dt);
        if (a.v <= 10) {  // leave at the next link, along the taxiway to the gate
          a.v = 10;
          int k = 3;
          for (int c = 0; c < 4; c++) if (destination.link(c) > a.y - dy + 20) { k = c; break; }
          float gy = dy + destination.gateY(a.dgate), linkY = dy + destination.link(k);
          a.wx[0] = dx;                       a.wy[0] = linkY;
          a.wx[1] = dx + destination.taxi;    a.wy[1] = linkY;
          a.wx[2] = dx + destination.taxi;    a.wy[2] = gy;
          a.wx[3] = dx + destination.parkX(); a.wy[3] = gy;
          a.nw = 4; a.wi = 0;
          a.state = AI_TAXI_IN;
        }
        break;
      case AI_TAXI_IN: {
        bool last = a.wi == a.nw - 1;
        float d = aiSteer(a, a.wx[a.wi], a.wy[a.wi], last ? fminf(10, 0.4f * hypotf(a.wx[a.wi] - a.x, a.wy[a.wi] - a.y) + 0.5f) : 10, dt);
        if (!last && d < 8) a.wi++;
        else if (last && d < 0.8f) {
          a.x = a.wx[a.wi]; a.y = a.wy[a.wi];
          a.yaw = (float)M_PI / 2;
          a.v = 0;
          a.ap = a.dap;
          a.gate = a.dgate;
          a.timer = 20 + frand(s.rng) * 60;
          a.state = AI_PARKED;
        }
        break;
      }
    }
    // move along the heading (and up/down when flying)
    float cp = cosf(a.pitch);
    a.x += a.v * (fly ? cp : 1) * sinf(a.yaw) * dt;
    a.y += a.v * (fly ? cp : 1) * cosf(a.yaw) * dt;
  }
}

// ---- roads: from terminal to terminal, routed round every airport (runway, apron and approaches)
struct Rect { float x0, y0, x1, y1; };
static inline Rect airportFootprint(const Sim &s, int ap) {
  float ox = s.airports[ap].x, oy = s.airports[ap].y;
  return {ox - RWY_HW - 250 + (ap == 0 ? RWY2_X : 0), oy - 1200, ox + AIRPORT_LAYOUTS[ap].eastEdge() + 60, oy + RWY_LEN + 1200};
}
static bool segHitsRect(float ax, float ay, float bx, float by, const Rect &r) {  // Liang-Barsky
  float t0 = 0, t1 = 1, dx = bx - ax, dy = by - ay;
  float p[4] = {-dx, dx, -dy, dy}, q[4] = {ax - r.x0, r.x1 - ax, ay - r.y0, r.y1 - ay};
  for (int i = 0; i < 4; i++) {
    if (p[i] == 0) { if (q[i] < 0) return false; continue; }
    float t = q[i] / p[i];
    if (p[i] < 0) { if (t > t1) return false; if (t > t0) t0 = t; }
    else { if (t < t0) return false; if (t < t1) t1 = t; }
  }
  return true;
}
static bool makeRoad(const Sim &s, Sim::Road &rd, int a, int b) {
  float ax = s.airports[a].x + AIRPORT_LAYOUTS[a].eastEdge() + 90, ay = s.airports[a].y + 750;
  float bx = s.airports[b].x + AIRPORT_LAYOUTS[b].eastEdge() + 90, by = s.airports[b].y + 750;
  rd.n = 0;
  auto add = [&](float x, float y) { rd.x[rd.n] = x; rd.y[rd.n] = y; rd.n++; };
  add(ax, ay); add(ax + 500, ay); add(bx + 500, by); add(bx, by);  // leave and arrive on the terminal side
  for (int iter = 0; iter < 8 && rd.n < 10; iter++) {
    bool fixed = false;
    for (int i = 0; i + 1 < rd.n && !fixed; i++)
      for (int ap = 0; ap < airportCount(s) && !fixed; ap++) {
        Rect F = airportFootprint(s, ap);
        if (!segHitsRect(rd.x[i], rd.y[i], rd.x[i + 1], rd.y[i + 1], F)) continue;
        // go round a corner of the footprint: the one that adds the least distance and clears it
        const float C[4][2] = {{F.x1 + 300, F.y0 - 300}, {F.x1 + 300, F.y1 + 300}, {F.x0 - 300, F.y0 - 300}, {F.x0 - 300, F.y1 + 300}};
        int best = -1;
        float bestL = 1e18f;
        for (int c = 0; c < 4; c++) {
          bool clear = !segHitsRect(rd.x[i], rd.y[i], C[c][0], C[c][1], F) && !segHitsRect(C[c][0], C[c][1], rd.x[i + 1], rd.y[i + 1], F);
          float L = hypotf(C[c][0] - rd.x[i], C[c][1] - rd.y[i]) + hypotf(rd.x[i + 1] - C[c][0], rd.y[i + 1] - C[c][1]) + (clear ? 0 : 1e9f);
          if (L < bestL) { bestL = L; best = c; }
        }
        for (int k = rd.n; k > i + 1; k--) { rd.x[k] = rd.x[k - 1]; rd.y[k] = rd.y[k - 1]; }
        rd.x[i + 1] = C[best][0];
        rd.y[i + 1] = C[best][1];
        rd.n++;
        fixed = true;
      }
    if (!fixed) break;
  }
  // The bounded detour search can run out of corners. Only keep fully clear roads.
  for (int i = 0; i + 1 < rd.n; i++)
    for (int ap = 0; ap < airportCount(s); ap++)
      if (segHitsRect(rd.x[i], rd.y[i], rd.x[i + 1], rd.y[i + 1], airportFootprint(s, ap))) return false;
  rd.cum[0] = 0;
  for (int i = 1; i < rd.n; i++) rd.cum[i] = rd.cum[i - 1] + hypotf(rd.x[i] - rd.x[i - 1], rd.y[i] - rd.y[i - 1]);
  return true;
}
// point and direction at distance d along a road
static void roadAt(const Sim::Road &rd, float d, float &x, float &y, float &ux, float &uy) {
  int i = 0;
  while (i < rd.n - 2 && rd.cum[i + 1] < d) i++;
  float L = fmaxf(1e-3f, rd.cum[i + 1] - rd.cum[i]), t = fmaxf(0, fminf(1, (d - rd.cum[i]) / L));
  ux = (rd.x[i + 1] - rd.x[i]) / L;
  uy = (rd.y[i + 1] - rd.y[i]) / L;
  x = rd.x[i] + (rd.x[i + 1] - rd.x[i]) * t;
  y = rd.y[i] + (rd.y[i + 1] - rd.y[i]) * t;
}

// New trip to a new destination. fromGate: start parked at the home gate (pushback first);
// otherwise lined up on the runway (quick restart after a crash).
static void simReset(Sim &s, bool fromGate = true) {
  int best = s.best;
  uint8_t cam = s.cam, plane = s.plane, mission = s.mission, lvl = s.lvl;
  bool skipPushback = s.skipPushback, emergOn = s.emergOn, clockStop = s.clockStop;
  uint8_t wxChoice = s.wxChoice, season = s.season, livery = s.livery;
  bool jobsOn = s.jobsOn, units = s.units;
  int cT = s.cntTakeoff, cL = s.cntLanding, cC = s.cntCrash, cD = s.cntDeliv;
  float cA = s.cntAir;
  uint32_t day = s.day;
  float tod = s.tod ? s.tod : 0.3f;  // first flight starts in the morning
  FlightMode mode = s.mode;
  const bool longHaul = s.longHaul;
  Location location = longHaul ? s.homeLand : s.location;
  uint8_t approach = s.approach, customFrom = s.customFrom, customTo = s.customTo;
  bool approachCoach = s.approachCoach, navReadout = s.navReadout;
  uint8_t mapMode = s.mapMode;
  uint8_t tyreWear = s.tyreWear, brakeWear = s.brakeWear;
  bool manualPower = s.manualPower;
  bool apEnabled = s.apEnabled;
  float camOrbit = s.camOrbit;
  uint32_t rng = s.rng ? s.rng : 12345;
  if (mode == MISSION && isPlace(location)) location = LOC_CLASSIC;  // the challenges are built for the classic map
  memset(&s, 0, sizeof s);
  s.best = best;
  s.cam = cam;
  s.camOrbit = camOrbit;
  s.camLocked = true;
  s.plane = plane;
  s.mode = mode;
  s.location = location;
  s.approach = approach % APPROACH_COUNT;
  s.customFrom = customFrom % 4;
  s.customTo = customTo % 4;
  if (s.customFrom == s.customTo) s.customTo = (s.customFrom + 1) % 4;
  s.approachCoach = approachCoach;
  s.navReadout = navReadout;
  s.mapMode = mapMode;
  s.tyreWear = tyreWear;
  s.brakeWear = brakeWear;
  s.manualPower = manualPower;
  s.apEnabled = apEnabled;
  s.thrustNotch = 4;
  s.brakeNotch = 2;
  s.mission = mission;
  s.lvl = lvl;
  s.skipPushback = skipPushback;
  s.emergOn = emergOn;
  s.clockStop = clockStop;
  s.wxChoice = wxChoice;
  s.season = season;
  s.livery = livery;
  s.jobsOn = jobsOn;
  s.units = units;
  s.cntTakeoff = cT; s.cntLanding = cL; s.cntCrash = cC; s.cntAir = cA; s.cntDeliv = cD;
  s.day = day;
  s.tod = tod;
  s.rng = rng;
  s.seed = rng;
  s.longHaul = longHaul && mode == ROUTE;

  // destination ~10 km away
  s.airports[1] = {(frand(s.rng) - 0.5f) * 6000, 9000 + frand(s.rng) * 3000};
  if (fullMap(s)) {  // a bigger map: fields further apart, a far one up north, and the island (placed below)
    s.airports[1] = {(frand(s.rng) - 0.5f) * 9000, 13000 + frand(s.rng) * 4000};
    s.airports[2] = {-8000 - frand(s.rng) * 4000, 3000 + frand(s.rng) * 7000};
    s.airports[3] = {8000 + frand(s.rng) * 4000, 3000 + frand(s.rng) * 7000};
    s.airports[5] = {(frand(s.rng) < 0.5f ? -1 : 1) * (11000 + frand(s.rng) * 3000), 19000 + frand(s.rng) * 4000};
    s.airports[ISLAND_AP] = {0, 0};  // set once the bay exists
    s.gate = NG;
  } else if (s.mode == MISSION) {
    // Put the two extra fields on opposite sides of the map so their approaches stay clear.
    s.airports[2] = {-5500 - frand(s.rng) * 3000, 2400 + frand(s.rng) * 4600};
    s.airports[3] = {5500 + frand(s.rng) * 3000, 2400 + frand(s.rng) * 4600};
    s.gate = NG;
  } else if (s.longHaul) {
    s.homeLand = location;
    s.awayLand = (Location)((location + 1 + rng / 13 % (LOC_COUNT - 1)) % LOC_COUNT);
    s.haulCruise = haulLevel(plane);
    s.airports[1] = {(frand(s.rng) - 0.5f) * 5000, haulDistance(plane)};
    s.gate = NG;
  } else {
    makeRoute(s, 0, RWY_LEN, s.airports[1].x, s.airports[1].y, 1);
  }
  if (const Place *place = placeAt(location); place && !s.longHaul) {  // a real place: its own airports
    for (int ap = 1; ap < MAX_AIRPORTS; ap++) s.airports[ap] = {(float)place->apX[ap], (float)place->apY[ap]};
    if (!fullMap(s)) makeRoute(s, 0, RWY_LEN, s.airports[1].x, s.airports[1].y, 1);
  }
  if (s.longHaul) {  // scenery only; each country's weather is picked below, with the trip's weather
    s.homeWeather = s.awayWeather = s.weather;
    s.homeWind = s.awayWind = 0;
    haulWorld(s, 0);
  } else worldInit(s);
  if (fullMap(s)) s.airports[ISLAND_AP] = {s.bayX - 100, s.bayY - RWY_LEN / 2};  // the island field
  // Keep seeded traffic, weather and missions aligned with saves from before storm cells were removed.
  for (int i = 0; i < 6; i++) frand(s.rng);
  aiInit(s);
  // roads from the home airport's terminal to the others
  s.nroads = 0;
  for (int ap = 1; !s.longHaul && ap < airportCount(s) && ap <= 3; ap++)
    if (makeRoad(s, s.roads[s.nroads], 0, ap)) s.nroads++;
  s.jobTo = -1;
  if (s.mode == FREEPLAY && s.jobsOn) newJob(s, 0);
  s.landClr = -1;
  s.fuel = 1;
  s.cloudBase = 250 + frand(s.rng) * 120;
  s.cloudTop = s.cloudBase + 180;
  if (s.wxChoice) {  // picked in the flight setup
    s.weather = s.wxChoice - 1;
  } else if (s.mode == ROUTE || s.mode == FREEPLAY) {  // random weather for each trip
    static const uint8_t BAG[] = {WX_CLEAR, WX_CLEAR, WX_CLEAR, WX_CLOUDY, WX_CLOUDY, WX_OVERCAST, WX_RAIN,
                                  WX_STORM, WX_FOG, WX_SNOW, WX_WINDY};
    s.weather = BAG[s.rng % sizeof BAG];
    frand(s.rng);
  }
  if (s.weather == WX_SNOW) { s.cloudBase = 300; s.cloudTop = 480; }
  if (s.weather == WX_STORM) { s.cloudBase = 220; s.cloudTop = 520; }
  s.lead = -1;
  if (s.weather == WX_WINDY) s.wind = (frand(s.rng) < 0.5f ? -1 : 1) * (5 + frand(s.rng) * 4);
  if (s.longHaul) {
    if (wxLayer(s.weather)) { s.cloudBase = 500 + (s.seed % 300); s.cloudTop = s.cloudBase + 1100; }  // a deck to climb through
    haulWeather(s);  // the far country's weather and wind, and the chop on the way
    haulWorld(s, 0);  // rebuilt with the home weather set (scenery is seeded, so it doesn't change)
  }
  if (s.mode == MISSION) missionStart(s);
  else if (s.mode == LANDING) landingStart(s);
  else if (fromGate) startPushback(s, 0, 0);
  else { s.phase = P_TAKEOFF; s.y = 30; }

  refreshWeatherCells(s);

  // Fit the whole airfield network, including both runway ends and every grass strip.
  float x0 = fminf(RWY2_X, s.x), x1 = fmaxf(0, s.x);
  float y0 = fminf(0, s.y), y1 = fmaxf(RWY_LEN, s.y);
  auto includeRunway = [&](float x, float y, float length) {
    x0 = fminf(x0, x);
    x1 = fmaxf(x1, x);
    y0 = fminf(y0, y);
    y1 = fmaxf(y1, y + length);
  };
  for (int ap = 0; ap < airportCount(s); ++ap)
    includeRunway(s.airports[ap].x, s.airports[ap].y, RWY_LEN);
  for (int strip = 0; strip < s.nstrips; ++strip)
    includeRunway(s.strips[strip].x, s.strips[strip].y, STRIP_LEN);
  if ((s.mode == ROUTE && !s.longHaul) || (s.mode == MISSION &&
      (s.mission == M_GATE_RUSH || s.mission == M_MOVING || s.mission == M_RACE || s.mission == M_RIVER_RUN)))
    for (const auto &gate : s.g) includeRunway(gate.x, gate.y, 0);
  if (missionIs(s, M_HELIPADS))
    for (const auto &pad : CIRCUIT_PADS) includeRunway(pad.x, pad.y, 0);
  if (missionIs(s, M_THERMAL)) includeRunway(THERMAL_X, THERMAL_Y, 0);
  if (missionIs(s, M_THERMAL_XC))
    for (const auto &station : CROSS_COUNTRY) includeRunway(station.x, station.y, 0);
  if (missionIs(s, M_PHOTO_SURVEY))
    for (const auto &landmark : SURVEY) includeRunway(landmark.x, landmark.y, 0);
  if (missionIs(s, M_AIRSHOW)) includeRunway(SHOW_X, SHOW_Y, 0);
  if (isExtraMission(s)) {
    includeRunway(-3200, -7200, 0);
    includeRunway(3200, 4800, 0);
  }
  float span = fmaxf(x1 - x0, y1 - y0) * 1.12f;
  s.mapK = 1 / span;
  s.mapX0 = (x0 + x1 - span) * 0.5f;
  s.mapY0 = (y0 + y1 - span) * 0.5f;
}

static void recordIncident(Sim &s, const char *cause) {
  if (s.incident) return;
  s.incident = cause;
  s.incidentSpeed = s.v;
  s.incidentBank = s.bank;
  s.incidentHeight = s.h;
}

static void endFlight(Sim &s, Phase p) {
  if (p == P_CRASHED) {
    recordIncident(s, s.flashT > 0 && !s.flashGood && s.flash ? s.flash :
                   s.res2[0] && s.mode == MISSION ? s.res2 : "IMPACT");
    s.cntCrash++;
  }
  s.phase = p;
  s.timer = p == P_PARKED ? 6 : 4;
  if (s.mode != ROUTE) return;
  s.score = s.score0 + (int)fmaxf(0, s.gatesHit * 100 + s.bonus - s.handlingPenalty);
  if (s.score > s.best) s.best = s.score;
}

static void flashMsg(Sim &s, const char *m, bool good) {
  s.flash = m;
  s.flashGood = good;
  s.flashT = 1.0f;
  s.sound |= 1u << (good ? SND_GOOD : SND_WARN);
  if (!good && (!strcmp(m, "OUT OF FUEL") || !strcmp(m, "ENGINE FAILURE") || !strcmp(m, "BIRD STRIKE!")))
    recordIncident(s, m);
}

static void nextGate(Sim &s, bool good) {
  if (good) s.gatesHit++;
  s.gateT[s.gate] = s.mtime;
  if (s.mode == MISSION && s.mission == M_GATE_RUSH && ghostPlayN > 0 && good)  // split against your ghost
    atcSay(s, "GHOST %+.1fS", s.mtime - ghostGateT[s.gate]);
  s.gate++;
  flashMsg(s, good ? "+100" : "MISSED", good);
}

enum DeckAP : uint8_t { DECK_HDG = 1, DECK_ALT = 2, DECK_APP = 4 };

static void deckThreshold(const Sim &s, float &x, float &y, int &dir) {
  uint8_t runway = s.deckRunway - 1;
  dir = runway & 1 ? -1 : 1;
  const auto &a = s.airports[runway / 2];
  x = a.x;
  y = a.y + (dir < 0 ? RWY_LEN : 0);
}

static void deckWaypoint(const Sim &s, int leg, float &x, float &y) {
  int dir;
  deckThreshold(s, x, y, dir);
  if (!s.deckGoAround) return;
  const float forward[] = {2400, 2400, -4200, -4200, 0};
  x += (leg == 1 || leg == 2 ? (s.deckRightPattern ? 2200 : -2200) : 0);
  y += dir * forward[leg];
}

static inline bool deckPowered(const Sim &s) { return s.plane != HELICOPTER && s.plane != GLIDER; }

static bool startDeckGoAround(Sim &s) {
  if (s.phase != P_AIR || !deckPowered(s) || s.mode == MISSION) return false;
  if (!s.deckRunway) {
    int airport = s.ap;
    if (s.landClr >= 0) airport = s.landClr;
    else if (s.mode == LANDING || s.mode == ROUTE) airport = destAirport(s);
    s.deckRunway = 1 + airport * 2 + (cosf(s.yaw) < 0);
  }
  float x, y;
  int dir;
  deckThreshold(s, x, y, dir);
  s.deckRightPattern = s.x >= x;
  s.deckGoAround = true;
  s.deckLeg = 0;
  s.deckClimbAltitude = fmaxf(260, s.h + 80);
  s.deckAP = 0;
  s.apOn = false;
  s.apStill = 0;
  s.landClr = -1;
  s.thrustNotch = 4;
  atcSay(s, "TOWER: GO AROUND, CLIMB");
  return true;
}

static void applyDeckControl(Sim &s, float &roll, float &pitch) {
  if (s.phase != P_AIR || s.plane == GLIDER) {
    s.deckAP = 0;
    s.deckGoAround = false;
    return;
  }
  if (s.plane == HELICOPTER) s.deckGoAround = false;
  if (s.deckGoAround) {
    float x, y;
    deckWaypoint(s, s.deckLeg, x, y);
    if (hypotf(s.x - x, s.y - y) < 470 && (s.deckLeg != 0 || s.h > 150)) {
      if (++s.deckLeg >= 4) s.deckGoAround = false;
    }
  }
  if (fabsf(roll) > 12 || fabsf(pitch) > 12) {
    if (s.deckAP) flashMsg(s, "AUTOPILOT OFF", false);
    s.deckAP = 0;
  }
  if (!s.deckAP || s.plane == HELICOPTER) return;  // the helicopter holds its modes in its own flight model
  float heading = s.apHdg, pitchTarget = atan2f(s.apAlt - s.h, 600);
  if (s.deckAP & DECK_APP) {
    float x, y;
    int dir;
    deckThreshold(s, x, y, dir);
    float remaining = (y - s.y) * dir;
    if (s.h < 55 || remaining < 250) { s.deckAP = 0; flashMsg(s, "FLY MANUAL FINAL", true); return; }
    heading = wrapPi((dir == 1 ? 0 : (float)M_PI) + atan2f((x - s.x) * dir, 900));
    pitchTarget = -3 * DEG + atan2f((remaining + 300) * 0.0524f - s.h, 650);
    pitchTarget = fmaxf(-0.17f, fminf(0.12f, pitchTarget));
  }
  if (s.deckAP & (DECK_HDG | DECK_APP)) {
    float bankTarget = fmaxf(-0.4f, fminf(0.4f, wrapPi(heading - s.yaw) * 1.5f));
    float correction = (bankTarget - s.bank) * RAD * 0.6f;
    roll = correction + copysignf(3, correction);
  }
  if (s.deckAP & (DECK_ALT | DECK_APP)) {
    float correction = (pitchTarget - s.pitch) * RAD * 2;
    pitch = correction + copysignf(3, correction);
  }
}

// Step the flight deck autopilot to its next mode: HDG, ALT, HDG+ALT and APP, or HDG+SPD and HOVER in the helicopter.
static void cycleDeckAutopilot(Sim &s) {
  if (s.phase != P_AIR || s.mode == MISSION || s.plane == GLIDER || displaysDead(s)) return;
  int modes = s.plane == HELICOPTER ? 3 : s.deckRunway && s.h >= 55 ? 5 : 4;
  s.deckAP = (s.deckAP + 1) % modes;
  s.apOn = false;
  s.apStill = 0;
  s.apHdg = s.yaw;
  s.apAlt = s.h;
  s.deckSpeed = s.v;
}

static float planeDrag(uint8_t id) {
  float scale = id < AI_TYPES ? 55.0f / PLANES[id].cruise : 1.0f;
  return 0.0025f * scale * scale;
}

// Integrate the takeoff model through rotation with a steady moderate pull.
static float takeoffEstimate(uint8_t id) {
  const float drag = planeDrag(id);
  float v = 0, pitch = 0, h = 0, distance = 0;
  constexpr float dt = 0.05f;
  while (h <= 0.3f && distance < RWY_LEN) {
    v += (6.5f - drag * v * v) * dt;
    if (v >= PLANES[id].rotate) pitch += 9.81f / v * dt;
    distance += v * cosf(pitch) * dt;
    h += v * sinf(pitch) * dt;
  }
  return distance;
}

static float glideEstimate(uint8_t id) {
  float speed = id == GLIDER ? PLANES[id].cruise : PLANES[id].approach;
  return 9.81f / (planeDrag(id) * (id == GLIDER ? 0.2f : 0.16f) * speed * speed);
}

static void updateWingControls(Sim &s, float dt) {
  bool supported = s.plane != HELICOPTER && s.mode != MISSION;
  bool approach = s.phase == P_AIR && s.h < 180 && s.vs < -0.25f && s.v < PLANES[s.plane].approach * 1.16f;
  const bool approach2 = s.phase == P_AIR && s.h < 180 && s.vs < -0.25f && s.v < PLANES[s.plane].approach * 1.16f + flaplessMargin(s);
  float flapTarget = !supported || s.plane == GLIDER ? 0 : s.phase == P_TAKEOFF ? 0.4f :
                     approach || approach2 || s.phase == P_ROLLOUT ? 1 : 0;
  if (s.emerg == FAIL_HYDRAULIC) flapTarget = 0;  // no pressure to move them
  if (s.emerg == FAIL_HYD_ALT) flapTarget = fminf(flapTarget, 0.5f);
  float spoilerTarget = supported && s.plane == GLIDER && s.phase == P_AIR ? s.airbrakes : supported && s.phase == P_ROLLOUT && !s.onWater && s.v > 10 && s.vs <= 0 ? 1 : 0;
  s.flaps += fmaxf(-dt, fminf(dt, flapTarget - s.flaps));
  s.spoilers += fmaxf(-dt * 2, fminf(dt * 2, spoilerTarget - s.spoilers));
}

static float wakeStrength(const Sim &s) {
  if (s.mode != FREEPLAY && s.mode != ROUTE) return 0;
  float result = 0;
  for (int i = 0; i < s.nai; ++i) {
    const auto &a = s.ai[i];
    if (a.type != WIDEBODY || (a.state != AI_TAKEOFF && a.state != AI_CRUISE && a.state != AI_FINAL)) continue;
    float dx = a.x - s.x, dy = a.y - s.y;
    if (fabsf(dx) > 1600 || fabsf(dy) > 1600) continue;
    float fx = sinf(a.yaw), fy = cosf(a.yaw);
    float behind = dx * fx + dy * fy;
    if (behind < 80 || behind > 1600) continue;
    float width = 50 + behind * 0.08f;
    float cross = fabsf(dx * fy - dy * fx);
    float vertical = fabsf((a.h - behind * 0.035f) - s.h);
    float envelope = (1 - cross / width) * (1 - vertical / 45);
    if (cross < width && vertical < 45)
      result = fmaxf(result, envelope * (1 - behind / 1800));
  }
  return result;
}

// inR/inP: board bank/pitch in degrees (right-wing-down, nose-up positive).
static bool manualPowerAvailable(const Sim &s) {
  return s.plane != HELICOPTER && s.plane != GLIDER && s.mode != MISSION;
}
static void simStepCore(Sim &s, float inR, float inP, float dt) {
  if (!s.replay) radioStep(s, dt);
  if (s.atcT > 0 && !s.talkText[0]) s.atcT -= dt;  // short notices wait for the conversation to finish
  if (s.phase != P_PARKED && s.phase != P_CRASHED && !s.replay) s.haulTime += dt;
  s.clockT += dt;
  if (!s.clockStop) s.tod += dt / (DAY_LEN * (s.longHaul ? 3 : 1));
  if (s.tod >= 1) s.tod -= 1;
  aiStep(s, dt);
  if (!s.replay) updateWingControls(s, dt);
  if (!s.replay && s.phase == P_AIR && (!s.trailCount || (s.trailClock += dt) >= 1)) {
    s.trailClock = 0;
    s.trail[s.trailHead] = {s.x, s.y, (uint16_t)fminf(65535, fmaxf(0, s.h))};
    s.trailHead = (s.trailHead + 1) % 96;
    if (s.trailCount < 96) ++s.trailCount;
  }
  if (s.mode == MISSION && s.mission == M_BB_REJECT && s.phase == P_TAKEOFF) {
    s.mtime += dt;
    if (s.rejectBraking) s.v = fmaxf(0, s.v - 4.5f * dt);
    else if (s.mtime < 2) s.v += 1.8f * dt;
    else s.v = fmaxf(0, s.v - 0.25f * dt);
    s.y += s.v * dt;
    if (s.y >= RWY_LEN) missionEnd(s, false, 0, "RUNWAY OVERRUN");
    else if (s.rejectBraking && s.v <= 0) {
      char result[40];
      int margin = (int)(RWY_LEN - s.y);
      snprintf(result, sizeof result, "%d M OF RUNWAY REMAINING", margin);
      missionEnd(s, true, margin >= 420 ? 3 : margin >= 220 ? 2 : 1, result);
    }
    return;
  }
  lessonStep(s, dt);
  missionTick(s, dt);
  if (s.phase != P_AIR) { s.lead = -1; if (s.phase != P_CRASHED) s.gear = 1; }
  if (s.replay) {  // the world goes on, your aircraft waits while the replay plays
    bool slow = s.replayT >= s.replayTouch - 0.8f && s.replayT < s.replayTouch + 1.2f;
    s.replayT += dt * (slow ? 0.35f : 1.0f);
    if (s.replayT >= s.replayLen) {
      s.replay = false;
      s.recN = 0;
      if (s.afterLanding) landingFinished(s);
      else radioVacated(s);
    }
    return;
  }
  if (s.phase == P_ROLLOUT) s.recRollout += dt;
  else s.recRollout = 0;
  if (missionIs(s, M_LANDING_GHOST) && s.phase == P_AIR) {
    if (landingAttemptCount < LANDING_GHOST_MAX &&
        landingAttemptTime >= landingAttemptCount * LANDING_GHOST_STEP) {
      landingAttempt[landingAttemptCount++] = ghostPack(s.x, s.y, s.h, s.yaw, s.pitch, s.bank);
    }
    landingAttemptTime += dt;
  }
  if (s.phase == P_AIR || (s.phase == P_ROLLOUT && s.recRollout < 5) || s.phase == P_TAKEOFF) {
    s.recAcc += dt;
    if (s.recAcc >= 0.1f) {
      s.recAcc -= 0.1f;
      s.rec[s.recHead] = {s.x, s.y, s.h, s.yaw, s.pitch, s.bank, s.gear, s.phase == P_ROLLOUT, (int8_t)fmaxf(-90, fminf(90, inR)), (int8_t)fmaxf(-90, fminf(90, inP)), (uint8_t)(s.flaps * 100), (uint8_t)(s.spoilers * 100)};
      s.recHead = (s.recHead + 1) % 200;
      if (s.recN < 200) s.recN++;
    }
  }
  if (s.flashT > 0) s.flashT -= dt;
  if (s.camT > 0) s.camT -= dt;
  if (s.phase == P_PARKED || s.phase == P_CRASHED) {
    s.v = 0;
    s.timer -= dt;
    if (s.timer <= 0 && s.phase == P_PARKED && missionIs(s, M_ISLAND_SHUTTLE) && !s.trainingStage) {
      s.trainingStage = 1;
      startIslandLeg(s);
      return;
    }
    if (s.timer <= 0 && s.phase == P_PARKED && missionIs(s, M_BUSH) && !s.done) {
      ++s.bushLeg;
      startBushLeg(s);
      return;
    }
    if (s.timer <= 0 && s.phase == P_PARKED && !missionIs(s, M_BUSH) && (s.onStrip || s.onWater || s.onCarrier)) {  // and off again from here
      if (s.onCarrier) {  // catapult
        float cx, cy, cyaw;
        carrierAt(s, cx, cy, cyaw);
        s.onCarrier = 0;
        placeAir(s, cx + sinf(cyaw) * 150, cy + cosf(cyaw) * 150, 40, cyaw, PLANES[s.plane].cruise);
        flashMsg(s, "CATAPULT LAUNCH", true);
      } else {
        if (s.onStrip) { s.x = s.strips[s.onStrip - 1].x; s.y = s.strips[s.onStrip - 1].y + 20; s.yaw = 0; }
        s.h = s.pitch = s.bank = 0;
        s.phase = P_TAKEOFF;
      }
      return;
    }
    if (s.timer <= 0) {
      if (s.phase == P_CRASHED) { s.gearWear = false; s.handlingPenalty = 0; s.incident = nullptr; }
      if (missionIs(s, M_WEEKLY) && s.phase == P_PARKED && s.tourLeg < 2) {
        ++s.tourLeg;
        startTourLeg(s);
      } else if (s.mode == MISSION) {
        s.toMenu = true;  // the app goes back to the mission list
        s.timer = 1e9f;
      } else if (s.mode == LANDING) {
        if (s.phase == P_PARKED) s.lvl++;  // next, harder approach; a crash repeats this one
        landingStart(s);
      } else if (s.mode == FREEPLAY) {
        clearLeg(s);
        s.emerg = 0;
        s.emergAt = 0;
        s.recN = 0;
        s.gate = NG;
        if (s.phase == P_CRASHED) { s.fuel = 1; s.noEngine = false; }
        if (s.phase == P_CRASHED) {
          airportOrigin(s, s.ap, s.x, s.y);
          s.y += 30;
          s.yaw = s.pitch = s.bank = s.h = s.vs = 0;
          s.phase = P_TAKEOFF;
          s.camLocked = true;
        } else {
          startPushback(s, s.ap, 0);
        }
      } else if (s.phase == P_CRASHED) {
        if (s.longHaul) s.rng = s.seed;  // try the same crossing again
        simReset(s, false);
      }
      else if (s.turnBack && !s.leg) {  // turned back: the same crossing again, in a sound aircraft
        s.rng = s.seed;
        simReset(s);
        s.emergAt = -1;  // the same seed would plan the same failure
      }
      else if (s.ap == 1) startReturn(s);  // at the destination: fly home (or again, after a turn-back)
      else simReset(s);                    // home again: trip done, next destination
    }
    return;
  }
  auto groundMove = [&]() {
    s.h = s.vs = s.pitch = s.bank = 0;
    s.x += s.v * sinf(s.yaw) * dt;
    s.y += s.v * cosf(s.yaw) * dt;
  };
  auto approach = [&](float vt, float acc, float dec) {  // ease speed towards vt
    float d = vt - s.v;
    s.v += d > 0 ? fminf(d, acc * dt) : fmaxf(d, -dec * dt);
  };
  // drive towards (tx, ty) like a tug/taxi autopilot; returns the distance left
  auto steerTo = [&](float tx, float ty, float vmax) {
    float dx = tx - s.x, dy = ty - s.y, err = wrapPi(atan2f(dx, dy) - s.yaw);
    approach(fabsf(err) > 0.6f ? 4 : vmax, 2, 4);
    float rate = fmaxf(s.v, 2) / 15;  // ~15 m turn radius
    s.yaw = wrapPi(s.yaw + fmaxf(-rate, fminf(rate, err * 2)) * dt);
    return hypotf(dx, dy);
  };
  if (s.phase == P_PUSHBACK) {
    float ox, oy;
    airportOrigin(s, s.ap, ox, oy);
    const bool talks = radioTalks(s);
    if (s.pb == 0) s.boardT += dt;
    if (s.pb == 0 && talks && (radioPending(s) || s.boardT < 10)) return;  // boarding, then the controller's word
    if (s.pb == 0) {  // tug pushes straight back onto the apron lane
      approach(-4, 1.5f, 2);
      if (s.x <= s.wpx[0]) { s.x = s.wpx[0]; s.v = 0; s.pb = 1; }
    } else if (s.pb == 1 || s.pb == 3) {  // pivot: towards the runway link, then onto the takeoff heading
      float want = s.pb == 1 ? (s.wpy[0] > s.y ? 0 : (float)M_PI) : s.tyaw;
      float err = wrapPi(want - s.yaw), st = 0.6f * dt;
      s.v = 0;
      if (fabsf(err) <= st) {
        s.yaw = want;
        if (s.pb == 1) {
          s.pb = 2;
          if (talks) { s.talk = TALK_TAXI; radioSay(s, CALL_TAXI); }
        } else {
          if (talks && s.talk < TALK_TAKEOFF) { s.talk = TALK_TAKEOFF; radioSay(s, CALL_TAKEOFF); }
          if (talks && radioPending(s)) return;
          s.phase = P_TAKEOFF;
          s.x = ox;
          if (!talks) atcSay(s, "TOWER: RWY %s CLEARED FOR TAKEOFF", rwyName(s.tyaw));
          return;
        }
      } else {
        s.yaw = wrapPi(s.yaw + (err > 0 ? st : -st));
      }
    } else {  // pb 2: taxi along the apron lane, across the link, onto the runway centreline
      // hold short while traffic is on the runway or about to land
      if (talks && s.longHaul && s.wi == 0 && radioPending(s)) { s.v = 0; return; }
      if (talks && s.longHaul && s.wi == 1 && s.talk == TALK_TAXI) { s.talk = TALK_TOWER; radioSay(s, CALL_TOWER_OUT); }
      const bool holding = s.wi == 1 && fabsf(s.x - ox) < RWY_HW + 25 && fabsf(s.x - ox) > RWY_HW + 5;
      if (holding && talks && s.talk < TALK_LINE_UP) {
        s.v = 0;
        bool busy = runwayBusy(s, s.ap, -1);
        if (busy && !s.holdMsg) { radioSay(s, CALL_HOLD); s.holdMsg = true; }
        if (!busy) { s.talk = TALK_LINE_UP; radioSay(s, CALL_LINE_UP); }
        return;
      }
      if (holding && talks && radioPending(s)) { s.v = 0; return; }
      if (holding && s.talk != TALK_LINE_UP && runwayBusy(s, s.ap, -1)) {
        s.v = 0;
        if (!s.holdMsg && !talks) { atcSay(s, "TOWER: HOLD SHORT RWY %s, TRAFFIC", rwyName(s.tyaw)); s.holdMsg = true; }
        return;
      }
      float d = steerTo(s.wpx[s.wi], s.wpy[s.wi], 15);
      if (d < (s.wi ? 3 : 8)) {
        if (++s.wi >= 2) { s.v = 0; s.pb = 3; }
      }
    }
    groundMove();
    return;
  }
  if (s.phase == P_PARKING) {  // roll up the lead-in line and stop at the jetbridge
    float px_, py_;
    parkPoint(s, s.ap, px_, py_);
    float along = px_ - s.x;
    steerTo(px_ + 20, py_, 6);
    if (s.v > 0.35f * along + 0.3f) s.v = 0.35f * along + 0.3f;
    if (along < 0.3f) {
      s.x = px_; s.y = py_; s.yaw = (float)M_PI / 2; s.v = 0;
      int dest = s.leg ? 0 : 1;
      if (s.mode == ROUTE && s.ap == dest) {
        s.bonus += 200;
        flashMsg(s, "PARKED", true);
        if (s.gatesHit == NG) s.achNew |= 1u << A_PERFECT;
      }
      if (s.mode == ROUTE || s.mode == FREEPLAY) {  // refuel at the gate
        if (s.fuel < 0.98f) atcSay(s, "GROUND: REFUELLED");
        s.fuel = 1;
        s.noEngine = false;
      }
      if (s.mode == FREEPLAY && s.ap == s.jobTo && s.jobKind == 1) {
        atcSay(s, "PASSENGER COMFORT %d%%", (int)s.comfort);
        if (s.comfort >= 90) s.achNew |= 1u << A_SMOOTH;
      }
      if (s.mode == FREEPLAY && s.ap == s.jobTo) {  // delivered: next load from here
        s.cntDeliv++;
        flashMsg(s, s.jobKind ? "PASSENGERS DELIVERED" : "CARGO DELIVERED", true);
        newJob(s, s.ap);
      }
      if (s.mode == MISSION) {  // AIRPORT HOP: par time from the distance flown at cruise
        const Airport &a = s.airports[s.target];
        float par = hypotf(a.x, a.y) / PLANES[s.plane].cruise + 110;
        char b[44], t1[8], t2[8];
        fmtTime(t1, sizeof t1, s.mtime);
        fmtTime(t2, sizeof t2, par);
        snprintf(b, sizeof b, s.ap == s.target ? "TIME %s  PAR %s" : "WRONG AIRPORT", t1, t2);
        missionEnd(s, s.ap == s.target, s.mtime < par * 1.15f ? 3 : s.mtime < par * 1.5f ? 2 : 1, b);
        return;
      }
      radioClear(s);
      atcSay(s, "WELCOME TO %s", s.longHaul ? HAUL_LANDS[haulLocation(s, s.ap)].city : airportName(s, s.ap));
      endFlight(s, P_PARKED);
      return;
    }
    groundMove();
    return;
  }
  auto dz = [](float v) {
    float a = fabsf(v) - 3;
    if (a < 0) return 0.0f;
    if (a > 40) a = 40;
    return v > 0 ? a : -a;
  };
  const Plane &plane = PLANES[s.plane];
  const float g = 9.81f;
  if (extraControls(s, inR, inP, dt)) return;
  if (missionIs(s, M_SHIFT)) inR += s.extra.offset * 7;
  // Keep the simplified power model balanced at the higher transport cruise speeds.
  const float DRAG = planeDrag(s.plane);
  // hands-off autopilot: hold the board level for 4 s in cruise and it flies itself (heading + altitude);
  // tilt it again to take over
  // (only with AUTOPILOT ON in the pause menu, long haul included)
  if (s.apEnabled && !displaysDead(s) && !s.deckAP && !s.deckGoAround && s.phase == P_AIR && !isExtraMission(s)) {
    bool level = fabsf(inR) < 4 && fabsf(inP) < 4;
    if (s.apOn && (fabsf(inR) > 8 || fabsf(inP) > 8)) { s.apOn = false; s.apStill = 0; flashMsg(s, "AP OFF", false); }
    s.apStill = level ? s.apStill + dt : 0;
    if (s.longHaul && s.apOn && s.h < 55 && s.talk > TALK_AIRBORNE) { s.apOn = false; s.apStill = 0; flashMsg(s, "FLY THE LANDING", true); }
    if (!s.apOn && s.apStill > (s.longHaul ? 2.5f : 4) && s.h > (s.longHaul ? 150 : 80) && (s.longHaul || s.landClr < 0) && !(missionIs(s, M_AERO) || missionIs(s, M_AIRSHOW)) &&
        s.plane != HELICOPTER) {
      s.apOn = true;
      s.apHdg = s.yaw;
      s.apAlt = s.h;
      flashMsg(s, "AUTOPILOT", true);
    }
    if (s.apOn) {
      float wantBank = fmaxf(-0.4f, fminf(0.4f, wrapPi(s.apHdg - s.yaw) * 1.5f));
      inR = (wantBank - s.bank) * RAD * 0.6f;
      float wantPitch = atan2f(s.apAlt - s.h, 600);
      if (s.longHaul) {
        haulSteer(s, wantBank, wantPitch);
        inR = (wantBank - s.bank) * RAD * 0.6f;
        s.apHdg = s.yaw;
        float slope;
        s.apAlt = haulProfile(s, haulToGo(s), slope);
      }
      inP = (wantPitch - s.pitch) * RAD * 2 + (wantPitch > s.pitch ? 3 : -3);
    }
  } else {
    s.apOn = false;
    s.apStill = 0;
  }
  applyDeckControl(s, inR, inP);
  float r = dz(inR), p = dz(inP);
  // HELICOPTER: tilt forward to fly, back to slow (and climb once stopped), left/right to turn; hold a still hover to land
  if (s.plane == HELICOPTER && (s.phase == P_AIR || s.phase == P_TAKEOFF)) {
    s.apOn = false;
    if (s.phase == P_TAKEOFF) {  // sitting on the ground: tilt back to lift off
      s.v = s.h = s.vs = s.pitch = s.bank = 0;
      if (p > 8) {
        s.phase = P_AIR;
        s.heliAlt = 40;
        s.hoverT = 0;
        s.cntTakeoff++;
        s.achNew |= 1u << A_FIRST_FLIGHT;
        flashMsg(s, "LIFT OFF", true);
      }
      return;
    }
    float vt = fmaxf(0, fminf(60, -p / 40 * 70));
    if (s.deckAP == DECK_HDG) {  // hold heading, speed and height
      vt = s.deckSpeed;
      p = 0;
      r = fmaxf(-20, fminf(20, wrapPi(s.apHdg - s.yaw) * 60));
    } else if (s.deckAP == DECK_ALT) {  // stop and hold the hover without settling
      vt = r = p = 0;
    }
    s.v += fmaxf(-4 * dt, fminf(3 * dt, vt - s.v));
    s.yaw = wrapPi(s.yaw + r / 40 * 1.1f * dt);
    s.bank += (r / 40 * 0.45f - s.bank) * fminf(1, 3 * dt);
    s.pitch += ((-(vt - s.v) * 0.012f - s.v * 0.004f) - s.pitch) * fminf(1, 3 * dt);
    if (p > 0 && s.v < 4) s.heliAlt += p / 37 * 6 * dt;  // stopped: tilt back to climb
    s.heliAlt = fminf(s.heliAlt, FLIGHT_CEILING);
    bool still = s.v < 3 && r == 0 && p == 0 && !s.deckAP;
    s.hoverT = still ? s.hoverT + dt : 0;
    if (s.hoverT > 2.5f) s.heliAlt = fmaxf(0, s.heliAlt - 4 * dt);
    if (missionIs(s, M_SLING) && s.extra.stage == 1 && s.heliAlt < 13) s.heliAlt = 13;  // a still hover comes down to land
    if (s.noEngine) s.heliAlt = fmaxf(0, fminf(s.heliAlt, s.h) - 4);  // autorotation: straight down, steerable
    s.vs = fmaxf(-5, fminf(oneEngine(s) ? 1.5f : 6, (s.heliAlt - s.h) * 0.8f));
    s.h += s.vs * dt;
    s.x += s.v * sinf(s.yaw) * dt + s.wind * dt;
    s.y += s.v * cosf(s.yaw) * dt;
    s.airT += dt;
    s.cntAir += dt;
    if (s.mode == MISSION) s.mtime += dt;  // the helicopter skips the aeroplane code that does this
    if (s.mode == ROUTE || s.mode == FREEPLAY) s.fuel = fmaxf(0, s.fuel - dt / (14 * 60));
    failureStep(s, dt);
    float terr = terrainHeight(s, s.x, s.y);
    if (extraHeli(s, dt, terr)) return;
    float clearance = s.h - terr;
    if (clearance < 25 || s.vs < -0.5f)
      s.gear = fminf(1, s.gear + dt);
    else if (clearance > 45)
      s.gear = fmaxf(0, s.gear - dt);
    if (missionIs(s, M_RESCUE) && !s.rstage && s.hikerFound &&
        hypotf(s.x - s.hikerX, s.y - s.hikerY) < 25 &&
        s.h <= terr + 1 && s.v < 2 && s.vs > -4.5f && fabsf(s.bank) < 10 * DEG) {
      s.h = fmaxf(s.h, terr);
      s.v = 0;
      rescuePickup(s);
      return;
    }
    if (terr > 1 && s.h < terr) { flashMsg(s, "HIT TERRAIN", false); endFlight(s, P_CRASHED); return; }
    if (s.h <= 0.05f && s.heliAlt <= 0.1f) {  // touched down
      if (missionIs(s, M_HELIPADS)) {
        const HeliPad &pad = CIRCUIT_PADS[FINAL_PAD];
        float offset = hypotf(s.x - pad.x, s.y - pad.y);
        bool good = s.trainingStage == FINAL_PAD && offset <= 14 && s.v < 2;
        s.tdVs = s.vs;
        s.tdSpeed = s.v;
        s.tdWX = s.x;
        s.tdWY = s.y;
        if (good) ++s.cntLanding;
        s.h = s.v = 0;
        s.score = good ? (int)lroundf(100 - offset * 5) : 0;
        char result[36];
        if (good) snprintf(result, sizeof result, "LANDED %.1f M FROM CENTRE", offset);
        else snprintf(result, sizeof result, "FINISH THE MARKED PAD CIRCUIT");
        missionEnd(s, good, offset <= 4 ? 3 : offset <= 8 ? 2 : 1, result);
        return;
      }
      s.tdVs = s.vs;
      s.tdSpeed = s.v;
      s.h = s.v = 0;
      s.gear = 1;
      s.phase = P_TAKEOFF;
      s.cntLanding++;
      s.achNew |= 1u << A_HELI | 1u << A_FIRST_LANDING;
      flashMsg(s, "LANDED", true);
      int ap = -1;
      for (int a = 0; a < airportCount(s); a++) {
        Rect F = airportFootprint(s, a);
        if (s.x > F.x0 && s.x < F.x1 && s.y > F.y0 && s.y < F.y1) ap = a;
      }
      bool landingMission = s.mode == LANDING || (s.mode == MISSION && (s.mission == M_ENGINE_OUT || s.mission == M_BB_POWER || s.mission == M_BB_DIVERT || s.mission == M_LOW_PASS ||
                            s.mission == M_NIGHT || s.mission == M_XWIND || s.mission == M_TIMED || s.mission == M_DAILY || s.mission == M_L3));
      if (landingMission) {
        s.ap = ap >= 0 ? ap : 0;
        s.tdY = s.y - s.airports[s.ap].y;
        s.tdWX = s.x; s.tdWY = s.y;
        landingFinished(s);
        return;
      }
      if (ap >= 0) {
        s.ap = ap;
        if (s.mode == FREEPLAY && ap == s.jobTo) { s.cntDeliv++; flashMsg(s, "DELIVERED", true); newJob(s, ap); }
        if (s.mode == ROUTE && ap == (s.leg ? 0 : 1)) { s.bonus += 200; endFlight(s, P_PARKED); }
      }
    }
    return;
  }
  float e = p / 40 * 3;  // tilt nose up = pull, up to 4 g

  if (s.phase == P_AIR) {
    s.bank += r * plane.rollRate * DEG * dt;  // 30 deg tilt -> 90 deg/s roll
    if (s.bank > M_PI) s.bank -= 2 * M_PI; else if (s.bank < -M_PI) s.bank += 2 * M_PI;
    float L = g * (1 + e);
    if (fabsf(s.bank) > 35 * DEG) s.comfort -= 6 * dt;  // passengers dislike steep banks and big g
    if (fabsf(L / g - 1) > 0.5f) s.comfort -= 8 * dt;
    if (s.comfort < 0) s.comfort = 0;
    if (fabsf(s.bank) > 55 * DEG || fabsf(L / g - 1) > 1.2f)
      s.handlingPenalty = fminf(250, s.handlingPenalty + 4 * dt);
    if (L < -g) L = -g;
    if (missionIs(s, M_PARABOLA)) s.extra.metric = L / g;
    float cp = cosf(s.pitch), cb = cosf(s.bank), sb = sinf(s.bank);
    float q = (L * cb - g * cp) / s.v;
    s.pullRate = (L - g * cp * cb) / s.v;  // about the wings, whichever way up
    float stall = plane.rotate - 8 - 6 * s.gear + (s.emerg == FAIL_HYDRAULIC ? 6 : s.emerg == FAIL_HYD_ALT ? 3 : 0);
    if (missionIs(s, M_FLAPS)) stall -= 8 * s.extra.setting;  // flaps come out with the gear: slower stall
    if (s.v < stall) {
      q -= (stall - s.v) * 0.06f;
      if (s.v < stall - 2) recordIncident(s, "STALL");
      if (s.h - terrainHeight(s, s.x, s.y) > 3) s.sound |= 1u << SND_STALL;  // raised every step while it lasts
    }
    float wake = wakeStrength(s);
    if (wake > 0.12f && !s.wakeActive) flashMsg(s, "WAKE TURBULENCE", false);
    s.wakeActive = wake > 0.12f;
    float response = s.plane == GLIDER || s.plane == TURBOPROP || s.plane == SEAPLANE ? 1.5f :
                     s.plane == WIDEBODY ? 0.45f : 0.8f;
    s.bank = wrapPi(s.bank + sinf(s.clockT * 8) * wake * response * dt);
    q += sinf(s.clockT * 5.7f) * wake * response * 0.25f;
    s.pitch += q * dt;
    s.yaw += L * sb / (s.v * fmaxf(cp, 0.2f)) * dt;
    if (s.yaw > M_PI) s.yaw -= 2 * M_PI; else if (s.yaw < -M_PI) s.yaw += 2 * M_PI;
    float vt = s.longHaul ? (haulToGo(s) < haulFinal(s.plane) + 600 && s.h < 1500 ? plane.approach : s.h > 2500 ? plane.cruise * 1.1f : plane.cruise) :
               s.gate >= NG - 3 && (s.mode == ROUTE || s.mode == LANDING || s.h < 100) ? plane.approach : plane.cruise;  // autothrottle: slow down for the approach
    if (vt <= plane.approach) vt += flaplessMargin(s);  // a faster approach without flaps
    if (s.mode == MISSION && s.mission == M_REFUEL) vt = s.tkV + fmaxf(-10, fminf(15, (s.tkY - s.y - 40) * 0.08f));  // close up on the tanker
    if (s.mode == MISSION && s.mission == M_SKYDIVE && !s.jumped) vt = fminf(vt, dropSpeedLimit(s) - 6);  // jump speed
    // formation: behind an airborne AI within 3 km, heading roughly the same way -> match its speed,
    // plus a bit to close in, and hold ~90 m behind it
    s.lead = -1;
    if (!s.longHaul && (s.h > 100 || s.vs >= 0)) {  // not while landing: departing traffic would drag you down the runway
      float fx = sinf(s.yaw), fy = cosf(s.yaw), best = 3000;
      for (int i = 0; i < s.nai; i++) {
        const Sim::Ai &a = s.ai[i];
        if (a.h < 20 || a.state == AI_PARKED) continue;
        float along = (a.x - s.x) * fx + (a.y - s.y) * fy;
        if (along < 20 || along > best || fabsf(wrapPi(a.yaw - s.yaw)) > 1.0f) continue;
        if (fabsf((a.x - s.x) * fy - (a.y - s.y) * fx) > along * 0.6f + 150) continue;  // well off to the side
        best = along;
        s.lead = i;
      }
      if (s.lead >= 0) {
        const Sim::Ai &a = s.ai[s.lead];
        s.leadDist = best;
        vt = fmaxf(a.v - 10, fminf(a.v + 25, a.v + (best - 90) * 0.06f));
      }
    }
    if (missionIs(s, M_FLAPS)) vt = plane.rotate + 1 - 8 * s.extra.setting;
    if (missionIs(s, M_FLOCK)) vt = s.extra.setting ? 71 : 46;
    float thrust = DRAG * vt * vt + 1.5f * (vt - s.v);
    float tmax = s.lead >= 0 ? 14 : 9;  // a little extra power to catch up
    if (oneEngine(s)) {  // just enough to stay up; a little more on a long crossing
      tmax = s.longHaul ? 7 : 4.5f;
      vt = fminf(vt, s.longHaul && vt > plane.approach ? plane.cruise * 0.9f : plane.approach);
    }
    if (s.manualPower && manualPowerAvailable(s)) thrust = tmax * (s.thrustNotch * 0.25f);
    if (s.deckGoAround && s.deckLeg == 0 && s.h < s.deckClimbAltitude)
      thrust = fminf(tmax, DRAG * plane.cruise * plane.cruise + 1.5f * (plane.cruise - s.v));
    thrust = thrust < 0 ? 0 : thrust > tmax ? tmax : thrust;
    float drag = DRAG;
    if (s.noEngine) { thrust = 0; drag = DRAG * 0.16f; }  // dead engine: clean glide, ~12:1
    if (s.plane == GLIDER) { thrust = 0; drag = DRAG * (s.airbrakes ? 0.75f : 0.2f); }  // no engine, very clean (~30:1) until the airbrakes open
    s.v += (thrust - drag * s.v * s.v - g * sinf(s.pitch)) * dt;
    if (s.v < 20) s.v = 20; else if (s.v > 160) s.v = 160;
  } else if (s.phase == P_TAKEOFF) {
    s.bank *= 1 - 5 * dt;
    float throttle = s.manualPower && manualPowerAvailable(s) ? s.thrustNotch * 0.25f : 1;
    float acceleration = missionIs(s, M_DENSITY) ? 5.8f - s.extra.setting * 0.9f : 6.5f;
    float rotate = plane.rotate + (missionIs(s, M_DENSITY) ? 2.5f * s.extra.setting : 0);
    s.v = fmaxf(0, s.v + (acceleration * throttle - DRAG * s.v * s.v) * dt);  // full power
    if (s.v >= rotate) s.pitch += (e > 0 ? g * e / s.v : -0.3f) * dt;
    else s.pitch -= 0.3f * dt;
    if (s.pitch < 0) s.pitch = 0;
  } else if (s.phase == P_ROLLOUT) {
    if (missionIs(s, M_TOUCH_GO) && s.trainingStage == 1) {
      if (p > 6 && s.v >= plane.approach * 0.82f && s.y < RWY_LEN - 220) {
        s.trainingStage = 2;
        s.h = 0.35f;
        s.pitch = 6 * DEG;
        s.v = fmaxf(s.v, plane.rotate);
        s.phase = P_AIR;
        ++s.cntTakeoff;
        atcSay(s, "CLIMB TO 100 M, THEN REJOIN");
      } else if (s.recRollout > 4.5f || s.y > RWY_LEN - 180) {
        missionEnd(s, false, 0, "PULL UP IMMEDIATELY AFTER TOUCHDOWN");
      } else {
        s.v = fmaxf(0, s.v - 2 * dt);
        s.y += s.v * cosf(s.yaw) * dt;
        s.x += s.v * sinf(s.yaw) * dt;
      }
      return;
    }
    s.bank = 0;
    s.pitch -= 0.15f * dt;
    if (s.pitch < 0) s.pitch = 0;
    float brakes = s.manualPower && manualPowerAvailable(s) ? 0.25f + 0.375f * s.brakeNotch : 1;
    float deceleration = missionIs(s, M_BUSH) && s.onStrip ? (s.gearWear ? 5.0f : 6.5f) * brakes :
                         pavedAt(s, s.x, s.y) ? (s.gearWear ? 2.8f : 3.5f) * brakes : 8;
    deceleration *= (1 - 0.003f * s.brakeWear) * (1 + 0.22f * s.spoilers);
    if (missionIs(s, M_BRAKING)) {
      const float grip[] = {1.0f, 0.72f, 0.5f};
      deceleration *= grip[s.extra.stage];
      s.v = fmaxf(0, s.v - deceleration * dt);
      s.x += s.v * sinf(s.yaw) * dt;
      s.y += s.v * cosf(s.yaw) * dt;
      if (s.y > RWY_LEN || fabsf(s.x) > RWY_HW) missionEnd(s, false, 0, "LEFT THE RUNWAY");
      else if (s.v == 0) extraLanding(s);
      return;
    }
    s.v = fmaxf(0, s.v - deceleration * dt);
    s.yaw = wrapPi(s.yaw + r / 40 * 0.15f * dt);   // gentle nosewheel steering at speed
    if (missionIs(s, M_SHORT)) {
      if (s.y > SHORT_END || fabsf(s.x) >= RWY_HW || s.ap != 0)
        missionEnd(s, false, 0, "SHORT RUNWAY OVERRUN");
      else if (s.v <= 0)
        landingFinished(s);
      else {
        s.x += s.v * sinf(s.yaw) * dt;
        s.y += s.v * cosf(s.yaw) * dt;
      }
      return;
    }
    if (missionIs(s, M_BUSH) && s.onStrip) {
      const Sim::Strip &strip = s.strips[s.bushLeg];
      bool onRunway = fabsf(s.x - strip.x) < STRIP_HW && s.y >= strip.y && s.y <= strip.y + STRIP_LEN;
      if (!onRunway) missionEnd(s, false, 0, "GRASS STRIP OVERRUN");
      else if (s.v <= 0) {
        int margin = (int)(strip.y + STRIP_LEN - s.y);
        s.score += margin;
        char result[42];
        snprintf(result, sizeof result, "%s  %d M LEFT",
                 s.bushLeg == 1 ? "PASSENGERS SAFE" : "SUPPLIES DELIVERED", margin);
        if (s.bushLeg + 1 >= s.nstrips)
          missionEnd(s, true, s.score >= 700 ? 3 : s.score >= 400 ? 2 : 1, result);
        else {
          snprintf(s.res1, sizeof s.res1, "STRIP %d COMPLETE", s.bushLeg + 1);
          snprintf(s.res2, sizeof s.res2, "%s", result);
          endFlight(s, P_PARKED);
        }
      } else {
        s.x += s.v * sinf(s.yaw) * dt;
        s.y += s.v * cosf(s.yaw) * dt;
      }
      return;
    }
    if (s.v <= 10 && (s.onStrip || s.onWater)) {  // stopped on a strip / the water: then off again
      s.v = 0;
      s.pitch = 0;
      s.phase = P_PARKED;
      s.timer = 4;
      flashMsg(s, s.onWater ? "LANDED ON WATER" : "LANDED ON A GRASS STRIP", true);
      return;
    }
    if (s.v <= 10) {
      s.v = 10; s.pitch = 0; s.phase = P_TAXI;
      s.landClr = -1;
      // landing replay of the last 20 s, then the result (practice / missions) or taxi on
      s.afterLanding = s.mode == LANDING || finishesOnRunway(s) || (s.mode == MISSION && (s.mission == M_ENGINE_OUT || s.mission == M_BB_POWER || s.mission == M_BB_DIVERT || s.mission == M_LOW_PASS ||
                       s.mission == M_NIGHT || s.mission == M_XWIND || s.mission == M_TIMED || s.mission == M_DAILY ||
                       s.mission == M_L3 || s.mission == M_IFR));
      if (s.recN > 30) {
        s.replay = true;
        s.replayT = 0;
        s.replayLen = (s.recN - 1) * 0.1f;
        s.replayCam = 0;
        s.replayTouch = s.replayLen;
        for (int i = 0; i < s.recN; i++) {
          if (!s.rec[(s.recHead - s.recN + i + 200) % 200].rollout) continue;
          s.replayTouch = i * 0.1f;
          break;
        }
        return;
      }
      if (s.afterLanding) { landingFinished(s); return; }
      radioVacated(s);
    }
  } else {  // P_TAXI: tilt left/right steers, forward = faster, back = slow / stop
    bool paved = pavedAt(s, s.x, s.y);
    float vt = 8 - p / 40 * 8;  // level = 8 m/s (~30 km/h), 0..16
    vt = vt < 0 ? 0 : vt > 16 ? 16 : vt;
    if (!paved) vt = fminf(vt, 3);
    approach(vt, 2, 4);
    s.yaw = wrapPi(s.yaw + s.v * (r / 40) / 18 * (1 - 0.003f * s.tyreWear) * dt);  // full tilt = 18 m radius
    groundMove();
    for (int ap = 0; ap < airportCount(s); ap++) {  // close to a free gate, nose to the terminal: auto-park
      float px_, py_;
      parkPoint(s, ap, px_, py_);
      float d = hypotf(px_ - s.x, py_ - s.y);
      if (d < 35 && px_ - s.x > 2 && fabsf(wrapPi((float)M_PI / 2 - s.yaw)) < 0.9f) {
        s.ap = ap;
        s.phase = P_PARKING;
        break;
      }
    }
    return;
  }
  if (s.phase == P_AIR && s.plane != HELICOPTER) {
    // Loops: past vertical the same attitude is written from the opposite heading (inverted, coming back down),
    // so pitch stays within +-90 degrees and everything that reads heading or bank keeps working.
    if (fabsf(s.pitch) > (float)M_PI / 2) {
      s.pitch = (s.pitch > 0 ? (float)M_PI : -(float)M_PI) - s.pitch;
      s.yaw = wrapPi(s.yaw + (float)M_PI);
      s.bank = wrapPi(s.bank + (float)M_PI);
      s.lastYaw = wrapPi(s.lastYaw + (float)M_PI);
      s.lastBank = wrapPi(s.lastBank + (float)M_PI);
      s.viewFlip = !s.viewFlip;
    }
    if (s.viewFlip && fabsf(s.bank) < 60 * DEG) {  // upright again on the new heading: the camera rolls level
      s.viewFlip = false;
      s.viewRoll = wrapPi(s.viewRoll + (float)M_PI);
    }
  } else {
    if (s.pitch > 80 * DEG) s.pitch = 80 * DEG; else if (s.pitch < -80 * DEG) s.pitch = -80 * DEG;
    s.viewFlip = false;
  }
  if (s.viewRoll != 0) {
    const float turn = 3 * dt;
    s.viewRoll = fabsf(s.viewRoll) <= turn ? 0 : s.viewRoll - (s.viewRoll > 0 ? turn : -turn);
  }

  float px = s.x, py = s.y, cp = cosf(s.pitch), sp = sinf(s.pitch);
  const float ground = s.longHaul ? airspeedGain(s.h) : 1;
  s.x += s.v * ground * cp * sinf(s.yaw) * dt;
  s.y += s.v * ground * cp * cosf(s.yaw) * dt;
  if (s.phase == P_AIR) s.x += s.wind * dt;  // crosswind drift
  float gust = s.phase == P_AIR ? weatherTurbulence(s) : 0;
  if (s.emerg == FAIL_BIRD && s.phase == P_AIR) gust += 0.35f;  // damaged engine shakes the airframe
  if (gust > 0) {
    s.comfort = fmaxf(0, s.comfort - gust * 1.6f * dt);  // the cabin feels every bump
    float t = s.gustT += dt, k = gust;
    s.bank += (sinf(t * 1.7f) + sinf(t * 4.1f + 1.3f)) * 0.12f * k * dt;
    s.pitch += (sinf(t * 2.3f + 0.7f) + sinf(t * 5.3f)) * 0.025f * k * dt;
    s.h += (sinf(t * 1.1f + 2.1f) + 0.6f * sinf(t * 3.7f)) * 1.8f * k * dt;
  }
  if (s.mode == MISSION) s.mtime += dt;
  s.vs = s.phase == P_ROLLOUT ? 0 : s.v * ground * sp;
  if (s.phase != P_ROLLOUT) s.h += s.vs * dt;
  if (s.plane == GLIDER && s.phase == P_AIR) {  // rising air: thermals on a 1.8 km grid
    float lift = thermalLift(s, s.x, s.y);
    s.h += lift * dt;
    s.vs += lift;
    s.glideDist += s.v * dt;
    s.gear = 1;  // fixed wheel
  }
  const float ceiling = s.longHaul ? 13500 : FLIGHT_CEILING;
  if (s.h >= ceiling) {
    s.h = ceiling;
    s.vs = fminf(s.vs, 0);
  }

  if (missionIs(s, M_DENSITY) && (s.phase == P_TAKEOFF || s.h < 18) && s.y > RWY_LEN) {
    missionEnd(s, false, 0, "TOO HEAVY FOR THIS RUNWAY");
    return;
  }
  if (s.phase == P_TAKEOFF) {
    if (s.h < 0) s.h = 0;
    if (s.h > 0.3f) {
      s.phase = P_AIR;
      s.onStrip = s.onWater = 0;
      s.cntTakeoff++;
      s.achNew |= 1u << A_FIRST_FLIGHT;
      s.comfort = 100;
      s.fuelStart = s.fuel;
      s.handlingPenalty = 0;
      s.airT = 0;
      if (!s.emerg && s.emergAt > 0) s.emergAt = 0;  // planned but not yet happened: plan again; once one has happened, none this trip
    }
    else if (s.v > 5 && !runwayAt(s, s.x, s.y) && !(s.onWater && lakeAt(s, s.x, s.y) >= 0)) {
      flashMsg(s, "OFF RUNWAY", false);
      endFlight(s, P_CRASHED);
    }
    return;
  }
  if (s.phase == P_ROLLOUT) {
    // off the strip either side of the runway at speed = runway excursion
    if (!pavedAt(s, s.x, s.y) && !runwayAt(s, s.x, s.y) && !s.onWater && s.v > 15) {
      flashMsg(s, "OFF RUNWAY", false);
      endFlight(s, P_CRASHED);
    }
    return;
  }

  if (s.phase != P_AIR) return;  // e.g. rollout just handed over to taxi
  float terr = terrainHeight(s, s.x, s.y);
  if (terr > 1 && s.h < terr) {  // over a mountain (flat ground is handled by the touchdown check)
    flashMsg(s, "HIT TERRAIN", false);
    endFlight(s, P_CRASHED);
    return;
  }
  {  // the aircraft carrier: land on the deck lined up with it and catch the wire
    float cx, cy, cyaw;
    carrierAt(s, cx, cy, cyaw);
    float dx = s.x - cx, dy = s.y - cy, along = dx * sinf(cyaw) + dy * cosf(cyaw), lat = dx * cosf(cyaw) - dy * sinf(cyaw);
    if (fabsf(lat) < 17 && fabsf(along) < 120 && s.h < 18.5f) {
      bool ok = s.vs > -4.5f && fabsf(s.bank) < 15 * DEG && fabsf(wrapPi(s.yaw - cyaw)) < 0.35f && s.gear > 0.95f;
      if (!ok) { flashMsg(s, "CRASHED INTO THE CARRIER", false); endFlight(s, P_CRASHED); return; }
      s.h = 18.5f;
      s.tdVs = s.vs;
      s.tdSpeed = s.v;
      s.v = 0;
      s.cntLanding++;
      s.achNew |= 1u << A_CARRIER | 1u << A_FIRST_LANDING;
      flashMsg(s, "TRAPPED!", true);
      if (s.mode == MISSION && s.mission == M_CARRIER) {
        char b[44];
        snprintf(b, sizeof b, "SINK %.1f M/S  CENTRE %d M", -s.vs, (int)fabsf(lat));
        missionEnd(s, true, 1 + (s.vs > -2.5f) + (fabsf(lat) < 5), b);
      } else {
        s.phase = P_PARKED;
        s.timer = 4;
        s.onCarrier = 1;
      }
      return;
    }
  }

  // landing clearance: lined up within 4.5 km of a runway end, below 450 m
  if (s.landClr < 0 && s.h < 450) {
    for (int ap = 0; ap < airportCount(s); ap++) {
      float ox = s.airports[ap].x, oy = s.airports[ap].y;
      bool north = fabsf(wrapPi(s.yaw)) < 0.45f, south = fabsf(wrapPi(s.yaw - (float)M_PI)) < 0.45f;
      float toGo = north ? oy - s.y : south ? s.y - (oy + RWY_LEN) : -1;
      if (toGo > 0 && toGo < 4500 && fabsf(s.x - ox) < 400) {
        bool busy = runwayBusy(s, ap, -1);
        if (radioTalks(s)) {
          if (s.talkAirport != ap || s.talk != TALK_TOWER_IN) {
            s.talk = TALK_TOWER_IN;
            s.talkAirport = ap;
            s.holdMsg = false;
            radioSay(s, CALL_FINAL);
          }
          s.talkNorth = north;
          if (busy) {
            if (!s.holdMsg) radioSay(s, CALL_CONTINUE);
            s.holdMsg = true;
            break;
          }
          s.landClr = ap;
          radioSay(s, CALL_LAND);
          break;
        }
        s.landClr = ap;
        atcSay(s, busy ? "TOWER: RWY %s TRAFFIC ON RWY, CONTINUE" : "TOWER: RWY %s CLEARED TO LAND", north ? "36" : "18");
        break;
      }
    }
  } else if (s.landClr >= 0) {  // cancel the clearance if you fly away
    float ox = s.airports[s.landClr].x, oy = s.airports[s.landClr].y;
    if (hypotf(s.x - ox, s.y - (oy + RWY_LEN / 2)) > 7000) s.landClr = -1;
  }

  if (radioTalks(s)) radioFlight(s);
  s.airT += dt;
  s.cntAir += dt;
  if (s.mode == ROUTE || s.mode == FREEPLAY || missionIs(s, M_FUEL)) {
    float burn = missionIs(s, M_FUEL) ? 1 + fabsf(s.bank) * 0.7f + fmaxf(0, s.vs) * 0.14f : 1;
    s.fuel -= burn * dt / ((s.longHaul ? 26 : 14) * 60);
    if (s.fuel <= 0 && !s.noEngine) {
      s.fuel = 0;
      s.noEngine = true;
      flashMsg(s, "OUT OF FUEL", false);
      atcSay(s, "MAYDAY - OUT OF FUEL, GLIDE IN");
    }
  }
  if (missionIs(s, M_TOUCH_GO) && s.trainingStage == 2 && s.h >= 100) {
    s.trainingStage = 3;
    s.recN = s.recHead = 0;
    s.recAcc = s.recRollout = 0;
    atcSay(s, "CIRCUIT CLEARED: LAND TO STOP");
  }
  if (missionIs(s, M_GO_AROUND)) {
    if (!s.goAroundStage && s.y > -2400 && s.y < 0 && fabsf(s.x) < 400 && s.h < 180) {
      s.goAroundStage = 1;
      atcSay(s, "GO AROUND! RUNWAY OCCUPIED");
    } else if (s.goAroundStage == 1 && s.h >= 210 && s.vs > 0) {
      s.goAroundStage = 2;
      atcSay(s, "TRAFFIC CLEAR - REJOIN FINAL");
    }
  }
  // landing gear: up after takeoff, down when coming back below 150 m
  if (s.plane != GLIDER) {
    float target = s.gear;
    if (s.h > 60 && s.vs > 1) target = 0;
    if (s.h < 150 && s.vs < -0.5f) target = 1;
    if (s.emerg == FAIL_GEAR) target = 0;
    if (s.emerg == FAIL_GEAR_FREE) target = 1;  // dropped by hand, can't come back up
    s.gear += fmaxf(-dt / 3, fminf(dt / 3, target - s.gear));
    if (s.h < 40 && s.gear < 1 && s.vs < -0.5f && s.flashT <= 0) flashMsg(s, "GEAR UP!", false);
  }
  // birds: a flock crosses in front of you now and then
  if (s.h < 1500 && (s.birdT -= dt) <= 0) {
    s.birdT = 40 + frand(s.rng) * 50;
    float side = frand(s.rng) < 0.5f ? -1 : 1, fx = sinf(s.yaw), fy = cosf(s.yaw);
    s.birdX = s.x + fx * 450 - fy * side * 160;
    s.birdY = s.y + fy * 450 + fx * side * 160;
    s.birdZ = s.h + (frand(s.rng) - 0.5f) * 20;
    s.birdVX = fy * side * 13;
    s.birdVY = -fx * side * 13;
    s.birdLife = 30;
  }
  if (s.birdLife > 0) {
    s.birdLife -= dt;
    s.birdX += s.birdVX * dt;
    s.birdY += s.birdVY * dt;
    if (hypotf(s.birdX - s.x, s.birdY - s.y) < 14 && fabsf(s.birdZ - s.h) < 8) {
      flashMsg(s, "BIRD STRIKE!", false);
      s.achNew |= 1u << A_BIRD;
      s.birdLife = 0;
    }
  }
  if (s.mode == MISSION && s.mission == M_MOVING)  // gates slide along their own crosswise axis
    for (int i = s.gate; i < NG; i++) {
      float off = sinf(s.mtime * 0.25f + i * 1.3f) * 90;  // up to ~22 m/s sideways: catchable
      s.g[i].x = s.gbx[i] + cosf(s.g[i].yaw) * off;
      s.g[i].y = s.gby[i] - sinf(s.g[i].yaw) * off;
    }
  if (missionIs(s, M_AERO) || missionIs(s, M_AIRSHOW)) {
    bool show = missionIs(s, M_AIRSHOW);
    bool inBox = !show || (s.h >= 95 && s.h < 950 && hypotf(s.x - SHOW_X, s.y - SHOW_Y) < SHOW_RADIUS);
    float db = wrapPi(s.bank - s.lastBank), dyaw = wrapPi(s.yaw - s.lastYaw);
    s.lastBank = s.bank;
    s.lastYaw = s.yaw;
    float ab = fabsf(s.bank);
    auto done = [&](int bit, const char *name, float perMetre = 2) {
      if (!inBox || (s.aeroMask & (1 << bit))) return;
      s.aeroMask |= 1 << bit;
      float pts = fmaxf(0, 100 - fabsf(s.h - s.aeroH0[bit]) * perMetre);  // clean = no height lost or gained
      s.aeroScore += pts;
      char b[24];
      snprintf(b, sizeof b, "%s %d", name, (int)pts);
      atcSay(s, "%s", b);
      flashMsg(s, name, true);
    };
    s.rollAcc += db;  // full roll either way
    if (fabsf(s.rollAcc) > 2 * (float)M_PI) done(0, "ROLL");
    if (fabsf(db) < 0.02f && ab < 0.3f) { s.rollAcc = 0; s.aeroH0[0] = s.h; }
    if (ab > 75 * DEG && ab < 105 * DEG) { if ((s.edgeT += dt) > 3) done(1, "KNIFE EDGE"); }
    else { s.edgeT = 0; s.aeroH0[1] = s.h; }
    if (ab > 150 * DEG) { if ((s.invT += dt) > 3) done(2, "INVERTED"); }
    else { s.invT = 0; s.aeroH0[2] = s.h; }
    if (ab > 45 * DEG && ab < 110 * DEG) { s.turnAcc += dyaw; if (fabsf(s.turnAcc) > 2 * (float)M_PI) done(3, "360 TURN"); }
    else { s.turnAcc = 0; s.aeroH0[3] = s.h; }
    // loop: keep pulling with the wings level (or level inverted) until the nose has come all the way round
    if (fabsf(sinf(s.bank)) > 0.6f) s.loopAcc = 0;
    else if (s.pullRate > 0) s.loopAcc += s.pullRate * dt;
    else s.loopAcc = fmaxf(0, s.loopAcc - dt);
    if (s.loopAcc < 0.3f) s.aeroH0[4] = s.h;
    if (!show && s.loopAcc > 2 * (float)M_PI * 0.95f) done(4, "LOOP", 0.4f);  // a loop is hundreds of metres tall: ending near the entry height is the skill
    const int all = show ? 15 : 31;
    if (!inBox) {
      s.rollAcc = s.turnAcc = s.edgeT = s.invT = s.loopAcc = 0;
      for (float &alt : s.aeroH0) alt = s.h;
    }
    if ((s.aeroMask & all) == all || s.mtime > (show ? SHOW_LIMIT : 300)) {
      char b[44];
      s.score = (int)s.aeroScore;
      const int full = show ? 400 : 500;
      snprintf(b, sizeof b, "SCORE %d / %d", s.score, full);
      missionEnd(s, (s.aeroMask & all) == all, s.score >= full * 4 / 5 ? 3 : s.score >= full * 11 / 20 ? 2 : 1,
                 (s.aeroMask & all) == all ? b : "OUT OF TIME");
      return;
    }
  }
  if (s.mode == MISSION && s.mission == M_RACE)  // racers fly the path; they slow a touch in the turns
    for (int k = 0; k < 3; k++) s.racerD[k] += s.racerV[k] * (0.95f + 0.05f * sinf(s.mtime * 0.3f + k)) * dt;
  if (s.mode == MISSION && s.mission == M_TIMED && s.mtime > 180) {
    missionEnd(s, false, 0, "OUT OF TIME");
    return;
  }
  if (s.mode == MISSION && s.mission == M_GATE_RUSH) {  // record for the ghost
    ghostRecAcc += dt;
    if (ghostRecAcc >= 0.2f && ghostRecN < GHOST_MAX) {
      ghostRecAcc -= 0.2f;
      ghostRec[ghostRecN++] = ghostPack(s.x, s.y, s.h, s.yaw, s.pitch, s.bank);
    }
  }
  failureStep(s, dt);
  // FORMATION mission: 60 s within 150 m of the target jet
  if (s.mode == MISSION && s.mission == M_FORMATION) {
    const Sim::Ai &a = s.ai[s.target];
    float d = sqrtf((a.x - s.x) * (a.x - s.x) + (a.y - s.y) * (a.y - s.y) + (a.h - s.h) * (a.h - s.h));
    if (d < 150) { s.passDist += dt; s.formSum += d * dt; }
    char b[44];
    if (s.passDist >= 60) {
      float avg = s.formSum / s.passDist;
      snprintf(b, sizeof b, "AVERAGE GAP %d M", (int)avg);
      missionEnd(s, true, avg < 80 ? 3 : avg < 115 ? 2 : 1, b);
      return;
    }
    if (d > 4000 || a.state == AI_FINAL || s.mtime > 300) {
      missionEnd(s, false, 0, d > 4000 ? "LOST THE FORMATION" : "OUT OF TIME");
      return;
    }
  }
  if (s.mode == MISSION && s.mission == M_LOW_PASS && !s.passDone) {
    if (fabsf(s.x) < RWY_HW && s.y > 0 && s.y < RWY_LEN && s.h < 30 && s.h > 0.5f) {
      s.passDist += s.v * dt;
      s.minH = fminf(s.minH, s.h);
      if (s.passDist >= 800) { s.passDone = true; flashMsg(s, "LOW PASS!", true); }
    } else {
      s.passDist = 0;  // must be one continuous pass
    }
  }

  // gates
  if (s.gate < NG) {
    const Gate &G = s.g[s.gate];
    float gx = sinf(G.yaw), gy = cosf(G.yaw);
    float before = (px - G.x) * gx + (py - G.y) * gy, after = (s.x - G.x) * gx + (s.y - G.y) * gy;
    if (before < 0 && after >= 0) {
      float lat = (s.x - G.x) * gy - (s.y - G.y) * gx;
      nextGate(s, fabsf(lat) < GATE_HW && fabsf(s.h - G.z) < GATE_HH);
    } else if (hypotf(s.x - G.x, s.y - G.y) > 3500) {
      nextGate(s, false);
    }
    if (s.mode == MISSION && s.gate >= NG && s.mission == M_RACE) {  // race finish: count who's ahead
      int place = 1;
      for (int k = 0; k < 3; k++) if (s.racerD[k] >= s.pathCum[NG]) place++;
      char b[44];
      snprintf(b, sizeof b, "FINISHED %d%s  GATES %d/%d", place, place == 1 ? "ST" : place == 2 ? "ND" : place == 3 ? "RD" : "TH", s.gatesHit, NG);
      missionEnd(s, place <= 3, 4 - place, b);
      return;
    }
    if (s.mode == MISSION && s.gate >= NG) {  // GATE RUSH / MOVING GATES done
      if (s.mission == M_GATE_RUSH &&
          (s.gatesHit > ghostBestGates || (s.gatesHit == ghostBestGates && s.mtime < ghostBestTime))) {  // new best ghost
        if (ghostPlayN > 0) s.achNew |= 1u << A_GHOST;
        memcpy(ghostPlay, ghostRec, sizeof(GhostSample) * ghostRecN);
        ghostPlayN = ghostRecN;
        memcpy(ghostGateT, s.gateT, sizeof ghostGateT);
        ghostBestGates = s.gatesHit;
        ghostBestTime = s.mtime;
        ghostDirty = true;
      }
      char b[44], t[8];
      fmtTime(t, sizeof t, s.mtime);
      snprintf(b, sizeof b, "GATES %d/%d  TIME %s", s.gatesHit, NG, t);
      if (missionIs(s, M_RIVER_RUN)) s.score = s.gatesHit * 100;
      missionEnd(s, s.gatesHit >= 4, s.gatesHit == NG ? 3 : s.gatesHit >= 6 ? 2 : 1, b);
      return;
    }
  }

  // WATER BOMBER: touching a lake at speed skims it and fills the tank
  if (s.h < 1.5f && s.mode == MISSION && s.mission == M_FIRE && lakeAt(s, s.x, s.y) >= 0 && s.v > 18) {
    if (s.tank < 1) {  // skimming within 1.5 m of the water: about 3 s fills the tank
      s.tank = fminf(1, s.tank + dt / 3);
      s.v -= 2 * dt;
      if (s.flashT <= 0 || s.tank >= 1) flashMsg(s, s.tank >= 1 ? "TANK FULL - PULL UP" : "SCOOPING", true);
    }
    if (s.h <= 0) {  // the hull touches: skim along, don't land
      s.h = 0.3f;
      s.vs = 0;
      if (s.pitch < 0) s.pitch = 0;
      return;
    }
  }
  // ground contact
  if (s.h <= 0) {
    s.h = 0;
    int rw = runwayAt(s, s.x, s.y);
    bool gentle = s.vs > -4 && fabsf(s.bank) < 20 * DEG && s.pitch > -8 * DEG;
    if (missionIs(s, M_QUEUE) && s.extra.stage < 2) {
      missionEnd(s, false, 0, "LANDING CLEARANCE REQUIRED");
      return;
    }
    if (missionIs(s, M_TOUCH_GO) && s.trainingStage == 2) {
      missionEnd(s, false, 0, "CLIMB TO 100 M FIRST");
      return;
    }
    if (missionIs(s, M_GO_AROUND) && s.goAroundStage < 2) {
      missionEnd(s, false, 0, "RUNWAY OCCUPIED: CLIMB AWAY");
      return;
    }
    if (missionIs(s, M_BUSH) &&
        (rw != 100 + s.bushLeg || !gentle ||
         s.y < s.strips[s.bushLeg].y || fabsf(wrapPi(s.yaw)) > 0.6f)) {
      missionEnd(s, false, 0, "LAND NORTH ON THE MARKED STRIP");
      return;
    }
    int lake = !finishesOnRunway(s) && !missionIs(s, M_BUSH) && s.plane == SEAPLANE ? lakeAt(s, s.x, s.y) : -1;
    if (lake >= 0 && gentle) {  // seaplane: splashdown
      s.onWater = lake + 1;
      s.tdVs = s.vs;
      s.tdSpeed = s.v;
      s.tdWX = s.x; s.tdWY = s.y;
      s.cntLanding++;
      s.achNew |= 1u << A_WATER | 1u << A_FIRST_LANDING;
      s.bank = 0;
      s.phase = P_ROLLOUT;
      flashMsg(s, "SPLASHDOWN", true);
      return;
    }
    if (s.gear < 0.95f) {  // wheels not down yet
      flashMsg(s, "GEAR UP LANDING", false);
      endFlight(s, P_CRASHED);
      return;
    }
    if ((s.emerg == FAIL_WEAK_GEAR || s.gearWear) && (s.vs < -1.8f || fabsf(s.bank) > 10 * DEG)) {  // gear fault: it only holds a soft landing
      flashMsg(s, "GEAR COLLAPSED", false);
      endFlight(s, P_CRASHED);
      return;
    }
    if (finishesOnRunway(s) && rw != destAirport(s) + 1) {
      missionEnd(s, false, 0, "MISSED THE TARGET RUNWAY");
      return;
    }
    if (rw && gentle) {
      s.tdWX = s.x;
      s.tdWY = s.y;
      s.cntLanding++;
      s.achNew |= 1u << A_FIRST_LANDING;
      if (sinf(2 * (float)M_PI * (s.tod - 0.25f)) < -0.05f) s.achNew |= 1u << A_NIGHT;
      if (s.weather == WX_STORM) s.achNew |= 1u << A_STORM;
      if (s.vs > -0.6f) s.achNew |= 1u << A_GREASER;
      if (s.vs < -2.5f) s.comfort -= 25;
      if (s.emerg) { atcSay(s, "TOWER: NICE WORK, EMERGENCY CLOSED"); s.emerg = 0; }
      if (rw >= 100) {  // grass strip
        s.onStrip = rw - 99;
        s.ap = 0;
        s.tdVs = s.vs;
        s.tdSpeed = s.v;
        s.tdY = 0;
        s.achNew |= 1u << A_GRASS;
        s.bank = 0;
        s.phase = P_ROLLOUT;
        flashMsg(s, "GRASS STRIP", true);
        return;
      }
      s.bank = 0;
      // any runway, either direction: roll out, then taxi to a gate
      s.tdVs = s.vs;
      s.tdSpeed = s.v;
      s.ap = rw - 1;
      s.tdY = s.y - s.airports[s.ap].y;
      if (s.mode == MISSION && s.mission == M_LOW_PASS && !s.passDone) {
        missionEnd(s, false, 0, "LANDED BEFORE THE LOW PASS");
        return;
      }
      if (s.mode == ROUTE && rw == (s.leg ? 1 : 2)) {  // this leg's destination: landing bonus
        float rx = s.airports[s.ap].x;
        float soft = 1 - fabsf(s.vs) / 4, centre = 1 - fabsf(s.x - rx) / RWY_HW;
        s.bonus = (int)(600 * (soft < 0 ? 0 : soft) + 300 * (centre < 0 ? 0 : centre)) + 200;
      }
      s.phase = P_ROLLOUT;
      if (missionIs(s, M_TOUCH_GO) && !s.trainingStage) {
        s.trainingStage = 1;
        s.recRollout = 0;
        atcSay(s, "TOUCH AND GO: PULL UP");
      }
      if (s.vs < -2.7f) s.gearWear = true;
      flashMsg(s, s.gearWear ? "GEAR DAMAGE" : "TOUCHDOWN", !s.gearWear);
    } else {
      flashMsg(s, rw ? "HARD LANDING" : overSea(s, s.x, s.y) ? "DITCHED IN THE SEA" : "CRASHED", false);
      endFlight(s, P_CRASHED);
    }
  }
}

// ---------------- sim rendering ----------------
struct Seg { float x0, y0, x1, y1; uint8_t t; uint16_t c; };
// sprite: tree (triangle + trunk) or cloud (circles)
struct Spr {
  float z;  // depth for sorting
  float a[6];
  float r;
  int16_t ya, yb;
  uint8_t kind, seed;
};
#define MAX_SPR 72
// screen-space triangle of a 3D object (aircraft, buildings) or the own aircraft's ground shadow
struct PTri { int32_t p[3][2]; int16_t ya, yb; uint16_t c; };  // corners in 1/16 px
#define MAX_WORLD_TRI 760
#define MAX_TRI 980
#define MAX_SHADOW 24

// Everything needed to draw one frame, computed once per frame.
struct View {
  int32_t F[3], R[3], U[3];  // camera basis * 256
  int32_t px, py, hq;        // eye position in 1/64 m
  int focal;                // focal length in pixels
  int32_t invA, invH;        // ground detail / haze thresholds
  struct GroundAirport { int32_t x, y; uint8_t id; };
  int32_t bayXq, bayYq;  // the bay's centre (1/64 m) for the ground pass
  bool bayOn, island;
  const Place *place;      // real place being drawn, or null
  int32_t placeXq, placeYq;  // its anchor (1/64 m)
  bool sea;                  // long haul: water between the two coasts (1/64 m)
  int32_t coastSouth, coastNorth;
  int cloudSheet, sheetRatio;  // cloud seen from above: strength 0..32, layer distance / ground distance * 1024
  GroundAirport fields[MAX_AIRPORTS];  // visible runway thresholds in 1/64 m
  int nfields;
  Seg seg[NG * 4];
  int nseg;
  Spr spr[MAX_SPR];
  int nspr;
  PTri shadow[MAX_SHADOW];
  PTri tri[MAX_TRI];  // [0, nworld): airport objects far first; [nworld, ntri): own aircraft
  int nshadow, nworld, ntri;
  bool external;  // chase view: no cockpit reticle
  int surveyScore;
  int16_t surveyX, surveyY;
  bool surveyInFrame;
  bool extraAiming;
  int16_t aimX, aimY;
  bool arrow;
  float ax, ay;  // arrow direction to next target
  // guidance corridor: per station the screen positions of its left and right side markers
  // per station: screen corners of the tunnel frame (TL, TR, BR, BL), size, path direction, distance shade
  struct Chev { float cx[4], cy[4], sz, ux, uy; uint8_t shade; } chev[14];
  int nchev;
  uint8_t onPath;  // 0 inside the corridor (green), 1 near its edge (amber), 2 outside (red)
  bool arrowRed;   // the off-screen arrow points back to the corridor
  float mhx, mhy;  // minimap heading
  char spd[12], alt[12], vs[12], gate[24], hint[36], end1[16], end2[40], end3[40], clock[24];
  char report[4][40];  // flight report at the stand: route, time and passengers, landing, fuel and comfort
  uint8_t reportStars;
  // night: point lights (stars, runway/taxiway lights) drawn on the ground; nav lights drawn last
  struct Light { int16_t x, y; uint16_t c; uint8_t sz; };
  Light glow[440], nav[40];
  // Board position of a pixel: column = a / w, row = b / w, each linear in x and y (constant, per x, per y; half pixels).
  struct TaxiSign { int64_t a[3], b[3], w[3]; int16_t x0, x1, y0, y1; const char *label; } taxiSigns[6];
  int taxiSignCount;
  struct Tag { int16_t x, y; char name[9]; bool lead; } tag[MAX_AIRPORTS * 2];
  int ntag;
  int nglow, nnav;
  bool sunOn;
  int16_t grpStart[96];  // world triangles per object (far first) and each object's distance,
  float grpZ[96];        // so clouds can be drawn in between in the right order
  int ngrp;
  PTri mtn[200], water[140];  // mountains (far first) and lakes/river, drawn just after the ground
  int nmtn, nwater;
  bool stall;        // stall warning (flashing text + shake)
  int nbird;
  struct Bird { int16_t x, y; uint8_t sz; } bird[7];
  bool instr;        // cockpit instruments
  bool hood;
  bool ils;          // an approach is lined up: show the ILS needles
  int8_t ilsLoc, ilsGs;  // needle offsets in px (localizer: left/right, glide slope: up/down)
  bool replay;               // replay playing: its own overlay instead of the HUD
  float tdx[12], tdy[12];    // touchdown ring on screen
  bool tdOn;
  bool deck;      // above the overcast: the "ground" is the cloud top
  bool rain;      // draw rain streaks
  bool snow;      // draw snowflakes
  bool flash;     // lightning this frame
  int boltX;
  uint32_t boltSeed;
  float fog;      // 0..1 inside the cloud layer
  float layerZ;   // height of what the ground pass draws (0, or the cloud top)
  float sunX, sunY, sunR;
  uint16_t sunC;
  const Sim *sim;
};

static const uint16_t SKY_LUT[10] = {
    RGB(190, 215, 235), RGB(165, 205, 240), RGB(140, 195, 245), RGB(115, 182, 245), RGB(95, 170, 245),
    RGB(78, 158, 242),  RGB(64, 146, 238),  RGB(52, 134, 232),  RGB(42, 122, 225),  RGB(34, 110, 216)};

// One step of the sim, then the sounds that step calls for: gear, touchdown, crash, height call-outs, warnings.
static void simStep(Sim &s, float inR, float inP, float dt) {
  const float gear = s.gear, above = s.h - terrainHeight(s, s.x, s.y);
  const int landings = s.cntLanding, crashes = s.cntCrash;
  const bool flying = s.phase == P_AIR;
  simStepCore(s, inR, inP, dt);
  if (s.replay) { s.sound = 0; return; }
  if (s.cntCrash > crashes) s.sound |= 1u << SND_CRASH;
  else if (s.cntLanding > landings) s.sound |= 1u << (s.tdVs < -2.5f ? SND_HARD : SND_TOUCHDOWN);
  if (flying && s.phase == P_AIR) {
    if ((gear < 1 && s.gear >= 1) || (gear > 0 && s.gear <= 0)) s.sound |= 1u << SND_GEAR;  // locked down or up
    if (s.vs < -0.3f && s.gear > 0.5f) {  // on the way down to land: 50, 30 and 10 feet
      const float now = s.h - terrainHeight(s, s.x, s.y);
      static constexpr float CALL[3] = {15.2f, 9.1f, 3.0f};
      for (int k = 0; k < 3; k++)
        if (above > CALL[k] && now <= CALL[k]) s.sound |= 1u << (SND_CALL_50 + k);
    }
    if (failureLive(s)) s.sound |= 1u << SND_ALARM;  // raised every step until the crew deals with it
  }
}

// Forward/right/up unit vectors for a yaw/pitch/bank attitude.
static void attitudeBasis(float yaw, float pitch, float bank, float F[3], float R[3], float U[3]) {
  float cy = cosf(yaw), sy = sinf(yaw), cp = cosf(pitch), sp = sinf(pitch);
  float cb = cosf(bank), sb = sinf(bank);
  float R0[3] = {cy, -sy, 0}, U0[3] = {-sp * sy, -sp * cy, cp};
  F[0] = cp * sy; F[1] = cp * cy; F[2] = sp;
  for (int i = 0; i < 3; i++) {
    R[i] = R0[i] * cb - U0[i] * sb;
    U[i] = U0[i] * cb + R0[i] * sb;
  }
}

// Airliner model (twin-jet, ~33 m long, 34 m span): white body, grey belly, red tail.
// Body frame: f forward, r right, u up, metres from the ground point under the wheels.
// Built once into a vertex list + faces. One-sided (culled) faces form the closed hull and engines;
// two-sided faces (wings, tailplane, fin) pick their colour from the side you see. Decals (windows)
// draw right after their parent face.
struct MFace { uint8_t n, v[4], parent; bool cull, shadow; int8_t hint[3]; uint16_t cf, cb; };
#define MAXV 128
#define MAXF 96
struct AircraftMesh {
  MFace faces[MAXF];
  int verticesUsed, facesUsed;
  int coreVertices, coreFaces;  // everything before the engines (used for far-away aircraft)
  int16_t vq[MAXV][3];          // vertices in 1/16 m
};

static const AircraftMesh &aircraftMesh(uint8_t id) {
  static AircraftMesh meshes[PLANE_COUNT];
  AircraftMesh &mesh = meshes[id];
  if (mesh.verticesUsed) return mesh;
  static float vertices[MAXV][3];  // metres, only while a mesh is being built
  const Plane &plane = PLANES[id];
  const bool prop = id == TURBOPROP || id == SEAPLANE, wide = id == WIDEBODY;
  const bool rear = id == BUSINESS_JET, cargo = id == CARGO_JET;
  auto V = [&](float f, float r, float u) {
    auto &vertex = vertices[mesh.verticesUsed];
    vertex[0] = f; vertex[1] = r; vertex[2] = u;
    return (uint8_t)mesh.verticesUsed++;
  };
  auto Fc = [&](int n, const uint8_t *v, int hf, int hr, int hu, uint16_t cf, uint16_t cb, bool cull, bool shadow,
                int parent = 255) {
    MFace &F = mesh.faces[mesh.facesUsed];
    F.n = n; memcpy(F.v, v, n); F.parent = parent; F.cull = cull; F.shadow = shadow;
    F.hint[0] = hf; F.hint[1] = hr; F.hint[2] = hu; F.cf = cf; F.cb = cb;
    return mesh.facesUsed++;
  };
  struct Ring { uint8_t lb, rb, rt, lt; };
  auto ring = [&](float f, float rc, float hw, float ub, float ut) {
    return Ring{V(f, rc - hw, ub), V(f, rc + hw, ub), V(f, rc + hw, ut), V(f, rc - hw, ut)};
  };
  // connect two rings with 4 quads (top, sides, bottom); returns index of the right side face
  auto tube = [&](Ring A, Ring B, uint16_t top, uint16_t side, uint16_t bot, bool shadow) {
    uint8_t q[4];
    q[0] = A.lb; q[1] = A.rb; q[2] = B.rb; q[3] = B.lb; Fc(4, q, 0, 0, -1, bot, bot, true, shadow);
    q[0] = A.rb; q[1] = A.rt; q[2] = B.rt; q[3] = B.rb; int right = Fc(4, q, 0, 1, 0, side, side, true, false);
    q[0] = A.rt; q[1] = A.lt; q[2] = B.lt; q[3] = B.rt; Fc(4, q, 0, 0, 1, top, top, true, false);
    q[0] = A.lt; q[1] = A.lb; q[2] = B.lb; q[3] = B.lt; Fc(4, q, 0, -1, 0, side, side, true, false);
    return right;
  };
  const uint16_t WHITE = RGB(250, 250, 250), SIDE = RGB(226, 228, 233), BELLY = RGB(165, 170, 178),
                 RED = plane.tail, DRED = plane.tailShade, WING = RGB(208, 211, 217), WINGB = RGB(150, 155, 163),
                 GLASS = RGB(30, 40, 58), WIN = RGB(70, 80, 95), ENG = RGB(232, 232, 236), ENGS = RGB(205, 207, 213),
                 INTAKE = RGB(35, 35, 40);
  if (id == GLIDER) {  // slim pod and boom, glass canopy, long thin wings, T-tail
    uint8_t gq[4];
    Ring R1 = ring(2.0f, 0, 0.32f, 0.6f, 1.25f), R2 = ring(0.3f, 0, 0.38f, 0.55f, 1.35f), R3 = ring(-1.5f, 0, 0.26f, 0.7f, 1.2f),
         R4 = ring(-6.0f, 0, 0.09f, 0.95f, 1.1f);
    uint8_t tip = V(2.9f, 0, 0.95f);
    const uint8_t r1[4] = {R1.lb, R1.rb, R1.rt, R1.lt};
    for (int k = 0; k < 4; k++) {
      uint8_t t3[3] = {r1[k], r1[(k + 1) & 3], tip};
      Fc(3, t3, 1, k == 1 ? 1 : k == 3 ? -1 : 0, k == 0 ? -1 : k == 2 ? 1 : 0, k == 2 ? GLASS : WHITE, WHITE, true, false);
    }
    tube(R1, R2, GLASS, WHITE, BELLY, false);
    tube(R2, R3, WHITE, SIDE, BELLY, true);
    tube(R3, R4, WHITE, SIDE, BELLY, false);
    for (int sd = -1; sd <= 1; sd += 2) {
      gq[0] = V(0.9f, sd * 0.35f, 1.25f); gq[1] = V(0.35f, sd * 9.0f, 1.5f); gq[2] = V(-0.25f, sd * 9.0f, 1.5f); gq[3] = V(-0.45f, sd * 0.35f, 1.25f);
      Fc(4, gq, 0, 0, 1, WHITE, WINGB, false, true);
      gq[0] = V(0.35f, sd * 8.2f, 1.47f); gq[1] = V(0.35f, sd * 9.0f, 1.5f); gq[2] = V(-0.25f, sd * 9.0f, 1.5f); gq[3] = V(-0.25f, sd * 8.2f, 1.47f);
      Fc(4, gq, 0, 0, 1, RED, DRED, false, false, mesh.facesUsed - 1 >= 0 ? 255 : 255);  // red wingtips
      gq[0] = V(-5.55f, sd * 1.4f, 2.4f); gq[1] = V(-5.55f, 0, 2.4f); gq[2] = V(-6.25f, 0, 2.4f); gq[3] = V(-6.25f, sd * 1.4f, 2.4f);
      Fc(4, gq, 0, 0, 1, WHITE, WINGB, false, false);
    }
    gq[0] = V(-5.0f, 0, 1.08f); gq[1] = V(-6.1f, 0, 1.05f); gq[2] = V(-6.3f, 0, 2.4f); gq[3] = V(-5.6f, 0, 2.4f);
    Fc(4, gq, 0, 1, 0, RED, DRED, false, false);
    mesh.coreVertices = mesh.verticesUsed;
    mesh.coreFaces = mesh.facesUsed;
    for (int k = 0; k < mesh.verticesUsed; k++)
      for (int c = 0; c < 3; c++) mesh.vq[k][c] = (int16_t)lroundf(vertices[k][c] * 16);
    return mesh;
  }
  if (id == HELICOPTER) {  // rounded cabin, glass bubble nose, engine cowling, tapered boom, fin + tailplane, wheel fairings
    uint8_t hq[4];
    const uint16_t BODY = RED, BODYD = DRED, BELLYC = RGB(70, 72, 80), GL = RGB(40, 60, 85), GLL = RGB(70, 100, 130),
                   METAL = RGB(60, 62, 68);
    // 8-sided ring: centre height zc, radius r, squashed sideways by sx
    auto oring = [&](float f, float r, float zc, float sx) {
      uint8_t first = 0;
      for (int k = 0; k < 8; k++) {
        float a = k * 0.7854f + 0.3927f;
        uint8_t i = V(f, cosf(a) * r * sx, zc + sinf(a) * r);
        if (k == 0) first = i;
      }
      return first;
    };
    // join two 8-rings; glassTop: upper faces are glass (cockpit)
    auto tube8 = [&](uint8_t A, uint8_t B, bool glassTop, bool shadow) {
      for (int k = 0; k < 8; k++) {
        int k1 = (k + 1) & 7;
        float am = (k + 0.5f) * 0.7854f + 0.3927f, cz = cosf(am), sz = sinf(am);
        hq[0] = A + k; hq[1] = A + k1; hq[2] = B + k1; hq[3] = B + k;
        uint16_t c = sz > 0.5f ? BODY : sz < -0.5f ? BELLYC : BODYD;
        if (glassTop && sz > -0.35f) c = sz > 0.5f ? GLL : GL;
        Fc(4, hq, 0, (int)lroundf(cz * 3), (int)lroundf(sz * 3), c, c, true, shadow && sz < -0.5f);
      }
    };
    uint8_t N1 = oring(3.4f, 0.55f, 1.75f, 1.0f), N2 = oring(2.6f, 1.05f, 1.75f, 1.0f), C1 = oring(1.4f, 1.25f, 1.8f, 0.95f);
    uint8_t C2 = oring(-1.6f, 1.2f, 1.85f, 0.95f), T0 = oring(-2.8f, 0.55f, 2.25f, 1.0f), T1 = oring(-9.0f, 0.18f, 2.55f, 1.0f);
    uint8_t tip = V(3.9f, 0, 1.7f);
    for (int k = 0; k < 8; k++) {  // glass bubble nose
      int k1 = (k + 1) & 7;
      float am = (k + 0.5f) * 0.7854f + 0.3927f;
      uint8_t t3[3] = {(uint8_t)(N1 + k), (uint8_t)(N1 + k1), tip};
      Fc(3, t3, 2, (int)lroundf(cosf(am) * 2), (int)lroundf(sinf(am) * 2), sinf(am) < -0.5f ? BELLYC : GL, GL, true, false);
    }
    tube8(N1, N2, true, false);
    tube8(N2, C1, true, false);
    tube8(C1, C2, false, true);
    tube8(C2, T0, false, false);
    tube8(T0, T1, false, false);
    // engine cowling on the roof
    Ring E0 = ring(0.9f, 0, 0.55f, 2.75f, 3.35f), E1 = ring(-2.2f, 0, 0.45f, 2.75f, 3.2f);
    tube(E0, E1, BODY, BODYD, BODYD, false);
    hq[0] = E0.lb; hq[1] = E0.rb; hq[2] = E0.rt; hq[3] = E0.lt; Fc(4, hq, 1, 0, 0, METAL, METAL, true, false);
    hq[0] = E1.lb; hq[1] = E1.lt; hq[2] = E1.rt; hq[3] = E1.rb; Fc(4, hq, -1, 0, 0, METAL, METAL, true, false);
    // fin and tailplane
    hq[0] = V(-8.1f, 0, 2.45f); hq[1] = V(-9.3f, 0, 2.45f); hq[2] = V(-9.8f, 0, 4.1f); hq[3] = V(-9.0f, 0, 4.1f);
    Fc(4, hq, 0, 1, 0, BODY, BODYD, false, false);
    hq[0] = V(-7.0f, -1.5f, 2.4f); hq[1] = V(-7.0f, 1.5f, 2.4f); hq[2] = V(-7.8f, 1.5f, 2.4f); hq[3] = V(-7.8f, -1.5f, 2.4f);
    Fc(4, hq, 0, 0, 1, BODY, BODYD, false, true);
    // Small fairings at the main gear mounts.
    for (int side : {-1, 1}) {
      Ring front = ring(-0.3f, side * 1.15f, 0.46f, 0.78f, 1.38f);
      Ring rear = ring(-2.35f, side * 1.15f, 0.28f, 0.97f, 1.4f);
      tube(front, rear, BODY, BODYD, BELLYC, false);
    }
    mesh.coreVertices = mesh.verticesUsed;
    mesh.coreFaces = mesh.facesUsed;
    for (int k = 0; k < mesh.verticesUsed; k++)
      for (int c = 0; c < 3; c++) mesh.vq[k][c] = (int16_t)lroundf(vertices[k][c] * 16);
    return mesh;
  }
  // hull
  float hullWidth = wide || cargo ? 2.65f : rear ? 1.55f : 1.9f;
  float top = wide || cargo ? 6.4f : 5.4f;
  Ring N2 = ring(15.6f, 0, cargo ? 1.75f : 0.9f, 2.3f, cargo ? 5.2f : 4.3f),
       N1 = ring(11, 0, hullWidth, 1.6f, top), B1 = ring(-8, 0, hullWidth, 1.6f, top),
       T1 = ring(-16, 0, 0.35f, 4.7f, 5.4f);
  uint8_t tip = V(rear ? 19 : 17.2f, 0, cargo ? 4.1f : 3.1f);
  uint8_t t3[3];
  t3[0] = N2.lb; t3[1] = N2.rb; t3[2] = tip; Fc(3, t3, 1, 0, -1, BELLY, BELLY, true, false);
  t3[0] = N2.rb; t3[1] = N2.rt; t3[2] = tip; Fc(3, t3, 1, 1, 0, SIDE, SIDE, true, false);
  t3[0] = N2.rt; t3[1] = N2.lt; t3[2] = tip; Fc(3, t3, 1, 0, 1, WHITE, WHITE, true, false);
  t3[0] = N2.lt; t3[1] = N2.lb; t3[2] = tip; Fc(3, t3, 1, -1, 0, SIDE, SIDE, true, false);
  tube(N2, N1, WHITE, SIDE, BELLY, false);
  int noseTop = mesh.facesUsed - 2;
  int bodyR = tube(N1, B1, WHITE, SIDE, BELLY, true);
  tube(B1, T1, RED, SIDE, BELLY, false);  // the red tail wraps over the rear fuselage
  uint8_t q[4] = {T1.lb, T1.lt, T1.rt, T1.rb};
  Fc(4, q, -1, 0, 0, SIDE, SIDE, true, false);
  // windshield on the nose top, passenger windows along both sides
  float glassBack = top + (4.3f - top) * 2.1f / 4.6f + 0.06f;
  float glassFront = top + (4.3f - top) * 4.1f / 4.6f + 0.06f;
  if (cargo) {
    glassBack = top + (5.2f - top) * 2.1f / 4.6f + 0.06f;
    glassFront = top + (5.2f - top) * 4.1f / 4.6f + 0.06f;
  }
  q[0] = V(13.1f, 1.2f, glassBack); q[1] = V(15.1f, 0.85f, glassFront);
  q[2] = V(15.1f, -0.85f, glassFront); q[3] = V(13.1f, -1.2f, glassBack);
  Fc(4, q, 0, 0, 1, GLASS, GLASS, true, false, noseTop);
  if (!cargo) {
    for (int sd : {-1, 1}) {
      float r = sd * (hullWidth + 0.02f);
      q[0] = V(rear ? 4 : 10, r, 4.1f); q[1] = V(rear ? 4 : 10, r, 4.5f);
      q[2] = V(-7, r, 4.5f); q[3] = V(-7, r, 4.1f);
      int parent = sd > 0 ? bodyR : bodyR + 2;
      Fc(4, q, 0, sd, 0, WIN, WIN, true, false, parent);
      if (wide) {
        q[0] = V(8, r, 5.3f); q[1] = V(8, r, 5.66f);
        q[2] = V(-7, r, 5.66f); q[3] = V(-7, r, 5.3f);
        Fc(4, q, 0, sd, 0, WIN, WIN, true, false, parent);
      }
    }
  }
  // High wings for the Twin Otter and BAe 146. Others mount lower on the fuselage.
  float wingZ = id == SEAPLANE || cargo ? top - 0.45f : id == TURBOPROP ? 3.05f : 2.0f;
  float wingTip = prop ? 2 : cargo ? -2 : rear ? -9 : -5;
  float wingBack = prop ? -1 : cargo ? -6 : wingTip - 2.5f;
  float tailZ = prop || rear || cargo ? 11.8f : 5.0f;
  for (int sd : {-1, 1}) {
    float tipSpan = id == TWINJET ? 14.6f : 17.0f;
    uint8_t leading = V(wingTip, sd * tipSpan, wingZ + 1.2f);
    uint8_t trailing = V(wingBack, sd * tipSpan, wingZ + 1.2f);
    q[0] = V(4, sd * hullWidth, wingZ); q[1] = leading;
    q[2] = trailing; q[3] = V(cargo ? -5 : -2.5f, sd * hullWidth, wingZ);
    Fc(4, q, 0, 0, 1, WING, WINGB, false, true);
    if (id == TWINJET) {  // 787 curved raked extensions
      q[0] = leading; q[1] = V(wingTip - 3.4f, sd * 18.25f, wingZ + 2.15f);
      q[2] = V(wingBack - 1.25f, sd * 18.25f, wingZ + 2.15f); q[3] = trailing;
      Fc(4, q, 0, 0, 1, WING, WINGB, false, true);
    } else if (rear || wide) {  // Learjet winglets and A380 upper/lower tip fences
      q[0] = leading; q[1] = V(wingTip - 1.0f, sd * (rear ? 18.1f : 17.25f), wingZ + (rear ? 4.25f : 3.55f));
      q[2] = V(wingBack - 0.22f, sd * (rear ? 18.1f : 17.25f), wingZ + (rear ? 4.25f : 3.55f)); q[3] = trailing;
      Fc(4, q, 0, sd, 0, SIDE, WINGB, false, false);
      if (wide) {
        uint8_t lower[] = {leading, V(wingBack - 0.25f, sd * 17.2f, wingZ + 0.08f), trailing};
        Fc(3, lower, 0, sd, 0, SIDE, WINGB, false, false);
      }
    }
    float tailRoot = tailZ > 10 ? -14.4f : -11.5f;
    q[0] = V(tailRoot, 0, tailZ); q[1] = V(-15.5f, sd * 6.5f, tailZ + 0.4f);
    q[2] = V(-17.2f, sd * 6.5f, tailZ + 0.4f); q[3] = V(-17, 0, tailZ);
    Fc(4, q, 0, 0, 1, WING, WINGB, false, true);
  }
  q[0] = V(-10, 0, 5.4f); q[1] = V(-16.2f, 0, 5.4f); q[2] = V(-17, 0, 12); q[3] = V(-14.3f, 0, 12);
  Fc(4, q, 0, 1, 0, RED, DRED, false, false);
  auto engine = [&](float f, float r, float z, float radius) {
    Ring front = ring(f, r, radius, z - radius, z + radius);
    Ring back = ring(f - 5, r, radius * 0.74f, z - radius * 0.74f, z + radius * 0.74f);
    tube(front, back, ENG, ENGS, BELLY, false);
    q[0] = front.lb; q[1] = front.rb; q[2] = front.rt; q[3] = front.lt;
    Fc(4, q, 1, 0, 0, INTAKE, INTAKE, true, false);
    q[0] = back.lb; q[1] = back.lt; q[2] = back.rt; q[3] = back.rb;
    Fc(4, q, -1, 0, 0, INTAKE, INTAKE, true, false);
  };
  if (id == SEAPLANE)  // floats under the hull
    for (int sd = -1; sd <= 1; sd += 2) {
      Ring A = ring(9, sd * 3.6f, 0.55f, -0.6f, 0.4f), B = ring(-7, sd * 3.6f, 0.4f, -0.4f, 0.4f);
      tube(A, B, WHITE, SIDE, BELLY, true);
      q[0] = V(3, sd * 3.6f, 0.4f); q[1] = V(2, sd * 3.6f, 0.4f); q[2] = V(2, sd * 1.6f, 1.6f); q[3] = V(3, sd * 1.6f, 1.6f);
      Fc(4, q, 1, 0, 0, SIDE, SIDE, false, false);
    }
  mesh.coreVertices = mesh.verticesUsed;
  mesh.coreFaces = mesh.facesUsed;
  for (int sd : {-1, 1}) {
    if (prop) {
      float r = sd * 6.2f;
      engine(6.4f, r, wingZ, 0.75f);
      q[0] = V(6.7f, r - 0.24f, wingZ - 3); q[1] = V(7.7f, r - 0.24f, wingZ + 3);
      q[2] = V(7.7f, r + 0.24f, wingZ + 3); q[3] = V(6.7f, r + 0.24f, wingZ - 3);
      Fc(4, q, 1, 0, 0, RED, DRED, false, false);
      q[0] = V(7.1f, r - 3, wingZ - 0.24f); q[1] = V(7.1f, r + 3, wingZ - 0.24f);
      q[2] = V(7.5f, r + 3, wingZ + 0.24f); q[3] = V(7.5f, r - 3, wingZ + 0.24f);
      Fc(4, q, 1, 0, 0, RED, DRED, false, false);
    } else if (rear) {
      engine(-7.2f, sd * 2.55f, 5, 1.1f);
    } else {
      engine(5.5f, sd * 6.2f, cargo ? wingZ - 1.5f : 1.4f, wide || cargo ? 1.25f : 0.95f);
      if (wide || cargo)
        engine(wide ? 1.5f : 3.0f, sd * 11.2f, cargo ? wingZ - 1.0f : 1.55f, 1.05f);
    }
  }
  for (int k = 0; k < mesh.verticesUsed; k++)
    for (int c = 0; c < 3; c++) mesh.vq[k][c] = (int16_t)lroundf(vertices[k][c] * 16);
  return mesh;
}


enum : uint8_t { CAM_REPLAY = CAM_COUNT };
static const char *const REPLAY_CAMS[] = {"RUNWAY", "TOWER", "FLYBY", "WING"};
constexpr int REPLAY_CAM_COUNT = sizeof REPLAY_CAMS / sizeof REPLAY_CAMS[0];
static const Sim &replaySim(const Sim &s0) {
  static Sim t;
  t = s0;
  float pos = (s0.recN - 1) * s0.replayT / s0.replayLen;  // sample index in the recording, oldest = 0
  int i0 = (int)pos, i1 = i0 + 1 < s0.recN ? i0 + 1 : i0;
  float f = pos - i0;
  if (s0.director && i0 * 0.1f < s0.directorCut && i1 * 0.1f >= s0.directorCut) i1 = i0;
  const Sim::Rec &a = s0.rec[(s0.recHead - s0.recN + i0 + 400) % 200], &b = s0.rec[(s0.recHead - s0.recN + i1 + 400) % 200];
  t.x = a.x + (b.x - a.x) * f; t.y = a.y + (b.y - a.y) * f; t.h = a.h + (b.h - a.h) * f;
  if (fabsf(wrapPi(b.yaw - a.yaw)) > 2 && fabsf(wrapPi(b.bank - a.bank)) > 2) f = f < 0.5f ? 0 : 1;  // went over the top between samples
  t.yaw = a.yaw + wrapPi(b.yaw - a.yaw) * f;
  t.pitch = a.pitch + (b.pitch - a.pitch) * f;
  t.bank = a.bank + wrapPi(b.bank - a.bank) * f;
  t.gear = a.gear + (b.gear - a.gear) * f;
  t.flaps = (a.flaps + (b.flaps - a.flaps) * f) * 0.01f;
  t.spoilers = (a.spoilers + (b.spoilers - a.spoilers) * f) * 0.01f;
  t.phase = a.rollout ? P_ROLLOUT : P_AIR;
  t.cam = CAM_REPLAY;
  return t;
}

// Trucks go up and down the service road behind the stands.
static void apronVehicle(const AirportLayout &field, float clock, int ap, int k, float &x, float &y) {
  float len = field.apronNorth - field.apronSouth - 80, p = fmodf(clock * 6 + k * 290 + ap * 77, 2 * len);
  x = field.taxi + TAXI_HALF + (p < len ? 18 : 24);
  y = field.apronSouth + 40 + (p < len ? p : 2 * len - p);
}

static void simView(const Sim &s0, View &v) {
  const Sim &s = s0.replay ? replaySim(s0) : s0;
  const Landscape &land = LOCATIONS[s.location];
  const bool city = s.location == LOC_CITY;
  float F[3], R[3], U[3], PF[3], PR[3], PU[3];
  attitudeBasis(s.yaw, s.pitch, s.bank, PF, PR, PU);  // the aircraft's own axes
  const Plane &plane = PLANES[s.plane];
  float ex = s.x, ey = s.y, ez = s.h + EYE * plane.height;
  v.external = s.cam != CAM_COCKPIT;
  v.stall = !s0.replay && s.phase == P_AIR && s.plane != HELICOPTER && s.v < plane.rotate - 8 - 6 * s.gear + 3;
  float shake = v.stall ? sinf(s.clockT * 37) * 0.006f : 0, shake2 = v.stall ? sinf(s.clockT * 29 + 1) * 0.006f : 0;
  if (!v.external) {
    // The pilot's eye: metres forward of the aircraft origin, right of its centreline and above the wheels.
    static constexpr float SEAT[PLANE_COUNT][3] = {{13.5f, -1.1f, 4.7f}, {9.5f, -0.5f, 3.2f}, {20, -1.1f, 6.8f}, {8, -0.5f, 2.4f},
                                                   {13, -0.7f, 3.9f},    {5, -0.5f, 2.8f},    {2.6f, 0.5f, 2.1f}, {1.2f, 0, 1.4f}};
    const float *seat = SEAT[s.plane];
    ex = s.x + seat[0] * PF[0] + seat[1] * PR[0] + seat[2] * PU[0];
    ey = s.y + seat[0] * PF[1] + seat[1] * PR[1] + seat[2] * PU[1];
    ez = fmaxf(s.h + 1.4f, s.h + seat[0] * PF[2] + seat[1] * PR[2] + seat[2] * PU[2]);
    attitudeBasis(s.yaw + shake, s.pitch + shake2, s.bank, F, R, U);
  } else if (s.cam == CAM_PHOTO) {  // slow orbit round the aircraft, no HUD
    float sc = fmaxf(plane.length, plane.span) * (s.plane == HELICOPTER ? 0.4f : 1), a = s.clockT * 0.15f;
    ex = s.x + sinf(a) * 70 * sc; ey = s.y + cosf(a) * 70 * sc; ez = fmaxf(2, s.h + 4 + 14 * sc);
    float tx = s.x - ex, ty = s.y - ey, tz = s.h + 3 - ez;
    attitudeBasis(atan2f(tx, ty), atan2f(tz, hypotf(tx, ty)), 0, F, R, U);
  } else if (s.spotting) {
    const Airport &a = s.airports[s.ap];
    const AirportLayout &field = AIRPORT_LAYOUTS[s.ap];
    ex = a.x + field.towerX - 7;
    ey = a.y + field.towerY;
    ez = field.towerHeight + 4;
    attitudeBasis(s.spotYaw, s.spotPitch, 0, F, R, U);
  } else if (s.cam == CAM_REPLAY) {
    const Airport &a = s.airports[s.ap];
    if (s.replayCam == 3) {
      float f[3], r[3], u[3];
      attitudeBasis(s.yaw, s.pitch, s.bank, f, r, u);
      float span = 31 * plane.span;
      ex = s.x + span * r[0] - 7 * f[0];
      ey = s.y + span * r[1] - 7 * f[1];
      ez = fmaxf(1.5f, s.h + span * r[2] - 7 * f[2] + 4);
      float tx = s.x + 26 * f[0] - ex, ty = s.y + 26 * f[1] - ey;
      attitudeBasis(atan2f(tx, ty), atan2f(s.h + 26 * f[2] + 4 - ez, hypotf(tx, ty)), s.bank * 0.5f, F, R, U);
    } else {
      if (s.director && missionIs(s, M_AIRSHOW) && s.replayCam != 1) {
        ex = SHOW_X + 70; ey = SHOW_Y - 305; ez = terrainHeight(s, ex, ey) + 13;
      } else if (s.director && s.replayCam != 1 && (s.replayT < s.directorCut || !s.directorHasTouch)) {
        float side = s.replayCam == 1 ? -1 : 1;
        ex = s.x + 64 * side; ey = s.y - 90; ez = s.h + (s.replayCam == 2 ? 32 : 12);
      } else if (s.replayCam == 1) {
        const AirportLayout &field = AIRPORT_LAYOUTS[s.ap];
        ex = a.x + field.towerX - 7; ey = a.y + field.towerY; ez = field.towerHeight + 4;
      } else if (s.replayCam == 2) {
        float dir = cosf(s.yaw) < 0 ? -1 : 1;
        ex = s.tdWX - 140; ey = s.tdWY + 160 * dir; ez = 27;
      } else {
        ex = a.x + RWY_HW + 55; ey = s.tdWY - 40; ez = 9;
      }
      float tx = s.x - ex, ty = s.y - ey, tz = s.h + 3 - ez;
      attitudeBasis(atan2f(tx, ty), atan2f(tz, hypotf(tx, ty)), 0, F, R, U);
    }
  } else {
    // Chase: behind and above along the flight path, wings-level camera so you see the plane bank.
    float dist = s.cam == CAM_CHASE ? 52 : 120, up = s.cam == CAM_CHASE ? 13 : 32;
    // past vertical the camera keeps following round the loop: pitch carried beyond 90 degrees on the old heading
    const float fullPitch = s.viewFlip ? (float)M_PI - s.pitch : s.pitch;
    float cpitch = fullPitch - 0.075f * sinf(2 * fullPitch);  // 0.85 of the pitch near level, in step again when inverted
    float cameraYaw = (s.viewFlip ? s.yaw - (float)M_PI : s.yaw) + s.camOrbit;
    float back[3] = {sinf(cameraYaw) * cosf(cpitch), cosf(cameraYaw) * cosf(cpitch), sinf(cpitch)};
    dist *= fmaxf(plane.length, plane.span) * (s.plane == HELICOPTER ? 0.4f : s.plane == GLIDER ? 0.55f : 1);
    up *= plane.height;
    ex = s.x - back[0] * dist;
    ey = s.y - back[1] * dist;
    ez = s.h + 4 - back[2] * dist + up;
    if (ez < 1.5f) ez = 1.5f;
    // aim a little above the plane so it sits just below the screen centre
    float tx = s.x - ex, ty = s.y - ey, tz = s.h + 4 + up * 0.35f - ez;
    const float steep = fminf(1, fmaxf(0, (fabsf(s.pitch) * RAD - 45) / 30));
    if (!s.viewFlip && s.viewRoll == 0 && steep == 0) {
      attitudeBasis(atan2f(tx, ty) + shake, atan2f(tz, hypotf(tx, ty)) + shake2, 0, F, R, U);
    } else {
      // Steep or inverted: a wings-level camera would snap round as it passes under the aircraft, so its "up"
      // leans with the loop instead (blended in from 45 degrees of pitch).
      const float blend = s.viewFlip || s.viewRoll != 0 ? 1 : steep * steep * (3 - 2 * steep);
      float hint[3] = {-sinf(fullPitch) * sinf(cameraYaw) * blend, -sinf(fullPitch) * cosf(cameraYaw) * blend,
                       1 - blend + cosf(fullPitch) * blend};
      const float tl = sqrtf(tx * tx + ty * ty + tz * tz);
      F[0] = tx / tl; F[1] = ty / tl; F[2] = tz / tl;
      auto cross = [](const float *a, const float *b, float *out) {
        out[0] = a[1] * b[2] - a[2] * b[1]; out[1] = a[2] * b[0] - a[0] * b[2]; out[2] = a[0] * b[1] - a[1] * b[0];
      };
      cross(F, hint, R);
      float rl = sqrtf(R[0] * R[0] + R[1] * R[1] + R[2] * R[2]);
      if (rl < 1e-3f) { R[0] = cosf(cameraYaw); R[1] = -sinf(cameraYaw); R[2] = 0; rl = 1; }
      for (float &c : R) c /= rl;
      cross(R, F, U);
      const float ca = cosf(s.viewRoll), sa = sinf(s.viewRoll);
      for (int k = 0; k < 3; k++) {
        const float r0 = R[k], u0 = U[k];
        R[k] = r0 * ca + u0 * sa;
        U[k] = u0 * ca - r0 * sa;
      }
    }
  }
  for (int i = 0; i < 3; i++) {
    v.F[i] = lroundf(F[i] * 256);
    v.R[i] = lroundf(R[i] * 256);
    v.U[i] = lroundf(U[i] * 256);
  }
  int focal = FOCAL;
  if (s.replay && s.director && missionIs(s, M_AIRSHOW)) {
    float dx = s.x - ex, dy = s.y - ey, dz = s.h - ez;
    focal = (int)fminf(680, fmaxf(310, sqrtf(dx*dx + dy*dy + dz*dz) * 1.25f));
  }
  v.focal = focal;
  float eye = ez;
  v.px = lroundf(ex * 64);
  v.py = lroundf(ey * 64);
  v.hq = lroundf(eye * 64);
  v.place = placeOf(s);
  v.placeXq = (int32_t)(s.placeX * 64);
  v.placeYq = (int32_t)(s.placeY * 64);
  v.bayOn = s.nlakes > 0 && hypotf(s.bayX - ex, s.bayY - ey) < BAY_R + 4000;
  v.bayXq = (int32_t)(s.bayX * 64);
  v.bayYq = (int32_t)(s.bayY * 64);
  v.island = fullMap(s);
  v.sea = s.longHaul;
  v.coastSouth = (int32_t)(COAST * 64);
  v.coastNorth = (int32_t)((s.airports[1].y - COAST) * 64);
  v.cloudSheet = s.longHaul ? (int)fmaxf(0, fminf(30, (ez - 1500) / 60)) : 0;
  v.sheetRatio = (int)(1024 * (1 - 900 / fmaxf(1000, ez)));
  // only airports near enough to show up before the haze are checked per pixel
  v.nfields = 0;
  for (int ap = 0; ap < airportCount(s); ap++) {
    const Airport &a = s.airports[ap];
    float east = a.x + AIRPORT_LAYOUTS[ap].eastEdge();
    float dx = fmaxf(0, fmaxf(a.x - 400 - ex, ex - east));
    float dy = fmaxf(0, fmaxf(a.y - ey, ey - (a.y + RWY_LEN)));
    const float range = 3200 + fmaxf(0, eye - 1400) * 2;
    if (dx * dx + dy * dy > range * range) continue;
    v.fields[v.nfields++] = {(int32_t)lroundf(a.x * 64), (int32_t)lroundf(a.y * 64), uint8_t(ap)};
  }
  // inv = hq*4096/-rz ~= 6.4 * ground distance (m). Checker detail out to where a pixel spans half a tile.
  v.invA = lroundf(6.4f * sqrtf(2560 * eye));
  v.invH = lroundf(6.4f * (2600 + fmaxf(0, eye - 1400) * 1.65f));
  if (s.longHaul)  // much clearer from high up, but never so far that both coasts show
    v.invH = lroundf(6.4f * fminf(s.airports[1].y * 0.5f - COAST - 2500, 2600 + fmaxf(0, eye - 400) * 5));
  v.sim = &s;

  profMark(0);
  // ---- time of day: palette, sun/moon, clock
  {
    float e = sinf(2 * (float)M_PI * (s.tod - 0.25f));  // sun elevation, -1..1 (0 at 6:00 and 18:00)
    auto smooth = [](float a, float b, float x) { float t = fminf(1, fmaxf(0, (x - a) / (b - a))); return t * t * (3 - 2 * t); };
    float day = smooth(-0.12f, 0.18f, e);
    int D = (int)(day * 256), K = (int)(fmaxf(0, 1 - fabsf(e - 0.02f) / 0.2f) * 200);  // daylight, dusk glow
    static const uint16_t DAY_SKY[10] = {
        RGB(190, 215, 235), RGB(165, 205, 240), RGB(140, 195, 245), RGB(115, 182, 245), RGB(95, 170, 245),
        RGB(78, 158, 242),  RGB(64, 146, 238),  RGB(52, 134, 232),  RGB(42, 122, 225),  RGB(34, 110, 216)};
    for (int i = 0; i < 10; i++) {
      uint16_t night = mix565(RGB(20, 24, 38), RGB(4, 6, 16), i * 28);  // neutral, not purple
      uint16_t c = mix565(night, DAY_SKY[i], D);
      PAL.sky[i] = mix565(c, mix565(RGB(255, 140, 70), RGB(90, 90, 160), i * 28), K * (10 - i) / 10);
    }
    PAL.haze = PAL.sky[0];
    PAL.clock = s.clockT;
    int L = 56 + day * 200;  // ground and objects: 22% at night
    PAL.light = L;
    PAL.night = day < 0.45f;
    PAL.g1 = dim565(land.ground, L); PAL.g2 = dim565(land.lightGround, L);
    PAL.field = dim565(land.field, L);
    PAL.flat = dim565(s.location == LOC_CLASSIC ? RGB(85, 152, 64) : mix565(land.ground, land.lightGround, 128), L);
    PAL.asph = dim565(RGB(70, 70, 75), L + 20 > 256 ? 256 : L + 20); PAL.stripe = dim565(RGB(235, 235, 235), L);
    PAL.taxi = dim565(RGB(100, 100, 106), L); PAL.taxiY = dim565(RGB(235, 190, 25), L);
    PAL.cloudG = dim565(RGB(205, 212, 222), L);
    PAL.cloudW = mix565(dim565(RGB(250, 250, 252), L), RGB(255, 170, 120), K / 2);
    PAL.trunk = dim565(RGB(90, 60, 30), L); PAL.leaf = dim565(land.trees, L);
    // sun by day (orange near the horizon), moon by night; it rises in the east and sets in the west
    float az = 2 * (float)M_PI * (s.tod - 0.25f), sunUp = e > -0.05f;
    float el = sunUp ? asinf(e) : asinf(-e);
    float dx = sunUp ? cosf(az) : -cosf(az);  // east (+x) in the morning
    float dir[3] = {dx * cosf(el), 0.35f * cosf(el), sinf(el)};
    float c0 = dir[0] * R[0] + dir[1] * R[1] + dir[2] * R[2], c1 = dir[0] * U[0] + dir[1] * U[1] + dir[2] * U[2];
    float c2 = dir[0] * F[0] + dir[1] * F[1] + dir[2] * F[2];
    v.sunOn = c2 > 0.1f && el > 0.02f;
    if (v.sunOn) {
      v.sunX = CX + focal * c0 / c2; v.sunY = CY - focal * c1 / c2;
      v.sunR = sunUp ? 9 + 9 * fmaxf(0, 1 - el / 0.25f) : 7;  // bigger near the horizon
      v.sunC = sunUp ? mix565(RGB(255, 250, 220), RGB(255, 150, 60), K) : RGB(225, 230, 240);
    }
    int mins = (int)(s.tod * 24 * 60);
    if (missionIs(s, M_ECLIPSE) && s.extra.toggled) {
      for (int i = 0; i < 10; ++i) PAL.sky[i] = mix565(PAL.sky[i], RGB(19,26,56), 224);
      PAL.haze = PAL.sky[0];
      PAL.g1 = dim565(PAL.g1, 94); PAL.g2 = dim565(PAL.g2, 94);
      PAL.field = dim565(PAL.field, 94); PAL.flat = dim565(PAL.flat, 94);
      PAL.night = true;
      v.sunOn = false;
    }
    const char *conditions = wxLayer(s.weather) && ez >= s.cloudTop ? "ABOVE CLOUDS" :
                             s.weather == WX_FOG && ez >= 520 ? "ABOVE FOG" :
                             s.weather ? WX_NAME[s.weather] : "";
    snprintf(v.clock, sizeof v.clock, "%02d:%02d %s", mins / 60, mins % 60, conditions);

    // weather: grey sky under the overcast, fog inside it, a white deck above it; snow, fog, storms
    v.deck = false;
    v.fog = 0;
    v.layerZ = 0;
    v.rain = v.snow = false;
    v.flash = false;
    uint8_t w = s.weather;
    if (s.season == 1 && (s.location == LOC_CLASSIC || s.location == LOC_ALPINE || s.location == LOC_LAKES)) {  // autumn: golden fields, orange trees
      PAL.g1 = dim565(RGB(150, 130, 55), L); PAL.g2 = dim565(RGB(175, 148, 70), L);
      PAL.field = dim565(RGB(185, 115, 50), L); PAL.flat = dim565(RGB(160, 138, 65), L);
      PAL.leaf = dim565(RGB(200, 95, 30), L);
    } else if (s.season == 3 && (s.location == LOC_CLASSIC || s.location == LOC_ALPINE || s.location == LOC_LAKES)) {  // spring: bright green, yellow rapeseed fields
      PAL.g1 = dim565(RGB(85, 175, 60), L); PAL.g2 = dim565(RGB(115, 198, 80), L);
      PAL.field = dim565(RGB(225, 210, 70), L); PAL.flat = dim565(RGB(105, 185, 72), L);
      PAL.leaf = dim565(RGB(55, 145, 60), L);
    }
    if (w == WX_SNOW || s.season == 2) {  // white countryside (runways stay cleared)
      PAL.g1 = dim565(RGB(228, 232, 240), L); PAL.g2 = dim565(RGB(208, 214, 224), L);
      PAL.field = dim565(RGB(190, 197, 208), L); PAL.flat = dim565(RGB(218, 223, 232), L);
      PAL.leaf = dim565(RGB(45, 80, 60), L);
    }
    if (wxLayer(w)) {
      float base = s.cloudBase, top = s.cloudTop;
      v.fog = fminf(fminf(1, (ez - base + 25) / 50), fminf(1, (top - ez) / 25));
      v.fog = fmaxf(0, v.fog);
      uint16_t grey = dim565(w == WX_STORM ? RGB(95, 100, 112) : w == WX_RAIN ? RGB(150, 155, 165)
                             : w == WX_SNOW ? RGB(200, 204, 212) : RGB(185, 190, 198), L);
      if (ez < top) {  // under (or in) the layer: overcast sky, no sun
        for (int i = 0; i < 10; i++) PAL.sky[i] = mix565(PAL.sky[i], grey, 220);
        PAL.haze = PAL.sky[0];
        v.sunOn = false;
        float echo = weatherEcho(s, s.x, s.y);
        v.rain = (w == WX_RAIN || w == WX_STORM) && echo > 0.08f && ez < base + 40;
        v.snow = w == WX_SNOW && echo > 0.08f && ez < base + 40;
      } else {  // above it: bright cloud deck instead of the ground
        v.deck = true;
        v.layerZ = top;
      }
      if (v.fog > 0) {
        uint16_t fogC = dim565(RGB(200, 204, 210), L);
        for (int i = 0; i < 10; i++) PAL.sky[i] = mix565(PAL.sky[i], fogC, (int)(v.fog * 256));
        PAL.haze = mix565(PAL.haze, fogC, (int)(v.fog * 256));
      }
      PAL.cloudW = dim565(RGB(245, 246, 250), L);  // the deck colour
      PAL.cloudG = dim565(RGB(215, 220, 228), L);
      // thunderstorm: lightning every few seconds lights everything up for a moment
      if (w == WX_STORM && !v.deck && weatherEcho(s, s.x, s.y) > 0.38f) {
        float t = s.gustT;
        uint32_t n = (uint32_t)(t / 5.0f);
        float at = (hash2(n, 3, 11) % 1000) / 1000.0f * 4.0f;  // somewhere in each 5 s window
        float ph = fmodf(t, 5.0f) - at;
        if (ph > 0 && ph < 0.22f && !(ph > 0.07f && ph < 0.12f)) {  // double flicker
          v.flash = true;
          v.boltX = 30 + hash2(n, 5, 13) % 260;
          v.boltSeed = n;
          for (int i = 0; i < 10; i++) PAL.sky[i] = mix565(PAL.sky[i], RGB(225, 225, 255), 170);
          PAL.haze = PAL.sky[0];
        }
      }
    }
    if (w == WX_FOG && ez < 520) {
      float opacity = fminf(1, (520 - ez) / 360);
      uint16_t fogC = dim565(RGB(198, 202, 208), L);
      for (int i = 0; i < 10; i++) PAL.sky[i] = mix565(PAL.sky[i], fogC, (int)((230 - i * 14) * opacity));
      PAL.haze = fogC;
      PAL.cloudW = mix565(PAL.cloudW, fogC, 120);
      v.sunOn = v.sunOn && ez > 200;
    }
  }
  if (s.longHaul && ez > 2000) {  // the sky deepens towards space as you climb
    const float depth = fminf(1, (ez - 2000) / 10000) * 200;
    for (int i = 0; i < 10; i++) PAL.sky[i] = mix565(PAL.sky[i], PAL.night ? RGB(0, 0, 8) : RGB(6, 26, 92), (int)(depth * i / 9));
  }
  for (int i = 0; i < 80; i++) PAL.fine[i] = i >= 72 ? PAL.sky[9] : mix565(PAL.sky[i / 8], PAL.sky[i / 8 + 1], i % 8 * 32);
  if (v.deck) v.hq = lroundf(fmaxf(1, eye - v.layerZ) * 64);          // the cloud top is the floor
  if (v.fog > 0) v.invH = lroundf(6.4f * (2600 - v.fog * 2550));      // in cloud: ~50 m visibility
  if (s.weather == WX_FOG && eye < 520) v.invH = lroundf(6.4f * fminf(2600, 350 + eye * 4.33f));
  if (s.ifr) v.invH = lroundf(6.4f * (eye > 60 ? 120 : 900));  // instrument landing: you break out at 60 m

  auto cam = [&](float wx, float wy, float wz, float c[3]) {
    float d[3] = {wx - ex, wy - ey, wz - ez};
    c[0] = d[0] * R[0] + d[1] * R[1] + d[2] * R[2];
    c[1] = d[0] * U[0] + d[1] * U[1] + d[2] * U[2];
    c[2] = d[0] * F[0] + d[1] * F[1] + d[2] * F[2];
  };
  // Integer camera transform (the C3 has no FPU): world in 1/16 m, basis * 1024 -> camera space in 1/16 m.
  const int32_t E16[3] = {(int32_t)(ex * 16), (int32_t)(ey * 16), (int32_t)(ez * 16)};
  int32_t BI[3][3];
  for (int i = 0; i < 3; i++) {
    BI[0][i] = (int32_t)lroundf(R[i] * 1024);
    BI[1][i] = (int32_t)lroundf(U[i] * 1024);
    BI[2][i] = (int32_t)lroundf(F[i] * 1024);
  }
  auto camI = [&](int32_t wx, int32_t wy, int32_t wz, int32_t c[3]) {
    int32_t dx = wx - E16[0], dy = wy - E16[1], dz = wz - E16[2];
    for (int k = 0; k < 3; k++) c[k] = (int32_t)(((int64_t)dx * BI[k][0] + (int64_t)dy * BI[k][1] + (int64_t)dz * BI[k][2]) >> 10);
  };
  v.extraAiming = false;
  if (isExtraMission(s) && (s.phase == P_AIR || s.phase == P_TAXI)) {
    float x, y, z, c[3];
    if (extraTarget(s,x,y,z)) {
      cam(x,y,z,c);
      if (c[2] > 1) {
        float sx = CX + focal*c[0]/c[2], sy = CY - focal*c[1]/c[2];
        if (sx > 55 && sx < W-55 && sy > 58 && sy < H-36) {
          v.extraAiming = true;
          v.aimX = lroundf(sx); v.aimY = lroundf(sy);
        }
      }
    }
  }
  v.surveyScore = 0;
  v.surveyInFrame = false;
  if (missionIs(s, M_PHOTO_SURVEY) && s.trainingStage < SURVEY_COUNT && s.phase == P_AIR) {
    const auto &target = SURVEY[s.trainingStage];
    float z = terrainHeight(s, target.x, target.y) + target.height * 0.57f;
    float c[3];
    cam(target.x, target.y, z, c);
    if (c[2] > 1) {
      float sx = CX + focal * c[0] / c[2], sy = CY - focal * c[1] / c[2];
      if (sx >= 32 && sx < W - 32 && sy >= 42 && sy < H - 42) {
        v.surveyInFrame = true;
        v.surveyX = lroundf(sx);
        v.surveyY = lroundf(sy);
        float range = sqrtf(c[0]*c[0] + c[1]*c[1] + c[2]*c[2]);
        if (range >= 160 && range <= 1150) {
          float framing = fmaxf(0, 1 - hypotf((sx - CX) / 135, (sy - CY) / 98));
          float distance = fmaxf(0, 1 - fabsf(range - 460) / 720);
          v.surveyScore = (int)lroundf(30 + 43 * framing + 27 * distance);
        }
      }
    }
  }
  auto camF = [&](float wx, float wy, float wz, int32_t c[3]) {  // float world point -> integer camera space
    camI((int32_t)(wx * 16), (int32_t)(wy * 16), (int32_t)(wz * 16), c);
  };

  profMark(1);
  // ---- night lights: stars, runway edge / threshold / end lights, taxiway edge lights
  v.nglow = v.nnav = 0;
  // in fog, lights vanish where the ground does (visibility in 1/16 m)
  const int32_t lightVis = s.ifr ? (int32_t)((ez > 60 ? 120 : 900) * 16) : s.weather == WX_FOG ? (int32_t)((350 + ez * 4) * 16) : INT32_MAX;
  auto light = [&](View::Light *arr, int &n, int maxn, float wx, float wy, float wz, uint16_t c, bool farOk) {
    if (n >= maxn) return;
    int32_t q[3];
    camF(wx, wy, wz, q);
    if (q[2] < 32 || q[2] > lightVis) return;  // 2 m; nothing beyond the fog
    int32_t sx = CX + focal * q[0] / q[2], sy = CY - focal * q[1] / q[2];
    if (sx < 0 || sx >= W || sy < 0 || sy >= H) return;
    if (!farOk && q[2] > 3000 * 16) return;
    arr[n++] = {(int16_t)sx, (int16_t)sy, c, (uint8_t)(q[2] < 1500 * 16 ? 2 : 1)};
  };
  bool seeGround = !v.deck && v.fog < 0.5f;
  v.taxiSignCount = 0;
  if (seeGround && ez < 65 && s.ap < airportCount(s)) {
    float ox, oy;
    airportOrigin(s, s.ap, ox, oy);
    const AirportLayout &field = AIRPORT_LAYOUTS[s.ap];
    // boards stand on the grass between taxiway and runway, square to the taxiway and lettered on both faces
    struct { float y; const char *north, *south; } const boards[] = {
        {field.takeoffSouth, "<A>|<18-36", "18-36>|<A>"}, {field.takeoffNorth, "<B>|<18-36", "18-36>|<B>"},
        {field.gateY(FREE_GATE(s.ap)) + 30, "<C>|GATES>", "<GATES|<C>"}};
    for (const auto &board : boards)
      for (int side = -1; side <= 1; side += 2) {
        const float wy = oy + board.y + side * (CONN_HW + 5), wx = ox + field.taxi - TAXI_HALF - 9;
        const bool fromSouth = ey < wy;  // which face you see
        const char *label = fromSouth ? board.north : board.south;
        const float height = 2.6f, width = height * (strlen(label) * 6 + 5) / 11.0f, foot = 0.95f;
        const float right = fromSouth ? 1 : -1;  // the board's reading direction, east or west
        View::TaxiSign sign;
        float origin[3], c[4][3];
        cam(wx - right * width / 2, wy, foot + height, origin);  // top left corner
        bool visible = true;
        float lowX = 1e9f, highX = -1e9f, lowY = 1e9f, highY = -1e9f;
        for (int k = 0; k < 4; k++) {
          cam(wx + right * width * (k == 1 || k == 2 ? 0.5f : -0.5f), wy, k < 2 ? foot + height : 0, c[k]);
          if (c[k][2] < 1.5f || c[k][2] > 700 || c[k][2] * 16 > lightVis) { visible = false; break; }
          float px = CX + focal * c[k][0] / c[k][2], py = CY - focal * c[k][1] / c[k][2];
          lowX = fminf(lowX, px); highX = fmaxf(highX, px); lowY = fminf(lowY, py); highY = fmaxf(highY, py);
        }
        if (!visible || highX < 0 || lowX >= W || highY < 0 || lowY >= H || highX - lowX < 1.5f) continue;
        // Invert pixel -> board: ray = (px, py, focal); solve ray * t = origin + a * across + b * down.
        const float across[3] = {R[0] * right, U[0] * right, F[0] * right}, down[3] = {-R[2], -U[2], -F[2]};
        auto cross = [](const float *a, const float *b, float *o) {
          o[0] = a[1] * b[2] - a[2] * b[1]; o[1] = a[2] * b[0] - a[0] * b[2]; o[2] = a[0] * b[1] - a[1] * b[0];
        };
        float na[3], nb[3], nw[3];
        cross(down, origin, na);
        cross(origin, across, nb);
        cross(across, down, nw);
        // fixed point: w is about a million across the board, columns and rows are font dots
        const float px0 = lowX - CX, py0 = CY - lowY, atCorner = nw[0] * px0 + nw[1] * py0 + nw[2] * focal;
        if (fabsf(atCorner) < 1e-6f) continue;
        const float unit = 1048576.0f / atCorner, dots[3] = {(strlen(label) * 6 + 5) / width, 11 / height, 1};
        const float *from[3] = {na, nb, nw};
        int64_t *to[3] = {sign.a, sign.b, sign.w};
        for (int k = 0; k < 3; k++) {
          const float m = unit * dots[k], *n = from[k];
          to[k][0] = (int64_t)((n[2] * focal + n[0] * (0.25f - CX) + n[1] * (CY - 0.25f)) * m);
          to[k][1] = (int64_t)(n[0] * 0.5f * m);
          to[k][2] = (int64_t)(-n[1] * 0.5f * m);
        }
        sign.x0 = fmaxf(0, floorf(lowX)); sign.x1 = fminf(W - 1, ceilf(highX));
        sign.y0 = fmaxf(0, floorf(lowY)); sign.y1 = fminf(H - 1, ceilf(highY));
        sign.label = label;
        v.taxiSigns[v.taxiSignCount++] = sign;
      }
  }
  if (seeGround && ez < 65 && s.ap < airportCount(s)) {
    float ox, oy;
    airportOrigin(s, s.ap, ox, oy);
    const AirportLayout &field = AIRPORT_LAYOUTS[s.ap];
    if (PAL.night && (s.phase == P_TAXI || s.phase == P_PARKING || s.phase == P_ROLLOUT)) {
      float gx, gy;
      parkPoint(s, s.ap, gx, gy);
      float lane = ox + field.taxi;
      float link = fabsf(s.y - oy - field.takeoffNorth) < fabsf(s.y - oy - field.takeoffSouth) ?
                   oy + field.takeoffNorth : oy + field.takeoffSouth;
      const float xs[] = {ox + RWY_HW + 8, lane, lane, gx};
      const float ys[] = {link, link, gy, gy};
      for (int i = 1; i < 4; ++i) {
        int count = 1 + (int)(hypotf(xs[i] - xs[i-1], ys[i] - ys[i-1]) / 18);
        for (int k = 0; k <= count; ++k) {
          float t = (float)k / count;
          light(v.glow, v.nglow, 440, xs[i-1] + (xs[i]-xs[i-1])*t,
                ys[i-1] + (ys[i]-ys[i-1])*t, 0.4f, RGB(50, 255, 140), false);
        }
      }
    }
  }

  if (PAL.night && ((!wxLayer(s.weather) && s.weather != WX_FOG) || v.deck)) {
    // stars: fixed directions, rotation only
    for (int i = 0; i < 48 && v.nglow < 440; i++) {
      uint32_t h = hash2(i, 7, 99);
      float az = (h & 1023) * (6.2832f / 1024), elv = 0.06f + ((h >> 10) & 511) * (1.3f / 512);
      float d[3] = {cosf(az) * cosf(elv), sinf(az) * cosf(elv), sinf(elv)};
      float c2 = d[0] * F[0] + d[1] * F[1] + d[2] * F[2];
      if (c2 < 0.05f) continue;
      float sx = CX + focal * (d[0] * R[0] + d[1] * R[1] + d[2] * R[2]) / c2;
      float sy = CY - focal * (d[0] * U[0] + d[1] * U[1] + d[2] * U[2]) / c2;
      if (sx < 0 || sx >= W || sy < 0 || sy >= H) continue;
      v.glow[v.nglow++] = {(int16_t)sx, (int16_t)sy, (h >> 20) & 1 ? RGB(255, 255, 255) : RGB(170, 180, 210), 1};
    }
  }
  if (PAL.night && seeGround && s.longHaul && ez > 1200 && !v.deck) {  // towns glowing across the land below
    const float CELL = 3000, reach = fminf(36000, v.invH / 6.4f);
    const int ci = (int)floorf(s.x / CELL), cj = (int)floorf(s.y / CELL), span = (int)(reach / CELL) + 1;
    int budget = 300;
    for (int j = cj - span; j <= cj + span && budget > 0; j++)
      for (int i = ci - span; i <= ci + span && budget > 0; i++) {
        const uint32_t h = hash2(i, j, 4242);
        if (h % 3) continue;  // one cell in three has a town
        const float tx = (i + ((h >> 4) & 255) / 256.0f) * CELL, ty = (j + ((h >> 12) & 255) / 256.0f) * CELL;
        if (waterAt(s, tx, ty) || hypotf(tx - s.x, ty - s.y) > reach) continue;
        const int count = 6 + (h >> 20) % 9, spread = 500 + (h >> 24) % 700;  // bigger towns spread wider
        for (int k = 0; k < count && budget > 0; k++, budget--) {
          const uint32_t g = hash2(i * 7 + k, j, 977);
          // points bunch towards the town centre, which glows brighter
          const float r = spread * ((g & 255) / 255.0f) * ((g >> 8 & 255) / 255.0f), a = (g >> 16 & 1023) * 0.00614f;
          const int before = v.nglow;
          light(v.glow, v.nglow, 440, tx + r * cosf(a), ty + r * sinf(a), 0, (g >> 26) & 3 ? RGB(255, 190, 100) : RGB(255, 240, 205), true);
          if (v.nglow > before && k < 2) v.glow[before].sz = 2;
        }
      }
  }
  if (PAL.night && seeGround) {
    for (int ap = 0; ap < airportCount(s); ap++) {
      float ox, oy;
      airportOrigin(s, ap, ox, oy);
      const AirportLayout &field = AIRPORT_LAYOUTS[ap];
      float dist = hypotf(ox - ex, oy + RWY_LEN / 2 - ey);
      if (dist > 6000) continue;
      int step = dist > 3000 ? 2 : 1;  // thin out far away
      for (int k = 0; k <= 30; k += step) {
        float y = oy + k * 60;
        light(v.glow, v.nglow, 440, ox - RWY_HW - 1, y, 0.3f, RGB(255, 240, 190), true);
        light(v.glow, v.nglow, 440, ox + RWY_HW + 1, y, 0.3f, RGB(255, 240, 190), true);
        if (dist < 2500) {
          light(v.glow, v.nglow, 440, ox + field.taxi - TAXI_HALF, y, 0.3f, RGB(70, 110, 255), false);
          light(v.glow, v.nglow, 440, ox + field.taxi + TAXI_HALF, y, 0.3f, RGB(70, 110, 255), false);
        }
      }
      for (int k = -3; k <= 3; k++) {
        light(v.glow, v.nglow, 440, ox + k * 12, oy - 2, 0.3f, RGB(60, 255, 90), true);           // threshold: green
        light(v.glow, v.nglow, 440, ox + k * 12, oy + RWY_LEN + 2, 0.3f, RGB(255, 50, 40), true);  // end: red
      }
      {  // rotating beacon on the tower: green / white
        int n0 = v.nglow;
        light(v.glow, v.nglow, 440, ox + field.towerX, oy + field.towerY, field.towerHeight + 1, ((int)(s.clockT / 0.75f)) & 1 ? RGB(60, 255, 90) : RGB(255, 255, 255), true);
        if (v.nglow > n0) v.glow[n0].sz = 3;
      }
      // approach lights out from both ends: a bar every 75 m for 900 m, and the sequenced strobe
      // ("the rabbit") running in towards the runway twice a second
      int rabbit = 11 - (int)(fmodf(s.tod * DAY_LEN, 0.5f) / 0.5f * 12);
      for (int end = 0; end < 2; end++) {
        float base = end ? oy + RWY_LEN : oy, dir = end ? 1 : -1;
        for (int k = 0; k < 12; k += step) {
          float y = base + dir * (75 + k * 75);
          const uint16_t BAR = RGB(255, 235, 170);
          light(v.glow, v.nglow, 440, ox - 9, y, 2, BAR, true);
          light(v.glow, v.nglow, 440, ox, y, 2, BAR, true);
          light(v.glow, v.nglow, 440, ox + 9, y, 2, BAR, true);
          if (k == rabbit) {
            int n0 = v.nglow;
            light(v.glow, v.nglow, 440, ox, y, 3, RGB(255, 255, 255), true);
            if (v.nglow > n0) v.glow[n0].sz = 3;  // the strobe is bigger
          }
        }
      }
    }
  }

  // ---- PAPI: four lights left of each runway end; red/white by your angle above the 3 deg glide path
  if (!v.deck && v.fog < 0.5f)
    for (int ap = 0; ap < airportCount(s); ap++) {
      float ox = s.airports[ap].x, oy = s.airports[ap].y;
      for (int end = 0; end < 2; end++) {
        float py = end ? oy + RWY_LEN - 300 : oy + 300, d = end ? ey - py : py - ey;  // distance in front of it
        if (d < 60 || d > 9000) continue;
        float ang = atan2f(ez, d) * RAD;
        const float TH[4] = {3.5f, 3.17f, 2.83f, 2.5f};  // outer to inner
        for (int k = 0; k < 4; k++) {
          float px = end ? ox + RWY_HW + 14 + k * 9 : ox - RWY_HW - 14 - k * 9;
          int n0 = v.nglow;
          light(v.glow, v.nglow, 440, px, py, 1.2f, ang > TH[k] ? RGB(255, 255, 255) : RGB(255, 40, 30), true);
          if (v.nglow > n0) v.glow[n0].sz = d < 2500 ? 3 : 2;
        }
      }
    }

  if (s.mode == MISSION && s.mission == M_RESCUE && s.rstage == 0 && ((int)(s.clockT * 3) & 1)) {  // the hiker's flashing light
    int n0 = v.nglow;
    light(v.glow, v.nglow, 440, s.hikerX, s.hikerY, s.hikerZ + 1.5f, RGB(255, 140, 20), true);
    if (v.nglow > n0) v.glow[n0].sz = 3;
  }
  // ---- towns at night: clusters of warm twinkling lights on a 3 km grid
  if (PAL.night && seeGround) {
    const float CELL = 3000;
    int ci = (int)floorf(ex / CELL), cj = (int)floorf(ey / CELL);
    float tsec = s.tod * DAY_LEN;
    for (int j = cj - 2; j <= cj + 2; j++)
      for (int i = ci - 2; i <= ci + 2; i++) {
        uint32_t h = hash2(i, j, 31);
        if ((h & 3) == 0) continue;  // 3 of 4 cells have a town
        float tx = (i + 0.2f + ((h >> 4) & 255) / 420.0f) * CELL, ty = (j + 0.2f + ((h >> 12) & 255) / 420.0f) * CELL;
        if (waterAt(s, tx, ty)) continue;
        bool nearField = false;  // keep airports dark around their runways
        for (int ap = 0; ap < airportCount(s); ap++)
          if (fabsf(tx - s.airports[ap].x) < 900 && ty > s.airports[ap].y - 1200 && ty < s.airports[ap].y + RWY_LEN + 1200) nearField = true;
        if (nearField) continue;
        float c[3];
        cam(tx, ty, 0, c);
        if (c[2] < -400 || c[2] > 9000 || fabsf(c[0]) > c[2] + 600) continue;
        int n = 10 + (h >> 20) % 14;
        for (int k = 0; k < n && v.nglow < 440; k++) {
          uint32_t g = hash2(i * 64 + k, j, 77);
          float lx = tx + (int)(g & 511) - 256, ly = ty + (int)((g >> 9) & 511) - 256;
          if (((g >> 18) + (uint32_t)(tsec * 3)) % 23 == 0) continue;  // twinkle
          uint16_t col = (g >> 27) & 1 ? RGB(255, 200, 110) : RGB(255, 235, 170);
          light(v.glow, v.nglow, 440, lx, ly, 3, col, true);
        }
      }
  }

  profMark(2);
  // ---- 3D objects
  v.ntri = v.nshadow = 0;
  // Project a convex world polygon (<= 4 corners), clipped at the near plane, fanned into triangles.
  // Clip a polygon (camera space, 1/16 m integers) at the near plane, project it and fan it into
  // screen triangles. All integer except the final pixel coordinates.
  // camera space to 1/16 px from the centre; nearly always fits the hardware's 32-bit divide
  const int32_t focal16 = focal * 16, focalFits = INT32_MAX / focal16;
  auto project = [&](int32_t a, int32_t z) -> int32_t {
    if (abs(a) < focalFits) return focal16 * a / z;
    int64_t far = (int64_t)focal16 * a / z;
    return far > 1 << 28 ? 1 << 28 : far < -(1 << 28) ? -(1 << 28) : (int32_t)far;
  };
  auto polyI = [&](const int32_t (*c)[3], int n, uint16_t col, PTri *out, int &cnt, int maxc, bool lit = false) {
    if (!lit && PAL.light < 250) col = dim565(col, PAL.light);
    const int32_t NEAR = 8;  // 0.5 m
    int32_t p[6][3];
    int m = 0;
    for (int k = 0; k < n; k++) {
      const int32_t *a = c[k], *b = c[(k + 1) % n];
      if (a[2] >= NEAR) { p[m][0] = a[0]; p[m][1] = a[1]; p[m][2] = a[2]; m++; }
      if ((a[2] >= NEAR) != (b[2] >= NEAR)) {
        int32_t den = b[2] - a[2], num = NEAR - a[2];
        p[m][0] = a[0] + (int32_t)((int64_t)(b[0] - a[0]) * num / den);
        p[m][1] = a[1] + (int32_t)((int64_t)(b[1] - a[1]) * num / den);
        p[m][2] = NEAR;
        m++;
      }
    }
    if (m < 3) return;
    int32_t sx[6], sy[6], x0 = INT32_MAX, x1 = INT32_MIN, y0 = INT32_MAX, y1 = INT32_MIN;  // 1/16 px
    for (int k = 0; k < m; k++) {
      sx[k] = CX * 16 + project(p[k][0], p[k][2]);
      sy[k] = CY * 16 - project(p[k][1], p[k][2]);
      if (sx[k] < x0) x0 = sx[k];
      if (sx[k] > x1) x1 = sx[k];
      if (sy[k] < y0) y0 = sy[k];
      if (sy[k] > y1) y1 = sy[k];
    }
    if (x1 < 0 || x0 > W * 16 || y1 < 0 || y0 > H * 16 || (x1 - x0 < 5 && y1 - y0 < 5)) return;
    int16_t ya = (int16_t)(y0 < -16 ? -1 : (y0 >> 4)), yb = (int16_t)(y1 > H * 16 ? H : (y1 + 15) >> 4);
    for (int k = 0; k < m; k++) {  // keep the edge arithmetic in range
      const int32_t LIMIT = 60000 * 16;
      sx[k] = sx[k] < -LIMIT ? -LIMIT : sx[k] > LIMIT ? LIMIT : sx[k];
      sy[k] = sy[k] < -LIMIT ? -LIMIT : sy[k] > LIMIT ? LIMIT : sy[k];
    }
    for (int k = 1; k + 1 < m && cnt < maxc; k++) {
      PTri &q = out[cnt++];
      const int from[3] = {0, k, k + 1};
      for (int i = 0; i < 3; i++) { q.p[i][0] = sx[from[i]]; q.p[i][1] = sy[from[i]]; }
      q.ya = ya; q.yb = yb; q.c = col;
    }
  };
  // World-space polygon (floats, metres): to integer camera space, then polyI.
  auto poly = [&](const float (*w)[3], int n, uint16_t col, PTri *out, int &cnt, int maxc, bool lit = false) {
    int32_t c[4][3];
    for (int k = 0; k < n; k++) camF(w[k][0], w[k][1], w[k][2], c[k]);
    polyI(c, n, col, out, cnt, maxc, lit);
  };
  auto quad = [&](float ax, float ay, float az, float bx, float by, float bz, float cx, float cy, float cz,
                  float dx, float dy, float dz, uint16_t col, bool lit = false) {
    const float w[4][3] = {{ax, ay, az}, {bx, by, bz}, {cx, cy, cz}, {dx, dy, dz}};
    poly(w, 4, col, v.tri, v.ntri, MAX_WORLD_TRI, lit);
  };
  // Axis-aligned box, only the faces turned towards the eye (convex, so no sorting needed).
  // cw/ce: west/east wall colours, cns: north/south walls, ct: roof.
  // box rotated to heading yaw (cars, boats): top + the sides facing the eye
  auto obox = [&](float cx_, float cy_, float yaw, float len, float wid, float z0, float z1, uint16_t top, uint16_t side) {
    float fx = sinf(yaw) * len / 2, fy = cosf(yaw) * len / 2, rx = cosf(yaw) * wid / 2, ry = -sinf(yaw) * wid / 2;
    float P[4][2] = {{cx_ + fx + rx, cy_ + fy + ry}, {cx_ + fx - rx, cy_ + fy - ry}, {cx_ - fx - rx, cy_ - fy - ry}, {cx_ - fx + rx, cy_ - fy + ry}};
    for (int k = 0; k < 4; k++) {
      int j = (k + 1) & 3;
      float mx = (P[k][0] + P[j][0]) / 2 - cx_, my = (P[k][1] + P[j][1]) / 2 - cy_;
      if (mx * (ex - cx_) + my * (ey - cy_) <= 0) continue;  // faces away
      const float w[4][3] = {{P[k][0], P[k][1], z0}, {P[j][0], P[j][1], z0}, {P[j][0], P[j][1], z1}, {P[k][0], P[k][1], z1}};
      poly(w, 4, side, v.tri, v.ntri, MAX_WORLD_TRI);
    }
    const float w[4][3] = {{P[0][0], P[0][1], z1}, {P[1][0], P[1][1], z1}, {P[2][0], P[2][1], z1}, {P[3][0], P[3][1], z1}};
    if (ez > z1) poly(w, 4, top, v.tri, v.ntri, MAX_WORLD_TRI);
  };
  auto box = [&](float x0, float x1, float y0, float y1, float z0, float z1, uint16_t cw, uint16_t ce,
                 uint16_t cns, uint16_t ct) {
    const int32_t X[2] = {(int32_t)(x0 * 16), (int32_t)(x1 * 16)}, Y[2] = {(int32_t)(y0 * 16), (int32_t)(y1 * 16)},
                  Z[2] = {(int32_t)(z0 * 16), (int32_t)(z1 * 16)};
    int32_t corner[8][3];  // bit 0: east, bit 1: north, bit 2: top
    for (int i = 0; i < 8; i++) camI(X[i & 1], Y[i >> 1 & 1], Z[i >> 2], corner[i]);
    auto side = [&](int a, int b, int c, int d, uint16_t color) {
      int32_t face[4][3];
      const int order[4] = {a, b, c, d};
      for (int k = 0; k < 4; k++) memcpy(face[k], corner[order[k]], sizeof face[k]);
      polyI(face, 4, color, v.tri, v.ntri, MAX_WORLD_TRI);
    };
    if (E16[0] < X[0]) side(0, 2, 6, 4, cw);
    if (E16[0] > X[1]) side(1, 3, 7, 5, ce);
    if (E16[1] < Y[0]) side(0, 1, 5, 4, cns);
    if (E16[1] > Y[1]) side(2, 3, 7, 6, cns);
    if (E16[2] > Z[1]) side(4, 5, 7, 6, ct);
  };
  // Project a polygon already in camera space (same clipping as poly()).
  auto polyC = [&](const float (*c)[3], int n, uint16_t col, PTri *out, int &cnt, int maxc) {
    if (PAL.light < 250) col = dim565(col, PAL.light);
    const float NEAR = 0.5f;
    float p[6][3];
    int m = 0;
    for (int k = 0; k < n; k++) {
      const float *a = c[k], *b = c[(k + 1) % n];
      if (a[2] >= NEAR) { memcpy(p[m], a, sizeof p[m]); m++; }
      if ((a[2] >= NEAR) != (b[2] >= NEAR)) {
        float t = (NEAR - a[2]) / (b[2] - a[2]);
        p[m][0] = a[0] + (b[0] - a[0]) * t; p[m][1] = a[1] + (b[1] - a[1]) * t; p[m][2] = NEAR; m++;
      }
    }
    if (m < 3) return;
    float sx[6], sy[6], x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
    for (int k = 0; k < m; k++) {
      sx[k] = CX + focal * p[k][0] / p[k][2];
      sy[k] = CY - focal * p[k][1] / p[k][2];
      x0 = fminf(x0, sx[k]); x1 = fmaxf(x1, sx[k]); y0 = fminf(y0, sy[k]); y1 = fmaxf(y1, sy[k]);
    }
    if (x1 < 0 || x0 > W || y1 < 0 || y0 > H || (x1 - x0 < 0.3f && y1 - y0 < 0.3f)) return;
    int16_t ya = (int16_t)fmaxf(-1, floorf(y0)), yb = (int16_t)fminf(H, ceilf(y1));
    for (int k = 1; k + 1 < m && cnt < maxc; k++) {
      PTri &t = out[cnt++];
      const int from[3] = {0, k, k + 1};
      for (int i = 0; i < 3; i++) { t.p[i][0] = fx16(sx[from[i]]); t.p[i][1] = fx16(sy[from[i]]); }
      t.ya = ya; t.yb = yb; t.c = col;
    }
  };
  // Airliner at (px, py, pz) with body axes MF/MR/MU: vertices go straight to camera space once,
  // hidden hull faces are culled, the rest drawn far to near.
  auto model = [&](float px, float py, float pz, const float *MF, const float *MR, const float *MU, PTri *out,
                   int &cnt, int maxc, bool shadow, uint8_t id, uint8_t livery = 0, bool ghost = false, float gearF = 0, bool scenery = false) {
    const AircraftMesh &mesh = aircraftMesh(id);
    const Plane &shape = PLANES[id];
    const float scale[] = {shape.length, shape.span, shape.height};
    float K[3][3], o[3];
    const float *CA[3] = {R, U, F}, *BA[3] = {MF, MR, MU};
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) K[i][j] = scale[j] * (CA[i][0] * BA[j][0] + CA[i][1] * BA[j][1] + CA[i][2] * BA[j][2]);
    // Underbody detail before hull faces. Distant traffic uses a cheaper tire profile.
    float side = ((ex - px) * MR[0] + (ey - py) * MR[1] + (ez - pz) * MR[2]) / shape.span;
    float distance = fabsf(ex - px) + fabsf(ey - py) + fabsf(ez - pz);
    if (gearF > 0.06f || id == GLIDER)
      drawGearModel(id, gearF, distance < 130, side, [&](const float q[4][3], uint16_t color) {
        float w[4][3];
        for (int k = 0; k < 4; ++k)
          for (int i = 0; i < 3; ++i)
            w[k][i] = (i == 0 ? px : i == 1 ? py : pz) +
                      q[k][0] * scale[0] * MF[i] + q[k][1] * scale[1] * MR[i] + q[k][2] * scale[2] * MU[i];
        poly(w, 4, ghost ? mix565(color, RGB(140, 230, 255), 170) : color, out, cnt, maxc);
      });
    // integer pipeline: body (1/16 m) -> camera (1/16 m) with K * 1024
    int32_t o16[3], Kq[3][3];
    camF(px, py, pz, o16);
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) Kq[i][j] = (int32_t)lroundf(K[i][j] * 1024);
    (void)o;
    // far away (under ~22 px across, more for parked scenery): hull, wings and tail only - no engines, no windows
    bool lod = o16[2] > 0 && focal * 18 * 16 * fmaxf(shape.length, shape.span) < o16[2] * (scenery ? 48 : 22);
    int nVerts = lod ? mesh.coreVertices : mesh.verticesUsed, nFaces = lod ? mesh.coreFaces : mesh.facesUsed;
    static int32_t cv[MAXV][3];
    for (int k = 0; k < nVerts; k++) {
      int32_t bx = mesh.vq[k][0], by = mesh.vq[k][1], bz = mesh.vq[k][2];
      for (int i = 0; i < 3; i++) cv[k][i] = o16[i] + ((Kq[i][0] * bx + Kq[i][1] * by + Kq[i][2] * bz) >> 10);
    }
    int32_t key[MAXF];
    uint8_t vis[MAXF], ord[MAXF];
    uint16_t col[MAXF];
    int nv = 0;
    for (int fi = 0; fi < nFaces; fi++) {
      const MFace &f = mesh.faces[fi];
      vis[fi] = 0;
      if (f.parent != 255) {
        if (lod || !vis[f.parent]) continue;
        key[fi] = key[f.parent] - 1;  // just in front of its parent
      } else {
        const int32_t *a = cv[f.v[0]], *b = cv[f.v[1]], *c = cv[f.v[2]];
        int32_t e1[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, e2[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
        int64_t n[3] = {(int64_t)e1[1] * e2[2] - (int64_t)e1[2] * e2[1], (int64_t)e1[2] * e2[0] - (int64_t)e1[0] * e2[2],
                        (int64_t)e1[0] * e2[1] - (int64_t)e1[1] * e2[0]};
        int64_t hn = 0, d = 0;
        for (int i = 0; i < 3; i++) {
          hn += n[i] * (Kq[i][0] * f.hint[0] + Kq[i][1] * f.hint[1] + Kq[i][2] * f.hint[2]);
          d += n[i] * a[i];
        }
        bool front = (hn >= 0) == (d < 0);  // outward normal points back at the eye
        if (f.cull && !front) continue;
        col[fi] = front ? f.cf : f.cb;
        int32_t z = 0;
        for (int k = 0; k < f.n; k++) z += cv[f.v[k]][2];
        key[fi] = z * 4 / f.n;
      }
      if (f.parent != 255) col[fi] = f.cf;
      vis[fi] = 1;
      int j = nv++;  // insertion sort by key, far first
      while (j > 0 && key[ord[j - 1]] < key[fi]) { ord[j] = ord[j - 1]; j--; }
      ord[j] = fi;
    }
    for (int i = 0; i < nv; i++) {
      const MFace &f = mesh.faces[ord[i]];
      int32_t c[4][3];
      for (int k = 0; k < f.n; k++) { c[k][0] = cv[f.v[k]][0]; c[k][1] = cv[f.v[k]][1]; c[k][2] = cv[f.v[k]][2]; }
      uint16_t cc = col[ord[i]];
      if (livery && (cc == shape.tail || cc == shape.tailShade)) cc = cc == shape.tail ? LIVERIES[livery].tail : LIVERIES[livery].shade;
      if (ghost) cc = mix565(cc, RGB(140, 230, 255), 170);  // see-through-looking cyan
      polyI(c, f.n, cc, out, cnt, maxc);
    }
    if (id == HELICOPTER) {  // main rotor (five broad blades on a hub) and the tail rotor
      auto W3 = [&](float f, float r, float u, float *w) {
        for (int i = 0; i < 3; i++) w[i] = (i == 0 ? px : i == 1 ? py : pz) + f * MF[i] + r * MR[i] + u * MU[i];
      };
      float w[4][3], a = s.clockT * 17;
      W3(0.0f, -0.25f, 3.35f, w[0]); W3(-0.5f, -0.25f, 3.35f, w[1]); W3(-0.5f, 0.25f, 3.75f, w[2]); W3(0.0f, 0.25f, 3.75f, w[3]);
      poly(w, 4, RGB(50, 52, 58), out, cnt, maxc);  // mast + hub
      for (int b = 0; b < 5; b++) {
        float angle = a + b * 1.256637f;
        float ca = cosf(angle), sa = sinf(angle);
        const float pts[4][2] = {{0.3f, -0.22f}, {6.8f, -0.32f}, {6.8f, 0.32f}, {0.3f, 0.22f}};
        for (int k = 0; k < 4; k++) W3(pts[k][0] * ca - pts[k][1] * sa - 0.25f, pts[k][0] * sa + pts[k][1] * ca, 3.8f, w[k]);
        poly(w, 4, b & 1 ? RGB(55, 57, 64) : RGB(70, 72, 80), out, cnt, maxc);
        // light tip so the spin reads
        for (int k = 0; k < 4; k++) {
          float e = k == 1 || k == 2 ? 6.8f : 6.0f, wd = k == 0 || k == 1 ? -0.3f : 0.3f;
          W3(e * ca - wd * sa - 0.25f, e * sa + wd * ca, 3.81f, w[k]);
        }
        poly(w, 4, RGB(235, 235, 240), out, cnt, maxc);
      }
      float t = s.clockT * 40;  // tail rotor, on the right of the fin
      for (int b = 0; b < 2; b++) {
        float ct = cosf(t + b * 1.5708f), st = sinf(t + b * 1.5708f);
        const float pts[4][2] = {{-1.1f, -0.1f}, {1.1f, -0.1f}, {1.1f, 0.1f}, {-1.1f, 0.1f}};
        for (int k = 0; k < 4; k++) W3(-9.4f + pts[k][0] * ct - pts[k][1] * st, 0.35f, 3.2f + pts[k][0] * st + pts[k][1] * ct, w[k]);
        poly(w, 4, RGB(60, 62, 70), out, cnt, maxc);
      }
    }
    if (!scenery && PAL.night) {  // navigation lights: red left wingtip, green right, white tail, white strobe
      const Plane &pl = PLANES[id];
      bool strobe = fmodf(s.tod * DAY_LEN + px * 0.01f, 1.2f) < 0.1f;
      float span = id == TWINJET ? 18.25f : id == GLIDER ? 9 : id == HELICOPTER ? 1.3f : 17;
      float wingF = id == TWINJET ? -8.5f : id == GLIDER || id == HELICOPTER ? 0 : -6.5f;
      float wingU = id == TWINJET ? 4.15f : id == GLIDER ? 1.5f : id == HELICOPTER ? 1.6f :
                    id == CARGO_JET ? 7.15f : id == SEAPLANE ? 6.15f : id == TURBOPROP ? 4.25f : 3.2f;
      const float L[3][3] = {{wingF, -span, wingU}, {wingF, span, wingU},
                              {id == HELICOPTER ? -9.4f : id == GLIDER ? -6.3f : -17.5f,
                               0, id == HELICOPTER ? 3.6f : id == GLIDER ? 2.4f : 6}};
      const uint16_t LC[3] = {RGB(255, 40, 30), RGB(40, 255, 60), RGB(255, 255, 255)};
      for (int i = 0; i < 3; i++) {
        float f = L[i][0] * pl.length, r = L[i][1] * pl.span, u = L[i][2] * pl.height;
        light(v.nav, v.nnav, 40, px + f * MF[0] + r * MR[0] + u * MU[0], py + f * MF[1] + r * MR[1] + u * MU[1],
              pz + f * MF[2] + r * MR[2] + u * MU[2], strobe && i < 2 ? RGB(255, 255, 255) : LC[i], true);
      }
    }
    const uint16_t shade = shadow && pavedAt(s, px, py) ? RGB(58, 56, 54) : RGB(40, 75, 35);
    if (shadow && pz < 400)
      for (int fi = 0; fi < mesh.facesUsed; fi++) {
        const MFace &f = mesh.faces[fi];
        if (!f.shadow) continue;
        float w[4][3];
        for (int k = 0; k < f.n; k++) {
          const int16_t *q = mesh.vq[f.v[k]];
          const float m[3] = {q[0] / 16.0f, q[1] / 16.0f, q[2] / 16.0f};
          for (int i = 0; i < 2; i++) w[k][i] = (i ? py : px) + m[0] * shape.length * MF[i] + m[1] * shape.span * MR[i] + m[2] * shape.height * MU[i];
          w[k][2] = 0.05f;
        }
        poly(w, f.n, shade, v.shadow, v.nshadow, MAX_SHADOW);
      }
  };

  // ---- terrain: lakes and the river (flat on the ground), mountains (pyramids with snow caps)
  v.nmtn = v.nwater = 0;
  if (!v.deck) {
    float vis = fminf(12000, v.invH / 6.4f);
    uint16_t WATER = mix565(PAL.sky[4], land.water, 150);
    for (int i = 0; i < s.nlakes - 1; i++) {  // (the bay, last, is drawn by the ground pass round its island)
      const Sim::Lake &L = s.lakes[i];
      if (hypotf(L.x - ex, L.y - ey) - L.r > vis) continue;
      for (int k = 0; k < 8; k++) {
        float a0 = k * 0.7854f, a1 = (k + 1) * 0.7854f;
        const float w[3][3] = {{L.x, L.y, 0.2f}, {L.x + L.r * cosf(a0), L.y + L.r * sinf(a0) * 0.8f, 0.2f},
                               {L.x + L.r * cosf(a1), L.y + L.r * sinf(a1) * 0.8f, 0.2f}};
        poly(w, 3, WATER, v.water, v.nwater, 140);
      }
    }
    for (int k = 0; land.riverWidth > 0 && k < 13; k++) {
      float ax = s.riverX[k], ay = s.riverY[k], bx = s.riverX[k + 1], by = s.riverY[k + 1];
      if (fminf(hypotf(ax - ex, ay - ey), hypotf(bx - ex, by - ey)) > vis + 2000) continue;
      float dx = bx - ax, dy = by - ay, n = hypotf(dx, dy), nx = -dy / n * (land.riverWidth / 2), ny = dx / n * (land.riverWidth / 2);
      const float w[4][3] = {{ax + nx, ay + ny, 0.2f}, {bx + nx, by + ny, 0.2f}, {bx - nx, by - ny, 0.2f}, {ax - nx, ay - ny, 0.2f}};
      poly(w, 4, WATER, v.water, v.nwater, 140);
    }
    if (missionIs(s, M_SLING)) {
      for (int i = 0; i < 8; ++i) {
        float y0 = -1500+i*130, y1 = y0+130;
        for (int side : {-1,1}) {
          float x0 = -535+(y0+1240)*.16f, x1 = -535+(y1+1240)*.16f;
          for (int j = 0; j < 2; ++j) {
            float from = (70+j*75)*side, to = from+75*side;
            const float ridge[4][3] = {{x0+from,y0,terrainHeight(s,x0+from,y0)},
                                      {x1+from,y1,terrainHeight(s,x1+from,y1)},
                                      {x1+to,y1,terrainHeight(s,x1+to,y1)},
                                      {x0+to,y0,terrainHeight(s,x0+to,y0)}};
            poly(ridge,4,j ? RGB(94,111,74) : RGB(114,128,86),v.mtn,v.nmtn,200);
          }
        }
      }
    }
    if (missionIs(s, M_RIDGE)) {
      for (int k = 0; k < 10; ++k) {
        float y = -4350 + k*790, end = y + 790;
        float x = -1210 + (y + 3600)*.34f, ex_ = -1210 + (end + 3600)*.34f;
        float z = terrainHeight(s,x,y), ez_ = terrainHeight(s,ex_,end);
        for (int side : {-1,1}) {
          const float face[4][3] = {{x,y,z},{ex_,end,ez_},
                                   {ex_+side*290,end,.2f},{x+side*290,y,.2f}};
          poly(face,4,side > 0 ? RGB(124,139,76) : RGB(86,106,63),v.mtn,v.nmtn,200);
        }
      }
    }
    // roads: grey strips, in 1 km pieces so they clip and cull well
    for (int r = 0; r < s.nroads && !(missionIs(s, M_HISTORY) && s.extra.stage); r++)
      for (int sg = 0; sg + 1 < s.roads[r].n; sg++) {
      const Sim::Road &rd = s.roads[r];
      float x0r = rd.x[sg], y0r = rd.y[sg], dx = rd.x[sg + 1] - x0r, dy = rd.y[sg + 1] - y0r, L = hypotf(dx, dy);
      if (L < 1) continue;
      float ux = dx / L, uy = dy / L, nx = -uy * 6, ny = ux * 6;
      for (float d = 0; d < L; d += 1000) {
        float d1 = fminf(L, d + 1000), ax = x0r + ux * d, ay = y0r + uy * d, bx = x0r + ux * d1, by = y0r + uy * d1;
        if (fminf(hypotf(ax - ex, ay - ey), hypotf(bx - ex, by - ey)) > fminf(vis, 6000)) continue;
        const float w[4][3] = {{ax + nx, ay + ny, 0.15f}, {bx + nx, by + ny, 0.15f}, {bx - nx, by - ny, 0.15f}, {ax - nx, ay - ny, 0.15f}};
        poly(w, 4, RGB(85, 85, 90), v.water, v.nwater, 140);
      }
    }
    if (s.mode == MISSION && s.mission == M_SKYDIVE)  // the drop target: a white ring and cross in a field
      for (int k = 0; k < 8; k++) {
        float a0 = k * 0.785f, a1 = (k + 0.6f) * 0.785f;
        const float w[4][3] = {{s.targX + cosf(a0) * 40, s.targY + sinf(a0) * 40, 0.2f}, {s.targX + cosf(a1) * 40, s.targY + sinf(a1) * 40, 0.2f},
                               {s.targX + cosf(a1) * 34, s.targY + sinf(a1) * 34, 0.2f}, {s.targX + cosf(a0) * 34, s.targY + sinf(a0) * 34, 0.2f}};
        poly(w, 4, RGB(245, 245, 245), v.water, v.nwater, 140, true);
      }
    // grass airstrips: a mown strip with white corner markers
    for (int i = 0; i < s.nstrips; i++) {
      const Sim::Strip &g = s.strips[i];
      if (hypotf(g.x - ex, g.y + STRIP_LEN / 2 - ey) > fminf(vis, 7000)) continue;
      const float w[4][3] = {{g.x - STRIP_HW, g.y, 0.15f}, {g.x + STRIP_HW, g.y, 0.15f}, {g.x + STRIP_HW, g.y + STRIP_LEN, 0.15f},
                             {g.x - STRIP_HW, g.y + STRIP_LEN, 0.15f}};
      poly(w, 4, s.season == 2 || s.weather == WX_SNOW ? RGB(200, 205, 212) : RGB(150, 170, 80), v.water, v.nwater, 140);
      for (int k = 0; k < 4; k++) {
        float mx = g.x + (k & 1 ? STRIP_HW - 3 : -STRIP_HW + 1), my = g.y + (k & 2 ? STRIP_LEN - 8 : 2);
        const float m[4][3] = {{mx, my, 0.2f}, {mx + 2, my, 0.2f}, {mx + 2, my + 6, 0.2f}, {mx, my + 6, 0.2f}};
        poly(m, 4, RGB(240, 240, 240), v.water, v.nwater, 140);
      }
    }
    // mountains, far to near, hazier with distance
    int ord[24], n = 0;
    float dist[24];
    for (int i = 0; i < s.npeaks; i++) {
      const Sim::Peak &p = s.peaks[i];
      float d = hypotf(p.x - ex, p.y - ey);
      if (d > 30000) continue;
      float c[3];
      cam(p.x, p.y, p.h / 2, c);
      if (c[2] < -p.r || fabsf(c[0]) > c[2] + p.r * 1.5f) continue;
      dist[i] = d;
      int j = n++;
      while (j > 0 && dist[ord[j - 1]] < d) { ord[j] = ord[j - 1]; j--; }
      ord[j] = i;
    }
    for (int q = 0; q < n; q++) {
      const Sim::Peak &p = s.peaks[ord[q]];
      int haze = (int)fminf(220, fmaxf(0, (dist[ord[q]] - 3000) / 22000 * 220));
      const float bx[4] = {1, 0, -1, 0}, by[4] = {0, 1, 0, -1};
      const uint16_t ROCK[4] = {RGB(125, 118, 108), RGB(100, 94, 86), RGB(82, 78, 72), RGB(110, 104, 95)};
      bool snowy = s.season == 2 || s.weather == WX_SNOW;
      for (int f = 0; f < 4; f++) {  // 4 sides; back sides are hidden by the front ones (drawn after)
        int g = (f + 1) & 3;
        float ax = p.x + bx[f] * p.r, ay = p.y + by[f] * p.r, cx2 = p.x + bx[g] * p.r, cy2 = p.y + by[g] * p.r;
        // only the sides facing the camera
        float mx = (ax + cx2) / 2 - p.x, my = (ay + cy2) / 2 - p.y;
        if (mx * (ex - p.x) + my * (ey - p.y) < 0) continue;
        uint16_t stone = ROCK[f];
        if (s.location == LOC_DESERT) stone = mix565(stone, RGB(194, 84, 48), 180);
        if (s.location == LOC_LAKES || s.location == LOC_COAST) stone = mix565(stone, land.ground, 185);
        uint16_t rock = mix565(snowy ? RGB(225, 228, 235) : stone, PAL.haze, haze);
        const float w[3][3] = {{ax, ay, 0}, {cx2, cy2, 0}, {p.x, p.y, p.h}};
        poly(w, 3, rock, v.mtn, v.nmtn, 200);
        if (!snowy && s.location != LOC_CLASSIC && s.location != LOC_ALPINE) continue;
        const float k = s.location == LOC_ALPINE ? 0.55f : 0.7f;
        const float sw[3][3] = {{ax + (p.x - ax) * k, ay + (p.y - ay) * k, p.h * k}, {cx2 + (p.x - cx2) * k, cy2 + (p.y - cy2) * k, p.h * k},
                                {p.x, p.y, p.h}};
        poly(sw, 3, mix565(RGB(240, 242, 248), PAL.haze, haze), v.mtn, v.nmtn, 200);
      }
    }
  }

  // Airports: terminal sections, a tower and parked airliners, drawn far to near (per object).
  {
    struct Obj { float d; uint8_t kind, idx, ap; };
    constexpr int MAX_BUILDINGS = 44;
    constexpr int MAX_OBJ = MAX_AIRPORTS * 12 + 32 + MAX_BUILDINGS + 48 + 16;
    Obj ob[MAX_OBJ];
    constexpr int PIER_PARTS = 3, TERMINAL_PARTS = 4 + 1 + PIER_PARTS + 1;  // concourse, hub, pier, its end block
    struct Bld { float x0, x1, y0, y1, h; } bld[MAX_BUILDINGS];
    int nb = 0;
    int no = 0;
    for (int ap = 0; ap < airportCount(s); ap++) {
      float ox, oy;
      airportOrigin(s, ap, ox, oy);
      const AirportLayout &field = AIRPORT_LAYOUTS[ap];
      bool historic = missionIs(s, M_HISTORY) && s.extra.stage;
      if (historic && ap != 0) continue;
      if (hypotf(ox + field.terminal - ex, oy + (field.apronSouth + field.apronNorth) / 2 - ey) > 7000 || !seeGround) continue;
      // skip objects behind the camera, outside the 90 deg view, or under a pixel big
      auto add = [&](uint8_t kind, uint8_t idx, float cx_, float cy_, float cz_, float rad) {
        float c[3];
        cam(cx_, cy_, cz_, c);
        if (c[2] < -rad || fabsf(c[0]) > c[2] + rad * 1.5f || fabsf(c[1]) > c[2] * 0.75f + rad * 1.3f) return;
        if ((c[2] > 0 && rad * focal < c[2]) || no >= MAX_OBJ - MAX_BUILDINGS - 48) return;
        ob[no++] = {(cx_ - ex) * (cx_ - ex) + (cy_ - ey) * (cy_ - ey), kind, idx, (uint8_t)ap};
      };
      if (historic) {
        for (int i = 0; i < 2; i++) add(0, i, ox + field.terminal + 18, oy + field.gateY(i), 5, 40);
        continue;
      }
      for (int i = 0; i < 4; i++)
        add(0, i, ox + field.terminal + field.terminalDepth * 0.5f, oy + field.gateY(i), field.terminalHeight * 0.5f, 42);
      add(0, 4, ox + field.hubX, oy + field.hubY, 10, field.hubRadius + 4);
      for (int i = 0; i <= PIER_PARTS; i++) {
        float along = i < PIER_PARTS ? 28 + (i + 0.5f) * (field.pierLength - 28) / PIER_PARTS : field.pierLength + 17;
        add(0, 5 + i, ox + field.hubX + field.pierX * along, oy + field.hubY + field.pierY * along, 8, 40);
      }
      add(2, 0, ox + field.towerX, oy + field.towerY, field.towerHeight * 0.5f, field.towerHeight * 0.55f);
      if (hypotf(ox + field.hubX - ex, oy + field.hubY - ey) < 2500) {
        for (int k = 0; k < 3; k++) {
          float vx, vy;
          apronVehicle(field, s.clockT, ap, k, vx, vy);
          add(4, k, ox + vx, oy + vy, 2, 8);
        }
        // at ground level the terminal hides whatever is parked on its far side
        bool low = ez < field.terminalHeight && ey > oy + field.terminalSouth && ey < oy + field.terminalNorth();
        bool westSide = low && ex < ox + field.terminal, eastSide = low && ex > ox + field.terminal + field.terminalDepth;
        for (int i = 0; i < PARKED_JET_COUNT; i++)
          if (!(westSide && (i < 3 || i == 5 || i == 6))) add(12, i, ox + PARKED_JETS[i].x, oy + PARKED_JETS[i].y, 4, 26);
        for (int i = 0; i < JET_BRIDGE_COUNT; i++)
          if (!(westSide && i == 6) && !(eastSide && i < 6)) add(13, i, ox + (JET_BRIDGES[i].x0 + JET_BRIDGES[i].x1) * 0.5f, oy + (JET_BRIDGES[i].y0 + JET_BRIDGES[i].y1) * 0.5f, 5, 20);
      }
    }
    if (missionIs(s, M_PHOTO_SURVEY)) {
      for (int i = 0; i < SURVEY_COUNT; ++i) {
        const auto &mark = SURVEY[i];
        float dx = mark.x - ex, dy = mark.y - ey;
        if (dx*dx + dy*dy < 4800 * 4800 && no < sizeof ob / sizeof ob[0])
          ob[no++] = {dx*dx + dy*dy, 10, uint8_t(i), 0};
      }
    }
    if (const Place *place = placeOf(s); place && seeGround) {  // landmarks of a real place, seen from far off
      const float haze = v.invH < 6.4f * 2600 ? v.invH / 6.4f : 1e9f;  // fog hides them like everything else
      for (int i = 0; i < place->nlandmarks; i++) {
        const Landmark &m = place->landmarks[i];
        const float lx = s.placeX + m.x, ly = s.placeY + m.y, dx = lx - ex, dy = ly - ey;
        const float reach = fminf(m.kind == LM_TOWER ? 7000 : 10000, haze);
        const float rad = m.kind == LM_ARCH_BRIDGE ? m.a + 200 : m.kind == LM_SUSPENSION ? m.a + 340 :
                          m.kind == LM_BAY_BRIDGE || m.kind == LM_CAUSEWAY ? m.a : m.kind == LM_OPERA ? 120 :
                          m.kind == LM_MBS ? 230 : m.c;
        if (dx * dx + dy * dy > reach * reach || overSea(s, lx, ly) || no >= MAX_OBJ - MAX_BUILDINGS - 48) continue;
        float c[3];
        cam(lx, ly, 60, c);
        if (c[2] < -rad || fabsf(c[0]) > c[2] + rad * 1.5f || fabsf(c[1]) > c[2] * 0.75f + rad * 1.5f) continue;
        ob[no++] = {dx * dx + dy * dy, 14, (uint8_t)i, 0};
      }
    }
    if (missionIs(s, M_AIRSHOW)) {
      float dx = SHOW_X - ex, dy = SHOW_Y - 310 - ey;
      if (dx*dx + dy*dy < 4500 * 4500 && no < sizeof ob / sizeof ob[0])
        ob[no++] = {dx*dx + dy*dy, 11, 0, 0};
    }
    // buildings everywhere: one per 200 m cell (denser and taller in towns), nearest first, kept off the
    // airports and their approaches, lakes, roads and mountains
    if (seeGround && ez < 3000 && !(missionIs(s, M_HISTORY) && s.extra.stage)) {
      const float cell = city ? float(1 << CITY_BLOCK_SHIFT) : 200.0f;
      const int limit = city ? MAX_BUILDINGS : 28, reach = city ? 14 : 5;
      int ci = (int)floorf(ex / cell), cj = (int)floorf(ey / cell);
      const int fields = airportCount(s);
      Rect footprints[MAX_AIRPORTS];
      for (int ap = 0; ap < fields; ++ap) footprints[ap] = airportFootprint(s, ap);
      for (int ring = 0; ring <= reach && nb < limit; ring++)
        for (int j = cj - ring; j <= cj + ring && nb < limit; j++)
          for (int i = ci - ring; i <= ci + ring && nb < limit; i++) {
            if (abs(i - ci) != ring && abs(j - cj) != ring) continue;
            const int32_t maxHeight = city ? 310 * 16 : 57 * 16;
            int32_t ci16[3];
            auto outOfView = [&] {
              return ci16[2] < -maxHeight || abs(ci16[0]) > ci16[2] + maxHeight * 2 || abs(ci16[1]) > ci16[2] * 3 / 4 + maxHeight * 2;
            };
            if (city) {  // most blocks are out of view: settle that before any floating point
              camI((2 * i + 1) * (8 << CITY_BLOCK_SHIFT), (2 * j + 1) * (8 << CITY_BLOCK_SHIFT), maxHeight / 2, ci16);
              if (outOfView()) continue;
            }
            uint32_t g = hash2(i, j, 91);
            float bx = (i + (city ? 0.5f : 0.2f + (g & 255) / 420.0f)) * cell;
            float by = (j + (city ? 0.5f : 0.2f + ((g >> 8) & 255) / 420.0f)) * cell;
            bool town = false;
            int districtHeight = 0;
            if (city) {
              if (cityPark(i, j)) continue;
            } else if (v.place) {  // real places: built up where the city really is
              districtHeight = placeDistrict(s, bx, by);
              town = districtHeight > 0;
              if ((g >> 16) % 100 >= (town ? 85u : 30u) || placeBuilt(s, bx, by)) continue;
            } else {
              // The country maps use the same town centres as the night lights.
              int ti = (int)floorf(bx / 3000), tj = (int)floorf(by / 3000);
              uint32_t th = hash2(ti, tj, 31);
              float tx = (ti + 0.2f + ((th >> 4) & 255) / 420.0f) * 3000;
              float ty = (tj + 0.2f + ((th >> 12) & 255) / 420.0f) * 3000;
              town = (th & 3) != 0 && fabsf(bx - tx) < 600 && fabsf(by - ty) < 600;
              if ((g >> 16) % 100 >= (town ? 85u : 30u)) continue;
            }
            // Reject scenery outside the view before testing roads, terrain, or airport exclusions.
            if (!city) {
              camI((int32_t)(bx * 16), (int32_t)(by * 16), maxHeight / 2, ci16);
              if (outOfView()) continue;
            }
            float c[3];
            bool skip = false;
            for (int ap = 0; ap < fields && !skip; ap++) {
              const Rect &F = footprints[ap];
              float pad = city ? 70 : 40;
              skip = bx > F.x0 - pad && bx < F.x1 + pad && by > F.y0 - pad && by < F.y1 + pad;
            }
            if (!skip) skip = waterAt(s, bx, by, (city ? 45 : 20) + 10);  // nothing standing in the water
            for (int k = 0; k < s.nlakes && !skip; k++)  // the bay's island stays clear too
              skip = fabsf(bx - s.lakes[k].x) < s.lakes[k].r * 1.1f && fabsf(by - s.lakes[k].y) < s.lakes[k].r;
            for (int r = 0; r < s.nroads && !skip; r++)
              for (int sg = 0; sg + 1 < s.roads[r].n && !skip; sg++) {
                const Sim::Road &rd = s.roads[r];
                float x0r = rd.x[sg], y0r = rd.y[sg], x1r = rd.x[sg + 1], y1r = rd.y[sg + 1];
                if (bx < fminf(x0r, x1r) - 40 || bx > fmaxf(x0r, x1r) + 40 || by < fminf(y0r, y1r) - 40 || by > fmaxf(y0r, y1r) + 40) continue;
                float dx = x1r - x0r, dy = y1r - y0r, L2 = dx * dx + dy * dy, t = L2 > 0 ? ((bx - x0r) * dx + (by - y0r) * dy) / L2 : 0;
                t = fmaxf(0, fminf(1, t));
                float offX = bx - (x0r + dx * t), offY = by - (y0r + dy * t);
                skip = offX * offX + offY * offY < 35 * 35;
              }
            if (skip || terrainHeight(s, bx, by) > 3) continue;
            float wd = town ? 16 + (g >> 22) % 20 : 9 + (g >> 22) % 10, dp = town ? 16 + (g >> 26) % 20 : 9 + (g >> 26) % 9;
            float ht = town ? 12 + (g >> 3) % (districtHeight ? districtHeight : 45) : 5 + (g >> 3) % 9;
            if (city) {
              wd = 43 + ((g >> 22) & 47);
              dp = 43 + ((g >> 25) & 47);
              int downtown = abs((i & 15) - 8) + abs((j & 15) - 8);
              ht = downtown < 6 || (g & 15) == 0 ? 90 + (g % 220) : 17 + (g % 74);
              for (int ap = 0; ap < airportCount(s); ap++) {
                const Airport &a = s.airports[ap];
                if (fabsf(bx - a.x) < 850 && by > a.y - 4000 && by < a.y + RWY_LEN + 4000)
                  ht = fminf(ht, 26);
              }
            }
            cam(bx, by, ht / 2, c);
            float rad = fmaxf(fmaxf(wd, dp), ht);
            if (c[2] < -rad || fabsf(c[0]) > c[2] + rad * 1.5f || (c[2] > 0 && rad * focal < c[2] * 0.7f)) continue;
            bld[nb] = {bx - wd / 2, bx + wd / 2, by - dp / 2, by + dp / 2, ht};
#ifndef ARDUINO  // host tests count buildings that end up in water
            hostBuildings++;
            hostWetBuildings += waterAt(s, bx, by);
#endif
            ob[no++] = {(bx - ex) * (bx - ex) + (by - ey) * (by - ey), 3, (uint8_t)nb, 0};
            nb++;
          }
    }
    // cars on the roads (both ways) and a boat on each lake, near you only
    if (seeGround) {
      for (int r = 0; r < s.nroads; r++) {
        const Sim::Road &rd = s.roads[r];
        float L = rd.cum[rd.n - 1];
        for (int k = 0; k < 8; k++) {
          float d = fmodf(s.clockT * 20 + k * L / 8, L), cx_, cy_, ux, uy;
          if (k & 1) d = L - d;
          roadAt(rd, d, cx_, cy_, ux, uy);
          if (fabsf(cx_ - ex) > 1000 || fabsf(cy_ - ey) > 1000 || no >= (int)(sizeof ob / sizeof ob[0])) continue;
          ob[no++] = {(cx_ - ex) * (cx_ - ex) + (cy_ - ey) * (cy_ - ey), 5, (uint8_t)(r * 8 + k), 0};
        }
      }
      for (int i = 0; i < s.nlakes - 1; i++) {  // no boat on the bay: the carrier's there
        const Sim::Lake &L = s.lakes[i];
        float a = s.clockT * 5 / (L.r * 0.55f) + i, bx = L.x + cosf(a) * L.r * 0.55f, by = L.y + sinf(a) * L.r * 0.44f;
        if (hypotf(bx - ex, by - ey) > 2500 || no >= (int)(sizeof ob / sizeof ob[0])) continue;
        ob[no++] = {(bx - ex) * (bx - ex) + (by - ey) * (by - ey), 6, (uint8_t)i, 0};
      }
    }
    if (s.mode == MISSION && s.mission == M_RESCUE && hypotf(s.hospX - ex, s.hospY - ey) < 5000 && no < (int)(sizeof ob / sizeof ob[0]))
      ob[no++] = {(s.hospX - ex) * (s.hospX - ex) + (s.hospY - ey) * (s.hospY - ey), 8, 0, 0};
    if (s.mode == MISSION && s.mission == M_REFUEL && hypotf(s.tkX - ex, s.tkY - ey) < 6000 && no < (int)(sizeof ob / sizeof ob[0]))
      ob[no++] = {(s.tkX - ex) * (s.tkX - ex) + (s.tkY - ey) * (s.tkY - ey), 9, 0, 0};
    {  // the aircraft carrier
      float cx, cy, cyaw;
      carrierAt(s, cx, cy, cyaw);
      float c[3];
      cam(cx, cy, 15, c);
      if (seeGround && hypotf(cx - ex, cy - ey) < 9000 && c[2] > -150 && no < (int)(sizeof ob / sizeof ob[0]))
        ob[no++] = {(cx - ex) * (cx - ex) + (cy - ey) * (cy - ey), 7, 0, 0};
    }
    for (int i = 0; i < s.nai; i++) {  // AI aircraft, wherever they are
      const Sim::Ai &a = s.ai[i];
      const Plane &pl = PLANES[a.type];
      float rad = 20 * fmaxf(pl.length, pl.span), c[3];
      if (hypotf(a.x - ex, a.y - ey) > 8000) continue;
      if ((v.deck && a.h < s.cloudTop) || (v.fog > 0.5f && hypotf(a.x - ex, a.y - ey) > 300)) continue;
      cam(a.x, a.y, a.h + 4, c);
      if (c[2] < -rad || fabsf(c[0]) > c[2] + rad * 1.5f || fabsf(c[1]) > c[2] * 0.75f + rad * 1.3f) continue;
      if (c[2] > 0 && rad * focal < c[2] * 0.7f) continue;
      ob[no++] = {(a.x - ex) * (a.x - ex) + (a.y - ey) * (a.y - ey), 1, (uint8_t)i, 0};
    }
    for (int i = 1; i < no; i++) {
      Obj k = ob[i];
      int j = i - 1;
      while (j >= 0 && ob[j].d < k.d) { ob[j + 1] = ob[j]; j--; }
      ob[j + 1] = k;
    }
    static constexpr uint16_t GLASS = RGB(45, 70, 105), JB = RGB(206, 206, 203), JB_S = RGB(158, 158, 156),
                              WALL = RGB(206, 204, 196), WALL_S = RGB(168, 167, 161), ROOF = RGB(188, 190, 190),
                              SKYLIGHT = RGB(66, 70, 74);
    const uint16_t windows = PAL.night ? RGB(255, 213, 135) : RGB(62, 92, 120);
    // Terminal geometry runs in integers (1/16 m) in a frame lying along the building: a = along, b = to its right.
    struct Frame { int32_t o[3], a[3], b[3], eyeA, eyeB; };
    const int32_t eyeZ = ez * 16;
    auto frameAt = [&](float px, float py, float ax, float ay) {
      Frame q;
      camF(px, py, 0, q.o);
      const float *basis[3] = {R, U, F};
      for (int i = 0; i < 3; i++) {
        q.a[i] = lroundf((basis[i][0] * ax + basis[i][1] * ay) * 1024);
        q.b[i] = lroundf((basis[i][0] * ay - basis[i][1] * ax) * 1024);
      }
      q.eyeA = ((ex - px) * ax + (ey - py) * ay) * 16;
      q.eyeB = ((ex - px) * ay - (ey - py) * ax) * 16;
      return q;
    };
    auto point = [&](const Frame &q, int32_t a, int32_t b, int32_t z, int32_t c[3]) {
      for (int i = 0; i < 3; i++) c[i] = q.o[i] + ((q.a[i] * a + q.b[i] * b + BI[i][2] * z) >> 10);
    };
    auto wall = [&](const Frame &q, int a0, int b0, int a1, int b1, int z0, int z1, uint16_t color, bool lit = false) {
      int32_t c[4][3];
      point(q, a0, b0, z0, c[0]); point(q, a1, b1, z0, c[1]); point(q, a1, b1, z1, c[2]); point(q, a0, b0, z1, c[3]);
      polyI(c, 4, color, v.tri, v.ntri, MAX_WORLD_TRI, lit);
    };
    auto flat = [&](const Frame &q, int a0, int b0, int a1, int b1, int z, uint16_t color, bool lit = false) {
      int32_t c[4][3];
      point(q, a0, b0, z, c[0]); point(q, a1, b0, z, c[1]); point(q, a1, b1, z, c[2]); point(q, a0, b1, z, c[3]);
      polyI(c, 4, color, v.tri, v.ntri, MAX_WORLD_TRI, lit);
    };
    auto block = [&](const Frame &q, int a0, int a1, int b, int z0, int z1, uint16_t top, uint16_t side) {
      if (q.eyeA < a0) wall(q, a0, -b, a0, b, z0, z1, side);
      if (q.eyeA > a1) wall(q, a1, -b, a1, b, z0, z1, side);
      if (abs(q.eyeB) > b) { int near = q.eyeB > 0 ? b : -b; wall(q, a0, near, a1, near, z0, z1, side); }
      if (eyeZ > z1) flat(q, a0, -b, a1, b, z1, top);
    };
    // A straight stretch of terminal: pale walls, a window band and a row of dark skylights along the roof.
    auto pier = [&](float px, float py, float ax, float ay, int len, int wid, int h, int skylights, bool ends) {
      const Frame q = frameAt(px, py, ax, ay);
      const int L = len / 2, B = wid / 2;
      const bool detail = abs(q.eyeA) + abs(q.eyeB) < 1800 * 16;
      const int z0 = 5 * 16, z1 = h - 56;
      if (abs(q.eyeB) > B) {
        int side = q.eyeB > 0 ? 1 : -1;
        wall(q, -L, B * side, L, B * side, 0, h, side * ay > 0 ? WALL_S : WALL);
        if (detail) wall(q, -L, (B + 3) * side, L, (B + 3) * side, z0, z1, windows, PAL.night);
      }
      if (ends && abs(q.eyeA) > L) {
        int side = q.eyeA > 0 ? 1 : -1;
        wall(q, L * side, -B, L * side, B, 0, h, WALL_S);
        if (detail) wall(q, (L + 3) * side, 64 - B, (L + 3) * side, B - 64, z0, z1, windows, PAL.night);
      }
      if (eyeZ <= h) return;
      flat(q, -L, -B, L, B, h, ROOF);
      for (int i = 0; detail && i < skylights; i++) {
        int a = -L + (2 * i + 1) * len / (2 * skylights), half = len * 3 / (8 * skylights);
        flat(q, a - half, -128, a + half, 96, h + 2, PAL.night ? RGB(196, 158, 92) : SKYLIGHT, PAL.night);
      }
    };
    // Regular prism with 8 or 12 sides: the walls facing the eye, then the roof. Sizes in 1/16 m.
    auto drum = [&](const Frame &q, int n, int r, int z0, int z1, uint16_t color, uint16_t roof, bool band) {
      static constexpr int16_t RIM12[12][2] = {{265, 989}, {724, 724}, {989, 265}, {989, -265}, {724, -724}, {265, -989},
                                               {-265, -989}, {-724, -724}, {-989, -265}, {-989, 265}, {-724, 724}, {-265, 989}};
      static constexpr int16_t RIM8[8][2] = {{392, 946}, {946, 392}, {946, -392}, {392, -946}, {-392, -946}, {-946, -392}, {-946, 392}, {-392, 946}};
      const int16_t(*rim)[2] = n == 12 ? RIM12 : RIM8;
      for (int i = 0; i < n; i++) {
        const int16_t *p0 = rim[i], *p1 = rim[(i + 1) % n];
        int nx = p0[0] + p1[0], ny = p0[1] + p1[1];  // outward normal
        if ((int64_t)nx * (q.eyeB * 2048 / r - nx) + (int64_t)ny * (q.eyeA * 2048 / r - ny) <= 0) continue;
        wall(q, p0[1] * r >> 10, p0[0] * r >> 10, p1[1] * r >> 10, p1[0] * r >> 10, z0, z1, dim565(color, nx < 0 ? 252 : 206));
        int out = r + 4;
        if (band) wall(q, p0[1] * out >> 10, p0[0] * out >> 10, p1[1] * out >> 10, p1[0] * out >> 10, z0 + 80, z1 - 64, windows, PAL.night);
      }
      if (eyeZ <= z1) return;
      int32_t c[12][3];
      for (int i = 0; i < n; i++) point(q, rim[i][1] * r >> 10, rim[i][0] * r >> 10, z1, c[i]);
      for (int i = 1; i + 2 < n; i += 2) {
        int32_t four[4][3];
        memcpy(four[0], c[0], sizeof four[0]);
        memcpy(four[1], c[i], 3 * sizeof four[0]);
        polyI(four, 4, roof, v.tri, v.ntri, MAX_WORLD_TRI);
      }
    };
    auto jetBridge = [&](float x0, float y0, float x1, float y1) {
      float dx = x1 - x0, dy = y1 - y0, len = hypotf(dx, dy);
      const Frame q = frameAt(x0, y0, dx / len, dy / len);
      const int L = len * 16;
      const bool near = abs(q.eyeA - L) + abs(q.eyeB) < 260 * 16;
      if (near) block(q, L * 4 / 5 - 10, L * 4 / 5 + 10, 10, 0, 58, JB_S, JB_S);  // wheeled leg
      block(q, 0, L, 26, 58, 106, JB, JB_S);
      if (near) block(q, L - 36, L + 36, 37, 54, 112, JB, JB_S);  // cab at the door
    };
    // Over the triangle budget: leave out the farthest parked jets and city blocks, never what's close to you.
    auto cost = [&](const Obj &o) {
      if (o.kind == 12) return o.d < 150 * 150 ? 130 : 46;
      if (o.kind == 1) return o.d < 260 * 260 ? 130 : 46;
      return o.kind == 0 ? (o.idx == 4 ? 60 : 22) : o.kind == 3 ? 6 : o.kind == 13 ? 8 : o.kind == 14 ? 40 : 12;
    };
    int budget = MAX_WORLD_TRI + 90;  // the costs are upper estimates
    for (int i = 0; i < no; i++) budget -= cost(ob[i]);
    v.ngrp = 0;
    for (int i = 0; i < no; i++) {
      if (budget < 0 && (ob[i].kind == 12 || ob[i].kind == 3)) { budget += cost(ob[i]); continue; }
      if (v.ngrp < 95) { v.grpStart[v.ngrp] = v.ntri; v.grpZ[v.ngrp] = sqrtf(ob[i].d); v.ngrp++; }
      float ox, oy;
      int ap = ob[i].ap;
      airportOrigin(s, ap, ox, oy);
      const AirportLayout &field = AIRPORT_LAYOUTS[ap];
      if (ob[i].kind == 0) {
        int part = ob[i].idx;
        if (missionIs(s, M_HISTORY) && s.extra.stage) {
          float tx = ox + field.terminal, center = oy + field.gateY(part);
          auto wood = RGB(154,106,62), dark = RGB(87,61,43), roof = RGB(92,109,94);
          box(tx, tx + 37, center - 30, center + 30, 0, 8, wood, dark, wood, roof);
          box(tx + 8, tx + 29, center - 29, center + 29, 8, 11, wood, dark, wood, roof);
          continue;
        }
        float hx = ox + field.hubX, hy = oy + field.hubY;
        if (part < 4) {
          pier(ox + field.terminal + field.terminalDepth * 0.5f, oy + field.gateY(part), 0, 1, field.standPitch * 16,
               field.terminalDepth * 16, field.terminalHeight * 16, part < 3 ? 4 : 0, part == 3);
        } else if (part == 4) {  // the round hub, with a raised drum and a glass lantern in the middle
          const Frame q = frameAt(hx, hy, 0, 1);
          const int top = 19 * 16;
          auto middle = [&] {
            drum(q, 8, 16 * 16, top, top + 64, WALL, ROOF, false);
            if (eyeZ > top + 64) drum(q, 8, 10 * 16, top + 64, top + 66, SKYLIGHT, PAL.night ? RGB(196, 158, 92) : SKYLIGHT, false);
          };
          if (eyeZ <= top) middle();
          drum(q, 12, field.hubRadius * 16, 0, top, WALL, RGB(176, 178, 177), true);
          if (eyeZ > top) middle();
        } else if (part < 5 + PIER_PARTS) {
          float len = (field.pierLength - 28) / PIER_PARTS, along = 28 + (part - 4.5f) * len;
          pier(hx + field.pierX * along, hy + field.pierY * along, field.pierX, field.pierY, len * 16, field.pierWidth * 16,
               field.terminalHeight * 16, 4, false);
        } else {  // check-in hall at the landside end
          float along = field.pierLength + 17;
          pier(hx + field.pierX * along, hy + field.pierY * along, field.pierX, field.pierY, 34 * 16, 72 * 16, 20 * 16, 0, true);
        }
      } else if (ob[i].kind == 12) {  // airliner parked for scenery, with its jet bridge
        const ParkedJet &jet = PARKED_JETS[ob[i].idx];
        float x = ox + jet.x, y = oy + jet.y;
        const float f[3] = {jet.fx, jet.fy, 0}, r[3] = {jet.fy, -jet.fx, 0}, u[3] = {0, 0, 1};
        float doorX = x + 13 * f[0] - 3.7f * r[0], doorY = y + 13 * f[1] - 3.7f * r[1];
        float wallX = x + 43 * f[0] - 14 * r[0], wallY = y + 43 * f[1] - 14 * r[1];
        bool bridgeFirst = hypotf(doorX - ex, doorY - ey) > sqrtf(ob[i].d);
        if (bridgeFirst) jetBridge(wallX, wallY, doorX, doorY);
        model(x, y, 0, f, r, u, v.tri, v.ntri, MAX_WORLD_TRI, false, TWINJET, ob[i].idx % 3, false, ob[i].d < 150 * 150, true);
        if (!bridgeFirst) jetBridge(wallX, wallY, doorX, doorY);
      } else if (ob[i].kind == 13) {
        const JetBridge &bridge = JET_BRIDGES[ob[i].idx];
        jetBridge(ox + bridge.x0, oy + bridge.y0, ox + bridge.x1, oy + bridge.y1);
      } else if (ob[i].kind == 14) {
        const Landmark &m = v.place->landmarks[ob[i].idx];
        // beyond the ground's own haze a landmark fades into the sky instead of popping in
        const float away = sqrtf(ob[i].d);
        const int fade = away < 2200 ? 0 : (int)fminf(215, (away - 2200) / 7800 * 215);
        auto far = [&](uint16_t col) { return fade ? mix565(col, PAL.haze, fade) : col; };
        auto tri3 = [&](float ax, float ay, float az, float bx, float by, float bz, float cx, float cy, float cz, uint16_t col) {
          const float w[3][3] = {{ax, ay, az}, {bx, by, bz}, {cx, cy, cz}};
          poly(w, 3, far(col), v.tri, v.ntri, MAX_WORLD_TRI);
        };
        auto flat = [&](float ax, float ay, float az, float bx, float by, float bz, float cx, float cy, float cz,
                        float dx, float dy, float dz, uint16_t col) { quad(ax, ay, az, bx, by, bz, cx, cy, cz, dx, dy, dz, far(col)); };
        auto hazeBox = [&](float x0, float x1, float y0, float y1, float z0, float z1, uint16_t cw, uint16_t ce, uint16_t cns,
                           uint16_t ct) { box(x0, x1, y0, y1, z0, z1, far(cw), far(ce), far(cns), far(ct)); };
        auto beacon = [&](float bx, float by, float bz) {
          if (PAL.night && fmodf(s.clockT, 1.6f) < 1.1f) light(v.nav, v.nnav, 40, bx, by, bz, RGB(255, 60, 40), true);
        };
        drawLandmark(m, s.placeX + m.x, s.placeY + m.y, ex, ey, ez, hazeBox, flat, tri3, beacon);
      } else if (ob[i].kind == 10) {
        const auto &mark = SURVEY[ob[i].idx];
        float x = mark.x, y = mark.y, z = terrainHeight(s, x, y);
        uint16_t stone = RGB(215, 217, 207), shadow = RGB(145, 152, 157), red = RGB(205, 52, 38);
        if (ob[i].idx == 0) {
          for (int band = 0; band < 5; ++band) {
            float width = 11 - band * 0.9f;
            uint16_t color = band % 2 ? red : stone;
            box(x - width, x + width, y - width, y + width, z + band * 11, z + band * 11 + 11,
                color, dim565(color, 166), color, color);
          }
          box(x - 10, x + 10, y - 10, y + 10, z + 55, z + 64, RGB(245,194,73), shadow, stone, red);
        } else if (ob[i].idx == 1) {
          box(x - 31, x + 31, y - 31, y + 31, z, z + 4, stone, shadow, stone, RGB(178,150,111));
          for (int k : {-1, 1})
            box(x + k * 15 - 7, x + k * 15 + 7, y - 9, y + 9, z + 4, z + 44, stone, shadow, stone, stone);
          box(x - 26, x + 26, y - 11, y + 11, z + 44, z + 55, stone, shadow, stone, stone);
        } else {
          box(x - 25, x + 25, y - 23, y + 23, z, z + 23, stone, shadow, stone, RGB(71,97,127));
          box(x - 20, x + 20, y - 18, y + 18, z + 23, z + 36, RGB(129,171,189), shadow, stone, RGB(203,216,222));
          box(x - 12, x + 12, y - 13, y + 13, z + 36, z + 46, RGB(203,216,222), shadow, stone, RGB(228,234,238));
        }
      } else if (ob[i].kind == 11) {  // three stepped spectator stands
        for (int block : {-1, 0, 1}) {
          float x = SHOW_X + block * 75, y = SHOW_Y - 310;
          for (int row = 0; row < 4; ++row) {
            float edge = y + 15 - row * 7, height = 2 + row * 2.4f;
            uint16_t seats = (row + block + 1) % 2 ? RGB(214,96,55) : RGB(67,142,177);
            float base = terrainHeight(s, x, y);
            box(x - 30, x + 30, edge - 7, edge, base, base + height,
                RGB(150,157,156), RGB(107,115,118), RGB(162,165,160), seats);
            if (fabsf(x - ex) + fabsf(y - ey) < 950) {
              for (int person = 0; person < 8; ++person) {
                float px = x - 24 + person * 6.5f, py = edge - 3.5f;
                uint16_t jacket = (person + row + block + 1) % 3 ? RGB(47,54,76) : RGB(254,219,148);
                box(px - 0.6f, px + 0.6f, py - 0.5f, py + 0.5f,
                    base + height, base + height + 1.7f, jacket, jacket, jacket, jacket);
              }
            }
          }
        }
      } else if (ob[i].kind == 8) {  // hospital: white block, red cross and H on the roof
        float hx = s.hospX, hy = s.hospY;
        box(hx - 15, hx + 15, hy - 15, hy + 15, 0, 22, RGB(240, 240, 242), RGB(200, 202, 208), RGB(220, 222, 226), RGB(170, 172, 178));
        const float c1[4][3] = {{hx - 10, hy - 2.5f, 22.1f}, {hx + 10, hy - 2.5f, 22.1f}, {hx + 10, hy + 2.5f, 22.1f}, {hx - 10, hy + 2.5f, 22.1f}};
        const float c2[4][3] = {{hx - 2.5f, hy - 10, 22.15f}, {hx + 2.5f, hy - 10, 22.15f}, {hx + 2.5f, hy + 10, 22.15f}, {hx - 2.5f, hy + 10, 22.15f}};
        poly(c1, 4, RGB(220, 30, 30), v.tri, v.ntri, MAX_WORLD_TRI, true);
        poly(c2, 4, RGB(220, 30, 30), v.tri, v.ntri, MAX_WORLD_TRI, true);
      } else if (ob[i].kind == 9) {  // tanker + hose with a drogue
        static const float TF[3] = {0, 1, 0}, TR[3] = {1, 0, 0}, TU[3] = {0, 0, 1};
        model(s.tkX, s.tkY, s.tkH, TF, TR, TU, v.tri, v.ntri, MAX_WORLD_TRI, false, WIDEBODY);
        const float hw[4][3] = {{s.tkX - 0.3f, s.tkY - 22, s.tkH + 2}, {s.tkX + 0.3f, s.tkY - 22, s.tkH + 2},
                                {s.tkX + 0.3f, s.tkY - 45, s.tkH - 6}, {s.tkX - 0.3f, s.tkY - 45, s.tkH - 6}};
        poly(hw, 4, RGB(40, 40, 45), v.tri, v.ntri, MAX_WORLD_TRI);
        const float dr[4][3] = {{s.tkX - 1.2f, s.tkY - 45, s.tkH - 7.2f}, {s.tkX + 1.2f, s.tkY - 45, s.tkH - 7.2f},
                                {s.tkX + 1.2f, s.tkY - 45, s.tkH - 4.8f}, {s.tkX - 1.2f, s.tkY - 45, s.tkH - 4.8f}};
        poly(dr, 4, RGB(230, 230, 235), v.tri, v.ntri, MAX_WORLD_TRI, true);
      } else if (ob[i].kind == 7) {  // carrier: hull, flight deck with a centreline, island
        float cx, cy, cyaw;
        carrierAt(s, cx, cy, cyaw);
        float fx = sinf(cyaw), fy = cosf(cyaw), rx = cosf(cyaw), ry = -sinf(cyaw);
        obox(cx, cy, cyaw, 250, 32, 0, 14, RGB(110, 115, 122), RGB(90, 95, 102));
        obox(cx, cy, cyaw, 244, 36, 14, 18, RGB(70, 72, 78), RGB(100, 104, 110));
        const float cl[4][3] = {{cx - fx * 110 - rx * 0.6f, cy - fy * 110 - ry * 0.6f, 18.1f}, {cx + fx * 110 - rx * 0.6f, cy + fy * 110 - ry * 0.6f, 18.1f},
                                {cx + fx * 110 + rx * 0.6f, cy + fy * 110 + ry * 0.6f, 18.1f}, {cx - fx * 110 + rx * 0.6f, cy - fy * 110 + ry * 0.6f, 18.1f}};
        poly(cl, 4, RGB(235, 235, 235), v.tri, v.ntri, MAX_WORLD_TRI);
        obox(cx + rx * 13 - fx * 20, cy + ry * 13 - fy * 20, cyaw, 26, 8, 18, 34, RGB(120, 125, 132), RGB(95, 100, 108));
      } else if (ob[i].kind == 5) {  // car
        const Sim::Road &rd = s.roads[ob[i].idx / 8];
        int k = ob[i].idx % 8;
        float L = rd.cum[rd.n - 1], d = fmodf(s.clockT * 20 + k * L / 8, L), px_, py_, ux, uy, lane = k & 1 ? -3 : 3;
        if (k & 1) d = L - d;
        roadAt(rd, d, px_, py_, ux, uy);
        float cx_ = px_ - uy * lane, cy_ = py_ + ux * lane;
        float yaw = atan2f(ux, uy) + (k & 1 ? (float)M_PI : 0);
        static const uint16_t CARC[4] = {RGB(200, 40, 40), RGB(40, 90, 200), RGB(230, 230, 235), RGB(60, 60, 65)};
        obox(cx_, cy_, yaw, 4.5f, 2, 0.2f, 1.5f, CARC[k & 3], CARC[k & 3]);
        if (PAL.night) light(v.nav, v.nnav, 40, cx_ + sinf(yaw) * 2.4f, cy_ + cosf(yaw) * 2.4f, 0.8f, RGB(255, 250, 210), false);
      } else if (ob[i].kind == 6) {  // boat
        const Sim::Lake &L = s.lakes[ob[i].idx];
        float a = s.clockT * 5 / (L.r * 0.55f) + ob[i].idx;
        float bx = L.x + cosf(a) * L.r * 0.55f, by = L.y + sinf(a) * L.r * 0.44f;
        float yaw = atan2f(-sinf(a) * L.r * 0.55f, cosf(a) * L.r * 0.44f);  // along the circle
        obox(bx, by, yaw, 14, 5, 0.2f, 1.6f, RGB(245, 245, 248), RGB(200, 205, 215));
        obox(bx - sinf(yaw) * 2, by - cosf(yaw) * 2, yaw, 5, 3, 1.6f, 3.4f, RGB(230, 232, 238), RGB(60, 90, 140));
      } else if (ob[i].kind == 4) {  // apron vehicle
        int k = ob[i].idx;
        float vx, vy;
        apronVehicle(field, s.clockT, ap, k, vx, vy);
        vx += ox;
        vy += oy;
        uint16_t c = k == 0 ? RGB(235, 200, 40) : RGB(225, 228, 235), cs = k == 0 ? RGB(185, 150, 25) : RGB(170, 175, 185);
        box(vx - 1.3f, vx + 1.3f, vy - (k ? 2.5f : 4), vy + (k ? 2.5f : 4), 0, k ? 2 : 3, c, cs, cs, c);
      } else if (ob[i].kind == 3) {  // city block: concrete, lit windows at night
        const Bld &b = bld[ob[i].idx];
        if (city && b.h >= 90) {
          box(b.x0, b.x1, b.y0, b.y1, 0, b.h, RGB(124, 159, 182), RGB(69, 99, 128), RGB(96, 128, 153), RGB(151, 167, 179));
        } else {
          box(b.x0, b.x1, b.y0, b.y1, 0, b.h, RGB(190, 185, 175), RGB(140, 136, 130), RGB(165, 160, 152), RGB(110, 108, 106));
        }
        if (PAL.night)
          for (int k = 0; k < 4; k++) {
            float fz = b.h * (0.25f + 0.2f * k);
            light(v.nav, v.nnav, 40, ex < b.x0 ? b.x0 - 0.2f : b.x1 + 0.2f, (b.y0 + b.y1) / 2 + (k & 1 ? 4 : -4), fz, RGB(255, 210, 120), false);
          }
      } else if (ob[i].kind == 1) {
        const Sim::Ai &a = s.ai[ob[i].idx];
        float AF[3], AR[3], AU[3];
        attitudeBasis(a.yaw, a.pitch, a.bank, AF, AR, AU);
        bool nearAI = fabsf(a.x - ex) < 600 && fabsf(a.y - ey) < 600;  // gear legs only show up close
        model(a.x, a.y, a.h, AF, AR, AU, v.tri, v.ntri, MAX_WORLD_TRI, false, a.type, 0, false,
              !nearAI || a.state == AI_CRUISE || (a.state == AI_TAKEOFF && a.h > 50) ? 0 : 1);
      } else if (ob[i].kind == 2) {
        float tx = ox + field.towerX, ty = oy + field.towerY, h = field.towerHeight;
        box(tx - 4.5f, tx + 4.5f, ty - 4.5f, ty + 4.5f, 0, h - 6, WALL, dim565(WALL, 170), WALL_S, ROOF);
        box(tx - 8, tx + 8, ty - 8, ty + 8, h - 6, h, GLASS, GLASS, GLASS, ROOF);
        box(tx - 9, tx + 9, ty - 9, ty + 9, h - 1, h + 0.75f, ROOF, WALL_S, ROOF, ROOF);
      }
    }
  }
  if (missionIs(s, M_HELIPADS) && v.ngrp + 1 < sizeof v.grpStart / sizeof v.grpStart[0]) {
    v.grpStart[v.ngrp] = v.ntri;
    v.grpZ[v.ngrp++] = 0;
    for (int i = 0; i <= FINAL_PAD; ++i) {
      const HeliPad &pad = CIRCUIT_PADS[i];
      if (hypotf(pad.x - ex, pad.y - ey) > 1000) continue;
      uint16_t color = i == s.trainingStage ? C_YELLOW : i < s.trainingStage ? C_GREEN : RGB(143, 165, 163);
      auto paint = [&](float x0, float y0, float x1, float y1) {
        float q[4][3] = {{pad.x + x0, pad.y + y0, 0.22f}, {pad.x + x1, pad.y + y0, 0.22f},
                         {pad.x + x1, pad.y + y1, 0.22f}, {pad.x + x0, pad.y + y1, 0.22f}};
        poly(q, 4, color, v.tri, v.ntri, MAX_WORLD_TRI);
      };
      paint(-4, -8, -2, 8);
      paint(2, -8, 4, 8);
      paint(-2, -1, 2, 1);
      paint(-13, -13, 13, -11);
      paint(-13, 11, 13, 13);
    }
  }
  v.grpStart[v.ngrp] = v.ntri;
  v.nworld = v.ntri;
  // air race: the three racers along the gate path
  if (s.mode == MISSION && s.mission == M_RACE && s.phase == P_AIR)
    for (int k = 0; k < 3; k++) {
      float d = fmaxf(0, fminf(s.pathCum[NG] - 1, s.racerD[k]));
      int sg = 0;
      while (sg < NG - 1 && s.pathCum[sg + 1] < d) sg++;
      float L = s.pathCum[sg + 1] - s.pathCum[sg], t = L > 0 ? (d - s.pathCum[sg]) / L : 0;
      float rx = s.pathX[sg] + (s.pathX[sg + 1] - s.pathX[sg]) * t, ry = s.pathY[sg] + (s.pathY[sg + 1] - s.pathY[sg]) * t;
      float rz = s.pathZ[sg] + (s.pathZ[sg + 1] - s.pathZ[sg]) * t;
      float side = (k - 1) * 35;  // spread across the gate
      float hy = atan2f(s.pathX[sg + 1] - s.pathX[sg], s.pathY[sg + 1] - s.pathY[sg]);
      rx += cosf(hy) * side; ry -= sinf(hy) * side;
      float c[3];
      cam(rx, ry, rz, c);
      if (c[2] < 2 || c[2] > 6000) continue;
      float RF[3], RR[3], RU[3];
      attitudeBasis(hy, 0, 0, RF, RR, RU);
      model(rx, ry, rz, RF, RR, RU, v.tri, v.ntri, MAX_TRI, false, s.racerType[k], 1 + k % 3, false, 0);
    }
  // ghost of your best gate rush
  if (s.mode == MISSION && s.mission == M_GATE_RUSH && ghostPlayN > 1 && s.phase == P_AIR) {
    float pos = s.mtime / 0.2f;
    int i0 = (int)pos;
    if (i0 < ghostPlayN - 1) {
      float f = pos - i0;
      const GhostSample &a = ghostPlay[i0], &b = ghostPlay[i0 + 1];
      float gx = (a.x + (b.x - a.x) * f) * 0.5f, gy = (a.y + (b.y - a.y) * f) * 0.5f, gh = (a.h + (b.h - a.h) * f) * 0.1f;
      float GF[3], GR[3], GU[3];
      attitudeBasis(a.yaw / 40.0f, a.pitch / 80.0f, a.bank / 40.0f, GF, GR, GU);
      float c[3];
      cam(gx, gy, gh, c);
      if (c[2] > 2 && c[2] < 6000) model(gx, gy, gh, GF, GR, GU, v.tri, v.ntri, MAX_TRI, false, s.plane, 0, true);
    }
  }
  if (missionIs(s, M_LANDING_GHOST) && landingGhost.count > 1 && s.phase == P_AIR && !s.replay) {
    float pos = landingAttemptTime / LANDING_GHOST_STEP;
    int i = static_cast<int>(pos);
    if (i + 1 < landingGhost.count) {
      const GhostSample &a = landingGhost.samples[i], &b = landingGhost.samples[i + 1];
      float f = pos - i;
      float gx = (a.x + (b.x - a.x) * f) * 0.5f, gy = (a.y + (b.y - a.y) * f) * 0.5f;
      float gh = (a.h + (b.h - a.h) * f) * 0.1f;
      float gf[3], gr[3], gu[3];
      attitudeBasis(a.yaw / 40.0f, a.pitch / 80.0f, a.bank / 40.0f, gf, gr, gu);
      float c[3]; cam(gx, gy, gh, c);
      if (c[2] > 2 && c[2] < 6000)
        model(gx, gy, gh, gf, gr, gu, v.tri, v.ntri, MAX_TRI, false, landingGhost.plane, 0, true, 1);
    }
  }
  if (missionIs(s, M_GO_AROUND) && s.goAroundStage < 2) {
    float c[3]; cam(0, 340, 0, c);
    if (c[2] > 2 && c[2] < 6000) {
      float f[3], r[3], u[3];
      attitudeBasis(1.57f, 0, 0, f, r, u);
      model(0, 340, 0, f, r, u, v.tri, v.ntri, MAX_TRI, false, TWINJET, 0, false, 1);
    }
  }
  if (isExtraMission(s)) {
    const auto wood = RGB(177,132,73), dark = RGB(102,75,47), mark = RGB(241,204,56);
    auto pad = [&](ExtraFix p, float width) {
      box(p.x-width,p.x+width,p.y-width,p.y+width,p.z-.7f,p.z, dark,dark,dark,mark);
      quad(p.x-width*.7f,p.y,p.z+.05f,p.x+width*.7f,p.y,p.z+.05f,
           p.x+width*.7f,p.y+2,p.z+.05f,p.x-width*.7f,p.y+2,p.z+.05f,C_BLACK);
    };
    auto cable = [&](float x,float y,float z,float ex_,float ey_,float ez_) {
      const float q[4][3] = {{x-.22f,y,z}, {x+.22f,y,z}, {ex_+.22f,ey_,ez_}, {ex_-.22f,ey_,ez_}};
      poly(q,4,RGB(242,220,111),v.tri,v.ntri,MAX_TRI);
    };
    switch (s.mission) {
      case M_SLING: {
        auto pickup = slingPad(s, false), drop = slingPad(s, true);
        pad(pickup, 10); pad(drop, 11);
        ExtraFix load = s.extra.stage ? ExtraFix{s.x+s.extra.loadX,s.y+s.extra.loadY,s.h-12} : pickup;
        if (s.extra.stage) cable(s.x,s.y,s.h+1,load.x,load.y,load.z+2);
        box(load.x-2,load.x+2,load.y-2,load.y+2,load.z,load.z+2.4f,wood,dark,dark,wood);
        break;
      }
      case M_DOCK: {
        auto dock = dockPoint(s);
        box(dock.x-9,dock.x+9,dock.y,dock.y+54,0,.7f,wood,dark,dark,wood);
        for (int i : {-1,1})
          box(dock.x+i*8-1,dock.x+i*8+1,dock.y-1,dock.y+1,0,3,dark,dark,dark,mark);
        break;
      }
      case M_ROOFTOP: {
        auto roof = roofPad(s);
        auto wall = RGB(147,171,184), shadow = RGB(81,115,130);
        box(roof.x-23,roof.x+23,roof.y-23,roof.y+23,roof.z-38,roof.z,wall,shadow,wall,shadow);
        pad(roof,17);
        for (int side : {-1,1}) {
          float x = roof.x+side*4;
          quad(x-1,roof.y-7,roof.z+.1f,x+1,roof.y-7,roof.z+.1f,x+1,roof.y+7,roof.z+.1f,x-1,roof.y+7,roof.z+.1f,C_WHITE);
        }
        break;
      }
      case M_NVG: pad({-200,800,.3f},15); break;
      case M_AEROTOW:
        if (!s.extra.stage) {
          auto tow = towPlane(s);
          static constexpr float north[] = {0,1,0}, east[] = {1,0,0}, up[] = {0,0,1};
          cable(s.x,s.y+3,s.h+1,tow.x,tow.y-12,tow.z+2);
          model(tow.x,tow.y,tow.z,north,east,up,v.tri,v.ntri,MAX_TRI,false,TURBOPROP);
        }
        break;
      case M_HISTORY:
        if (!s.extra.stage) {
          for (int side : {-1,1})
            box(side*142-3,side*142+3,-1055,-1045,20,250,mark,wood,mark,mark);
          box(-142,142,-1054,-1046,247,253,mark,wood,mark,mark);
        }
        break;
      default: break;
    }
  }
  if (v.external && !s.spotting) model(s.x, s.y, s.h, PF, PR, PU, v.tri, v.ntri, MAX_TRI, true, s.plane, s.livery, false, s.onWater ? 0 : s.gear);
  if (v.external && !s.spotting && s.plane != HELICOPTER && (s.flaps > 0.02f || s.spoilers > 0.02f)) {
    const bool prop = s.plane == TURBOPROP || s.plane == SEAPLANE;
    const bool cargo = s.plane == CARGO_JET, wide = s.plane == WIDEBODY;
    const bool rear = s.plane == BUSINESS_JET, glider = s.plane == GLIDER;
    const float rootZ = cargo ? 5.95f : s.plane == SEAPLANE ? 4.95f : s.plane == TURBOPROP ? 3.05f : 2.0f;
    const float rootSpan = cargo || wide ? 2.65f : rear ? 1.55f : 1.9f;
    const float tipSpan = s.plane == TWINJET ? 14.6f : 17.0f;
    const float flapIn = (4 - rootSpan) / (tipSpan - rootSpan), flapOut = (12 - rootSpan) / (tipSpan - rootSpan);
    const float back = cargo ? -5 : -2.5f, tipBack = prop ? -1 : cargo ? -6 : rear ? -11.5f : -7.5f;
    const float backIn = back + (tipBack - back) * flapIn;
    const float backOut = back + (tipBack - back) * flapOut;
    const float zIn = rootZ + 1.2f * flapIn, zOut = rootZ + 1.2f * flapOut;
    auto surface = [&](const float local[4][3], int side, uint16_t colour) {
      float world[4][3];
      for (int k = 0; k < 4; ++k)
        for (int i = 0; i < 3; ++i)
          world[k][i] = (i == 0 ? s.x : i == 1 ? s.y : s.h) + local[k][0] * plane.length * PF[i] +
                        side * local[k][1] * plane.span * PR[i] + local[k][2] * plane.height * PU[i];
      poly(world, 4, colour, v.tri, v.ntri, MAX_TRI);
    };
    for (int side : {-1, 1}) {
      if (s.flaps > 0.02f) {
        const float panel[][3] = {{backIn, 4, zIn}, {backOut, 12, zOut},
          {backOut - 1.6f*s.flaps, 12, zOut - 1.1f*s.flaps}, {backIn - 1.6f*s.flaps, 4, zIn - 1.1f*s.flaps}};
        surface(panel, side, RGB(176, 188, 194));
      }
      if (s.spoilers > 0.02f) {
        float inner = glider ? 2.0f : 5.0f, outer = glider ? 6.0f : 11.0f;
        float frontIn = glider ? 0.7f : backIn + 2.2f, frontOut = glider ? 0.2f : backOut + 2.2f;
        float low = glider ? 1.6f : zIn, high = glider ? 1.7f : zOut;
        const float panel[][3] = {{frontIn, inner, low}, {frontOut, outer, high},
          {frontOut - s.spoilers, outer, high + 1.5f*s.spoilers},
          {frontIn - s.spoilers, inner, low + 1.5f*s.spoilers}};
        surface(panel, side, RGB(126, 136, 148));
      }
    }
  }


  profMark(3);
  // ---- gates -> screen segments (near-plane clipped)
  v.nseg = 0;
  if (missionIs(s, M_SHORT) || (missionIs(s, M_LANDING_GHOST) && landingGhost.count)) {
    bool shortRunway = missionIs(s, M_SHORT);
    float x = shortRunway ? 0 : landingGhost.touchdownX;
    float y = shortRunway ? SHORT_END : landingGhost.touchdownY;
    float width = shortRunway ? RWY_HW : 12;
    float a[3], b[3];
    cam(x - width, y, 0.2f, a);
    cam(x + width, y, 0.2f, b);
    if (a[2] > 2 && b[2] > 2) {
      v.seg[v.nseg++] = {CX + focal * a[0] / a[2], CY - focal * a[1] / a[2],
                         CX + focal * b[0] / b[2], CY - focal * b[1] / b[2],
                         3, shortRunway ? C_RED : RGB(60, 230, 255)};
    }
  }

  if (missionIs(s, M_PRECISION)) {
    for (float y : {180.0f, 300.0f}) {
      float a[3], b[3];
      cam(-RWY_HW, y, 0.3f, a); cam(RWY_HW, y, 0.3f, b);
      if (a[2] > 2 && b[2] > 2)
        v.seg[v.nseg++] = {CX + focal * a[0] / a[2], CY - focal * a[1] / a[2],
                           CX + focal * b[0] / b[2], CY - focal * b[1] / b[2], 3, C_YELLOW};
    }
  }
  for (int i = s.gate; i < NG; i++) {
    const Gate &G = s.g[i];
    float gx = cosf(G.yaw), gy = -sinf(G.yaw);  // gate's lateral axis
    float wc[4][3];
    const float kx[4] = {-1, 1, 1, -1}, kz[4] = {-1, -1, 1, 1};
    for (int k = 0; k < 4; k++) {
      wc[k][0] = G.x + kx[k] * GATE_HW * gx;
      wc[k][1] = G.y + kx[k] * GATE_HW * gy;
      wc[k][2] = G.z + kz[k] * GATE_HH;
    }
    float dist = hypotf(G.x - s.x, G.y - s.y);
    if (dist > 4000) continue;
    uint16_t col = i == s.gate ? C_YELLOW : RGB(255, 140, 40);
    uint8_t t = dist < 250 ? 4 : dist < 600 ? 3 : dist < 1200 ? 2 : 1;
    for (int k = 0; k < 4; k++) {
      float a[3], b[3];
      cam(wc[k][0], wc[k][1], wc[k][2], a);
      cam(wc[(k + 1) & 3][0], wc[(k + 1) & 3][1], wc[(k + 1) & 3][2], b);
      const float NEAR = 1;
      if (a[2] < NEAR && b[2] < NEAR) continue;
      if (a[2] < NEAR || b[2] < NEAR) {
        float tt = (NEAR - a[2]) / (b[2] - a[2]);
        float m[3] = {a[0] + (b[0] - a[0]) * tt, a[1] + (b[1] - a[1]) * tt, NEAR};
        if (a[2] < NEAR) memcpy(a, m, sizeof m); else memcpy(b, m, sizeof m);
      }
      Seg &sg = v.seg[v.nseg++];
      sg.x0 = CX + focal * a[0] / a[2];
      sg.y0 = CY - focal * a[1] / a[2];
      sg.x1 = CX + focal * b[0] / b[2];
      sg.y1 = CY - focal * b[1] / b[2];
      sg.t = t;
      sg.c = col;
    }
  }

  profMark(4);
  // ---- sprites: clouds (600 m cells) and trees (40 m cells), back to front
  v.nspr = 0;
  auto push = [&](const Spr &sp_) {
    if (v.nspr < MAX_SPR) { v.spr[v.nspr++] = sp_; return; }
    int far = 0;  // full: replace the farthest if this one is nearer
    for (int i = 1; i < v.nspr; i++) if (v.spr[i].z > v.spr[far].z) far = i;
    if (sp_.z < v.spr[far].z) v.spr[far] = sp_;
  };
  if (ez < 3000 && (s.weather == WX_CLEAR || s.weather == WX_CLOUDY || s.weather == WX_WINDY)) {  // fair-weather clouds
    const float CELL = 600;
    int ci = (int)floorf(s.x / CELL), cj = (int)floorf(s.y / CELL);
    for (int j = cj - 7; j <= cj + 7; j++)
      for (int i = ci - 7; i <= ci + 7; i++) {
        uint32_t hh = hash2(i, j, 77);
        if ((hh & (s.weather == WX_CLOUDY ? 1 : 3)) != 0) continue;
        float wx = (i + ((hh >> 4) & 255) / 256.0f) * CELL, wy = (j + ((hh >> 12) & 255) / 256.0f) * CELL;
        float wz = 380 + ((hh >> 20) & 255), rad = 70 + ((hh >> 8) & 63) * 1.5f;
        float c[3];
        cam(wx, wy, wz, c);
        if (c[2] < 20) continue;
        // at cloud height, distant clouds all sit on the horizon and merge into one line: lose them in the haze
        if (c[2] > 2500 && fabsf(wz - ez) < rad * 1.5f + c[2] * 0.03f) continue;
        float rs = focal * rad / c[2];
        if (rs < 1.5f) continue;
        if (rs > 400) rs = 400;
        float sx_ = CX + focal * c[0] / c[2], sy_ = CY - focal * c[1] / c[2];
        if (sx_ < -2 * rs || sx_ > W + 2 * rs || sy_ < -rs || sy_ > H + rs) continue;
        Spr q = {};
        q.kind = 1;
        q.seed = hh >> 28;
        q.z = c[2];
        q.a[0] = sx_; q.a[1] = sy_;
        q.a[2] = R[2]; q.a[3] = U[2];  // world-up on screen, so the cloud row follows bank
        q.r = rs;
        q.ya = (int16_t)(sy_ - 1.6f * rs);
        q.yb = (int16_t)(sy_ + 1.6f * rs);
        push(q);
      }
  }
  if (eye < 700 && !v.deck && v.fog < 0.5f) {
    const float CELL = 40;
    int ci = (int)floorf(s.x / CELL), cj = (int)floorf(s.y / CELL);
    float hfx = F[0], hfy = F[1], hn = hypotf(hfx, hfy);
    if (hn > 1e-3f) { hfx /= hn; hfy /= hn; }
    for (int j = cj - 11; j <= cj + 11; j++)
      for (int i = ci - 11; i <= ci + 11; i++) {
        float dxc = (i + 0.5f) * CELL - ex, dyc = (j + 0.5f) * CELL - ey;
        if (dxc * hfx + dyc * hfy < -60) continue;  // behind the camera: no hash, no projection
        uint32_t hh = hash2(i, j, 5);
        if ((hh & land.treeMask) != 0) continue;
        float wx = (i + 0.2f + ((hh >> 4) & 255) / 420.0f) * CELL, wy = (j + 0.2f + ((hh >> 12) & 255) / 420.0f) * CELL;
        if (city && !cityPark((int)floorf(wx / (1 << CITY_BLOCK_SHIFT)), (int)floorf(wy / (1 << CITY_BLOCK_SHIFT)))) continue;
        if (waterAt(s, wx, wy, 6)) continue;  // no trees in the water
        // keep the airports (runway, apron, terminal) clear
        bool onField = false;
        for (int ap = 0; ap < airportCount(s); ap++) {
          float lx = wx - s.airports[ap].x, ly = wy - s.airports[ap].y;
          if (lx > -RWY_HW - 60 + (ap == 0 ? RWY2_X : 0) && lx < AIRPORT_LAYOUTS[ap].eastEdge() + 50 && ly > -1000 && ly < RWY_LEN + 1000) {  // approaches kept clear too
            onField = true;
            break;
          }
        }
        if (onField) continue;
        float c[3], t[3], hgt = 10 + ((hh >> 20) & 15);
        cam(wx, wy, 0, c);
        if (c[2] < 4) continue;
        cam(wx, wy, hgt, t);
        float bx_ = CX + focal * c[0] / c[2], by_ = CY - focal * c[1] / c[2];
        float tz = t[2] > 1 ? t[2] : c[2];
        float tx = CX + focal * t[0] / tz, ty = CY - focal * t[1] / tz;
        float axx = tx - bx_, ayy = ty - by_, len = hypotf(axx, ayy);
        if (len < 2) continue;
        float mx = fminf(bx_, tx), Mx = fmaxf(bx_, tx);
        if (Mx < -len || mx > W + len) continue;
        Spr q = {};
        q.kind = 0;
        q.z = c[2];
        q.a[0] = bx_; q.a[1] = by_; q.a[2] = tx; q.a[3] = ty;
        q.r = len;
        q.ya = (int16_t)fmaxf(-2000, fminf(by_, ty) - len * 0.4f);  // a tree beside the camera can reach far off screen
        q.yb = (int16_t)fminf(H + 2000, fmaxf(by_, ty) + len * 0.4f);
        push(q);
      }
  }
  // missions: fires and their smoke, the jumpers' canopies
  auto skySprite = [&](int kind, float wx, float wy, float wz, float rad, float colour) {
    float c[3];
    cam(wx, wy, wz, c);
    if (c[2] < 10) return;
    float rs = fminf(120, focal * rad / c[2]);
    if (rs < 1) return;
    float sx_ = CX + focal * c[0] / c[2], sy_ = CY - focal * c[1] / c[2];
    if (sx_ < -2 * rs || sx_ > W + 2 * rs || sy_ < -2 * rs || sy_ > H + 2 * rs) return;
    Spr q = {};
    q.kind = kind; q.z = c[2]; q.a[0] = sx_; q.a[1] = sy_; q.a[2] = colour; q.a[3] = U[2]; q.r = rs;
    q.ya = (int16_t)(sy_ - 1.6f * rs); q.yb = (int16_t)(sy_ + 2.2f * rs);
    push(q);
  };
  if (missionIs(s, M_SKYWRITE))
    for (int i = s.extra.sampleCount > 24 ? s.extra.sampleCount - 24 : 0; i < s.extra.sampleCount; ++i) {
      const auto &point = s.extra.smoke[i];
      if (point.pen) skySprite(1,point.x,point.y,point.z,13,0);
    }
  if (v.external && (s.emerg == FAIL_FIRE || (s.noEngine && s.emerg == FAIL_ENGINE))) {  // burning or smoking engine
    auto at = [&](uint8_t kind, float back, float up, float r) {
      skySprite(kind, s.x + PR[0] * 6 - PF[0] * back + PU[0] * up, s.y + PR[1] * 6 - PF[1] * back + PU[1] * up,
                s.h + PR[2] * 6 - PF[2] * back + PU[2] * up, r, 0);
    };
    for (int i = 0; i < 4; i++) at(6, 8 + i * 7 + fmodf(s.clockT * 14, 7), 2.4f + i * 0.6f, 0.7f + i * 0.3f);
    if (s.emerg == FAIL_FIRE) at(5, 1, 3, 1.6f);
  }
  if (s.mode == MISSION && s.mission == M_FIRE && !v.deck)
    for (int k = 0; k < 3; k++) {
      if (!(s.fireMask >> k & 1) || hypotf(s.fireX[k] - ex, s.fireY[k] - ey) > 9000) continue;
      skySprite(5, s.fireX[k], s.fireY[k], 6, 18, 0);
      for (int lvl = 0; lvl < 3; lvl++) skySprite(6, s.fireX[k] + lvl * 15, s.fireY[k], 40 + lvl * 55, 22 + lvl * 10, 0);
    }
  if (s.mode == MISSION && s.mission == M_SKYDIVE && s.jumped && s.jumpT < s.dropH / 12)
    for (int k = 0; k < 4; k++)
      skySprite(3, s.dropX + s.wind * s.jumpT + (k - 1.5f) * 12 * fminf(1, s.jumpT / 10), s.dropY + ((k & 1) ? 10 : -10) * fminf(1, s.jumpT / 10),
                s.dropH - 12 * s.jumpT, 4, (float)k);
  if (s.plane == GLIDER && !v.deck) {  // a small cumulus marks each thermal near you
    int ci = (int)floorf(ex / 1800), cj = (int)floorf(ey / 1800);
    for (int j = cj - 3; j <= cj + 3; j++)
      for (int i = ci - 3; i <= ci + 3; i++) {
        bool on;
        float tx, ty;
        thermalAt(i, j, on, tx, ty);
        if (on) skySprite(1, tx, ty, 700, 90, 0);
      }
  }
  // hot-air balloons drifting and paragliders circling (2.5 km cells near you)
  if (!v.deck && v.fog < 0.5f) {
    const float CELL = 2500;
    int ci = (int)floorf(ex / CELL), cj = (int)floorf(ey / CELL);
    for (int j = cj - 2; j <= cj + 2; j++)
      for (int i = ci - 2; i <= ci + 2; i++) {
        uint32_t h = hash2(i, j, 404);
        int kind = (h & 7) < 3 ? 2 : (h & 7) < 5 ? 3 : 0;
        if (!kind) continue;
        float bx = (i + 0.2f + ((h >> 4) & 255) / 420.0f) * CELL, by = (j + 0.2f + ((h >> 12) & 255) / 420.0f) * CELL, bz;
        float rad;
        if (kind == 2) { bx += s.clockT * 2; bz = 250 + (h >> 20) % 250; rad = 11; }
        else { float a = s.clockT * 0.25f + i; bx += cosf(a) * 60; by += sinf(a) * 60; bz = 150 + (h >> 20) % 150; rad = 6; }
        float c[3];
        cam(bx, by, bz, c);
        if (c[2] < 15) continue;
        float rs = focal * rad / c[2];
        if (rs < 1) continue;
        float sx_ = CX + focal * c[0] / c[2], sy_ = CY - focal * c[1] / c[2];
        if (sx_ < -2 * rs || sx_ > W + 2 * rs || sy_ < -2 * rs || sy_ > H + 2 * rs) continue;
        Spr q = {};
        q.kind = kind;
        q.z = c[2];
        q.a[0] = sx_; q.a[1] = sy_;
        q.a[2] = (float)((h >> 9) % 4);  // colour
        q.r = fminf(60, rs);
        q.ya = (int16_t)(sy_ - 1.5f * q.r);
        q.yb = (int16_t)(sy_ + 2.2f * q.r);
        push(q);
      }
  }
  for (int i = 1; i < v.nspr; i++) {  // insertion sort, far first
    Spr k = v.spr[i];
    int j = i - 1;
    while (j >= 0 && v.spr[j].z < k.z) { v.spr[j + 1] = v.spr[j]; j--; }
    v.spr[j + 1] = k;
  }

  profMark(5);
  // ---- arrow towards the next gate (or the destination runway) when it is off screen
  float tg[3] = {};
  bool taxi = s.phase == P_TAXI;
  if (taxi) {  // on the ground: point at the free gate
    float gx_, gy_;
    parkPoint(s, s.ap, gx_, gy_);
    cam(gx_, gy_, 3, tg);
  } else if (s.gate < NG) cam(s.g[s.gate].x, s.g[s.gate].y, s.g[s.gate].z, tg);
  else if (s.mode == MISSION && s.mission == M_CARRIER) {
    float cx, cy, cyaw;
    carrierAt(s, cx, cy, cyaw);
    cam(cx, cy, 18, tg);
  } else if (float mx, my, mz; missionTarget(s, mx, my, mz)) {
    cam(mx, my, mz, tg);
  } else if (s.emerg) {  // divert: to the nearer runway end
    float ox = s.airports[s.divert].x, oy = s.airports[s.divert].y;
    cam(ox, s.y < oy + RWY_LEN / 2 ? oy - 300 : oy + RWY_LEN + 300, 0, tg);
  } else if (s.mode != FREEPLAY) {
    float dtx, dty;
    int ddir;
    legDest(s, dtx, dty, ddir);
    cam(dtx, dty + ddir * 150, 0, tg);
  }
  float scx = tg[2] > 1 ? focal * tg[0] / tg[2] : 0, scy = tg[2] > 1 ? -focal * tg[1] / tg[2] : 0;
  v.arrow = ((s.phase == P_AIR && (s.mode != FREEPLAY || s.emerg || s.jobTo >= 0)) || taxi) && (tg[2] <= 1 || fabsf(scx) > CX - 10 || fabsf(scy) > CY - 10);
  if (v.arrow) {
    float ax = tg[2] > 1 ? scx : tg[0], ay = tg[2] > 1 ? scy : -tg[1];
    float n = hypotf(ax, ay);
    if (n < 1e-3f) { ax = 0; ay = -1; n = 1; }
    v.ax = ax / n;
    v.ay = ay / n;
  }

  // ---- guidance corridor: a tunnel of frames every 200 m along the path ahead, "^" chevrons on its
  // sides; green inside, amber near the edge, red outside (plus an arrow back to it)
  v.nchev = 0;
  v.onPath = 0;
  v.arrowRed = false;
  bool hasGates = s.mode == ROUTE || missionIs(s, M_RIVER_RUN) || (s.mode == MISSION && (s.mission == M_GATE_RUSH || s.mission == M_MOVING || s.mission == M_RACE));
  bool guided = (s.mode == ROUTE && (!s.longHaul || (s.talk >= TALK_APPROACH && haulToGo(s) < haulFinal(s.plane)))) || s.mode == LANDING || missionIs(s, M_BUSH) ||
                missionIs(s, M_RIVER_RUN) ||
                (finishesOnRunway(s) && (!missionIs(s, M_GO_AROUND) || s.goAroundStage == 2)) ||
                (s.mode == MISSION && (s.mission == M_BB_POWER || s.mission == M_BB_DIVERT)) ||
                (s.mode == MISSION && s.mission != M_AIRPORT_HOP && s.mission != M_NIGHT && s.mission != M_TIMED &&
                 s.mission != M_AERO && s.mission != M_CARRIER && s.mission != M_L1 && s.mission != M_L2 && s.mission < M_FIRE);
  if (s.phase == P_AIR && guided) {
    float px[NG + 2], py[NG + 2], pz[NG + 2];
    int np = 0;
    auto push = [&](float x, float y, float z) { px[np] = x; py[np] = y; pz[np] = z; np++; };
    if (hasGates && s.gate > 0 && s.gate <= NG) push(s.g[s.gate - 1].x, s.g[s.gate - 1].y, s.g[s.gate - 1].z);
    else if (s.longHaul) {  // the ILS beam
      float lx, ly;
      int ldir;
      legDest(s, lx, ly, ldir);
      push(lx, ly - ldir * haulFinal(s.plane), haulFinal(s.plane) * HAUL_GLIDE);
    } else push(s.rox, s.roy, s.roz);
    if (hasGates) for (int i = s.gate; i < NG; i++) push(s.g[i].x, s.g[i].y, s.g[i].z);
    if (!(s.mode == MISSION && (s.mission == M_GATE_RUSH || s.mission == M_MOVING || s.mission == M_RACE || s.mission == M_RIVER_RUN))) {
      float dtx, dty;
      int ddir;
      legDest(s, dtx, dty, ddir);
      float aim = missionIs(s, M_BUSH) ? 70 : 250;
      push(dtx, dty + ddir * aim, 3);
    }
    if (np >= 2) {
      // nearest point on the first two path legs: how far along, and how far off
      int seg0 = 0;
      float best = 1e18f, t = 0, lat = 0, dz = 0;
      for (int sg = 0; sg < np - 1 && sg < 2; sg++) {
        float ax_ = px[sg + 1] - px[sg], ay_ = py[sg + 1] - py[sg], L0 = fmaxf(1, hypotf(ax_, ay_));
        float tt = ((s.x - px[sg]) * ax_ + (s.y - py[sg]) * ay_) / L0;
        tt = tt < 0 ? 0 : tt > L0 ? L0 : tt;
        float qx = px[sg] + ax_ * tt / L0, qy = py[sg] + ay_ * tt / L0, qz = pz[sg] + (pz[sg + 1] - pz[sg]) * tt / L0;
        float l = hypotf(s.x - qx, s.y - qy), z = s.h - qz, d2 = l * l + z * z;
        if (d2 < best) { best = d2; seg0 = sg; t = tt; lat = l; dz = z; }
      }
      float dev = fmaxf(lat / 60, fabsf(dz) / 40);
      v.onPath = dev < 0.6f ? 0 : dev < 1 ? 1 : 2;
      const float HW = 40, HH = 25;  // tunnel half width / half height
      float d = t + 100;
      int seg = seg0;
      bool rejoinSet = false;
      while (v.nchev < 14 && seg < np - 1) {
        float sx_ = px[seg + 1] - px[seg], sy_ = py[seg + 1] - py[seg], L = fmaxf(1, hypotf(sx_, sy_));
        if (d > L) { d -= L; seg++; continue; }
        float k = d / L, cx_ = px[seg] + sx_ * k, cy_ = py[seg] + sy_ * k, cz_ = pz[seg] + (pz[seg + 1] - pz[seg]) * k;
        float rx_ = sy_ / L, ry_ = -sx_ / L;  // horizontal, right of the path direction
        if (!rejoinSet && v.onPath == 2) {  // red: point the arrow at the corridor ahead
          float c[3];
          cam(cx_, cy_, cz_, c);
          float sx = c[2] > 1 ? focal * c[0] / c[2] : c[0], sy = c[2] > 1 ? -focal * c[1] / c[2] : -c[1];
          float n = hypotf(sx, sy);
          if (c[2] <= 1 || fabsf(sx) > CX - 20 || fabsf(sy) > CY - 20) {
            v.arrow = true;
            v.arrowRed = true;
            v.ax = n > 1e-3f ? sx / n : 0;
            v.ay = n > 1e-3f ? sy / n : -1;
          }
          rejoinSet = true;
        }
        float cr[4][3];
        const float kx[4] = {-1, 1, 1, -1}, kz[4] = {1, 1, -1, -1};
        bool ok = true;
        float zsum = 0;
        for (int i = 0; i < 4 && ok; i++) {
          cam(cx_ + rx_ * HW * kx[i], cy_ + ry_ * HW * kx[i], cz_ + HH * kz[i], cr[i]);
          ok = cr[i][2] > 5;
          zsum += cr[i][2];
        }
        float f[3];
        float fk = fminf(1, (d + 40) / L);
        cam(px[seg] + sx_ * fk, py[seg] + sy_ * fk, pz[seg] + (pz[seg + 1] - pz[seg]) * fk, f);
        d += 200;
        if (!ok) continue;
        View::Chev &q = v.chev[v.nchev];
        float mnx = 1e9f, mxx = -1e9f, mny = 1e9f, mxy = -1e9f;
        for (int i = 0; i < 4; i++) {
          q.cx[i] = CX + focal * cr[i][0] / cr[i][2];
          q.cy[i] = CY - focal * cr[i][1] / cr[i][2];
          mnx = fminf(mnx, q.cx[i]); mxx = fmaxf(mxx, q.cx[i]); mny = fminf(mny, q.cy[i]); mxy = fmaxf(mxy, q.cy[i]);
        }
        float zc = zsum / 4;
        q.sz = fminf(44, focal * 14 / zc);
        if (q.sz < 2.5f) break;  // too far to see
        q.shade = zc > 1600 ? 2 : zc > 700 ? 1 : 0;
        if (mxx + q.sz < 0 || mnx - q.sz > W || mxy + q.sz < 0 || mny - q.sz > H) continue;
        float mx = (q.cx[0] + q.cx[2]) / 2, my = (q.cy[0] + q.cy[2]) / 2, ux, uy;
        if (f[2] > 1) { ux = CX + focal * f[0] / f[2] - mx; uy = CY - focal * f[1] / f[2] - my; }
        else { ux = f[0]; uy = -f[1]; }
        float un = hypotf(ux, uy);
        if (un < 1e-3f) { ux = 0; uy = -1; un = 1; }
        q.ux = ux / un; q.uy = uy / un;
        v.nchev++;
      }
    }
  }

  // ---- replay: ring on the runway where you touched down
  v.replay = s.replay;
  v.tdOn = false;
  if (s.replay && (!s.director || (s.directorHasTouch && s.replayT >= s.directorCut))) {
    v.tdOn = true;
    for (int k = 0; k < 12 && v.tdOn; k++) {
      float c[3];
      cam(s.tdWX + 14 * cosf(k * 0.5236f), s.tdWY + 14 * sinf(k * 0.5236f), 0.1f, c);
      if (c[2] < 2) v.tdOn = false;
      else { v.tdx[k] = CX + focal * c[0] / c[2]; v.tdy[k] = CY - focal * c[1] / c[2]; }
    }
  }

  // ---- birds: a V of 7, flapping
  v.nbird = 0;
  if ((s.birdLife > 0 || missionIs(s, M_FLOCK)) && s.phase == P_AIR) {
    bool escort = missionIs(s, M_FLOCK);
    auto flock = escort ? flockCenter(s) : ExtraFix{s.birdX,s.birdY,s.birdZ};
    float vx = escort ? .19f * cosf(s.mtime*.031f) : s.birdVX / 13;
    float vy = escort ? .98f : s.birdVY / 13;  // unit direction
    for (int k = 0; k < 7; k++) {
      float side = (k - 3) * 6, back = fabsf(k - 3.0f) * 5;
      float bx = flock.x - vx * back + vy * side, by = flock.y - vy * back - vx * side;
      float c[3];
      cam(bx, by, flock.z, c);
      if (c[2] < 3) continue;
      float sx = CX + focal * c[0] / c[2], sy = CY - focal * c[1] / c[2];
      if (sx < 0 || sx >= W || sy < 0 || sy >= H) continue;
      v.bird[v.nbird++] = {(int16_t)sx, (int16_t)sy, (uint8_t)fmaxf(2, fminf(12, focal * 1.2f / c[2]))};
    }
  }

  // ---- traffic callsigns for visible AI aircraft
  v.ntag = 0;
  for (int i = 0; i < s.nai; i++) {
    const Sim::Ai &a = s.ai[i];
    float d = sqrtf((a.x - s.x) * (a.x - s.x) + (a.y - s.y) * (a.y - s.y) + (a.h - s.h) * (a.h - s.h));
    if (d > 8000 || v.ntag >= MAX_AIRPORTS * 2) continue;
    if ((v.deck && a.h < s.cloudTop) || (v.fog > 0.5f && d > 300)) continue;
    float c[3];
    cam(a.x, a.y, a.h + 12 * PLANES[a.type].height, c);
    if (c[2] < 5) continue;
    float sx = CX + focal * c[0] / c[2], sy = CY - focal * c[1] / c[2];
    if (sx < 8 || sx > W - 8 || sy < 14 || sy > H - 30) continue;
    View::Tag &t = v.tag[v.ntag++];
    t.x = (int16_t)sx;
    t.y = (int16_t)sy;
    snprintf(t.name, sizeof t.name, "AIR %d", aiCallsign(i));
    t.lead = i == s.lead;
  }

  // ---- cockpit instruments + ILS: nearest runway end you're lined up on within 10 km
  v.hood = !s.replay && s.hood && s.phase == P_AIR && s.h > 60;
  v.instr = s.cam == CAM_COCKPIT && (s.phase == P_AIR || s.phase == P_TAKEOFF);
  v.ils = false;
  if (v.instr && s.phase == P_AIR) {
    float best = 10000;
    for (int ap = 0; ap < airportCount(s); ap++)
      for (int end = 0; end < 2; end++) {
        if (!s.deckRunway && s.mode == LANDING && (ap != destAirport(s) || end != (s.approach & 1))) continue;
        if (s.deckRunway && s.deckRunway != ap * 2 + end + 1) continue;
        if (!s.deckRunway && s.mode == FREEPLAY && s.radioRunway && s.radioRunway != ap * 2 + end + 1) continue;
        float ox = s.airports[ap].x, ty = end ? s.airports[ap].y + RWY_LEN : s.airports[ap].y;
        if (!s.deckRunway && s.mode == LANDING && s.approach / 2 == MAX_AIRPORTS) ox += RWY2_X;
        float hdg = end ? (float)M_PI : 0, toGo = end ? s.y - ty : ty - s.y;
        if (toGo < 200 || toGo > best || fabsf(wrapPi(s.yaw - hdg)) > 0.6f || fabsf(s.x - ox) > 1500) continue;
        best = toGo;
        float dist = toGo + 300, ideal = dist * 0.0524f;  // aim 300 m past the threshold, 3 degrees
        v.ils = true;
        // needles point to where the beam is: runway to your left -> needle left; you're high -> needle low
        v.ilsLoc = (int8_t)fmaxf(-22, fminf(22, -(s.x - ox) * (end ? -1 : 1) / 40 * 22 / 4));
        v.ilsGs = (int8_t)fmaxf(-22, fminf(22, (s.h - ideal) / fmaxf(15, dist * 0.012f) * 11));
      }
  }

  // ---- minimap (north up)
  v.mhx = sinf(s.yaw);
  v.mhy = cosf(s.yaw);

  profMark(6);
  // ---- HUD text
  if (s.units) {  // knots, feet, feet per minute
    snprintf(v.spd, sizeof v.spd, "%dKT", (int)(shownSpeed(s) * 1.944f));
    snprintf(v.alt, sizeof v.alt, "%dFT", (int)(shownAltitude(s) * 3.281f));
    snprintf(v.vs, sizeof v.vs, "VS %+d", (int)(s.vs * 196.85f));
  } else {
    snprintf(v.spd, sizeof v.spd, "%dkm/h", (int)(shownSpeed(s) * 3.6f));
    snprintf(v.alt, sizeof v.alt, "%dm", (int)shownAltitude(s));
    snprintf(v.vs, sizeof v.vs, "VS %+.1f", s.vs);
  }
  if (displaysDead(s)) {
    snprintf(v.spd, sizeof v.spd, "---");
    snprintf(v.alt, sizeof v.alt, "---");
    snprintf(v.vs, sizeof v.vs, "VS ---");
  }
  bool ground = s.phase == P_ROLLOUT || s.phase == P_TAXI || s.phase == P_PARKING;
  if (s.phase == P_PUSHBACK && s.pb == 0 && radioTalks(s) && s.pax > 1) {
    const int on = (int)fminf(s.pax, s.pax * s.boardT / 9);
    if (on < s.pax) snprintf(v.gate, sizeof v.gate, "BOARDING %d/%d", on, s.pax);
    else snprintf(v.gate, sizeof v.gate, "DOORS CLOSED");
  } else if (s.phase == P_PUSHBACK) snprintf(v.gate, sizeof v.gate, "TO RUNWAY");
  else if (ground) snprintf(v.gate, sizeof v.gate, "TO GATE");
  else if (s.longHaul) snprintf(v.gate, sizeof v.gate, "%s %dKM", HAUL_LANDS[haulLocation(s, destAirport(s))].city, (int)fmaxf(0, haulToGo(s) / 1000));
  else if (s.gate < NG) snprintf(v.gate, sizeof v.gate, "GATE %d/%d", s.gate + 1, NG);
  else if (s.mode == LANDING) snprintf(v.gate, sizeof v.gate, "APPROACH %d", s.lvl + 1);
  else if (missionIs(s, M_THERMAL_XC)) snprintf(v.gate, sizeof v.gate, "THERMAL XC");
  else if (missionIs(s, M_PHOTO_SURVEY)) snprintf(v.gate, sizeof v.gate, "PHOTO SURVEY");
  else if (s.mode == MISSION) snprintf(v.gate, sizeof v.gate, "%s", MISSIONS[s.mission].name);
  else snprintf(v.gate, sizeof v.gate, "%s", s.mode == FREEPLAY ? "FREEPLAY" : "LAND");
  v.hint[0] = 0;
  if (s.mode == MISSION && s.mission == M_BB_REJECT && s.phase == P_TAKEOFF)
    snprintf(v.hint, sizeof v.hint, "%s", s.rejectBraking ? "MAX BRAKING" : s.mtime >= 2 ? "FAILURE! TAP BOOT TO BRAKE" : "TAKEOFF ROLL");
  else if (s.phase == P_TAKEOFF)
    snprintf(v.hint, sizeof v.hint, "%s", s.v >= plane.rotate ? "PULL UP!" : s.leg ? "RETURN FLIGHT" : "TAKEOFF ROLL");
  else if (s.phase == P_ROLLOUT && missionIs(s, M_TOUCH_GO) && s.trainingStage == 1)
    snprintf(v.hint, sizeof v.hint, "PULL UP NOW");
  else if (s.phase == P_ROLLOUT && missionIs(s, M_SHORT))
    snprintf(v.hint, sizeof v.hint, "%d M LEFT - BRAKING", (int)fmaxf(0, SHORT_END - s.y));
  else if (s.phase == P_ROLLOUT) snprintf(v.hint, sizeof v.hint, "BRAKING");
  else if (s.phase == P_TAXI)
    snprintf(v.hint, sizeof v.hint, "%s", pavedAt(s, s.x, s.y) ? "TAXI TO GATE" : "ON GRASS");
  else if (s.phase == P_PARKING) snprintf(v.hint, sizeof v.hint, "PARKING");
  else if (s.phase == P_PUSHBACK) snprintf(v.hint, sizeof v.hint, "%s", s.pb == 0 ? "PUSHBACK" : "TAXI TO RUNWAY");
  else if (s.phase == P_AIR && s.mode == LANDING && s.wind != 0)
    snprintf(v.hint, sizeof v.hint, "WIND %d M/S %s", (int)fabsf(s.wind), s.wind > 0 ? "FROM W" : "FROM E");
  else if (s.phase == P_AIR && s.mode == MISSION) {
    char t[8];
    fmtTime(t, sizeof t, s.mtime);
    switch (s.mission) {
      case M_GATE_RUSH: snprintf(v.hint, sizeof v.hint, "TIME %s", t); break;
      case M_ENGINE_OUT: snprintf(v.hint, sizeof v.hint, "NO POWER - GLIDE"); break;
      case M_AIRPORT_HOP: snprintf(v.hint, sizeof v.hint, "FLY TO AIRPORT %c", 'A' + s.target); break;
      case M_NIGHT: snprintf(v.hint, sizeof v.hint, "FIND THE RUNWAY"); break;
      case M_XWIND: snprintf(v.hint, sizeof v.hint, "CROSSWIND %d M/S", (int)fabsf(s.wind)); break;
      case M_MOVING: snprintf(v.hint, sizeof v.hint, "TIME %s", t); break;
      case M_TIMED: snprintf(v.hint, sizeof v.hint, "LAND IN %dS", (int)fmaxf(0, 180 - s.mtime)); break;
      case M_DAILY: snprintf(v.hint, sizeof v.hint, "LAND AT %c", 'A' + s.target); break;
      case M_CARRIER: snprintf(v.hint, sizeof v.hint, "LAND ON THE CARRIER"); break;
      case M_FIRE:
        snprintf(v.hint, sizeof v.hint, "%s %d", s.tank >= 1 ? "DROP ON FIRE" : "SCOOP WATER",
                 (s.fireMask & 1) + (s.fireMask >> 1 & 1) + (s.fireMask >> 2 & 1));
        break;
      case M_RESCUE: snprintf(v.hint, sizeof v.hint, "%s", s.rstage ? "HOVER OVER THE HOSPITAL" :
                              s.hikerFound ? "HOVER OVER THE HIKER" : "SEARCH FOR FLASHING BEACON"); break;
      case M_WEEKLY: snprintf(v.hint, sizeof v.hint, "LEG %d/3: LAND AT %c", s.tourLeg + 1, 'A' + s.target); break;
      case M_LANDING_GHOST: snprintf(v.hint, sizeof v.hint, "%s", landingGhost.count ? "CYAN MARK: BEST TOUCHDOWN" : "LAND TO RECORD YOUR GHOST"); break;
      case M_SHORT: snprintf(v.hint, sizeof v.hint, "STOP BEFORE THE RED LINE"); break;
      case M_TOUCH_GO:
        snprintf(v.hint, sizeof v.hint, "%s", s.trainingStage == 2 ? "CLIMB TO 100 M" :
                 s.trainingStage == 3 ? "RETURN FOR FULL STOP" : "TOUCH DOWN THEN PULL UP");
        break;
      case M_HELIPADS:
        if (s.trainingStage == FINAL_PAD) snprintf(v.hint, sizeof v.hint, "LAND ON PAD 3");
        else snprintf(v.hint, sizeof v.hint, "HOVER 2 S AT PAD %d", s.trainingStage + 1);
        break;
      case M_THERMAL: snprintf(v.hint, sizeof v.hint, "LIFT %+.1f  TARGET 510 M", thermalLift(s, s.x, s.y)); break;
      case M_THERMAL_XC:
        snprintf(v.hint, sizeof v.hint, "THERMAL %d/%d: %d M", s.trainingStage + 1, XC_COUNT,
                 (int)CROSS_COUNTRY[s.trainingStage < XC_COUNT ? s.trainingStage : XC_COUNT - 1].altitude);
        break;
      case M_PHOTO_SURVEY:
        snprintf(v.hint, sizeof v.hint, "%s %d/%d%s",
                 SURVEY[s.trainingStage < SURVEY_COUNT ? s.trainingStage : SURVEY_COUNT - 1].name,
                 s.trainingStage + 1, SURVEY_COUNT, v.surveyScore ? " - TAP BOOT" : "");
        break;
      case M_AIRSHOW:
        snprintf(v.hint, sizeof v.hint, hypotf(s.x - SHOW_X, s.y - SHOW_Y) > SHOW_RADIUS ? "RETURN TO SHOW AREA"
                 : s.h < 95 ? "CLIMB ABOVE 95 M" : "SHOW %d/4  %d S LEFT",
                 __builtin_popcount((unsigned)s.aeroMask), (int)fmaxf(0, SHOW_LIMIT - s.mtime));
        break;
      case M_ISLAND_SHUTTLE:
        snprintf(v.hint, sizeof v.hint, "%s", s.trainingStage ? "RETURN TO HOME RUNWAY" : "LAND ON ISLAND");
        break;
      case M_RIVER_RUN: snprintf(v.hint, sizeof v.hint, "RIVER GATES %d/8", s.gatesHit); break;
      case M_BUSH: snprintf(v.hint, sizeof v.hint, "STRIP %d/%d - LAND NORTH", s.bushLeg + 1, s.nstrips); break;
      case M_CUSTOM: snprintf(v.hint, sizeof v.hint, "LAND AT AIRPORT %c", 'A' + s.customTo); break;
      case M_PRECISION: snprintf(v.hint, sizeof v.hint, "AIM BETWEEN YELLOW LINES"); break;
      case M_FUEL: snprintf(v.hint, sizeof v.hint, "FUEL %d%% - LAND DIRECT", (int)(s.fuel * 100)); break;
      case M_GO_AROUND:
        snprintf(v.hint, sizeof v.hint, "%s", s.goAroundStage == 2 ? "RUNWAY CLEAR - LAND" :
                 s.goAroundStage == 1 ? "GO AROUND - CLIMB TO 210 M" : "APPROACH RUNWAY");
        break;
      case M_IFR: snprintf(v.hint, sizeof v.hint, "%s", s.h > 60 ? "FLY THE NEEDLES" : "RUNWAY IN SIGHT - LAND"); break;
      case M_REFUEL: snprintf(v.hint, sizeof v.hint, "CONTACT %d/30S", (int)s.passDist); break;
      case M_SKYDIVE:
        snprintf(v.hint, sizeof v.hint, "%s", s.jumped ? "JUMPERS DESCENDING" : "DROP 800-1300M, SLOW");
        break;
      case M_BB_POWER: snprintf(v.hint, sizeof v.hint, "GLIDE TO HOME RUNWAY"); break;
      case M_BB_DIVERT: snprintf(v.hint, sizeof v.hint, "LAND AT AIRPORT B"); break;
      case M_AERO: {
        int bank = (int)(fabsf(s.bank) / DEG + 0.5f);
        if (!(s.aeroMask & 1))
          snprintf(v.hint, sizeof v.hint, "ROLL %d/360", (int)(fabsf(s.rollAcc) / DEG));
        else if (!(s.aeroMask & 2))
          snprintf(v.hint, sizeof v.hint, "BANK %d/90  HOLD %.1F/3S", bank, s.edgeT);
        else if (!(s.aeroMask & 4))
          snprintf(v.hint, sizeof v.hint, "BANK %d/180  HOLD %.1F/3S", bank, s.invT);
        else if (!(s.aeroMask & 8))
          snprintf(v.hint, sizeof v.hint, "BANK 55  TURN %d/360", (int)(fabsf(s.turnAcc) / DEG));
        else
          snprintf(v.hint, sizeof v.hint, "WINGS LEVEL  PULL  LOOP %d/360", (int)(s.loopAcc / DEG));
        break;
      }
      case M_RACE: {
        float prog = s.gate < NG ? s.pathCum[s.gate + 1] - hypotf(s.g[s.gate].x - s.x, s.g[s.gate].y - s.y) : s.pathCum[NG];
        int pos = 1;
        for (int k = 0; k < 3; k++) if (s.racerD[k] > prog) pos++;
        snprintf(v.hint, sizeof v.hint, "POSITION %d/4", pos);
        break;
      }
      default: snprintf(v.hint, sizeof v.hint, "%s", s.passDone ? "NOW LAND" : "LOW PASS UNDER 30M"); break;
    }
  } else if (s.phase == P_AIR && (s.mode == ROUTE || s.mode == LANDING) && s.gate >= NG && (!s.longHaul || haulToGo(s) < haulFinal(s.plane)))
    snprintf(v.hint, sizeof v.hint, "LAND ON RUNWAY");
  if (s.phase == P_AIR && s.mode == MISSION && s.mission == M_FORMATION) {
    snprintf(v.hint, sizeof v.hint, "FORMATION %d/60S", (int)s.passDist);
  } else if (s.phase == P_AIR && failureLive(s)) {
    snprintf(v.hint, sizeof v.hint, "HOLD: %s", failureControl(s));
  } else if (s.phase == P_AIR && s.emerg && s.mode == FREEPLAY) {
    snprintf(v.hint, sizeof v.hint, "%s", s.noEngine ? "NO ENGINES - GLIDE" : oneEngine(s) ? "ONE ENGINE - LAND" : "LAND NOW");
  } else if (s.phase == P_AIR && s.lead >= 0 && (!v.hint[0] || s.mode == FREEPLAY)) {
    if (s.leadDist < 250) snprintf(v.hint, sizeof v.hint, "FORMATION");
    else snprintf(v.hint, sizeof v.hint, "JOINING %.1fKM", s.leadDist / 1000);
  } else if (s.phase == P_AIR && s.mode == FREEPLAY && s.jobTo >= 0) {
    const Airport &a = s.airports[s.jobTo];
    snprintf(v.hint, sizeof v.hint, "%s TO %c %.1fKM", s.jobKind ? "PAX" : "CARGO", 'A' + s.jobTo,
             hypotf(a.x - s.x, a.y + RWY_LEN / 2 - s.y) / 1000);
  }
  if (s.mode == MISSION && (s.mission == M_L1 || s.mission == M_L2 || s.mission == M_L3) && s.phase != P_PARKED &&
      s.phase != P_CRASHED)
    snprintf(v.hint, sizeof v.hint, "%s", lessonText(s));
  if (s.plane == HELICOPTER && s.phase == P_TAKEOFF) snprintf(v.hint, sizeof v.hint, "TILT BACK TO LIFT OFF");
  if (s.plane == GLIDER && s.phase == P_AIR && s.mode != MISSION && !failureLive(s))
    snprintf(v.hint, sizeof v.hint, "LIFT %+.1f  %.1fKM", thermalLift(s, s.x, s.y), s.glideDist / 1000);
  if (s.phase != P_PARKED && s.phase != P_CRASHED) extraHint(s, v.hint, sizeof v.hint);
  if (s.phase == P_PARKED) {
    snprintf(v.end1, sizeof v.end1, "PARKED");
    snprintf(v.end2, sizeof v.end2, "TOUCHDOWN %.1f m/s  GATES %d/%d", s.tdVs, s.gatesHit, NG);
  } else {
    snprintf(v.end1, sizeof v.end1, "CRASHED");
    snprintf(v.end2, sizeof v.end2, "%s  GATES %d/%d", s.flash ? s.flash : "", s.gatesHit, NG);
  }
  if (s.longHaul) {
    if (s.phase == P_PARKED) snprintf(v.end2, sizeof v.end2, "TOUCHDOWN %.1f M/S  TIME %d:%02d", s.tdVs, (int)s.haulTime / 60, (int)s.haulTime % 60);
    else snprintf(v.end2, sizeof v.end2, "%s", s.flash ? s.flash : "");
  }
  if (s.mode == FREEPLAY) {
    if (s.phase == P_PARKED) snprintf(v.end2, sizeof v.end2, "TOUCHDOWN %.1f m/s", s.tdVs);
    else snprintf(v.end2, sizeof v.end2, "%s", s.flash ? s.flash : "");
    snprintf(v.end3, sizeof v.end3, "%s", s.phase == P_PARKED ? "PUSHBACK NEXT" : "RESTARTING AT RUNWAY");
  } else if (s.phase == P_PARKED && s.turnBack) snprintf(v.end3, sizeof v.end3, "SAME FLIGHT AGAIN, NEW AIRCRAFT");
  else if (s.phase == P_PARKED && s.ap == 1) snprintf(v.end3, sizeof v.end3, "RETURN FLIGHT NEXT");
  else snprintf(v.end3, sizeof v.end3, "SCORE %d  BEST %d", s.score, s.best);
  v.report[0][0] = 0;
  if (s.phase == P_PARKED && (s.mode == ROUTE || s.mode == FREEPLAY) && !s.onStrip && !s.onWater && !s.onCarrier && s.tdVs < 0) {
    auto place = [&](int ap, char *out, size_t size) {
      const char *name = s.longHaul ? HAUL_LANDS[haulLocation(s, ap)].city : airportName(s, ap);
      snprintf(out, size, "%.*s", (int)strcspn(name, " "), name);
    };
    char from[16], to[16];
    place(s.fromAp, from, sizeof from);
    place(s.ap, to, sizeof to);
    const int minutes = (int)s.haulTime / 60, seconds = (int)s.haulTime % 60;
    const char *touch = s.tdVs > -0.6f ? "BUTTER" : s.tdVs > -1.5f ? "SMOOTH" : s.tdVs > -2.5f ? "FIRM" : "HARD";
    if (s.turnBack) snprintf(v.report[0], sizeof v.report[0], "BACK TO %s", to);
    else snprintf(v.report[0], sizeof v.report[0], "%s - %s", from, to);
    snprintf(v.report[1], sizeof v.report[1], "TIME %d:%02d   %d PASSENGERS", minutes, seconds, s.pax);
    snprintf(v.report[2], sizeof v.report[2], "LANDING %.1f M/S  %s", s.tdVs, touch);
    snprintf(v.report[3], sizeof v.report[3], "FUEL USED %d%%   COMFORT %d%%", (int)lroundf(fmaxf(0, s.fuelStart - s.fuel) * 100), (int)s.comfort);
    v.reportStars = 1 + (s.tdVs > -2.5f && s.comfort >= 60) + (s.tdVs > -1.5f && s.comfort >= 80);
  }
  if (s.mode == MISSION) {
    snprintf(v.end1, sizeof v.end1, "%s", s.res1[0] ? s.res1 : "FAILED");
    snprintf(v.end2, sizeof v.end2, "%s", s.res1[0] ? s.res2 : (s.flash ? s.flash : ""));
    snprintf(v.end3, sizeof v.end3, "%s", s.done ? (s.stars == 3 ? "* * *" : s.stars == 2 ? "* *" : "*") : "TRY AGAIN");
  } else if (s.mode == LANDING) {
    if (s.phase == P_PARKED) {
      snprintf(v.end1, sizeof v.end1, "%s", s.res1);
      snprintf(v.end2, sizeof v.end2, "%s", s.res2);
      snprintf(v.end3, sizeof v.end3, "%s", s.res3);
    } else {
      snprintf(v.end2, sizeof v.end2, "%s", s.flash ? s.flash : "");
      snprintf(v.end3, sizeof v.end3, "RETRYING APPROACH %d", s.lvl + 1);
    }
  }
  profMark(7);
  profCur = -1;
}

static inline int32_t isqrt32(uint32_t n) {
  uint32_t r = 0, bit = 1u << 30;
  while (bit > n) bit >>= 2;
  while (bit) {
    if (n >= r + bit) { n -= r + bit; r = (r >> 1) + bit; }
    else r >>= 1;
    bit >>= 2;
  }
  return (int32_t)r;
}

// integer-only scanlines (no soft-float sqrt per row)
// Filled circle with a blended rim; soft widens the rim (clouds).
static void fillCircle(Strip &s, float cx, float cy, float r, uint16_t c, int soft = 1) {
  int32_t icx = lroundf(cx), icy = lroundf(cy), ir = lroundf(r);
  if (ir < 1) ir = 1;
  const int32_t out = ir + soft, in2 = ir * ir, rim = out * out - in2;
  int32_t ya = icy - out + 1, yb = icy + out - 1;
  if (ya < s.y0) ya = s.y0;
  if (yb > s.y0 + STRIP - 1) yb = s.y0 + STRIP - 1;
  for (int32_t y = ya; y <= yb; y++) {
    int32_t dy2 = (y - icy) * (y - icy), w2 = in2 - dy2;
    int32_t w = w2 < 0 ? -1 : isqrt32((uint32_t)w2);
    if (w >= 0) hspan(s, y, icx - w, icx + w + 1, c);
    uint16_t *p = s.buf + (y - s.y0) * W;
    for (int32_t dx = w + 1;; dx++) {
      int32_t beyond = dx * dx + dy2 - in2;
      if (beyond >= rim) break;
      int cover = 32 - beyond * 32 / rim;
      if ((unsigned)(icx - dx) < W) p[icx - dx] = blend565(p[icx - dx], c, cover);
      if (dx && (unsigned)(icx + dx) < W) p[icx + dx] = blend565(p[icx + dx], c, cover);
    }
  }
}

static void drawSprite(Strip &st, const Spr &q) {
  if (q.yb < st.y0 || q.ya >= st.y0 + STRIP) return;
  if (q.kind == 1) {  // cloud: grey underside + white puffs along the (banked) horizontal
    // distant clouds sink into the haze
    const int far = q.z < 800 ? 0 : q.z > 4400 ? 18 : (int)(q.z - 800) / 200;
    const uint16_t CG = blend565(PAL.cloudG, PAL.sky[1], far), CW = blend565(PAL.cloudW, PAL.sky[1], far),
                   CM = blend565(CG, CW, 18);
    float r = q.r, hx = q.a[3], hy = q.a[2];  // screen "right" = (U.z, R.z) rotated
    float rx = hx, ry = hy;                    // unit-ish horizontal direction on screen
    float n = hypotf(rx, ry);
    if (n < 1e-3f) { rx = 1; ry = 0; } else { rx /= n; ry /= n; }
    // screen right = (rx, ry') with screen y pointing down
    float sx = rx, sy = ry;
    if (r < 7) { fillCircle(st, q.a[0], q.a[1], r * 0.9f, CW); fillCircle(st, q.a[0] + rx * r * 0.9f, q.a[1] + ry * r * 0.9f, r * 0.6f, CM); return; }  // far: a single puff
    const int soft = 1 + (r < 80 ? (int)r : 80) / 14;
    // lumps along the cloud, across it (down positive) and their size: shaded base, body, sunlit tops
    static constexpr float LUMP[][4] = {{-0.95f, 0.32f, 0.62f, 0}, {0.95f, 0.34f, 0.66f, 0}, {0, 0.26f, 0.95f, 0}, {1.5f, 0.42f, 0.34f, 0},
                                        {-0.95f, 0.12f, 0.6f, 1},  {1, 0.14f, 0.62f, 1},    {0.1f, 0.02f, 0.92f, 1},
                                        {-0.78f, -0.06f, 0.44f, 2}, {0.82f, -0.04f, 0.46f, 2}, {-0.12f, -0.16f, 0.74f, 2}, {0.42f, -0.5f, 0.42f, 2}};
    const bool flip = q.seed & 1;
    for (const auto &l : LUMP) {
      float along = (flip ? -l[0] : l[0]) * r, down = l[1] * r;
      float x = q.a[0] + sx * along - sy * down, y = q.a[1] + sy * along + sx * down, size = l[2] * r;
      if (y + size + soft < st.y0 || y - size - soft >= st.y0 + STRIP) continue;
      fillCircle(st, x, y, size, l[3] == 0 ? CG : l[3] == 1 ? CM : CW, soft);
    }
  } else if (q.kind == 5) {  // fire: flickering flames
    float x = q.a[0], y = q.a[1], r = q.r, t = PAL.clock;
    for (int k = 0; k < 3; k++) {
      float fx = x + (k - 1) * r * 0.6f, fh = r * (1.4f + 0.4f * sinf(t * 9 + k * 2));
      fillTri(st, fx - r * 0.5f, y + r * 0.3f, fx + r * 0.5f, y + r * 0.3f, fx + sinf(t * 7 + k) * r * 0.2f, y + r * 0.3f - fh, RGB(255, 120, 20));
      fillTri(st, fx - r * 0.25f, y + r * 0.3f, fx + r * 0.25f, y + r * 0.3f, fx, y + r * 0.3f - fh * 0.6f, RGB(255, 220, 60));
    }
  } else if (q.kind == 6) {  // smoke
    fillCircle(st, q.a[0], q.a[1], q.r, dim565(RGB(90, 88, 86), PAL.light));
  } else if (q.kind == 2) {  // hot-air balloon: envelope, a stripe, ropes and a basket
    static const uint16_t BC[4][2] = {{RGB(230, 50, 40), RGB(255, 210, 40)}, {RGB(40, 120, 220), RGB(240, 240, 240)},
                                      {RGB(60, 180, 80), RGB(255, 140, 30)}, {RGB(170, 60, 200), RGB(255, 220, 90)}};
    int ci = (int)q.a[2] & 3;
    float x = q.a[0], y = q.a[1], r = q.r;
    fillCircle(st, x, y, r, dim565(BC[ci][0], PAL.light));
    fillCircle(st, x, y, r * 0.45f, dim565(BC[ci][1], PAL.light));
    line(st, x - r * 0.6f, y + r * 0.75f, x - r * 0.2f, y + r * 1.45f, RGB(60, 50, 40));
    line(st, x + r * 0.6f, y + r * 0.75f, x + r * 0.2f, y + r * 1.45f, RGB(60, 50, 40));
    fillRect(st, (int)(x - r * 0.22f), (int)(y + r * 1.45f), (int)fmaxf(1, r * 0.44f), (int)fmaxf(1, r * 0.4f), dim565(RGB(140, 95, 50), PAL.light));
  } else if (q.kind == 3) {  // paraglider: curved wing, lines, pilot
    static const uint16_t PC[4] = {RGB(240, 60, 60), RGB(255, 200, 30), RGB(60, 200, 240), RGB(160, 240, 80)};
    float x = q.a[0], y = q.a[1], r = q.r;
    uint16_t c = dim565(PC[(int)q.a[2] & 3], PAL.light);
    int t = r > 8 ? 2 : 1;
    thickLine(st, x - r, y + r * 0.2f, x - r * 0.4f, y - r * 0.15f, t, c);
    thickLine(st, x - r * 0.4f, y - r * 0.15f, x + r * 0.4f, y - r * 0.15f, t, c);
    thickLine(st, x + r * 0.4f, y - r * 0.15f, x + r, y + r * 0.2f, t, c);
    line(st, x - r * 0.8f, y + r * 0.2f, x, y + r * 1.2f, RGB(80, 80, 80));
    line(st, x + r * 0.8f, y + r * 0.2f, x, y + r * 1.2f, RGB(80, 80, 80));
    fillRect(st, (int)x - 1, (int)(y + r * 1.2f), 2, 2, RGB(30, 30, 30));
  } else {  // tree: trunk + conifer triangle along the projected vertical
    const uint16_t TRUNK = PAL.trunk, LEAF = PAL.leaf;
    float bx = q.a[0], by = q.a[1], tx = q.a[2], ty = q.a[3];
    float ax = tx - bx, ay = ty - by, len = q.r;
    float nx = -ay / len, ny = ax / len;
    float sx = bx + ax * 0.2f, sy = by + ay * 0.2f;  // foliage starts 20% up
    float hw = len * 0.3f;
    if (len > 6) thickLine(st, bx, by, sx, sy, len > 30 ? 3 : 2, TRUNK);
    fillTri(st, tx, ty, sx + nx * hw, sy + ny * hw, sx - nx * hw, sy - ny * hw, LEAF);
  }
}

// Runway the purple route on the 5 km map leads to: the flight computer's runway, the divert airport in an
// emergency, the mode's destination, or in freeplay the nearest airport. Gives the threshold, direction and length.
static float routeRunway(const Sim &s, float &x, float &y, int &dir) {
  auto nearerEnd = [&](int ap) {
    const Airport &a = s.airports[ap];
    dir = s.y < a.y + RWY_LEN / 2 ? 1 : -1;
    x = a.x;
    y = a.y + (dir < 0 ? RWY_LEN : 0);
  };
  if (s.deckRunway) { deckThreshold(s, x, y, dir); return RWY_LEN; }
  if (s.emerg && s.divert >= 0 && s.divert < airportCount(s) && !s.longHaul) { nearerEnd(s.divert); return RWY_LEN; }
  if (s.mode == FREEPLAY && s.jobTo < 0) {
    int best = s.landClr >= 0 ? s.landClr : 0;
    for (int ap = 0; s.landClr < 0 && ap < airportCount(s); ap++)
      if (hypotf(s.airports[ap].x - s.x, s.airports[ap].y + RWY_LEN / 2 - s.y) <
          hypotf(s.airports[best].x - s.x, s.airports[best].y + RWY_LEN / 2 - s.y)) best = ap;
    nearerEnd(best);
    return RWY_LEN;
  }
  if (s.mode == FREEPLAY) { nearerEnd(s.jobTo); return RWY_LEN; }
  legDest(s, x, y, dir);
  return missionIs(s, M_BUSH) ? STRIP_LEN : RWY_LEN;
}

static void drawMinimap(Strip &st, const View &v, int MX = W - 86, int MY = H - 86, int MS = 80) {
  constexpr int pad = 5;
  if (MY + MS + 1 < st.y0 || MY - 1 >= st.y0 + STRIP) return;
  const Sim &s = *v.sim;
  if (s.mapMode == 2) return;
  bool local = s.mapMode == 1;
  fillRect(st, MX - 1, MY - 1, MS + 2, MS + 2, RGB(185, 201, 199));
  fillRect(st, MX, MY, MS, MS, RGB(18, 34, 31));
  auto P = [&](float wx, float wy, float &sx, float &sy) {
    float x = local ? 0.5f + (wx - s.x) / 5000 : (wx - s.mapX0) * s.mapK;
    float y = local ? 0.5f + (wy - s.y) / 5000 : (wy - s.mapY0) * s.mapK;
    sx = MX + pad + x * (MS - 2 * pad);
    sy = MY + MS - pad - y * (MS - 2 * pad);
  };
  auto inside = [&](float x, float y, int margin = 4) {
    return x > MX + margin && x < MX + MS - margin &&
           y > MY + margin && y < MY + MS - margin;
  };
  float prevX = 0, prevY = 0;
  for (int i = 0; i < s.trailCount; ++i) {
    const auto &point = s.trail[(s.trailHead + 96 - s.trailCount + i) % 96];
    float x, y;
    P(point.x, point.y, x, y);
    if (i && inside(x, y, 1) && inside(prevX, prevY, 1)) {
      int tint = point.altitude < 1000 ? point.altitude * 190 / 1000 : 190;
      thickLine(st, prevX, prevY, x, y, 1, RGB(60 + tint, 220 - tint / 3, 250 - tint));
    }
    prevX = x;
    prevY = y;
  }
  auto runway = [&](float x, float y, float length, uint16_t color, int thickness) {
    float ax, ay, bx, by;
    P(x, y, ax, ay);
    P(x, y + length, bx, by);
    // A minimum marker size keeps a 600 m strip visible on large maps.
    float mid = (ay + by) * 0.5f;
    if (ax <= MX + 3 || ax >= MX + MS - 3 || ay < MY + 3 || by > MY + MS - 3) return;
    float bottom = fminf(MY + MS - 3, fmaxf(mid + 2, ay));
    float top = fmaxf(MY + 3, fminf(mid - 2, by));
    if (bottom >= top) thickLine(st, ax, bottom, bx, top, thickness, color);
  };
  const uint16_t grass = RGB(104, 231, 126), airport = RGB(221, 237, 246);
  float ax, ay;
  // Rasterize the same cells used to drive turbulence, behind runway and traffic symbols.
  for (int i = 0; i < s.weatherCellCount; ++i) {
    const auto cell = weatherCellAt(s, i);
    float x, y;
    P(cell.x, cell.y, x, y);
    float scale = (MS - 2 * pad) * (local ? 1.0f / 5000 : s.mapK);
    const float strengths[] = {0.12f, 0.38f, 0.72f};
    const uint16_t colors[] = {RGB(24,110,65), RGB(173,124,22), RGB(182,45,30)};
    for (int k = 0; k < 3; ++k) {
      if (cell.strength <= strengths[k]) break;
      float radius = cell.radius * scale * sqrtf(1 - strengths[k] / cell.strength);
      int y0 = fmaxf(fmaxf(MY + 1, st.y0), ceilf(y - radius));
      int y1 = fminf(fminf(MY + MS - 2, st.y0 + STRIP - 1), floorf(y + radius));
      for (int row = y0; row <= y1; ++row) {
        float dy = row - y, dx = sqrtf(fmaxf(0, radius*radius - dy*dy));
        int left = fmaxf(MX + 1, ceilf(x - dx)), right = fminf(MX + MS - 1, floorf(x + dx) + 1);
        if (left < right) hspan(st, row, left, right, colors[k]);
      }
    }
  }
  for (int i = 0; i < s.nstrips; ++i) {
    const auto &strip = s.strips[i];
    bool target = missionIs(s, M_BUSH) && s.bushLeg == i;
    runway(strip.x, strip.y, STRIP_LEN, target ? C_YELLOW : grass, target ? 3 : 2);
    if (target) {
      P(strip.x, strip.y + STRIP_LEN * 0.5f, ax, ay);
      if (!inside(ax, ay, 6)) continue;
      int x = lroundf(ax) - 4, y = lroundf(ay) - 4;
      fillRect(st, x, y, 9, 1, C_YELLOW);
      fillRect(st, x, y + 8, 9, 1, C_YELLOW);
      fillRect(st, x, y + 1, 1, 7, C_YELLOW);
      fillRect(st, x + 8, y + 1, 1, 7, C_YELLOW);
    }
  }
  int dest = missionIs(s, M_BUSH) ? -1 : destAirport(s);
  for (int ap = 0; ap < airportCount(s); ++ap) {
    const Airport &a = s.airports[ap];
    uint16_t color = ap == dest ? C_YELLOW : airport;
    runway(a.x, a.y, RWY_LEN, color, 1);
    // Separate the parallel home runways even at the full-map scale.
    if (local) {
      const AirportLayout &field = AIRPORT_LAYOUTS[ap];
      float west, south, east, north;
      P(a.x + field.taxi, a.y + field.apronSouth, west, south);
      P(a.x + field.apronEast, a.y + field.apronNorth, east, north);
      if (inside(west, south) && inside(east, north))
        fillRect(st, lroundf(west), lroundf(north), fmaxf(2, east - west),
                 fmaxf(2, south - north), RGB(170, 163, 148));
    }
    if (!ap && !(missionIs(s, M_HISTORY) && s.extra.stage)) {
      float west = a.x + RWY2_X;
      if (!local) west = fminf(west, a.x - 2 / (s.mapK * (MS - 2 * pad)));
      runway(west, a.y, RWY_LEN, color, 1);
    }
  }
  if (local && (s.phase == P_AIR || s.phase == P_TAKEOFF)) {  // purple route: gates, final approach fix, runway
    float rx, ry;
    int dir;
    const float length = routeRunway(s, rx, ry, dir);
    float wx[NG + 4], wy[NG + 4];
    int n = 0;
    wx[n] = s.x; wy[n++] = s.y;
    for (int i = s.gate; i < NG; i++) { wx[n] = s.g[i].x; wy[n++] = s.g[i].y; }
    const float along = (ry - wy[n - 1]) * dir, side = fabsf(rx - wx[n - 1]);
    if (along > 4000 || along < 0 || side > 300 + along * 0.2f) { wx[n] = rx; wy[n++] = ry - dir * 4000; }
    wx[n] = rx; wy[n++] = ry;
    wx[n] = rx; wy[n++] = ry + dir * length;
    const float left = MX + 2, right = MX + MS - 3, top = MY + 2, bottom = MY + MS - 3;
    for (int i = 1; i < n; i++) {
      float x0, y0, x1, y1;
      P(wx[i - 1], wy[i - 1], x0, y0);
      P(wx[i], wy[i], x1, y1);
      // clip the leg to the map
      float t0 = 0, t1 = 1;
      const float dx = x1 - x0, dy = y1 - y0, edge[4][2] = {{-dx, x0 - left}, {dx, right - x0}, {-dy, y0 - top}, {dy, bottom - y0}};
      bool shown = true;
      for (const auto &e : edge) {
        if (e[0] == 0) { if (e[1] < 0) shown = false; continue; }
        const float r = e[1] / e[0];
        if (e[0] < 0) t0 = fmaxf(t0, r); else t1 = fminf(t1, r);
      }
      if (shown && t0 < t1)
        thickLine(st, x0 + dx * t0, y0 + dy * t0, x0 + dx * t1, y0 + dy * t1, 2, RGB(214, 80, 255));
    }
  }
  for (int i = s.gate; i < NG; i++) {
    P(s.g[i].x, s.g[i].y, ax, ay);
    if (ax > MX + 2 && ax < MX + MS - 3 && ay > MY + 2 && ay < MY + MS - 3)
      fillRect(st, lroundf(ax) - 1, lroundf(ay) - 1, i == s.gate ? 3 : 2, i == s.gate ? 3 : 2,
               i == s.gate ? C_YELLOW : RGB(255, 140, 40));
  }
  for (int i = 0; i < s.nai; i++) {  // traffic
    const Sim::Ai &a = s.ai[i];
    if (a.state == AI_PARKED) continue;
    P(a.x, a.y, ax, ay);
    if (ax > MX + 1 && ax < MX + MS - 2 && ay > MY + 1 && ay < MY + MS - 2)
      fillRect(st, lroundf(ax) - 1, lroundf(ay) - 1, 2, 2, RGB(60, 230, 255));
  }
  if (missionIs(s, M_HELIPADS) || missionIs(s, M_THERMAL) || missionIs(s, M_THERMAL_XC) ||
      missionIs(s, M_PHOTO_SURVEY) || missionIs(s, M_AIRSHOW)) {
    float x, y, z;
    if (missionTarget(s, x, y, z)) {
      P(x, y, ax, ay);
      if (inside(ax, ay, 6)) {
        int ix = lroundf(ax), iy = lroundf(ay);
        fillRect(st, ix - 3, iy - 1, 7, 2, C_YELLOW);
        fillRect(st, ix - 1, iy - 3, 2, 7, C_YELLOW);
      }
    }
  }
  if (local) text(st, MX + 3, MY + 3, "5 KM", 1, RGB(190, 215, 209));
  if (s.weatherCellCount) text(st, MX + MS - 15, MY + 3, "WX", 1, RGB(255,210,110));
  if (isExtraMission(s)) {
    float x, y, z;
    if (extraTarget(s, x, y, z)) {
      P(x, y, ax, ay);
      if (inside(ax, ay, 6)) {
        int ix = lroundf(ax), iy = lroundf(ay);
        fillRect(st, ix - 3, iy, 7, 1, C_YELLOW);
        fillRect(st, ix, iy - 3, 1, 7, C_YELLOW);
      }
    }
  }
  if (missionIs(s, M_RESCUE)) {
    float x, y, z;
    if (missionTarget(s, x, y, z)) {
      P(x, y, ax, ay);
      if (ax > MX + 6 && ax < MX + MS - 6 && ay > MY + 6 && ay < MY + MS - 6) {
        int radius = s.rstage || s.hikerFound ? 2 : 5;
        for (int k = 0; k < 4; k++) {
          static constexpr int dx[] = {-1, 1, 1, -1}, dy[] = {-1, -1, 1, 1};
          int n = (k + 1) % 4;
          line(st, ax + dx[k]*radius, ay + dy[k]*radius, ax + dx[n]*radius, ay + dy[n]*radius, C_YELLOW);
        }
      }
    }
  }
  if (s.deckRunway) {
    float prevX, prevY, x, y, wx, wy;
    P(s.x, s.y, prevX, prevY);
    for (int leg = s.deckGoAround ? s.deckLeg : 4; leg <= 4; ++leg) {
      deckWaypoint(s, leg, wx, wy);
      P(wx, wy, x, y);
      float x0 = prevX, y0 = prevY, x1 = x, y1 = y;
      if (clipLine(x0, y0, x1, y1, MX + 2, MY + 2, MX + MS - 3, MY + MS - 3))
        line(st, x0, y0, x1, y1, RGB(226, 115, 255));
      prevX = x;
      prevY = y;
    }
  }
  P(s.x, s.y, ax, ay);
  ax = fmaxf(MX + pad, fminf(MX + MS - pad, ax));
  ay = fmaxf(MY + pad, fminf(MY + MS - pad, ay));
  float hx = v.mhx, hy = -v.mhy;
  fillTri(st, ax + hx * 5, ay + hy * 5, ax - hx * 3 - hy * 3, ay - hy * 3 + hx * 3, ax - hx * 3 + hy * 3,
          ay - hy * 3 - hx * 3, C_WHITE);
}

static inline void drawPTri(Strip &st, const PTri &q) {
  if (q.yb < st.y0 || q.ya >= st.y0 + STRIP) return;
  fillTriI(st, q.p, q.c, true);
}

// A taxiway guidance board, seen in true perspective: every pixel is traced back onto the board.
// Label: '<' and '>' are arrows, '|' divides two panels.
static void drawTaxiSign(Strip &st, const View::TaxiSign &q) {
  static constexpr uint8_t ARROW[5] = {0x08, 0x1C, 0x2A, 0x08, 0x08};  // font columns, pointing left
  const int letters = strlen(q.label), columns = letters * 6 + 5;
  const uint16_t YELLOW = dim565(RGB(238, 200, 40), PAL.night ? 256 : PAL.light), FRAME = dim565(RGB(28, 28, 30), PAL.light),
                 POST = dim565(RGB(150, 152, 155), PAL.light);
  auto sample = [&](int column, int row) -> int {  // 0 panel, 1 ink or frame
    if (row <= 0 || row >= 10 || column <= 0 || column >= columns - 1) return 1;
    column -= 3; row -= 2;
    if (column < 0 || column >= letters * 6) return 0;
    char ch = q.label[column / 6];
    int part = column % 6;
    if (ch == '|') return part == 2;
    if (part == 5 || row < 0 || row > 6) return 0;
    if (ch == '<') return ARROW[part] >> row & 1;
    if (ch == '>') return ARROW[4 - part] >> row & 1;
    return FONT5X7[(uint8_t)ch * 5 + part] >> row & 1;
  };
  for (int y = q.y0 > st.y0 ? q.y0 : st.y0; y <= q.y1 && y < st.y0 + STRIP; y++) {
    int32_t a[2], b[2], w[2];
    for (int k = 0; k < 2; k++) {
      a[k] = (int32_t)(q.a[0] + q.a[1] * (q.x0 * 2) + q.a[2] * (y * 2 + k));
      b[k] = (int32_t)(q.b[0] + q.b[1] * (q.x0 * 2) + q.b[2] * (y * 2 + k));
      w[k] = (int32_t)(q.w[0] + q.w[1] * (q.x0 * 2) + q.w[2] * (y * 2 + k));
    }
    for (int x = q.x0; x <= q.x1; x++) {
      int ink = 0, panel = 0, post = 0;
      for (int k = 0; k < 4; k++) {  // four samples a pixel keep distant lettering clean
        const int r = k >> 1;
        if (w[r] > 1024 && a[r] >= 0 && b[r] >= 0) {
          int column = a[r] / w[r], row = b[r] / w[r];
          if (column < columns) {
            if (row < 11) { if (sample(column, row)) ink++; else panel++; }
            else if (row < 15) post += (column + columns / 8) % (columns / 4) == 0;
          }
        }
        a[r] += (int32_t)q.a[1]; b[r] += (int32_t)q.b[1]; w[r] += (int32_t)q.w[1];
      }
      uint16_t &p = st.buf[(y - st.y0) * W + x];
      if (ink + panel) {
        uint16_t c = blend565(YELLOW, FRAME, ink * 32 / (ink + panel));
        p = ink + panel == 4 ? c : blend565(p, c, (ink + panel) * 8);
      } else if (post) p = blend565(p, POST, post * 8);
    }
  }
}

// Where to go next: the gate, the mission target or the runway. Returns its kind, or null in open freeplay.
static const char *navTarget(const Sim &s, float &x, float &y) {
  float z;
  if (s.gate < NG) {
    x = s.g[s.gate].x;
    y = s.g[s.gate].y;
    return "GATE";
  }
  if (missionTarget(s, x, y, z)) return "TARGET";
  int dir;
  legDest(s, x, y, dir);
  return s.mode == FREEPLAY && s.jobTo < 0 ? nullptr : "RWY";
}
static bool navLine(const Sim &s, char *line, size_t size) {
  float x, y;
  const char *kind = navTarget(s, x, y);
  if (!kind) return false;
  float dx = x - s.x, dy = y - s.y;
  snprintf(line, size, "%s %03d  %.1f %s", kind, (360 + (int)lroundf(atan2f(dx, dy) * RAD)) % 360,
           hypotf(dx, dy) / (s.units ? 1852 : 1000), s.units ? "NM" : "KM");
  return true;
}

#include "deck-systems.h"
#include "cockpit-787.h"
#include "cockpits.h"

static void drawExtraReview(Strip &st, const Sim &s) {
  const ExtraFlight &m = s.extra;
  if ((s.phase != P_PARKED && s.phase != P_CRASHED) || m.sampleCount < 2) return;
  if (missionIs(s, M_SKYWRITE)) {
    fillRect(st, 35, 150, 250, 80, RGB(15,27,40));
    text(st, 44, 154, "SMOKE TRAIL / TOP VIEW", 1, C_WHITE);
    float minX = m.smoke[0].x, maxX = minX, minY = m.smoke[0].y, maxY = minY;
    for (int i = 1; i < m.sampleCount; ++i) {
      const auto &p = m.smoke[i];
      minX = fminf(minX,p.x); maxX = fmaxf(maxX,p.x);
      minY = fminf(minY,p.y); maxY = fmaxf(maxY,p.y);
    }
    float scale = fminf(222/fmaxf(100,maxX-minX),55/fmaxf(100,maxY-minY));
    auto x = [&](float wx) { return CX + (wx-(minX+maxX)/2)*scale; };
    auto y = [&](float wy) { return 195 - (wy-(minY+maxY)/2)*scale; };
    for (int i = 1; i < m.sampleCount; ++i)
      if (m.smoke[i].pen && m.smoke[i-1].pen)
        thickLine(st,x(m.smoke[i-1].x),y(m.smoke[i-1].y),x(m.smoke[i].x),y(m.smoke[i].y),2,RGB(181,228,250));
  } else if (missionIs(s, M_COMFORT)) {
    fillRect(st, 35, 150, 250, 80, RGB(15,27,40));
    text(st, 44, 154, "CABIN ROUGHNESS / TIME", 1, C_WHITE);
    for (int i = 1; i < m.sampleCount; ++i) {
      int x0 = 46 + (i-1)*226/(m.sampleCount-1), x1 = 46 + i*226/(m.sampleCount-1);
      int y0 = 220-m.comfort[i-1]*52/100, y1 = 220-m.comfort[i]*52/100;
      line(st,x0,y0,x1,y1,m.comfort[i] > 44 ? C_YELLOW : C_GREEN);
    }
  }
}

static void outlineRect(Strip &s, int x, int y, int w, int h, int t, uint16_t c);
// The airport layout in 1/64 m for the ground pass.
struct AirportGround {
  int32_t inner, outer, taxi, apronSouth, apronNorth, apronEast, corner, gateStart, gateEnd, pitch, leadWest, leadEast, east;
  int32_t lotSouth, lotNorth;
  int32_t links[4];
  constexpr AirportGround(const AirportLayout &f)
      : inner((f.taxi - TAXI_HALF) * 64), outer((f.taxi + TAXI_HALF) * 64), taxi(f.taxi * 64),
        apronSouth(f.apronSouth * 64), apronNorth(f.apronNorth * 64), apronEast(f.apronEast * 64),
        corner((f.apronEast + f.apronNorth - APRON_CHAMFER) * 64), gateStart(f.terminalSouth * 64),
        gateEnd(f.terminalNorth() * 64), pitch(f.standPitch * 64), leadWest((f.terminal - 10) * 64),
        leadEast((f.terminal + f.terminalDepth + 10) * 64), east(f.eastEdge() * 64), lotSouth(660 * 64), lotNorth(880 * 64),
        links{int32_t(f.link(0) * 64), int32_t(f.link(1) * 64),
              int32_t(f.link(2) * 64), int32_t(f.link(3) * 64)} {}
};
static constexpr AirportGround AIRPORT_GROUND = AIRPORT_LAYOUTS[0];

static void drawSim(Strip &st, const View &v, bool photoQuality = false) {
  const bool flightDeck = v.sim->cam == CAM_COCKPIT &&
                          !v.replay && !v.sim->spotting &&
                          v.sim->phase != P_CRASHED && v.sim->phase != P_PARKED;
  // the 787 has its head-up display: there the arrow only shows in missions or when you leave the corridor
  const bool deckArrow = v.arrow && (v.arrowRed || v.sim->plane != TWINJET || v.sim->mode == MISSION);
  if (!photoQuality && flightDeck && st.y0 >= deckPanelTop(v.sim->plane) && !deckArrow && v.sim->mode != MISSION) {
    unsigned long start = PROF_T();
    drawFlightDeck(st, v);
    profHud += PROF_T() - start;
    return;
  }
  unsigned long t0 = PROF_T();
  // world colours for the time of day (PAL is set by simView)
  const uint16_t G1 = PAL.g1, G2 = PAL.g2, FIELD = PAL.field, FLAT = PAL.flat, HAZE = PAL.haze, ASPH = PAL.asph,
                 STRIPE = PAL.stripe, TAXI = PAL.taxi, TAXI_Y = PAL.taxiY;
  const uint16_t *SKY = PAL.fine;
  const bool city = v.sim->location == LOC_CITY;
  const bool historic = missionIs(*v.sim, M_HISTORY) && v.sim->extra.stage;
  const bool landingBeam = v.sim->deckLights && PAL.night && v.sim->h < 180;
  // Fade distant terrain into the sky colour at the visibility limit.
  const uint16_t BAYW = mix565(PAL.sky[4], LOCATIONS[v.sim->location].water, 150);
  const int32_t invF = v.invH < 6.4f * 1500 ? v.invH * 35 / 100 : v.invH * 60 / 100, fadeSpan = v.invH - invF;
  const int32_t fadeScale = fadeSpan > 0 ? (32 << 16) / fadeSpan : 0;
  // concrete apron with darker weathered slabs, and the service road round it
  const uint16_t CONCRETE = dim565(RGB(172, 163, 147), PAL.light), SLAB = dim565(RGB(157, 148, 132), PAL.light),
                 ROAD = dim565(RGB(108, 104, 98), PAL.light);
  // countryside: a patchwork of 128 m fields in related greens, each with a faint 32 m texture so speed still reads
  uint16_t FARM[16];
  for (int i = 0; i < 8; i++) {
    const uint16_t tone = i == 7 ? blend565(FLAT, FIELD, 22) : i == 6 ? blend565(G1, FIELD, 9) : blend565(G1, G2, 4 + i * 5);
    FARM[i * 2] = tone;
    FARM[i * 2 + 1] = blend565(tone, i & 1 ? G1 : G2, 8);
  }
  constexpr int32_t CHW = CONN_HW * 64;
  const int32_t f = v.focal;
  const int32_t RW = (int32_t)(RWY_HW * 64), RL = (int32_t)(RWY_LEN * 64), R2C = (int32_t)(RWY2_X * 64);
  bool prevSimple = false;
  CloudNoise wide, fine;
  const uint16_t SEA = mix565(PAL.sky[4], mix565(LOCATIONS[v.sim->homeLand].water, LOCATIONS[v.sim->awayLand].water,
                                                 v.sea ? (int)fmaxf(0, fminf(256, 256 * v.sim->y / v.sim->airports[1].y)) : 0), 168),
                 SWELL = blend565(SEA, PAL.sky[1], 7), SAND = dim565(RGB(222, 205, 158), PAL.light);
  const uint16_t PLACE_SEA = v.sea ? SEA : BAYW, PLACE_SWELL = blend565(PLACE_SEA, PAL.sky[1], 7);
  constexpr int32_t SHORE = 1100 * 64, CITY_FAR = (int32_t)(6.4f * 4200);
  // long haul: sea or beach at this point? Leaves land to the code below.
  auto atSea = [&](int32_t gx, int32_t gy, int32_t inv, uint16_t &c) {
    if (gy < v.coastSouth - SHORE || gy > v.coastNorth + SHORE) return false;
    int32_t depth = SHORE;  // how far out from the shore
    if (gy < v.coastSouth + SHORE) depth = gy - v.coastSouth - coastOffset(gx);
    else if (gy > v.coastNorth - SHORE) depth = v.coastNorth + coastOffset(gx) - gy;
    if (depth < -45 * 64) return false;
    if (depth < 0) c = SAND;
    else if (depth < 120 * 64) c = blend565(SEA, SAND, 12 - depth / (10 * 64));  // shallows
    else c = inv < v.invA && (hash2(gx >> 10, gy >> 9, 3) & 7) == 0 ? SWELL : SEA;
    return true;
  };
  for (int row = 0; row < STRIP; row++) {
    // rows with only sky and far ground barely differ from the one above: copy every other one
    if (!photoQuality && (row & 1) && prevSimple) {
      memcpy(st.buf + row * W, st.buf + (row - 1) * W, W * sizeof(uint16_t));
      prevSimple = false;
      continue;
    }
    bool simple = true;
    int32_t dyp = st.y0 + row - CY;
    int32_t rx = v.F[0] * f - dyp * v.U[0] - CX * v.R[0];
    int32_t ry = v.F[1] * f - dyp * v.U[1] - CX * v.R[1];
    int32_t rz = v.F[2] * f - dyp * v.U[2] - CX * v.R[2];
    uint16_t *p = st.buf + row * W;
    const int step = photoQuality ? 1 : 2;
    const int32_t sx = step * v.R[0], sy = step * v.R[1], sz = step * v.R[2];
    uint16_t last = 0;
    int32_t fieldX = INT32_MIN, fieldY = 0, fieldTone = 0;
    uint16_t hazeIn = 0, hazeOut = 0;
    int32_t hazeFade = -1;
    // A row of pixels lies along one straight line on the ground: leave out everything that line can't touch.
    uint8_t rowFields[MAX_AIRPORTS];
    int rowFieldCount = 0;
    bool rowBay = v.bayOn, rowSea = v.sea;
    int placeUntil = 0, placeFrom = -1, placeState = 0;  // real places: shore test results reused along the row
    int32_t placeGx = 0, placeGy = 0;
    // Sea, harbour or beach of a real place at this ground point? Far from any shore the answer holds for
    // the next few pixels, so most of them skip the test.
    auto placeSea = [&](int x, int32_t gx, int32_t gy, int32_t inv, uint16_t &c) {
      if (x >= placeUntil) {
        const int32_t depth = placeDepth(*v.place, (gx - v.placeXq) >> 6, (gy - v.placeYq) >> 6);
        placeState = depth > 0 ? 2 : depth > -22 ? 1 : 0;
        placeUntil = x;
        if (placeFrom >= 0 && x > placeFrom) {
          const int32_t perPixel = ((abs(gx - placeGx) + abs(gy - placeGy)) >> 6) / (x - placeFrom) + 1;
          const int32_t clear = (depth < 0 ? -depth : depth) - 40;
          if (clear > 0) placeUntil = x + (clear / (6 * perPixel) > 48 ? 48 : clear / (6 * perPixel));
        }
        placeFrom = x;
        placeGx = gx;
        placeGy = gy;
      }
      if (placeState == 2) c = inv < v.invA && (hash2(gx >> 10, gy >> 9, 3) & 7) == 0 ? PLACE_SWELL : PLACE_SEA;
      else if (placeState == 1) c = SAND;
      return placeState != 0;
    };
    const bool flatRow = sz == 0 && rz < 0;  // wings level: the whole row is equally far away
    uint32_t rowFar = flatRow ? ((uint32_t)v.hq << 12) / (uint32_t)-rz : 0;
    {
      const int32_t endZ = rz + (W / step) * sz;
      int32_t x0 = INT32_MIN, x1 = INT32_MAX, y0 = INT32_MIN, y1 = INT32_MAX;
      if (rz < 0 && endZ < 0) {
        const uint32_t farA = ((uint32_t)v.hq << 12) / (uint32_t)-rz, farB = ((uint32_t)v.hq << 12) / (uint32_t)-endZ;
        if (farA <= (uint32_t)v.invH && farB <= (uint32_t)v.invH) {
          const int32_t ax = v.px + (int32_t)((int64_t(rx) * farA) >> 12), ay = v.py + (int32_t)((int64_t(ry) * farA) >> 12);
          const int32_t bx = v.px + (int32_t)((int64_t(rx + (W / step) * sx) * farB) >> 12);
          const int32_t by = v.py + (int32_t)((int64_t(ry + (W / step) * sy) * farB) >> 12);
          constexpr int32_t SLACK = 8 * 64;  // rounding
          x0 = (ax < bx ? ax : bx) - SLACK; x1 = (ax < bx ? bx : ax) + SLACK;
          y0 = (ay < by ? ay : by) - SLACK; y1 = (ay < by ? by : ay) + SLACK;
        }
      }
      const bool bounded = x0 != INT32_MIN;
      const int32_t margin = 180 * 64;
      for (int ap = 0; ap < v.nfields; ap++) {
        const auto &field = v.fields[ap];
        if (bounded && (x1 < field.x + R2C - RW - margin || x0 > field.x + AIRPORT_GROUND.east + margin ||
                        y1 < field.y - margin || y0 > field.y + RL + margin)) continue;
        rowFields[rowFieldCount++] = ap;
      }
      if (bounded) {
        const int32_t bayR = (int32_t)(BAY_R * 64);
        rowBay = rowBay && x1 > v.bayXq - bayR && x0 < v.bayXq + bayR && y1 > v.bayYq - bayR && y0 < v.bayYq + bayR;
        rowSea = rowSea && y1 > v.coastSouth - SHORE && y0 < v.coastNorth + SHORE;
      }
    }
    for (int x = 0; x < W; x += step, rx += sx, ry += sy, rz += sz) {
      uint16_t c;
      int32_t invp = 0;  // ground distance measure of this pixel (0 = sky)
      if (rz >= 0) {
        int b = rz >> 8;
        c = SKY[b > 79 ? 79 : b];
      } else {
        // unsigned: from cruising height this passes 2^31
        const uint32_t far = flatRow ? rowFar : ((uint32_t)v.hq << 12) / (uint32_t)-rz;
        int32_t inv = far > (uint32_t)v.invH ? v.invH + 1 : (int32_t)far;
        invp = inv;
        if (inv > v.invH) c = HAZE;
        else {
          int32_t gx = v.px + (int32_t)((int64_t(rx) * inv) >> 12);
          int32_t gy = v.py + (int32_t)((int64_t(ry) * inv) >> 12);
          if (v.deck) {  // above the overcast: soft white cloud deck
            c = blend565(PAL.cloudG, PAL.cloudW, (wide.at(gx, gy, 15, 61) * 3 + fine.at(gx, gy, 13, 62)) >> 5);
            if (inv > invF) c = blend565(c, HAZE, (inv - invF) * fadeScale >> 16);
            p[x] = last = c;
            if (step == 2) p[x + 1] = c;
            continue;
          }
          int32_t lx = 0, ly = 0;
          const AirportGround *ground = nullptr;
          bool cityAirport = false;
          for (int k = 0; k < rowFieldCount; k++) {
            const auto &field = v.fields[rowFields[k]];
            const AirportGround &layout = AIRPORT_GROUND;
            ly = gy - field.y;
            lx = gx - field.x;
            const int32_t west = field.id == 0 ? R2C - RW : -RW;
            if (city && ly > -180 * 64 && ly < RL + 180 * 64)
              cityAirport |= lx > west - 120 * 64 && lx < layout.east + 30 * 64;
            if (ly > 0 && ly < RL && lx > west && lx < layout.east) {
              ground = &layout;
              break;
            }
          }
          uint8_t surf = 0;  // 0 grass, 1 runway, 2 taxiway, 3 yellow taxi line, 4 apron, 5 service road, 6 car park
          if (ground) {
            if (lx < RW && lx > -RW) surf = 1;
            else if (lx <= -RW) {
              if (lx < R2C + RW) { surf = 1; lx -= R2C; }
              else if (ly > 900 * 64 - CHW && ly < 900 * 64 + CHW) surf = 2;
            } else {
              int32_t lw = (inv * 51) >> 10;
              if (lw < 19) lw = 19;
              if (lx < ground->inner) {
                for (int32_t link : ground->links) {
                  int32_t d = ly - link;
                  if (d > -CHW && d < CHW) { surf = d > -lw && d < lw ? 3 : 2; break; }
                }
              } else if (lx < ground->outer) {
                int32_t d = lx - ground->taxi;
                surf = d > -lw && d < lw ? 3 : 2;
              } else if (lx < ground->apronEast && ly > ground->apronSouth && ly < ground->apronNorth) {
                int32_t edge = lx - ground->outer, d = ground->apronEast - lx;  // distance in from the nearest edge
                if (d < edge) edge = d;
                d = ly - ground->apronSouth;
                if (d < edge) edge = d;
                d = ground->apronNorth - ly;
                if (d < edge) edge = d;
                d = (ground->corner - lx - ly) * 3 / 4;
                if (d < edge) edge = d;
                if (edge > 0) {
                  surf = edge > 14 * 64 && edge < 28 * 64 ? 5 : 4;
                  if ((lx < ground->leadWest || (lx > ground->leadEast && edge > 28 * 64)) && ly > ground->gateStart && ly < ground->gateEnd) {
                    int32_t m = (ly - ground->gateStart) % ground->pitch - ground->pitch / 2;
                    if (m > -lw && m < lw) surf = 3;
                  }
                }
              } else if (lx > ground->apronEast + 6 * 64 && ly > ground->lotSouth && ly < ground->lotNorth) surf = 6;
            }
          }
          if (surf == 1) {
            // Centreline: 16 m dashes, 0.9 m wide up close, widened with distance so it stays about one
            // 2-px sample wide. Far away the dashes double in length in steps so they stay a few rows
            // tall instead of shimmering.
            int32_t clw = (inv * 77) >> 10;  // ~ distance/160 m * 1.2, in 1/64 m
            if (clw < 29) clw = 29;
            int sh = 10;
            for (int32_t lim = (v.invA * 181) >> 8; inv > lim && sh < 15; lim = (lim * 181) >> 7) sh++;
            bool mark = (lx > -clw && lx < clw && ((ly >> sh) & 1)) ||
                        (inv <= v.invA * 2 && (ly < 64 * 30 || ly > RL - 64 * 30) &&  // threshold bars
                         ((lx + RW) >> 7) % 3 == 1);
            // painted runway numbers just past the threshold bars: "36" at the south end, "18" at the north end,
            // each readable from its approach (5x7 font, 3 x 6 m per dot)
            if (!mark && inv <= v.invA * 2) {
              const int32_t NY0 = 64 * 45, NCH = 64 * 9, NCW = 64 * 3, NHW = 11 * NCW / 2;
              bool south = ly < RL / 2;
              int32_t ny = south ? ly : RL - ly, nx = south ? lx : -lx;
              if (ny > NY0 && ny < NY0 + 7 * NCH && nx > -NHW && nx < NHW) {
                int col = (nx + NHW) / NCW, row = 6 - (ny - NY0) / NCH, ci = col / 6, cc = col % 6;
                const char *num = south ? "36" : "18";
                if (cc < 5 && ci < 2 && row >= 0 && ((FONT5X7[num[ci] * 5 + cc] >> row) & 1)) mark = true;
              }
            }
            c = historic ? (mark ? RGB(186,179,124) : RGB(101,132,64)) : mark ? STRIPE : ASPH;
          } else if (surf == 2) {
            c = historic ? RGB(124,115,79) : TAXI;
          } else if (surf == 3) {
            c = historic ? RGB(143,131,82) : TAXI_Y;
          } else if (surf == 4) {
            int32_t tx = gx >> 10, ty = gy >> 10;  // 16 m slabs
            c = historic ? RGB(124,115,79) : inv < v.invA && (((tx * 7) ^ (ty * 13)) & 7) < 2 ? SLAB : CONCRETE;
          } else if (surf == 5) {
            c = historic ? RGB(124,115,79) : ROAD;
          } else if (surf == 6) {  // rows of parked cars
            uint32_t h = (uint32_t)((gx >> 8) * 31) ^ (uint32_t)((gy >> 7) * 17);
            bool car = !historic && inv < v.invA && ((gx >> 8) % 3) && ((gy >> 7) & 1) && (h & 3);
            c = historic ? G1 : !car ? ROAD : dim565(h & 4 ? RGB(206, 148, 82) : RGB(214, 214, 210), PAL.light);
          } else if (rowSea && atSea(gx, gy, inv, c)) {
          } else if (rowBay && abs(gx - v.bayXq) < (int32_t)(BAY_R * 64) && abs(gy - v.bayYq) < (int32_t)(BAY_R * 0.8f * 64)) {
            // the bay: an oval of water, with the island in the middle
            int64_t dx = (gx - v.bayXq) >> 6, dy = (gy - v.bayYq) >> 6;
            const int64_t A2 = (int64_t)(BAY_R * BAY_R), B2 = (int64_t)(BAY_R * 0.8f * BAY_R * 0.8f);
            bool island = v.island && dx > -260 && dx < ISLAND_EAST && dy > -1080 && dy < 1080;
            if (!island && dx * dx * B2 + dy * dy * A2 < A2 * B2) c = BAYW;
            else if (island || !v.place || !placeSea(x, gx, gy, inv, c)) c = FLAT;
          } else if (v.place && !cityAirport && placeSea(x, gx, gy, inv, c)) {
          } else if (cityAirport) {
            c = FLAT;
          } else if (city && inv < CITY_FAR) {
            constexpr int SHIFT = CITY_BLOCK_SHIFT + 6;
            constexpr int MASK = (1 << SHIFT) - 1;
            constexpr int STREET = 8 * 64;
            int32_t blockX = gx >> SHIFT, blockY = gy >> SHIFT;
            int32_t localX = gx & MASK, localY = gy & MASK;
            if (localX < STREET || localY < STREET || localX > MASK - STREET || localY > MASK - STREET) c = ASPH;
            else if (cityPark(blockX, blockY)) c = FIELD;
            else c = ((blockX + blockY) & 1) ? G1 : G2;
          } else if (inv > v.invA * 2) {
            c = FLAT;
          } else {
            int32_t ty = gy >> 13;
            int32_t tx = (gx + ty * 5003) >> 13;  // every row of fields is shifted, so they don't line up in a grid
            if (tx != fieldX || ty != fieldY) {  // neighbouring pixels nearly always share a field
              fieldX = tx;
              fieldY = ty;
              uint32_t h = (uint32_t)(tx * 0x9E37) ^ (uint32_t)(ty * 0x79B9);
              fieldTone = ((h >> 7 ^ h >> 3) & 7) * 2;
            }
            c = FARM[fieldTone + (inv < v.invA ? ((gx >> 11) + (gy >> 11)) & 1 : 0)];
          }
          if (v.cloudSheet) {
            int32_t layer = (int32_t)((int64_t)inv * v.sheetRatio >> 10);
            int32_t cx = v.px + (int32_t)((int64_t(rx) * layer) >> 12), cy = v.py + (int32_t)((int64_t(ry) * layer) >> 12);
            int cover = (wide.at(cx, cy, 17, 41) * 5 + fine.at(cx, cy, 15, 42) * 3) / 8 - 134;
            if (cover > 0) c = blend565(c, PAL.cloudW, cover > v.cloudSheet ? v.cloudSheet : cover);
          }
          if (landingBeam) {
            int32_t dx = gx - v.px, dy = gy - v.py;
            if (abs(dx) < 360 * 64 && abs(dy) < 360 * 64) {
              float along = (dx * v.mhx + dy * v.mhy) / 64;
              float side = fabsf(dx * v.mhy - dy * v.mhx) / 64;
              if (along > 0 && along < 340 && side < 8 + along * .25f) {
                float falloff = (1 - along / 340) * (1 - side / (8 + along * .25f));
                c = mix565(c, RGB(218, 212, 176), (int)(115 * falloff));
              }
            }
          }
        }
      }
      if (invp && invp <= v.invA * 2) simple = false;  // near, detailed ground: keep every row
      if (invp > invF && invp <= v.invH) {  // fade into the haze; neighbours usually repeat colour and distance
        const int32_t fade = (invp - invF) * fadeScale >> 16;
        if (c != hazeIn || fade != hazeFade) { hazeIn = c; hazeFade = fade; hazeOut = blend565(c, HAZE, fade); }
        c = hazeOut;
      }
      if (step == 1) { p[x] = c; continue; }
      // the pixel between two samples is their average: edges soften instead of turning into 2-pixel blocks
      if (c != last) {  // otherwise the pixel before already holds this colour
        if (x) p[x - 1] = blend565(last, c, 16);
        last = c;
      }
      p[x] = p[x + 1] = c;
    }
    prevSimple = simple;
  }

  unsigned long t1 = PROF_T();
  profGround += t1 - t0;
  if (v.sunOn && v.sunY + v.sunR * 2 >= st.y0 && v.sunY - v.sunR * 2 < st.y0 + STRIP) {
    if (v.sunR > 11) fillCircle(st, v.sunX, v.sunY, v.sunR * 1.7f, mix565(PAL.sky[1], v.sunC, 90));  // low sun glow
    fillCircle(st, v.sunX, v.sunY, v.sunR, v.sunC);
  }
  for (int i = 0; i < v.nwater; i++) drawPTri(st, v.water[i]);  // lakes, river
  for (int i = 0; i < v.nmtn; i++) drawPTri(st, v.mtn[i]);      // mountains
  for (int i = 0; i < v.nglow; i++) {  // stars and airfield lights
    const View::Light &l = v.glow[i];
    if (l.y + l.sz <= st.y0 || l.y >= st.y0 + STRIP) continue;
    fillRect(st, l.x, l.y, l.sz, l.sz, l.c);
  }
  for (int i = 0; i < v.nshadow; i++) drawPTri(st, v.shadow[i]);
  if (!photoQuality && v.tdOn)
    for (int k = 0; k < 12; k++) thickLine(st, v.tdx[k], v.tdy[k], v.tdx[(k + 1) % 12], v.tdy[(k + 1) % 12], 2, C_RED);
  // trees first (on the ground), then clouds and objects (buildings, aircraft) interleaved far to near,
  // so a cloud in front of an airport hides it
  for (int i = 0; i < v.nspr; i++) if (v.spr[i].kind == 0) drawSprite(st, v.spr[i]);
  {
    int ci = 0, g = 0;
    while (true) {
      while (ci < v.nspr && v.spr[ci].kind == 0) ci++;
      bool haveC = ci < v.nspr, haveG = g < v.ngrp;
      if (!haveC && !haveG) break;
      if (haveC && (!haveG || v.spr[ci].z >= v.grpZ[g])) { drawSprite(st, v.spr[ci]); ci++; }
      else { for (int t = v.grpStart[g]; t < v.grpStart[g + 1]; t++) drawPTri(st, v.tri[t]); g++; }
    }
  }
  unsigned long t2 = PROF_T();
  profSpr += t2 - t1;
  for (int i = 0; !photoQuality && i < v.nseg; i++) {
    const Seg &s = v.seg[i];
    thickLine(st, s.x0, s.y0, s.x1, s.y1, s.t, s.c);
  }

  // guidance corridor, far to near: frame corner brackets + a "^" chevron on each side, black outlined,
  // colour by how well you're following it, darker with distance
  {
    static constexpr uint16_t CC[3][3] = {
        {RGB(60, 255, 90), RGB(40, 190, 65), RGB(30, 130, 50)},    // on the path
        {RGB(255, 190, 0), RGB(200, 145, 0), RGB(140, 100, 0)},    // near the edge
        {RGB(255, 60, 40), RGB(200, 45, 30), RGB(140, 35, 25)}};   // outside
    for (int i = v.nchev - 1; !flightDeck && !photoQuality && i >= 0; i--) {
      const View::Chev &q = v.chev[i];
      float mny = fminf(fminf(q.cy[0], q.cy[1]), fminf(q.cy[2], q.cy[3])), mxy = fmaxf(fmaxf(q.cy[0], q.cy[1]), fmaxf(q.cy[2], q.cy[3]));
      if (mxy + q.sz < st.y0 || mny - q.sz > st.y0 + STRIP) continue;
      uint16_t cc = CC[v.onPath][q.shade];
      int t = q.sz > 20 ? 2 : 1;
      for (int pass = 0; pass < 2; pass++) {
        uint16_t c = pass ? cc : C_BLACK;
        int tt = pass ? t : t + 2;
        // corner brackets: from each corner a short stroke along both of its edges
        for (int k = 0; k < 4; k++) {
          int a = (k + 1) & 3, b = (k + 3) & 3;
          float x0 = q.cx[k], y0 = q.cy[k];
          thickLine(st, x0, y0, x0 + (q.cx[a] - x0) * 0.2f, y0 + (q.cy[a] - y0) * 0.2f, tt, c);
          thickLine(st, x0, y0, x0 + (q.cx[b] - x0) * 0.3f, y0 + (q.cy[b] - y0) * 0.3f, tt, c);
        }
        // "^" chevrons at the middle of the left and right sides, pointing along the path
        float ux = q.ux, uy = q.uy, nx = -uy, ny = ux, h = q.sz * 0.5f, w = h * 0.9f;
        for (int side = 0; side < 2; side++) {
          int p0 = side ? 1 : 0, p1 = side ? 2 : 3;  // TR/BR or TL/BL
          float bx = (q.cx[p0] + q.cx[p1]) / 2, by = (q.cy[p0] + q.cy[p1]) / 2;
          float tipx = bx + ux * h * 0.6f, tipy = by + uy * h * 0.6f, wx = bx - ux * h * 0.4f, wy = by - uy * h * 0.4f;
          thickLine(st, tipx, tipy, wx + nx * w, wy + ny * w, tt + 1, c);
          thickLine(st, tipx, tipy, wx - nx * w, wy - ny * w, tt + 1, c);
        }
      }
    }
  }

  for (int i = 0; i < v.nbird; i++) {  // birds: little flapping "v"
    const View::Bird &b = v.bird[i];
    if (b.y + b.sz < st.y0 || b.y - b.sz > st.y0 + STRIP) continue;
    float flap = sinf(v.sim->clockT * 11 + i) * b.sz * 0.5f;
    line(st, b.x - b.sz, b.y - flap, b.x, b.y, RGB(35, 35, 40));
    line(st, b.x + b.sz, b.y - flap, b.x, b.y, RGB(35, 35, 40));
  }
  for (int i = 0; i < v.taxiSignCount; ++i) drawTaxiSign(st, v.taxiSigns[i]);
  for (int i = v.nworld; i < v.ntri; i++) drawPTri(st, v.tri[i]);
  for (int i = 0; !flightDeck && !photoQuality && v.sim->cam != CAM_PHOTO && !v.replay && i < v.ntag; i++) {  // callsign above the aircraft
    const View::Tag &t = v.tag[i];
    if (t.y + 14 < st.y0 || t.y - 14 > st.y0 + STRIP) continue;
    const uint16_t TC = t.lead ? C_GREEN : RGB(60, 230, 255);
    int width = textW(t.name, 1);
    int x = (int)fmaxf(1, fminf(W - width - 1, t.x - width / 2));
    textO(st, x, t.y - 12, t.name, 1, TC);
  }
  for (int i = 0; i < v.nnav; i++) {  // aircraft navigation lights, on top
    const View::Light &l = v.nav[i];
    if (l.y + 2 <= st.y0 || l.y - 1 >= st.y0 + STRIP) continue;
    fillRect(st, l.x - 1, l.y - 1, l.sz + 1, l.sz + 1, l.c);
  }

  if (v.rain && (!flightDeck || photoQuality)) {  // rain streaks, re-scattered every frame
    uint32_t seed = (uint32_t)(v.sim->tod * DAY_LEN * 25);
    const uint16_t RC = mix565(PAL.sky[2], RGB(235, 240, 250), 200);
    int n = v.sim->weather == WX_STORM ? 120 : 70;
    for (int i = 0; i < n; i++) {
      uint32_t h = hash2(i, seed, 5);
      int x0 = h % W, y0 = (h >> 9) % H;
      if (y0 + 12 < st.y0 || y0 > st.y0 + STRIP) continue;
      line(st, x0, y0, x0 - 3, y0 + 11, RC);
    }
  }
  if (v.snow) {  // snowflakes drifting down
    float t = v.sim->gustT;
    for (int i = 0; i < 60; i++) {
      uint32_t h = hash2(i, 9, 21);
      int x0 = (int)(h % W + sinf(t * 0.8f + i) * 6), y0 = (int)((h >> 9) % H + t * (30 + (h >> 20) % 30)) % H;
      if (y0 + 2 < st.y0 || y0 > st.y0 + STRIP) continue;
      fillRect(st, x0, y0, 2, 2, RGB(245, 248, 255));
    }
  }
  if (v.flash) {  // lightning bolt: jagged line from the cloud base to the horizon
    float x = v.boltX, y = 0;
    for (int k = 0; k < 8; k++) {
      float nx = x + (int)(hash2(v.boltSeed, k, 17) % 31) - 15, ny = y + CY / 8.0f + 4;
      thickLine(st, x, y, nx, ny, 2, RGB(250, 250, 255));
      x = nx; y = ny;
    }
  }
  if (!photoQuality && missionIs(*v.sim, M_NVG) && v.sim->extra.toggled) {
    for (int row = 0; row < STRIP; ++row)
      for (int x = 0; x < W; ++x) {
        uint16_t &pixel = st.buf[row * W + x];
        int dx = x - CX, dy = st.y0 + row - CY;
        if (dx*dx + dy*dy > 116*116) {
          pixel = RGB(2,10,4);
        } else {
          uint16_t rgb = (pixel << 8) | (pixel >> 8);
          int light = ((rgb & 63) * 2 + ((rgb >> 5) & 63) * 4 + (rgb >> 11) * 2) / 7;
          int noise = ((x * 19 + row * 23 + ((int)(v.sim->clockT * 20) & 31)) & 15);
          pixel = RGB(light / 2, light * 3 + noise, light / 3);
        }
      }
  }
  if (photoQuality) return;
  if (v.hood) {
    fillRect(st, 0, st.y0, W, STRIP, RGB(12, 21, 29));
    textO(st, CX - textW("VIEW-LIMITING HOOD", 2) / 2, 100, "VIEW-LIMITING HOOD", 2, C_WHITE);
    textO(st, CX - textW("OUTSIDE VIEW BELOW 60 M", 1) / 2, 124, "OUTSIDE VIEW BELOW 60 M", 1, C_WHITE);
  }
  if (flightDeck) drawFlightDeck(st, v);
  const bool hudOn = !v.sim->spotting && (v.sim->cam != CAM_PHOTO || v.replay);
  if (!flightDeck && hudOn && (v.sim->mode == ROUTE || v.sim->mode == FREEPLAY) && st.y0 < 48 && st.y0 + STRIP > 38) {  // fuel gauge
    float f = v.sim->fuel;
    bool low = f < 0.15f;
    if (!low || ((int)(v.sim->clockT * 3) & 1)) {
      textO(st, W - 66, 40, "FUEL", 1, low ? C_RED : C_WHITE);
      fillRect(st, W - 38, 41, 32, 5, C_BLACK);
      fillRect(st, W - 37, 42, (int)(30 * f), 3, low ? C_RED : f < 0.35f ? C_YELLOW : C_GREEN);
    }
  }
  if (!flightDeck && hudOn && !v.replay && st.y0 < 67 && st.y0 + STRIP > 54 &&
      v.sim->phase != P_CRASHED && v.sim->phase != P_PARKED) {
    const Sim &aircraft = *v.sim;
    bool floats = aircraft.plane == SEAPLANE && aircraft.onWater;
    float g = floats ? 0 : aircraft.plane == GLIDER ? 1 : aircraft.gear;
    uint16_t status = aircraft.gearWear ? C_RED : g > 0.99f ? C_GREEN :
                      g < 0.01f ? RGB(180, 192, 208) : C_YELLOW;
    const char *label = aircraft.gearWear ? "GEAR DMG" : floats ? "FLOATS" :
                        aircraft.plane == GLIDER ? "FIXED GEAR" :
                        g > 0.99f ? "GEAR DOWN" : g < 0.01f ? "GEAR UP" : "IN TRANSIT";
    int x = W - 82;
    fillRect(st, x, 54, 78, 13, RGB(17, 27, 36));
    fillRect(st, x + 3, 58, 5, 5, status);
    text(st, x + 11, 57, label, 1, status);
  }
  if (hudOn && v.stall && ((int)(v.sim->clockT * 4) & 1))
    textO(st, (W - textW("STALL", 3)) / 2, v.instr ? 95 : 70, "STALL", 3, C_RED);
  if (hudOn && v.sim->apOn && st.y0 < 70 && st.y0 + STRIP > 60) {
    char b[24];
    snprintf(b, sizeof b, "AP %03d %dM", ((int)(v.sim->apHdg * RAD) + 360) % 360, (int)v.sim->apAlt);
    textO(st, 6, 62, b, 1, C_GREEN);
  }
  if (!flightDeck && !v.external) {  // reticle
    line(st, CX - 24, CY, CX - 8, CY, C_YELLOW);
    line(st, CX + 8, CY, CX + 24, CY, C_YELLOW);
    line(st, CX - 8, CY, CX, CY + 7, C_YELLOW);
    line(st, CX + 8, CY, CX, CY + 7, C_YELLOW);
  }

  const Sim &s = *v.sim;
  if (s.spotting) return;  // the app adds the spotting controls after drawing the scene
  if (s.cam == CAM_PHOTO && !v.replay) {  // photo mode: just the picture
    if (s.camT > 0) textO(st, (W - textW("PHOTO MODE", 2)) / 2, H - 30, "PHOTO MODE", 2, C_WHITE);
    return;
  }
  if (v.replay) {  // replay overlay
    if (st.y0 < 24) {
      fillCircle(st, 14, 13, 5, C_RED);
      textO(st, 24, 6, s.director ? (missionIs(s, M_AIRSHOW) ? "AIRSHOW REPLAY" : "FLYBY DIRECTOR")
                                     : REPLAY_CAMS[s.replayCam], 2, C_WHITE);
      char b[24];
      snprintf(b, sizeof b, "TOUCHDOWN %.1f M/S", -s.tdVs);
      if (!s.director) textO(st, W - 6 - textW(b, 1), 10, b, 1, C_WHITE);
    }
    if (s.director) {
      const char *cut = s.directorHasTouch && fabsf(s.replayT - s.replayTouch) < 0.011f ? "TOUCHDOWN" :
                        s.replayT < s.directorCut ? "DEPARTURE" :
                        REPLAY_CAMS[s.replayCam];
      textO(st, 8, H - 18, missionIs(s, M_AIRSHOW) && s.replayCam != 1 && s.replayCam != 3 ? "SPECTATOR CAMERA" : cut, 1, C_YELLOW);
      textO(st, W - 62, H - 18, "HOLD BACK", 1, C_WHITE);
      return;
    }
    if (s.replayT >= s.replayTouch - 0.8f && s.replayT < s.replayTouch + 1.2f)
      textO(st, 8, H - 28, "SLOW MOTION", 1, C_YELLOW);
    textO(st, 8, H - 14, "TAP CAMERA", 1, C_WHITE);
    textO(st, W - 62, H - 14, "HOLD SKIP", 1, C_WHITE);
    return;
  }
  if (!flightDeck && s.camT > 0) {
    const char *cn = CAM_NAME[s.cam];
    textO(st, (W - textW(cn, 2)) / 2, H - 44, cn, 2, C_WHITE);
  }
  if (v.external && s.camLocked)
    textO(st, 6, H - 16, "VIEW LOCKED", 1, C_WHITE);
  if (flightDeck ? deckArrow : v.arrow) {
    float bx = CX + v.ax * 96, by = CY + v.ay * 96, nx = -v.ay * 9, ny = v.ax * 9;
    fillTri(st, bx + v.ax * 16, by + v.ay * 16, bx + nx, by + ny, bx - nx, by - ny, v.arrowRed ? C_RED : C_YELLOW);
  }

  if (!flightDeck) {
    textO(st, 6, 6, v.spd, 2, C_WHITE);
    textO(st, W - 6 - textW(v.alt, 2), 6, v.alt, 2, C_WHITE);
  }
  if (!flightDeck && s.manualPower && manualPowerAvailable(s) && (s.phase == P_AIR || s.phase == P_TAKEOFF || s.phase == P_ROLLOUT)) {
    char power[22];
    if (s.phase == P_ROLLOUT) snprintf(power, sizeof power, "BRAKE %s", s.brakeNotch == 2 ? "MAX" : s.brakeNotch == 1 ? "MED" : "LOW");
    else snprintf(power, sizeof power, "THRUST %u%%", s.thrustNotch * 25);
    textO(st, 6, 31, power, 1, C_YELLOW);
  }
  if (!flightDeck) textO(st, (W - textW(v.vs, 1)) / 2, 8, v.vs, 1, C_WHITE);
  textO(st, (W - textW(v.clock, 1)) / 2, 18, v.clock, 1, PAL.night ? RGB(150, 170, 255) : C_WHITE);
  bool over = s.phase == P_PARKED || s.phase == P_CRASHED;
  if (!over && !flightDeck) {
    int scale = s.mapMode != 2 && textW(v.gate, 2) > 142 ? 1 : 2;
    textO(st, (W - textW(v.gate, scale)) / 2, H - 22, v.gate, scale, C_YELLOW);
  }
  if (v.hint[0]) {
    const bool alarm = failureLive(s);
    int scale = v.instr || alarm || textW(v.hint, 2) > W - 8 ? 1 : 2;
    textO(st, (W - textW(v.hint, scale)) / 2, v.instr ? 29 : 28, v.hint, scale, alarm ? C_YELLOW : C_WHITE);
  }
  int radioY = v.instr ? 38 : s.talkText[0] ? 50 : 46;
  if (s.talkText[0] && !over) drawRadio(st, s, radioY);
  else if (s.atcT > 0 && !over && st.y0 < radioY + 11 && st.y0 + STRIP > radioY) {  // radio call
    int w = textW(s.atc, 1) + 8, x = (W - w) / 2;
    fillRect(st, x, radioY, w, 11, RGB(0, 30, 10));
    text(st, x + 4, radioY + 2, s.atc, 1, RGB(120, 255, 160));
  }
  if (s.approachCoach && s.phase == P_AIR && s.plane != HELICOPTER && s.h < 100 &&
      (!missionIs(s, M_GO_AROUND) || s.goAroundStage == 2)) {
    float tx, ty; int dir;
    legDest(s, tx, ty, dir);
    float remaining = (ty - s.y) * dir;
    if (fabsf(s.x - tx) < 140 && remaining > -400 && remaining < 1700 && cosf(s.yaw) * dir > 0.8f) {
      const char *call = s.h < 14 && s.vs < -0.65f ? "FLARE" : s.vs < -3.5f ? "CHECK SINK RATE" :
                         s.v > PLANES[s.plane].approach + 14 ? "FAST ON FINAL" : "STABLE FINAL";
      textO(st, CX - textW(call, 1) / 2, 60, call, 1, RGB(140, 255, 190));
    }
  }
  if (!flightDeck && s.navReadout && s.phase == P_AIR && st.y0 + STRIP > 158 && st.y0 < 177) {
    char line[27];
    if (navLine(s, line, sizeof line)) {
      fillRect(st, 4, 159, textW(line, 1) + 8, 12, C_BLACK);
      text(st, 8, 162, line, 1, RGB(140, 255, 190));
    }
  }
  if (missionIs(s, M_PHOTO_SURVEY) && s.phase == P_AIR) {
    uint16_t frame = v.surveyScore ? C_GREEN : C_WHITE;
    for (int x : {CX - 31, CX + 24})
      for (int y : {CY - 26, CY + 18}) {
        fillRect(st, x, y, 8, 1, frame);
        fillRect(st, x == CX - 31 ? x : x + 7, y, 1, 8, frame);
      }
    if (v.surveyInFrame) {
      fillRect(st, v.surveyX - 2, v.surveyY, 5, 1, C_YELLOW);
      fillRect(st, v.surveyX, v.surveyY - 2, 1, 5, C_YELLOW);
    }
  }
  if (v.extraAiming) {
    int x = v.aimX, y = v.aimY;
    line(st,x-6,y,x,y-3,C_YELLOW);
    line(st,x,y-3,x+6,y,C_YELLOW);
    line(st,x-6,y,x,y+3,C_YELLOW);
    line(st,x,y+3,x+6,y,C_YELLOW);
  }
  if (!flightDeck && !v.hood) drawMinimap(st, v);

  if (over && v.report[0][0]) {  // flight report card
    fillRect(st, 20, 52, 280, 146, RGB(10, 18, 28));
    outlineRect(st, 20, 52, 280, 146, 1, RGB(90, 120, 150));
    text(st, (W - textW("FLIGHT REPORT", 2)) / 2, 58, "FLIGHT REPORT", 2, C_GREEN);
    text(st, (W - textW(v.report[0], 2)) / 2, 80, v.report[0], 2, C_WHITE);
    for (int i = 1; i < 4; i++) text(st, (W - textW(v.report[i], 1)) / 2, 91 + i * 13, v.report[i], 1, C_WHITE);
    for (int i = 0; i < 3; i++) {  // stars
      const int x = CX - 30 + i * 30, y = 160;
      const uint16_t c = i < v.reportStars ? C_YELLOW : RGB(60, 66, 74);
      fillTri(st, x, y - 8, x - 7, y + 6, x + 7, y + 6, c);
      fillTri(st, x - 8, y - 2, x + 8, y - 2, x, y + 9, c);
    }
    text(st, (W - textW(v.end3, 1)) / 2, 182, v.end3, 1, C_YELLOW);
  } else if (over) {
    bool ok = s.phase == P_PARKED;
    fillRect(st, 20, 72, 280, 96, C_BLACK);
    text(st, (W - textW(v.end1, 3)) / 2, 82, v.end1, 3, ok ? C_GREEN : C_RED);
    text(st, (W - textW(v.end2, 1)) / 2, 120, v.end2, 1, C_WHITE);
    text(st, (W - textW(v.end3, 2)) / 2, 140, v.end3, 2, C_YELLOW);
  } else if (s.flashT > 0 && s.flash) {
    int scale = v.instr ? 2 : 3;
    textO(st, (W - textW(s.flash, scale)) / 2, v.instr ? 77 : s.talkText[0] ? 92 : 52, s.flash, scale, s.flashGood ? C_GREEN : C_RED);
  }
  drawExtraReview(st, s);
  if (const float fade = hypoxia(s)) {  // short of oxygen: the picture closes in
    const int k = (int)(fade * 26);
    for (int i = 0; i < W * STRIP; i++) st.buf[i] = blend565(st.buf[i], C_BLACK, k);
  }
  profHud += PROF_T() - t2;
}

// ---------------- flight menus: aircraft and mode selection ----------------
// Tap BOOT = next option, hold = select (the hold bar fills while it's held).
enum MenuScreen : uint8_t { MENU_PLANE, MENU_MODE, MENU_MISSION, MENU_SETUP, MENU_LOG };
static const char *const SEASON_NAME[4] = {"SUMMER", "AUTUMN", "WINTER", "SPRING"};
// pilot logbook (kept by the app in preferences)
struct Logbook { uint32_t flights, landings, crashes, airSec; int bestLanding; };
// flight setup: time of day presets and the rows of that screen
struct TimePreset { const char *name; float hour; };
static const TimePreset TIMES[] = {{"DAWN", 6.0f}, {"MORNING", 9.0f}, {"NOON", 12.0f},
                                   {"AFTERNOON", 15.5f}, {"DUSK", 18.0f}, {"NIGHT", 22.5f}};
#define TIME_COUNT (int)(sizeof TIMES / sizeof TIMES[0])
enum SetupItem : uint8_t { SET_TIME, SET_WEATHER, SET_LOCATION, SET_SEASON, SET_CLOCK, SET_LIVERY, SET_CONTROLS, SET_JOBS, SET_UNITS, SET_APPROACH, SET_START,
                           SET_BACK, SET_COUNT };
static const char *const CTRL_NAME[6] = {"NORMAL", "GENTLE", "SHARP", "NORMAL, PITCH INV", "GENTLE, PITCH INV", "SHARP, PITCH INV"};
enum ModeItem : uint8_t { ITEM_ROUTE, ITEM_FREEPLAY, ITEM_MISSION, ITEM_LANDING, ITEM_HAUL, ITEM_PUSHBACK, ITEM_EMERG, ITEM_LOG, ITEM_CONTEST, ITEM_SPOT, ITEM_REEL, ITEM_HANGAR, ITEM_BACK,
                          ITEM_COUNT };
#define MISSION_ITEMS (MISSION_COUNT + 1)  // missions + back
struct Menu {
  MenuScreen screen;
  uint8_t plane, item, mitem;
  uint8_t stars[MISSION_COUNT];  // best stars per mission
  bool skipPushback, emergOn;
  uint8_t timeSel, wxSel, sitem;  // setup: time preset, weather (0 random, else WX_* + 1), selected row
  uint8_t season, livery, ctrl, logPage, approach, spotAirport;
  bool chooseApproach, chooseSpot;
  Location location;
  bool units;
  uint32_t ach;  // achievements unlocked
  bool jobs;
  uint32_t dailyWins;
  bool dailyClaimed, tourGold, bushGold;
  char tourGoal[40];
  char dailyGoal[40];  // today's challenge, for the mission list
  Logbook log;
  int deliveries;
  bool clockStop;
  float spin;  // preview turntable angle
  float hold;  // 0..1 while BOOT is held
};
#define MENU_TRI 330
struct MenuView {
  Menu m;
  PTri tri[MENU_TRI];  // the rotating aircraft, far first
  int ntri;
};

// Turntable render of the selected aircraft: orthographic, seen from slightly above,
// hidden hull faces culled, the rest painted far to near in the mesh's own colours.
static void menuView(const Menu &m, MenuView &v) {
  v.m = m;
  v.ntri = 0;
  if (m.screen != MENU_PLANE) return;
  const AircraftMesh &mesh = aircraftMesh(m.plane);
  const Plane &pl = PLANES[m.plane];
  const float sc[3] = {pl.length, pl.span, pl.height};
  const float el = 0.42f, se = sinf(el), ce = cosf(el), sa = sinf(m.spin), ca = cosf(m.spin);
  // fit the largest aircraft dimension to ~230 px whatever the angle
  float k = 230.0f / (36 * fmaxf(pl.length, pl.span));
  const float cx = 160, cy = 100;
  // body (f, r, u) -> camera (x right, y up, z depth into the screen); M maps body vectors
  float M[3][3];
  float bx[3] = {ca, sa, 0}, by[3] = {-sa, ca, 0}, bz[3] = {0, 0, 1};  // f, r, u after the turntable yaw
  const float *B[3] = {bx, by, bz};
  for (int j = 0; j < 3; j++) {
    M[0][j] = B[j][0];
    M[1][j] = B[j][1] * se + B[j][2] * ce;
    M[2][j] = B[j][1] * ce - B[j][2] * se;
  }
  drawGearModel(m.plane, 1, true, M[2][1] >= 0 ? 100 : -100,
                [&](const float q[4][3], uint16_t color) {
    float x[4], y[4];
    for (int j = 0; j < 4; ++j) {
      float f = q[j][0] * sc[0], r = q[j][1] * sc[1], u = (q[j][2] - 3.5f) * sc[2];
      x[j] = cx + k * (M[0][0] * f + M[0][1] * r + M[0][2] * u);
      y[j] = cy - k * (M[1][0] * f + M[1][1] * r + M[1][2] * u);
    }
    for (int j = 1; j < 3 && v.ntri < MENU_TRI; ++j) {
      PTri &t = v.tri[v.ntri++];
      int ids[3] = {0, j, j + 1};
      float low = H, high = 0;
      for (int k = 0; k < 3; ++k) {
        t.p[k][0] = fx16(x[ids[k]]);
        t.p[k][1] = fx16(y[ids[k]]);
        low = fminf(low, y[ids[k]]);
        high = fmaxf(high, y[ids[k]]);
      }
      t.ya = floorf(low);
      t.yb = ceilf(high);
      t.c = color;
    }
  });
  static float cv[MAXV][3];
  for (int i = 0; i < mesh.verticesUsed; i++) {
    float b[3] = {mesh.vq[i][0] / 16.0f * sc[0], mesh.vq[i][1] / 16.0f * sc[1], (mesh.vq[i][2] / 16.0f - 3.5f) * sc[2]};
    for (int r = 0; r < 3; r++) cv[i][r] = M[r][0] * b[0] + M[r][1] * b[1] + M[r][2] * b[2];
  }
  float key[MAXF];
  uint8_t vis[MAXF], ord[MAXF];
  uint16_t col[MAXF];
  int nv = 0;
  for (int fi = 0; fi < mesh.facesUsed; fi++) {
    const MFace &f = mesh.faces[fi];
    vis[fi] = 0;
    if (f.parent != 255) {
      if (!vis[f.parent]) continue;
      key[fi] = key[f.parent] - 0.01f;
      col[fi] = f.cf;
    } else {
      const float *a = cv[f.v[0]], *b = cv[f.v[1]], *c = cv[f.v[2]];
      float e1[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, e2[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
      float n[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
      float h[3];
      for (int r = 0; r < 3; r++) h[r] = M[r][0] * f.hint[0] + M[r][1] * f.hint[1] + M[r][2] * f.hint[2];
      if (n[0] * h[0] + n[1] * h[1] + n[2] * h[2] < 0) { n[0] = -n[0]; n[1] = -n[1]; n[2] = -n[2]; }
      bool front = n[2] < 0;  // outward normal faces the viewer
      if (f.cull && !front) continue;
      col[fi] = front ? f.cf : f.cb;
      float z = 0;
      for (int q = 0; q < f.n; q++) z += cv[f.v[q]][2];
      key[fi] = z / f.n;
    }
    vis[fi] = 1;
    int j = nv++;
    while (j > 0 && key[ord[j - 1]] < key[fi]) { ord[j] = ord[j - 1]; j--; }
    ord[j] = fi;
  }
  for (int i = 0; i < nv && v.ntri < MENU_TRI - 1; i++) {
    const MFace &f = mesh.faces[ord[i]];
    float sx[4], sy[4], y0 = 1e9f, y1 = -1e9f;
    for (int q = 0; q < f.n; q++) {
      sx[q] = cx + cv[f.v[q]][0] * k;
      sy[q] = cy - cv[f.v[q]][1] * k;
      y0 = fminf(y0, sy[q]); y1 = fmaxf(y1, sy[q]);
    }
    for (int t = 1; t + 1 < f.n; t++) {
      PTri &p = v.tri[v.ntri++];
      const int from[3] = {0, t, t + 1};
      for (int i = 0; i < 3; i++) { p.p[i][0] = fx16(sx[from[i]]); p.p[i][1] = fx16(sy[from[i]]); }
      p.ya = (int16_t)floorf(y0); p.yb = (int16_t)ceilf(y1);
      p.c = col[ord[i]];
    }
  }
}

static constexpr uint16_t MN_BG0 = RGB(18, 34, 58), MN_BG1 = RGB(6, 12, 24), MN_CARD = RGB(24, 42, 66),
                          MN_CARD_ON = RGB(40, 70, 104), MN_EDGE = RGB(62, 88, 118), MN_DIM = RGB(140, 160, 185),
                          MN_FLOOR = RGB(30, 52, 80);

static void outlineRect(Strip &s, int x, int y, int w, int h, int t, uint16_t c) {
  fillRect(s, x, y, w, t, c);
  fillRect(s, x, y + h - t, w, t, c);
  fillRect(s, x, y, t, h, c);
  fillRect(s, x + w - t, y, t, h, c);
}
static void textC(Strip &s, int cx, int y, const char *str, int sc, uint16_t c) { text(s, cx - textW(str, sc) / 2, y, str, sc, c); }

// Vertical gradient between two RGB565 colours (stored byte-swapped, so unpack first).
static void menuBackground(Strip &s) {
  auto unpack = [](uint16_t c, int &r, int &g, int &b) {
    c = (uint16_t)(c >> 8 | c << 8);
    r = (c >> 11) << 3; g = ((c >> 5) & 63) << 2; b = (c & 31) << 3;
  };
  int r0, g0, b0, r1, g1, b1;
  unpack(MN_BG0, r0, g0, b0);
  unpack(MN_BG1, r1, g1, b1);
  for (int y = s.y0; y < s.y0 + STRIP; y++) {
    int t = y * 256 / H;
    hspan(s, y, 0, W, RGB(r0 + (r1 - r0) * t / 256, g0 + (g1 - g0) * t / 256, b0 + (b1 - b0) * t / 256));
  }
}

static void menuHeader(Strip &s, const char *title, const char *step, const char *chip) {
  if (s.y0 > 34) return;
  text(s, 12, 9, title, 2, C_WHITE);
  if (chip) text(s, W - 12 - textW(chip, 1), 13, chip, 1, C_YELLOW);
  text(s, W - 12 - textW(step, 1), chip ? 4 : 13, step, 1, MN_DIM);
  fillRect(s, 12, 30, W - 24, 1, MN_EDGE);
  fillRect(s, 12, 29, 56, 3, C_YELLOW);
}

static void menuFooter(Strip &s, float hold, const char *holdWhat = "SELECT") {
  if (s.y0 + STRIP <= 222) return;
  if (hold > 0) {
    char b[24];
    snprintf(b, sizeof b, "HOLD TO %s", holdWhat);
    textC(s, W / 2, 224, b, 1, C_WHITE);
    fillRect(s, 12, 234, W - 24, 4, MN_CARD_ON);
    fillRect(s, 12, 234, (int)((W - 24) * fminf(1, hold)), 4, C_YELLOW);
  } else {
    text(s, 12, 228, "TAP", 1, C_YELLOW);
    text(s, 12 + 24, 228, "NEXT", 1, MN_DIM);
    text(s, W - 12 - textW(holdWhat, 1) - 30, 228, "HOLD", 1, C_YELLOW);
    text(s, W - 12 - textW(holdWhat, 1), 228, holdWhat, 1, MN_DIM);
  }
}

// 8-segment stat bar with a label above it.
static void statBar(Strip &s, int x, int y, const char *label, float v) {
  text(s, x, y, label, 1, MN_DIM);
  int on = (int)lroundf(fmaxf(1, fminf(8, v * 8)));
  for (int i = 0; i < 8; i++) fillRect(s, x + i * 11, y + 11, 9, 5, i < on ? C_YELLOW : MN_CARD_ON);
}

static void drawPlaneMenu(Strip &s, const MenuView &v) {
  const Menu &m = v.m;
  const Plane &pl = PLANES[m.plane];
  menuHeader(s, "SELECT AIRCRAFT", "STEP 1/3", nullptr);
  // lit stand under the turntable
  for (int y = s.y0; y < s.y0 + STRIP; y++) {
    float dy = (y - 142) / 13.0f;
    if (dy <= -1 || dy >= 1) continue;
    int hw = (int)(118 * sqrtf(1 - dy * dy));
    hspan(s, y, 160 - hw, 160 + hw, MN_FLOOR);
  }
  for (int i = 0; i < v.ntri; i++) {
    const PTri &q = v.tri[i];
    if (q.yb < s.y0 || q.ya >= s.y0 + STRIP) continue;
    fillTriI(s, q.p, q.c, true);
  }
  // which one of how many
  if (s.y0 <= 166 && s.y0 + STRIP > 160) {
    int x0 = 160 - (PLANE_COUNT * 14 - 6) / 2;
    for (int i = 0; i < PLANE_COUNT; i++) {
      bool on = i == m.plane;
      fillRect(s, x0 + i * 14, on ? 160 : 161, on ? 10 : 8, on ? 5 : 3, on ? C_YELLOW : MN_EDGE);
    }
  }
  textC(s, 160, 172, pl.name, textW(pl.name, 3) <= W - 16 ? 3 : 2, C_WHITE);
  if (s.y0 + STRIP > 198 && s.y0 < 216) {
    statBar(s, 22, 199, "SPEED", (pl.cruise - 44) / 16);
    statBar(s, 116, 199, "AGILITY", (pl.rollRate - 1.8f) / 2.6f);
    statBar(s, 210, 199, "SIZE", pl.length * pl.span / 2.1f);
  }
  menuFooter(s, m.hold);
}

// Small mode icons, drawn in a 64 x 30 box at (x, y).
static void drawModeIcon(Strip &s, int x, int y, int kind, bool on) {
  uint16_t rw = on ? C_WHITE : MN_DIM, acc = on ? C_YELLOW : MN_EDGE;
  switch (kind) {
    case ITEM_ROUTE: {  // two runways joined by a dashed route through gates
      fillRect(s, x, y + 25, 14, 3, rw);
      fillRect(s, x + 50, y + 2, 14, 3, rw);
      const float px[] = {x + 14.0f, x + 26.0f, x + 40.0f, x + 50.0f}, py[] = {y + 26.0f, y + 18.0f, y + 10.0f, y + 3.0f};
      for (int i = 0; i < 3; i++)
        for (int k = 0; k < 4; k += 2) {
          float t0 = k / 4.0f, t1 = (k + 1) / 4.0f;
          line(s, px[i] + (px[i + 1] - px[i]) * t0, py[i] + (py[i + 1] - py[i]) * t0,
               px[i] + (px[i + 1] - px[i]) * t1, py[i] + (py[i + 1] - py[i]) * t1, acc);
        }
      outlineRect(s, (int)px[1] - 3, (int)py[1] - 3, 7, 7, 1, acc);
      outlineRect(s, (int)px[2] - 3, (int)py[2] - 3, 7, 7, 1, acc);
      break;
    }
    case ITEM_FREEPLAY:  // a map with four airports and a plane
      outlineRect(s, x, y, 64, 30, 1, MN_EDGE);
      fillRect(s, x + 5, y + 5, 10, 2, rw);
      fillRect(s, x + 48, y + 6, 10, 2, rw);
      fillRect(s, x + 8, y + 23, 10, 2, rw);
      fillRect(s, x + 45, y + 23, 10, 2, rw);
      fillTri(s, x + 32, y + 8, x + 27, y + 21, x + 37, y + 21, acc);
      fillRect(s, x + 25, y + 15, 14, 2, acc);
      break;
    case ITEM_MISSION:  // target rings with a star
      for (int r = 14; r >= 6; r -= 4)
        for (int k = 0; k < 16; k++) {
          float a0 = k * 0.3927f, a1 = (k + 1) * 0.3927f;
          line(s, x + 32 + r * cosf(a0), y + 15 + r * sinf(a0), x + 32 + r * cosf(a1), y + 15 + r * sinf(a1), r == 6 ? acc : rw);
        }
      fillRect(s, x + 31, y + 14, 3, 3, acc);
      break;
    default:  // landing: runway in perspective with a glide path onto it
      fillTri(s, x + 22, y + 29, x + 42, y + 29, x + 35, y + 12, rw);
      fillTri(s, x + 22, y + 29, x + 35, y + 12, x + 29, y + 12, rw);
      for (int k = 0; k < 4; k++) fillRect(s, x + 31, y + 14 + k * 4, 2, 2, MN_CARD);
      line(s, x + 2, y + 2, x + 30, y + 22, acc);
      fillTri(s, x + 30, y + 22, x + 23, y + 20, x + 27, y + 15, acc);
      break;
  }
}

static void drawModeMenu(Strip &s, const MenuView &v) {
  const Menu &m = v.m;
  menuHeader(s, "SELECT MODE", "STEP 2/3", PLANES[m.plane].name);
  static const char *const TITLE[] = {"ROUTE", "FREEPLAY", "MISSION", "LANDING"};
  static const char *const DESC[] = {"GATES + ROUND TRIP", "4 AIRPORTS, NO RULES", "4 STAR CHALLENGES", "APPROACH PRACTICE"};
  for (int i = 0; i < 4; i++) {
    int x = 12 + (i & 1) * 152, y = 34 + (i >> 1) * 59, w = 144, h = 55;
    if (s.y0 >= y + h || s.y0 + STRIP <= y) continue;
    bool on = m.item == i;
    fillRect(s, x, y, w, h, on ? MN_CARD_ON : MN_CARD);
    outlineRect(s, x, y, w, h, on ? 2 : 1, on ? C_YELLOW : MN_EDGE);
    drawModeIcon(s, x + 40, y + 4, i, on);
    textC(s, x + w / 2, y + 38, TITLE[i], 2, on ? C_WHITE : MN_DIM);
  }
  if (m.item <= ITEM_LANDING) textC(s, W / 2, 190, DESC[m.item], 1, C_YELLOW);
  {  // long haul: coast to coast over the sea
    const int x = 12, y = 152, w = 296, h = 32;
    const bool on = m.item == ITEM_HAUL;
    if (s.y0 < y + h && s.y0 + STRIP > y) {
      fillRect(s, x, y, w, h, on ? MN_CARD_ON : MN_CARD);
      outlineRect(s, x, y, w, h, on ? 2 : 1, on ? C_YELLOW : MN_EDGE);
      fillRect(s, x + 12, y + 24, 22, 3, on ? C_WHITE : MN_DIM);
      fillRect(s, x + 34, y + 25, 44, 2, RGB(40, 110, 190));
      fillRect(s, x + 78, y + 24, 22, 3, on ? C_WHITE : MN_DIM);
      const uint16_t path = on ? C_YELLOW : MN_EDGE;
      line(s, x + 22, y + 22, x + 42, y + 8, path);
      line(s, x + 42, y + 8, x + 70, y + 8, path);
      line(s, x + 70, y + 8, x + 90, y + 22, path);
      textC(s, x + 198, y + 9, "LONG HAUL", 2, on ? C_WHITE : MN_DIM);
    }
    if (on) textC(s, W / 2, 190, "CROSS THE SEA TO ANOTHER COUNTRY, 10-15 MIN", 1, C_YELLOW);
  }
  const char *labels[] = {m.skipPushback ? "PB SKIP" : "PB AUTO", m.emergOn ? "EMERG ON" : "EMERG OFF",
                          "LOGBOOK", "VERSUS", "SPOTTING", "REEL", "HANGAR", "< BACK"};
  const uint8_t items[] = {ITEM_PUSHBACK, ITEM_EMERG, ITEM_LOG, ITEM_CONTEST, ITEM_SPOT, ITEM_REEL, ITEM_HANGAR, ITEM_BACK};
  for (int i = 0; i < 8; i++) {
    int x = 12 + i * 37, y = 203, w = 36, h = 17;
    bool on = m.item == items[i];
    fillRect(s, x, y, w, h, on ? MN_CARD_ON : MN_CARD);
    outlineRect(s, x, y, w, h, on ? 2 : 1, on ? C_YELLOW : MN_EDGE);
    // Long action names appear in the focus label above the footer.
    const char *shortLabel = i == 2 ? "LOG" : i == 4 ? "SPOT" : i == 0 ? "PUSH" : i == 1 ? "EMERG" : i == 3 ? "VS" : i == 6 ? "HGR" : labels[i];
    textC(s, x + w / 2, y + 5, shortLabel, 1, on ? C_WHITE : MN_DIM);
    if (on) textC(s, W / 2, 190, labels[i], 1, C_YELLOW);
  }
  menuFooter(s, m.hold);
}

static int totalStars(const Menu &m) {  // stars + one per 3 deliveries (unlocks liveries)
  int n = m.deliveries / 3 + m.dailyWins;
  for (int i = 0; i < MISSION_COUNT; i++) n += m.stars[i];
  return n;
}

static bool liveryUnlocked(const Menu &m, int livery) {
  if (livery == TOUR_LIVERY) return m.tourGold;
  if (livery == BUSH_LIVERY) return m.bushGold;
  return totalStars(m) >= LIVERIES[livery].stars;
}

// small 6-point star: two overlapping triangles
static void star(Strip &s, float cx, float cy, float r, uint16_t c) {
  fillTri(s, cx, cy - r, cx - r * 0.87f, cy + r * 0.5f, cx + r * 0.87f, cy + r * 0.5f, c);
  fillTri(s, cx, cy + r, cx - r * 0.87f, cy - r * 0.5f, cx + r * 0.87f, cy - r * 0.5f, c);
}

static void drawMissionMenu(Strip &s, const MenuView &v) {
  const Menu &m = v.m;
  menuHeader(s, "SELECT MISSION", "MISSIONS", PLANES[m.plane].name);
  int first = m.mitem < MISSION_COUNT ? m.mitem - 2 : MISSION_COUNT - 5;  // scroll so the selection shows
  if (first < 0) first = 0;
  if (first > MISSION_COUNT - 5) first = MISSION_COUNT - 5;
  if (s.y0 < 36 && first > 0) textC(s, W / 2, 34 - 4, "^", 1, MN_DIM);
  for (int i = first; i < first + 5; i++) {
    int x = 12, y = 36 + (i - first) * 33, w = W - 24, h = 30;
    if (s.y0 >= y + h || s.y0 + STRIP <= y) continue;
    bool on = m.mitem == i;
    fillRect(s, x, y, w, h, on ? MN_CARD_ON : MN_CARD);
    outlineRect(s, x, y, w, h, on ? 2 : 1, on ? C_YELLOW : MN_EDGE);
    int scale = textW(MISSIONS[i].name, 2) > w - 70 ? 1 : 2;
    text(s, x + 8, y + (scale == 1 ? 6 : 3), MISSIONS[i].name, scale, on ? C_WHITE : MN_DIM);
    text(s, x + 8, y + 20, i == M_DAILY && m.dailyGoal[0] ? m.dailyGoal : i == M_WEEKLY && m.tourGoal[0] ? m.tourGoal : MISSIONS[i].goal, 1, on ? C_WHITE : MN_DIM);
    for (int k = 0; k < 3; k++) {
      float sx = x + w - 52 + k * 17, sy = y + 10;
      bool got = k < m.stars[i];
      star(s, sx, sy, 7, got ? C_YELLOW : C_BLACK);
      if (!got) star(s, sx, sy, 5, MN_CARD_ON);
    }
  }
  {
    int x = 70, y = 203, w = 180, h = 17;
    if (s.y0 < y + h && s.y0 + STRIP > y) {
      bool on = m.mitem == MISSION_COUNT;
      fillRect(s, x, y, w, h, on ? MN_CARD_ON : MN_CARD);
      outlineRect(s, x, y, w, h, on ? 2 : 1, on ? C_YELLOW : MN_EDGE);
      textC(s, x + w / 2, y + 5, on ? "< CHANGE MODE" : "TILT + TAP TO SKIP 5", 1, on ? C_WHITE : MN_DIM);
    }
  }
  menuFooter(s, m.hold);
}

// Sky colours (horizon, zenith) and sun height for a time of day - a small preview of the palette.
static void presetSky(float hour, uint16_t &lo, uint16_t &hi, float &sunE) {
  float e = sinf(2 * (float)M_PI * (hour / 24 - 0.25f));
  float t = fminf(1, fmaxf(0, (e + 0.12f) / 0.3f)), day = t * t * (3 - 2 * t);
  int D = (int)(day * 256), K = (int)(fmaxf(0, 1 - fabsf(e - 0.02f) / 0.2f) * 200);
  lo = mix565(mix565(RGB(22, 30, 60), RGB(190, 215, 235), D), RGB(255, 140, 70), K);
  hi = mix565(mix565(RGB(4, 6, 20), RGB(34, 110, 216), D), RGB(90, 90, 160), K / 3);
  sunE = e;
}

// 36 x 26 weather icon at (x, y); kind = 0 random, else WX_* + 1
static void weatherIcon(Strip &s, int x, int y, int kind) {
  const uint16_t SUN = RGB(255, 210, 60), CL = RGB(220, 225, 235), DK = RGB(120, 125, 140), BL = RGB(110, 170, 255);
  auto cloud = [&](int cx, int cy, uint16_t c) {
    fillCircle(s, cx - 6, cy + 2, 5, c); fillCircle(s, cx + 6, cy + 2, 5, c); fillCircle(s, cx, cy - 2, 7, c);
    fillRect(s, cx - 11, cy + 2, 22, 5, c);
  };
  switch (kind) {
    case 0: textC(s, x + 18, y + 5, "?", 3, C_YELLOW); break;
    case WX_CLEAR + 1: fillCircle(s, x + 18, y + 13, 8, SUN); break;
    case WX_CLOUDY + 1: fillCircle(s, x + 12, y + 9, 7, SUN); cloud(x + 21, y + 14, CL); break;
    case WX_OVERCAST + 1: cloud(x + 13, y + 9, DK); cloud(x + 22, y + 14, CL); break;
    case WX_RAIN + 1:
      cloud(x + 18, y + 8, CL);
      for (int i = 0; i < 4; i++) line(s, x + 9 + i * 6, y + 18, x + 7 + i * 6, y + 25, BL);
      break;
    case WX_STORM + 1:
      cloud(x + 18, y + 8, DK);
      fillTri(s, x + 20, y + 14, x + 13, y + 21, x + 18, y + 21, SUN);
      fillTri(s, x + 18, y + 19, x + 22, y + 19, x + 14, y + 26, SUN);
      break;
    case WX_FOG + 1: for (int i = 0; i < 4; i++) fillRect(s, x + 4 + (i & 1) * 4, y + 5 + i * 5, 26, 2, CL); break;
    case WX_SNOW + 1:
      cloud(x + 18, y + 8, CL);
      for (int i = 0; i < 4; i++) fillRect(s, x + 9 + i * 6, y + 19 + (i & 1) * 4, 2, 2, C_WHITE);
      break;
    default:  // windy
      for (int i = 0; i < 3; i++) {
        int yy = y + 6 + i * 7, w = 26 - i * 6;
        fillRect(s, x + 4, yy, w, 2, CL);
        fillRect(s, x + 4 + w - 2, yy - 3, 2, 3, CL);
      }
      break;
  }
}

static void drawSetupMenu(Strip &s, const MenuView &v) {
  const Menu &m = v.m;
  menuHeader(s, "FLIGHT SETUP", "STEP 3/3", PLANES[m.plane].name);
  auto row = [&](int y, int h, int item) {
    bool on = m.sitem == item;
    fillRect(s, 12, y, W - 24, h, on ? MN_CARD_ON : MN_CARD);
    outlineRect(s, 12, y, W - 24, h, on ? 2 : 1, on ? C_YELLOW : MN_EDGE);
    return on;
  };
  if (s.y0 < 64 && s.y0 + STRIP > 36) {  // time of day, with a little sky preview
    bool on = row(36, 28, SET_TIME);
    const TimePreset &tp = TIMES[m.timeSel];
    char b[24];
    snprintf(b, sizeof b, "%s %02d:%02d", tp.name, (int)tp.hour, (int)(tp.hour * 60) % 60);
    text(s, 20, 38, "TIME OF DAY", 1, MN_DIM);
    text(s, 20, 48, b, 2, on ? C_WHITE : MN_DIM);
    uint16_t lo, hi;
    float e;
    presetSky(tp.hour, lo, hi, e);
    int sx = W - 72, sy = 38, sw = 52, sh = 24;
    for (int yy = 0; yy < sh; yy++) hspan(s, sy + yy, sx, sx + sw, mix565(hi, lo, yy * 256 / sh));
    if (e > -0.05f) fillCircle(s, sx + 32, sy + sh - 4 - e * 18, 4, e < 0.25f ? RGB(255, 160, 70) : RGB(255, 245, 200));
    else fillCircle(s, sx + 36, sy + 8, 4, RGB(225, 230, 240));
    outlineRect(s, sx, sy, sw, sh, 1, MN_EDGE);
  }
  if (s.y0 < 94 && s.y0 + STRIP > 66) {  // weather
    bool on = row(66, 28, SET_WEATHER);
    text(s, 20, 68, "WEATHER", 1, MN_DIM);
    text(s, 20, 78, m.wxSel ? WX_NAME[m.wxSel - 1] : "RANDOM", 2, on ? C_WHITE : MN_DIM);
    weatherIcon(s, W - 64, 67, m.wxSel);
  }
  auto small = [&](int y, int item, const char *label, const char *val) {
    int h = m.chooseApproach ? 9 : 12;
    if (s.y0 >= y + h || s.y0 + STRIP <= y) return;
    bool on = row(y, h, item);
    text(s, 20, y + (m.chooseApproach ? 1 : 3), label, 1, MN_DIM);
    text(s, W - 20 - textW(val, 1), y + (m.chooseApproach ? 1 : 3), val, 1, on ? C_WHITE : MN_DIM);
  };
  small(96, SET_LOCATION, "LOCATION", LOCATIONS[m.location].name);
  small(m.chooseApproach ? 106 : 109, SET_SEASON, "SEASON", SEASON_NAME[m.season]);
  small(m.chooseApproach ? 116 : 122, SET_CLOCK, "CLOCK", m.clockStop ? "STOPPED" : "RUNS (DAY CYCLE)");
  {
    char b[32];
    snprintf(b, sizeof b, "%s  (%d PTS)", LIVERIES[m.livery].name, totalStars(m));
    small(m.chooseApproach ? 126 : 135, SET_LIVERY, "TAIL LIVERY", m.livery ? b : "CLASSIC");
  }
  small(m.chooseApproach ? 136 : 148, SET_CONTROLS, "CONTROLS", CTRL_NAME[m.ctrl]);
  small(m.chooseApproach ? 146 : 161, SET_JOBS, "FREEPLAY JOBS", m.jobs ? "ON (DELIVERIES)" : "OFF");
  small(m.chooseApproach ? 156 : 174, SET_UNITS, "UNITS", m.units ? "KNOTS / FEET" : "KM/H / METRES");
  if (m.chooseApproach) {
    char runway[32];
    int ap = m.chooseSpot ? m.spotAirport : m.approach / 2;
    if (m.chooseSpot)
      snprintf(runway, sizeof runway, "%c  %s", 'A' + ap, airportNameAt(m.location, ap));
    else if (ap == MAX_AIRPORTS)
      snprintf(runway, sizeof runway, "METRO WEST / RWY %d", m.approach & 1 ? 18 : 36);
    else snprintf(runway, sizeof runway, "%c %s / %d", 'A' + ap, airportNameAt(m.location, ap),
                  m.approach & 1 ? 18 : 36);
    small(176, SET_APPROACH, m.chooseSpot ? "AIRPORT" : "APPROACH", runway);
  }
  if (s.y0 < 206 && s.y0 + STRIP > 188) {
    bool on = row(188, 18, SET_START);
    if (on) fillRect(s, 14, 190, W - 28, 14, C_YELLOW);
    textC(s, W / 2, 190, "START FLIGHT", 2, on ? C_BLACK : MN_DIM);
  }
  if (s.y0 < 221 && s.y0 + STRIP > 209) {
    bool on = m.sitem == SET_BACK;
    fillRect(s, 110, 209, 100, 12, on ? MN_CARD_ON : MN_CARD);
    outlineRect(s, 110, 209, 100, 12, on ? 2 : 1, on ? C_YELLOW : MN_EDGE);
    textC(s, W / 2, 211, "< BACK", 1, on ? C_WHITE : MN_DIM);
  }
  menuFooter(s, m.hold, m.sitem < SET_START ? "CHANGE" : "SELECT");
}

// Pilot logbook: totals, best landing, stars and the liveries they unlock.
static void drawLogMenu(Strip &s, const MenuView &v) {
  const Menu &m = v.m;
  if (m.logPage == 1 || m.logPage == 4) {  // achievements
    int first = m.logPage == 1 ? 0 : 16;
    int got = 0;
    for (int i = 0; i < ACH_COUNT; i++) got += (m.ach >> i) & 1;
    char hdr[24];
    snprintf(hdr, sizeof hdr, "%d / %d", got, ACH_COUNT);
    menuHeader(s, "ACHIEVEMENTS", hdr, nullptr);
    for (int i = first; i < ACH_COUNT && i < first + 16; i++) {
      int x = 14 + (i & 1) * 152, y = 40 + ((i - first) >> 1) * 22;
      if (s.y0 >= y + 12 || s.y0 + STRIP <= y) continue;
      bool on = (m.ach >> i) & 1;
      fillRect(s, x, y, 144, 18, on ? MN_CARD_ON : MN_CARD);
      if (on) star(s, x + 10, y + 9, 6, C_YELLOW);
      else outlineRect(s, x + 5, y + 4, 10, 10, 1, MN_EDGE);
      text(s, x + 22, y + 6, ACH_NAME[i], 1, on ? C_WHITE : MN_DIM);
    }
    if (s.y0 + STRIP > 222) textC(s, W / 2, 228, m.logPage == 1 ? "TAP: MORE   HOLD: BACK" : "TAP: LIVERIES   HOLD: BACK", 1, MN_DIM);
    return;
  }
  if (m.logPage == 5) {
    int unlockedCount = 0;
    for (int i = 0; i < LIVERY_COUNT; ++i)
      if (liveryUnlocked(m, i)) ++unlockedCount;
    char summary[32];
    snprintf(summary, sizeof summary, "%d/%d OWNED", unlockedCount, LIVERY_COUNT);
    menuHeader(s, "TAIL LIVERIES", summary, nullptr);
    for (int i = 0; i < LIVERY_COUNT; i++) {
      int x = 14 + (i % 3) * 100, y = 35 + (i / 3) * 37;
      bool unlocked = liveryUnlocked(m, i);
      fillRect(s, x, y, 94, 37, unlocked ? MN_CARD_ON : MN_CARD);
      fillTri(s, x + 5, y + 24, x + 28, y + 24, x + 22, y + 6,
              unlocked ? (i ? LIVERIES[i].tail : PLANES[m.plane].tail) : MN_DIM);
      text(s, x + 32, y + 6, LIVERIES[i].name, 1, unlocked ? C_WHITE : MN_DIM);
      char label[16];
      if (unlocked) snprintf(label, sizeof label, "OWNED");
      else if (i == TOUR_LIVERY) snprintf(label, sizeof label, "WIN TOUR");
      else if (i == BUSH_LIVERY) snprintf(label, sizeof label, "WIN BUSH");
      else snprintf(label, sizeof label, "%u PTS", (unsigned)LIVERIES[i].stars);
      text(s, x + 32, y + 18, unlocked ? label : "LOCKED", 1, unlocked ? C_YELLOW : MN_DIM);
      if (!unlocked) text(s, x + 32, y + 27, label, 1, MN_DIM);
    }
    textC(s, W / 2, 228, "TAP: GALLERY   HOLD: BACK", 1, MN_DIM);
    return;
  }
  const Logbook &L = m.log;
  menuHeader(s, "PILOT LOGBOOK", "", nullptr);
  char b[40];
  auto line2 = [&](int y, const char *k, const char *val) {
    if (s.y0 >= y + 10 || s.y0 + STRIP <= y) return;
    text(s, 20, y, k, 1, MN_DIM);
    text(s, W - 20 - textW(val, 2), y - 3, val, 2, C_WHITE);
  };
  snprintf(b, sizeof b, "%lu", (unsigned long)L.flights); line2(39, "FLIGHTS", b);
  snprintf(b, sizeof b, "%lu", (unsigned long)L.landings); line2(55, "LANDINGS", b);
  snprintf(b, sizeof b, "%lu", (unsigned long)L.crashes); line2(71, "CRASHES", b);
  snprintf(b, sizeof b, "%lu:%02lu", (unsigned long)(L.airSec / 3600), (unsigned long)(L.airSec / 60 % 60)); line2(87, "HOURS FLOWN", b);
  snprintf(b, sizeof b, "%d", L.bestLanding); line2(103, "BEST LANDING", b);
  snprintf(b, sizeof b, "%d", m.deliveries); line2(119, "DELIVERIES", b);
  snprintf(b, sizeof b, "%d", totalStars(m)); line2(135, "LIVERY POINTS", b);
  snprintf(b, sizeof b, "%lu", (unsigned long)m.dailyWins); line2(151, "DAILY WINS", b);
  text(s, 20, 171, m.dailyClaimed ? "DAILY REWARD COLLECTED" : "DAILY LANDING  +1 LIVERY POINT", 1, C_YELLOW);
  text(s, 20, 187, m.dailyGoal, 1, MN_DIM);
  if (s.y0 + STRIP > 222) textC(s, W / 2, 228, "TAP: ACHIEVEMENTS   HOLD: BACK", 1, MN_DIM);
}

static void drawMenu(Strip &s, const MenuView &v) {
  menuBackground(s);
  if (v.m.screen == MENU_PLANE) drawPlaneMenu(s, v);
  else if (v.m.screen == MENU_MODE) drawModeMenu(s, v);
  else if (v.m.screen == MENU_MISSION) drawMissionMenu(s, v);
  else if (v.m.screen == MENU_LOG) drawLogMenu(s, v);
  else drawSetupMenu(s, v);
}
