/*
 * NanoAA - antenna analyzer application for the NanoVNA-H4
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors
 *
 * Screens, input handling and sweep scheduling for the analyzer UI.
 * Live screens (SWR / R-X / Smith graphs, meter, multi-band scan, cable
 * TDR) are redrawn from aa_draw(); menus, keypad, settings, calibration
 * and L-match are modal and run their own small event loops.
 *
 * This is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 3, or (at your option)
 * any later version.
 */
#include <string.h>
#include "aa.h"
#include "aa_port.h"
#include "aa_gfx.h"
#include "aa_core.h"
#include "aa_fmt.h"
#include "aa_bands.h"
#include "aa_math.h"

#ifndef AA_HOST
#pragma GCC optimize ("Os")
#endif

uint8_t aa_active = 1;

//==============================================================================
// Layout (480 x 320)
//==============================================================================
#define SB_H      22                    // status bar
#define BAR_Y     274                   // bottom button bar
#define BAR_H     (LCD_HEIGHT - BAR_Y)
#define BTN_W     80
#define BTN_N     6
#define MAIN_Y    SB_H
#define MAIN_H    (BAR_Y - SB_H)
#define GR_W      332                   // graph region (left)
#define PAN_X     (GR_W + 4)            // info panel (right)
#define PAN_W     (LCD_WIDTH - PAN_X - 2)
#define PL_X      34                    // plot area
#define PL_Y      (MAIN_Y + 8)
#define PL_W      292
#define PL_H      (BAR_Y - 24 - PL_Y)
#define PL_X1     (PL_X + PL_W - 1)
#define PL_Y1     (PL_Y + PL_H - 1)
#define SM_R      ((PL_H) / 2 - 2)      // Smith chart radius
#define SM_CX     (PL_X + PL_W / 2 - 4)
#define SM_CY     (PL_Y + PL_H / 2)

#define AA_F_MIN  10000U
#define AA_F_MAX  1500000000U

enum { SCR_SWR = 0, SCR_RX, SCR_SMITH, SCR_METER, SCR_MULTI, SCR_TDR, SCR_COUNT };
#define IS_GRAPH(s) ((s) <= SCR_SMITH)

#define D_STATUS  0x01
#define D_BAR     0x02
#define D_MAIN    0x04
#define D_PANEL   0x08
#define D_CLEAR   0x10
#define D_CURSOR  0x20
#define D_ALL     (D_STATUS | D_BAR | D_MAIN | D_PANEL | D_CLEAR)

//==============================================================================
// State
//==============================================================================
static struct {
  uint8_t  screen, last_graph;
  uint8_t  wide;              // band view with margins
  uint8_t  swr_scale;         // 0: 1-2, 1: 1-3, 2: 1-5, 3: 1-10, 4: full (gamma)
  uint8_t  follow;            // cursor follows minimum SWR
  uint8_t  dirty;
  uint8_t  meter_step;
  uint8_t  tdr_range;
  uint8_t  pending;           // deferred action after a modal closed
  bool     data_ok;
  int16_t  cursor, old_cursor;
  uint32_t g_start, g_stop;   // graph view range
  uint32_t meter_f;
  uint32_t target;            // trim target (0 = centre of band)
  int      vbat;
  uint32_t vbat_t;
  float    cursor_f;          // cursor frequency to restore after a range change (0 = none)
} st;

#define PEND_SAVE  1

static aa_analysis_t an;
static int16_t  ya[SWEEP_POINTS_MAX], yb[SWEEP_POINTS_MAX];
static uint16_t npts;
static uint32_t d_start, d_stop;
static float    rx_lo, rx_hi, rx_step;      // R/X axis

static struct {
  bool     on;
  uint32_t f0, f1;
  uint16_t n;
  uint16_t g[SWEEP_POINTS_MAX];             // |gamma| * 65535
} ref;

static float meter_g[2];
static bool  meter_ok;

#define MB_MAX 20
static struct {
  uint8_t count, cur, sel, all, done;
  uint8_t idx[MB_MAX];
  uint8_t have[MB_MAX];
  float   swr[MB_MAX], f[MB_MAX];
} mb;

static aa_tdr_plan_t  tdr;
static aa_tdr_peaks_t tpk;
static bool           tdr_ok;
static float          tdr_scale;
#define TDR_H   (&measured[1][0][0])        // impulse stored in the (unused) S21 buffer, stride 2

static const uint16_t points_tab[4] = {101, 51, 201, 401};
static const uint32_t step_tab[6]   = {1000, 5000, 10000, 25000, 100000, 1000000};
static const uint16_t range_m_tab[8]  = {5, 10, 20, 30, 50, 100, 200, 500};
static const uint16_t range_ft_tab[8] = {15, 30, 60, 100, 150, 300, 600, 1500};
static const struct { char name[8]; uint8_t vf; } cables[] = {
  {"RG-58",  66}, {"RG-58 F", 78}, {"RG-8X",  78}, {"RG-213", 66}, {"LMR-240", 84},
  {"LMR-400",85}, {"RG-6",    85}, {"H-155",  79}, {"9913",   84}, {"LADDER", 91},
};
#define CABLE_N (int)(sizeof(cables) / sizeof(cables[0]))

//==============================================================================
// Settings helpers
//==============================================================================
static uint8_t region(void) {
  uint8_t r = (config._reserved[0] & AA_CFG_REGION_MASK) >> AA_CFG_REGION_SHIFT;
  return r > 2 ? 0 : r;
}
static bool  feet(void)   { return config._reserved[0] & AA_CFG_FEET; }
static float zref(void)   { return (config._reserved[0] & AA_CFG_ZREF75) ? 75.0f : 50.0f; }
static float bw_thr(void) { return (config._reserved[0] & AA_CFG_SWR_THR15) ? 1.5f : 2.0f; }
static const char *thr_label(void) { return (config._reserved[0] & AA_CFG_SWR_THR15) ? "1.5:1" : "2:1"; }
static uint16_t graph_points(void) { return points_tab[config._reserved[1] & 3]; }
static float vf(void) {
  uint8_t v = current_props._velocity_factor;
  if (v < 10 || v > 100) v = 66;
  return v / 100.0f;
}
static float tdr_range_m(void) {
  return feet() ? range_ft_tab[st.tdr_range & 7] / 3.2808399f : (float)range_m_tab[st.tdr_range & 7];
}

//==============================================================================
// Persistence of view state in RTC backup registers
//==============================================================================
#define BK_MAGIC 0xA7u
static void save_state(void) {
  uint32_t v = (BK_MAGIC << 24) | (st.last_graph & 7) | ((st.wide & 1) << 3) |
               ((st.swr_scale & 7) << 4) | ((st.tdr_range & 7) << 7) |
               ((st.meter_step & 7) << 10) | ((st.screen & 7) << 13);
  aa_port_bk_write(0, v);
  aa_port_bk_write(1, st.g_start);
  aa_port_bk_write(2, st.g_stop);
  aa_port_bk_write(3, st.meter_f);
  aa_port_bk_write(4, st.target);
}

static bool load_state(void) {
  uint32_t v = aa_port_bk_read(0);
  if ((v >> 24) != BK_MAGIC) return false;
  st.last_graph = v & 7;
  if (st.last_graph > SCR_SMITH) st.last_graph = SCR_SWR;
  st.wide       = (v >> 3) & 1;
  st.swr_scale  = (v >> 4) & 7;
  if (st.swr_scale > 4) st.swr_scale = 2;
  st.tdr_range  = (v >> 7) & 7;
  st.meter_step = (v >> 10) & 7;
  if (st.meter_step > 5) st.meter_step = 2;
  st.g_start = aa_port_bk_read(1);
  st.g_stop  = aa_port_bk_read(2);
  st.meter_f = aa_port_bk_read(3);
  st.target  = aa_port_bk_read(4);
  if (st.g_start < AA_F_MIN || st.g_stop > AA_F_MAX || st.g_stop <= st.g_start) return false;
  if (st.meter_f < AA_F_MIN || st.meter_f > AA_F_MAX) st.meter_f = 14200000;
  return true;
}

//==============================================================================
// Sweep control
//==============================================================================
static void invalidate(void) {
  st.data_ok = false;
  st.dirty |= D_MAIN | D_PANEL | D_STATUS | D_BAR;
}

static void set_range(uint32_t start, uint32_t stop, uint16_t points) {
  aa_port_set_sweep(start, stop, points);
  invalidate();
}

static void graph_set_range(uint32_t start, uint32_t stop) {
  if (start < AA_F_MIN) start = AA_F_MIN;
  if (stop > AA_F_MAX) stop = AA_F_MAX;
  if (stop < start + 200) stop = start + 200;
  st.g_start = start;
  st.g_stop  = stop;
  set_range(start, stop, graph_points());
  save_state();
}

static int band_idx(void) {
  return aa_band_match(region(), frequency0, frequency1);
}

static void select_band(int idx) {
  const aa_band_t *b = aa_band_get(region(), idx);
  if (!b) return;
  uint32_t s, e;
  aa_band_range(b, st.wide, &s, &e);
  st.target = 0;
  st.follow = 1;
  graph_set_range(s, e);
}

static float target_freq(void) {
  if (st.target) return (float)st.target;
  int b = band_idx();
  if (b < 0) return 0.0f;
  const aa_band_t *bp = aa_band_get(region(), b);
  return 0.5f * ((float)bp->f0 + (float)bp->f1);
}

//==============================================================================
// Coordinate helpers
//==============================================================================
static int idx_to_x(int i) {
  if (npts < 2) return PL_X;
  return PL_X + (i * (PL_W - 1) + (npts - 1) / 2) / (npts - 1);
}

static int x_to_idx(int x) {
  if (npts < 2) return 0;
  int i = ((x - PL_X) * (npts - 1) + (PL_W - 1) / 2) / (PL_W - 1);
  if (i < 0) i = 0;
  if (i >= npts) i = npts - 1;
  return i;
}

static int f_to_x(float f) {
  float span = (float)(frequency1 - frequency0);
  if (span <= 0.0f) return PL_X;
  return PL_X + (int)((f - (float)frequency0) * (PL_W - 1) / span + 0.5f);
}

static float cursor_freq(void) {
  return (float)aa_point_freq(d_start, d_stop, npts, st.cursor);
}

static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// "a - b unit" with both ends in the unit of b
static char *fmt_range(char *p, float a, float b, int dec, bool unit) {
  float u = b >= 1.0e9f ? 1.0e9f : (b >= 1.0e6f ? 1.0e6f : 1.0e3f);
  p = aa_fmt_fixed(p, a / u, dec);
  p = aa_cat(p, " - ");
  p = aa_fmt_fixed(p, b / u, dec);
  if (unit) p = aa_cat(p, u >= 1.0e9f ? " GHz" : (u >= 1.0e6f ? " MHz" : " kHz"));
  return p;
}

// SWR -> y for current scale
static const float swr_max_tab[4] = {2.0f, 3.0f, 5.0f, 10.0f};
static int swr_to_y(float swr) {
  float t;
  if (st.swr_scale >= 4) t = aa_mag_from_swr(swr);
  else t = (swr - 1.0f) / (swr_max_tab[st.swr_scale] - 1.0f);
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  return PL_Y1 - (int)(t * (PL_H - 1) + 0.5f);
}

static int rx_to_y(float v) {
  float t = (v - rx_lo) / (rx_hi - rx_lo);
  if (t < -0.02f) t = -0.02f;
  if (t > 1.02f) t = 1.02f;
  return PL_Y1 - (int)(t * (PL_H - 1) + 0.5f);
}

static float nice125(float raw) {
  float p = 1.0f;
  while (p * 10.0f <= raw) p *= 10.0f;
  while (p > raw) p *= 0.1f;
  if (raw >= 5.0f * p) return 5.0f * p;
  if (raw >= 2.0f * p) return 2.0f * p;
  return p;
}

static void compute_coords(void) {
  if (!st.data_ok) return;
  const float zr = zref();
  switch (st.screen) {
    case SCR_SWR:
      for (int i = 0; i < npts; i++) ya[i] = swr_to_y(aa_swr(measured[0][i], zr));
      break;
    case SCR_RX: {
      float lo = 0.0f, hi = 10.0f;
      for (int i = 0; i < npts; i++) {
        float r, x;
        aa_gamma_to_z(measured[0][i], &r, &x);
        if (r > 5000.0f) r = 5000.0f;
        if (x > 5000.0f) x = 5000.0f;
        if (x < -5000.0f) x = -5000.0f;
        if (r > hi) hi = r;
        if (x > hi) hi = x;
        if (x < lo) lo = x;
      }
      rx_step = nice125((hi - lo) / 5.0f);
      if (rx_step < 5.0f) rx_step = 5.0f;
      rx_lo = rx_step * (float)((int)(lo / rx_step) - (lo < 0.0f ? 1 : 0));
      if (rx_lo > lo) rx_lo -= rx_step;
      rx_hi = rx_step * (float)((int)(hi / rx_step) + 1);
      for (int i = 0; i < npts; i++) {
        float r, x;
        aa_gamma_to_z(measured[0][i], &r, &x);
        ya[i] = rx_to_y(r);
        yb[i] = rx_to_y(x);
      }
      break;
    }
    case SCR_SMITH:
      for (int i = 0; i < npts; i++) {
        ya[i] = SM_CX + (int)(measured[0][i][0] * SM_R + (measured[0][i][0] >= 0 ? 0.5f : -0.5f));
        yb[i] = SM_CY - (int)(measured[0][i][1] * SM_R + (measured[0][i][1] >= 0 ? 0.5f : -0.5f));
      }
      break;
    default:
      break;
  }
}

static void cursor_set(int idx) {
  if (!st.data_ok || npts == 0) return;
  idx = clampi(idx, 0, npts - 1);
  if (idx == st.cursor) return;
  st.old_cursor = st.cursor;
  st.cursor = idx;
  st.dirty |= D_CURSOR;
}

//==============================================================================
// Status bar and bottom bar
//==============================================================================
static uint8_t cal_state(void) {
  if (!(cal_status & CALSTAT_APPLY)) return 0;
  if (frequency0 < cal_frequency0 || frequency1 > cal_frequency1) return 2;
  return 1;
}

static void draw_battery(void) {
  int x = LCD_WIDTH - 74, y = 4;
  int mv = st.vbat;
  pixel_t bg = aa_col.panel;
  int pct = (mv - 3300) * 100 / (4150 - 3300);
  pct = clampi(pct, 0, 100);
  pixel_t c = pct < 15 ? aa_col.bad : (pct < 35 ? aa_col.warn : aa_col.good);
  gfx_frame(x, y + 1, 24, 13, aa_col.dim);
  gfx_fill(x + 24, y + 5, 2, 5, aa_col.dim);
  int fw = pct * 20 / 100;
  gfx_fill(x + 2, y + 3, fw, 9, c);
  gfx_fill(x + 2 + fw, y + 3, 20 - fw, 9, bg);
  char b[12], *p = aa_fmt_fixed(b, mv / 1000.0f, 2);
  aa_cat(p, "V");
  gfx_text_box(x + 30, 0, 44, SB_H, mv > 0 ? b : "", FNT_S, aa_col.text, bg, AL_LEFT);
}

static const char *view_name[] = {"SWR", "R/X", "SMITH", "METER", "BANDS", "CABLE"};

static void draw_status(void) {
  pixel_t bg = aa_col.panel;
  char b[40], *p;
  const char *label;
  int bi = band_idx();
  if (st.screen == SCR_MULTI) label = "MULTI";
  else if (st.screen == SCR_TDR) label = "TDR";
  else if (st.screen == SCR_METER) label = "METER";
  else label = bi >= 0 ? aa_band_get(region(), bi)->name : (frequency0 <= 2000000 && frequency1 >= 29000000 ? "HF" : "CUSTOM");
  gfx_text_box(0, 0, 4, SB_H, "", FNT_S, aa_col.text, bg, AL_LEFT);
  gfx_text_box(4, 0, 62, SB_H, label, FNT_M, aa_col.accent, bg, AL_LEFT);
  // range / mode text
  b[0] = 0;
  if (st.screen == SCR_METER) {
    p = aa_cat(b, "CW ");
    aa_fmt_freq(p, (float)frequency0, 6, true);
  } else if (st.screen == SCR_MULTI) {
    aa_cat(b, mb.all ? "all bands" : "160m - 70cm");
  } else if (st.screen == SCR_TDR) {
    p = aa_cat(b, "VF ");
    p = aa_fmt_fixed(p, vf(), 2);
    p = aa_cat(p, "  res ");
    aa_fmt_len(p, tdr.resolution, feet(), 2);
  } else {
    float span = (float)(frequency1 - frequency0);
    int dec = aa_freq_auto_dec(span * 10.0f, (float)frequency1);
    fmt_range(b, (float)frequency0, (float)frequency1, dec, true);
  }
  gfx_text_box(66, 0, 176, SB_H, b, FNT_S, aa_col.dim, bg, AL_LEFT);
  // points / IF bandwidth
  p = aa_fmt_u(b, sweep_points);
  p = aa_cat(p, "p ");
  uint32_t bw = aa_port_ifbw_hz(aa_port_ifbw());
  if (bw >= 1000) { p = aa_fmt_u(p, bw / 1000); p = aa_cat(p, "k"); }
  else p = aa_fmt_u(p, bw);
  gfx_text_box(242, 0, 56, SB_H, b, FNT_S, aa_col.dim, bg, AL_RIGHT);
  // HOLD badge
  bool hold = !aa_port_sweep_running();
  gfx_text_box(298, 0, 42, SB_H, hold ? "HOLD" : "", FNT_S, aa_col.warn, bg, AL_CENTER);
  // CAL badge
  static const char *cal_txt[3] = {"NO CAL", "CAL", "CAL!"};
  uint8_t cs = cal_state();
  pixel_t cc = cs == 1 ? aa_col.good : (cs == 2 ? aa_col.warn : aa_col.bad);
  gfx_text_box(340, 0, 64, SB_H, cal_txt[cs], FNT_S, cc, bg, AL_CENTER);
  draw_battery();
  gfx_fill(0, SB_H - 1, LCD_WIDTH, 1, aa_col.line);
}

typedef struct { const char *label; const char *sub; uint8_t state; } aa_item_t;

// Item pools are static to keep the sweep thread stack small. Modal screens
// fill g_it/g_sub right before calling modal_grid() and never use them after
// opening another modal, so one shared pool is enough.
#define POOL_N 24
static aa_item_t g_it[POOL_N];
static char      g_sub[POOL_N][24];
static aa_item_t bar_it[BTN_N];
static char      bar_sub[BTN_N][16];

static void bar_labels(void) {
  aa_item_t *it = bar_it;
  char (*sub)[16] = bar_sub;
  memset(it, 0, sizeof(aa_item_t) * BTN_N);
  for (int i = 0; i < BTN_N; i++) { sub[i][0] = 0; it[i].sub = sub[i]; }
  bool hold = !aa_port_sweep_running();
  switch (st.screen) {
    case SCR_SWR: case SCR_RX: case SCR_SMITH: {
      int bi = band_idx();
      it[0].label = "BAND"; aa_cat(sub[0], bi >= 0 ? aa_band_get(region(), bi)->name : (frequency0 <= 2000000 && frequency1 >= 29000000 ? "HF" : "custom"));
      it[1].label = "VIEW"; aa_cat(sub[1], view_name[st.screen]);
      it[2].label = "ZOOM-";
      it[3].label = "ZOOM+";
      { float span = (float)(frequency1 - frequency0);
        float s2 = span * 2.0f, s3 = span * 0.5f;
        aa_fmt_freq(sub[2], s2, (s2 >= 1.0e6f && s2 < 1.0e7f) || (s2 < 1.0e4f) ? 2 : (s2 < 1.0e5f || (s2 >= 1.0e7f && s2 < 1.0e8f) ? 1 : 0), true);
        aa_fmt_freq(sub[3], s3, (s3 >= 1.0e6f && s3 < 1.0e7f) || (s3 < 1.0e4f) ? 2 : (s3 < 1.0e5f || (s3 >= 1.0e7f && s3 < 1.0e8f) ? 1 : 0), true); }
      it[4].label = "HOLD"; it[4].state = hold ? BTN_ON : 0;
      it[5].label = "MENU";
      break;
    }
    case SCR_METER: {
      it[0].label = "FREQ"; aa_cat(sub[0], "keypad");
      uint32_t s = step_tab[st.meter_step];
      it[1].label = "F -"; it[2].label = "F +";
      aa_fmt_freq(sub[1], (float)s, 0, true);
      aa_cat(sub[2], sub[1]);
      it[3].label = "STEP"; aa_cat(sub[3], sub[1]);
      it[4].label = "HOLD"; it[4].state = hold ? BTN_ON : 0;
      it[5].label = "BACK";
      break;
    }
    case SCR_MULTI:
      it[0].label = "RESCAN";
      it[1].label = "BANDS"; aa_cat(sub[1], mb.all ? "all" : "160m-70cm");
      it[2].label = "OPEN"; if (mb.count) aa_cat(sub[2], aa_band_get(region(), mb.idx[mb.sel])->name);
      it[3].label = "";
      it[4].label = "HOLD"; it[4].state = hold ? BTN_ON : 0;
      it[5].label = "BACK";
      break;
    case SCR_TDR: {
      it[0].label = "CABLE";
      int ci = -1;
      for (int i = 0; i < CABLE_N; i++) if (cables[i].vf == current_props._velocity_factor) { ci = i; break; }
      aa_cat(sub[0], ci >= 0 ? cables[ci].name : "custom");
      it[1].label = "VF"; aa_fmt_fixed(sub[1], vf(), 2);
      it[2].label = "RANGE";
      { char *p = aa_fmt_u(sub[2], feet() ? range_ft_tab[st.tdr_range & 7] : range_m_tab[st.tdr_range & 7]);
        aa_cat(p, feet() ? " ft" : " m"); }
      it[3].label = "";
      it[4].label = "HOLD"; it[4].state = hold ? BTN_ON : 0;
      it[5].label = "BACK";
      break;
    }
  }
}

static void draw_bar_btn(int i, uint8_t extra) {
  bar_labels();
  aa_item_t *it = bar_it;
  if (!it[i].label || !*it[i].label) {
    gfx_fill(i * BTN_W, BAR_Y, BTN_W, BAR_H, aa_col.bg);
    return;
  }
  gfx_button(i * BTN_W + 2, BAR_Y + 3, BTN_W - 4, BAR_H - 5, it[i].label, it[i].sub, it[i].state | extra);
}

static void draw_bar(void) {
  gfx_fill(0, BAR_Y, LCD_WIDTH, 3, aa_col.bg);
  for (int i = 0; i < BTN_N; i++) {
    gfx_fill(i * BTN_W, BAR_Y + 3, 2, BAR_H - 3, aa_col.bg);
    gfx_fill(i * BTN_W + BTN_W - 2, BAR_Y + 3, 2, BAR_H - 3, aa_col.bg);
    gfx_fill(i * BTN_W + 2, LCD_HEIGHT - 2, BTN_W - 4, 2, aa_col.bg);
    draw_bar_btn(i, 0);
  }
}

//==============================================================================
// Graph rendering (tile callbacks)
//==============================================================================
static void tile_band_shading(void) {
  uint8_t r = region();
  int n = aa_band_count(r);
  for (int i = 0; i < n; i++) {
    const aa_band_t *b = aa_band_get(r, i);
    if (b->f1 < frequency0 || b->f0 > frequency1) continue;
    int x0 = f_to_x((float)b->f0), x1 = f_to_x((float)b->f1);
    x0 = clampi(x0, PL_X, PL_X1);
    x1 = clampi(x1, PL_X, PL_X1);
    t_fill(x0, PL_Y, x1 - x0 + 1, PL_H, aa_col.band);
  }
}

static void tile_freq_axis(void) {
  float span = (float)(frequency1 - frequency0);
  if (span <= 0.0f) return;
  float step = nice125(span / 5.0f);
  float unit = (frequency1 >= 1.0e9f) ? 1.0e9f : ((frequency1 >= 1.0e6f) ? 1.0e6f : 1.0e3f);
  int dec;
  char b[16];
  for (int k = 0; ; k++) {
    dec = 0;
    for (float s = step / unit; s < 0.999f && dec < 4; s *= 10.0f) dec++;
    // widen the grid step until the widest label fits between grid lines
    aa_fmt_fixed(b, (float)frequency1 / unit, dec);
    if (k >= 3 || step * (float)PL_W >= (float)(gfx_text_width(FNT_S, b) + 6) * span) break;
    step = nice125(step * 2.6f);
  }
  float f = step * (float)(int)((float)frequency0 / step);
  if (f < (float)frequency0) f += step;
  int last_r = -100;
  for (; f <= (float)frequency1 + 0.5f; f += step) {
    int x = f_to_x(f);
    t_vline(x, PL_Y, PL_Y1, aa_col.grid, 0);
    aa_fmt_fixed(b, f / unit, dec);
    int w = gfx_text_width(FNT_S, b);
    int lx = clampi(x - w / 2, PL_X - 6, PL_X1 + 4 - w);
    if (lx < last_r + 3) continue;      // never let labels run together at the edges
    t_text(lx, PL_Y1 + 4, b, FNT_S, aa_col.axis);
    last_r = lx + w;
  }
  const char *u = unit >= 1.0e9f ? "GHz" : (unit >= 1.0e6f ? "MHz" : "kHz");
  t_text(GR_W - gfx_text_width(FNT_S, u) - 2, PL_Y1 + 4 + FNT_S->height, u, FNT_S, aa_col.dim);
}

static void tile_frame(void) {
  t_hline(PL_X, PL_X1, PL_Y1, aa_col.grid2, 0);
  t_vline(PL_X, PL_Y, PL_Y1, aa_col.grid2, 0);
}

static void tile_message(const char *msg) {
  int w = gfx_text_width(FNT_M, msg);
  int x = PL_X + (PL_W - w) / 2, y = PL_Y + PL_H / 2 - 8;
  t_fill(x - 8, y - 4, w + 16, FNT_M->height + 8, aa_col.panel2);
  t_text(x, y, msg, FNT_M, aa_col.dim);
}

static const char *waiting_text(void) {
  return aa_port_sweep_running() ? "Sweeping..." : "On hold - tap HOLD";
}

static void tile_trace(const int16_t *yv, pixel_t c, bool thick) {
  int i0 = ((t_x - PL_X) * (npts - 1)) / (PL_W - 1) - 1;
  int i1 = ((t_x + t_w - PL_X) * (npts - 1) + PL_W - 2) / (PL_W - 1) + 1;
  i0 = clampi(i0, 0, npts - 1);
  i1 = clampi(i1, 0, npts - 1);
  for (int i = i0; i < i1; i++) {
    if (thick) t_line_thick(idx_to_x(i), yv[i], idx_to_x(i + 1), yv[i + 1], c);
    else       t_line(idx_to_x(i), yv[i], idx_to_x(i + 1), yv[i + 1], c);
  }
}

static void tile_ref_trace(void) {
  if (!ref.on || ref.n < 2) return;
  if (ref.f1 < frequency0 || ref.f0 > frequency1) return;
  int px = 0, py = 0;
  for (int j = 0; j < ref.n; j++) {
    float f = (float)aa_point_freq(ref.f0, ref.f1, ref.n, j);
    int x = f_to_x(f);
    float m = ref.g[j] / 65535.0f;
    int y = swr_to_y(aa_swr_from_mag(m));
    if (j && !((px < t_x && x < t_x) || (px >= t_x + t_w && x >= t_x + t_w)))
      t_line(px, py, x, y, aa_col.ref);
    px = x; py = y;
  }
}

static void tile_cursor_x(int x) {
  t_vline(x, PL_Y, PL_Y1, aa_col.cursor, 3);
}

static void tile_swr(void) {
  tile_band_shading();
  // horizontal grid with labels
  static const float g2[]  = {1.2f, 1.4f, 1.6f, 1.8f, 2.0f};
  static const float g3[]  = {1.5f, 2.0f, 2.5f, 3.0f};
  static const float g5[]  = {1.5f, 2.0f, 3.0f, 4.0f, 5.0f};
  static const float g10[] = {2.0f, 3.0f, 4.0f, 6.0f, 8.0f, 10.0f};
  static const float gG[]  = {1.5f, 2.0f, 3.0f, 5.0f, 10.0f};
  const float *gv; int gn;
  switch (st.swr_scale) {
    case 0: gv = g2; gn = 5; break;
    case 1: gv = g3; gn = 4; break;
    case 2: gv = g5; gn = 5; break;
    case 3: gv = g10; gn = 6; break;
    default: gv = gG; gn = 5; break;
  }
  char b[8];
  t_text(PL_X - 4 - gfx_text_width(FNT_S, "1.0"), PL_Y1 - 6, "1.0", FNT_S, aa_col.axis);
  for (int i = 0; i < gn; i++) {
    int y = swr_to_y(gv[i]);
    t_hline(PL_X, PL_X1, y, aa_col.grid, 0);
    aa_fmt_fixed(b, gv[i], gv[i] < 9.95f && (gv[i] - (int)gv[i]) > 0.01f ? 1 : 0);
    t_text(PL_X - 4 - gfx_text_width(FNT_S, b), y - 6, b, FNT_S, aa_col.axis);
  }
  if (st.swr_scale >= 4) t_text(PL_X - 4 - gfx_text_width(FNT_S, AA_S_INF), PL_Y - 6, AA_S_INF, FNT_S, aa_col.axis);
  tile_freq_axis();
  tile_frame();
  // threshold line
  float thr = bw_thr();
  int ty = swr_to_y(thr);
  t_hline(PL_X + 1, PL_X1, ty, aa_col.thr, 4);
  const char *tl = thr_label();
  t_text(PL_X1 - gfx_text_width(FNT_S, tl) - 2, ty - FNT_S->height - 1, tl, FNT_S, aa_col.thr);
  tile_ref_trace();
  if (!st.data_ok) { tile_message(waiting_text()); return; }
  // bandwidth bracket
  if (an.bw_hi > an.bw_lo) {
    int x0 = clampi(f_to_x(an.bw_lo), PL_X, PL_X1), x1 = clampi(f_to_x(an.bw_hi), PL_X, PL_X1);
    t_hline(x0, x1, ty, aa_col.thr, 0);
    t_hline(x0, x1, ty + 1, aa_col.thr, 0);
    t_vline(x0, ty - 4, ty + 4, aa_col.thr, 0);
    t_vline(x1, ty - 4, ty + 4, aa_col.thr, 0);
  }
  tile_trace(ya, aa_col.swr, true);
  // minimum marker
  if (an.min_idx >= 0) {
    int mx = f_to_x(an.min_freq);
    int my = swr_to_y(an.min_swr);
    t_triangle(mx, my + 9, 5, true, aa_col.marker);
  }
  // resonance ticks (X = 0) along the top
  for (int i = 0; i < an.res_count; i++) {
    int rx = f_to_x(an.res[i].f);
    t_triangle(rx, PL_Y + 4, 4, false, an.res[i].type > 0 ? aa_col.r : aa_col.dim);
  }
  int cx = idx_to_x(st.cursor);
  tile_cursor_x(cx);
  t_disc(cx, ya[st.cursor], 3, aa_col.cursor);
}

static void tile_rx(void) {
  tile_band_shading();
  char b[10];
  if (st.data_ok) {
    for (float v = rx_lo; v <= rx_hi + 0.01f; v += rx_step) {
      int y = rx_to_y(v);
      t_hline(PL_X, PL_X1, y, (v > -0.01f && v < 0.01f) ? aa_col.grid2 : aa_col.grid, 0);
      if (v >= 1000.0f || v <= -1000.0f) { char *p = aa_fmt_fixed(b, v / 1000.0f, (int)(v) % 1000 ? 1 : 0); aa_cat(p, "k"); }
      else aa_fmt_fixed(b, v, 0);
      t_text(PL_X - 4 - gfx_text_width(FNT_S, b), y - 6, b, FNT_S, aa_col.axis);
    }
  }
  tile_freq_axis();
  tile_frame();
  if (!st.data_ok) { tile_message(waiting_text()); return; }
  // zero line emphasized
  int y0 = rx_to_y(0.0f);
  t_hline(PL_X, PL_X1, y0, aa_col.grid2, 0);
  tile_trace(yb, aa_col.x, true);
  tile_trace(ya, aa_col.r, true);
  for (int i = 0; i < an.res_count; i++) {
    int rx = f_to_x(an.res[i].f);
    t_ring(rx, y0, 4, an.res[i].type > 0 ? aa_col.r : aa_col.dim);
  }
  int cx = idx_to_x(st.cursor);
  tile_cursor_x(cx);
  t_disc(cx, ya[st.cursor], 3, aa_col.r);
  t_disc(cx, yb[st.cursor], 3, aa_col.x);
  // legend
  t_fill(PL_X + 6, PL_Y + 6, 10, 3, aa_col.r);
  t_text(PL_X + 19, PL_Y + 1, "R", FNT_S, aa_col.r);
  t_fill(PL_X + 34, PL_Y + 6, 10, 3, aa_col.x);
  t_text(PL_X + 47, PL_Y + 1, "X", FNT_S, aa_col.x);
}

// Smith chart grid circles: centre (u,v) and radius in chart units
static const float sm_rc[5] = {0.2f, 0.5f, 1.0f, 2.0f, 5.0f};
static const float sm_xc[5] = {0.2f, 0.5f, 1.0f, 2.0f, 5.0f};

static void tile_smith(void) {
  const float R = (float)SM_R, w = 0.55f / R;
  int x0 = t_x, y0 = t_y;
  int xa = x0 < SM_CX - SM_R - 1 ? SM_CX - SM_R - 1 : x0;
  int xb = x0 + t_w > SM_CX + SM_R + 2 ? SM_CX + SM_R + 2 : x0 + t_w;
  int ya0 = y0 < SM_CY - SM_R - 1 ? SM_CY - SM_R - 1 : y0;
  int yb0 = y0 + t_h > SM_CY + SM_R + 2 ? SM_CY + SM_R + 2 : y0 + t_h;
  const float g2 = (1.0f / 3.0f) * (1.0f / 3.0f);   // SWR 2 circle |gamma| = 1/3
  for (int py = ya0; py < yb0; py++) {
    float v = (float)(SM_CY - py) / R;
    for (int px = xa; px < xb; px++) {
      float u = (float)(px - SM_CX) / R;
      float d2 = u * u + v * v;
      if (d2 > (1.0f + w) * (1.0f + w)) continue;
      pixel_t c = 0; bool hit = false;
      if (d2 >= (1.0f - w) * (1.0f - w)) { c = aa_col.grid2; hit = true; }
      else if (v < w && v > -w) { c = aa_col.grid; hit = true; }
      else {
        for (int k = 0; k < 5 && !hit; k++) {
          float r = sm_rc[k], cu = r / (1.0f + r), rad = 1.0f / (1.0f + r);
          float dd = (u - cu) * (u - cu) + v * v;
          if (dd > (rad - w) * (rad - w) && dd < (rad + w) * (rad + w)) { c = aa_col.grid; hit = true; }
        }
        for (int k = 0; k < 5 && !hit; k++) {
          float x = sm_xc[k], cv = 1.0f / x, rad = cv;
          float du = u - 1.0f;
          float dd1 = du * du + (v - cv) * (v - cv);
          float dd2 = du * du + (v + cv) * (v + cv);
          float lo = (rad - w) * (rad - w), hi = (rad + w) * (rad + w);
          if ((dd1 > lo && dd1 < hi) || (dd2 > lo && dd2 < hi)) { c = aa_col.grid; hit = true; }
        }
        if (!hit) {
          float e = d2 - g2;
          if (e < 2.0f * w * 0.3333f && e > -2.0f * w * 0.3333f && (((px + py) >> 2) & 1)) { c = aa_col.thr; hit = true; }
        }
      }
      if (hit) t_buf[(py - y0) * CELLWIDTH + (px - x0)] = c;
    }
  }
  // labels on the real axis
  static const char *lab[5] = {"0.2", "0.5", "1", "2", "5"};
  for (int k = 0; k < 5; k++) {
    float r = sm_rc[k];
    int lx = SM_CX + (int)((r - 1.0f) / (r + 1.0f) * R) + 2;
    t_text(lx, SM_CY + 1, lab[k], FNT_S, aa_col.dim);
  }
  if (!st.data_ok) { tile_message(waiting_text()); return; }
  // trace
  int i0 = 0, i1 = npts - 1;
  for (int i = i0; i < i1; i++) t_line_thick(ya[i], yb[i], ya[i + 1], yb[i + 1], aa_col.swr);
  if (an.min_idx >= 0) t_ring(ya[an.min_idx], yb[an.min_idx], 5, aa_col.marker);
  t_disc(ya[st.cursor], yb[st.cursor], 4, aa_col.cursor);
  // endpoints
  t_text(ya[0] + 4, yb[0] - 4, "S", FNT_S, aa_col.dim);
  t_text(ya[npts - 1] + 4, yb[npts - 1] - 4, "E", FNT_S, aa_col.dim);
}

static void render_graph_region(int x, int w) {
  gfx_tile_fn fn = st.screen == SCR_SWR ? tile_swr : (st.screen == SCR_RX ? tile_rx : tile_smith);
  gfx_render(x, MAIN_Y, w, MAIN_H, aa_col.bg, fn);
}

static void draw_graph_cursor_update(void) {
  if (st.screen == SCR_SMITH) {
    // redraw boxes around old and new cursor points
    int o = clampi(st.old_cursor, 0, npts - 1), n = st.cursor;
    int xa = ya[o] < ya[n] ? ya[o] : ya[n], xb = ya[o] > ya[n] ? ya[o] : ya[n];
    int y0 = yb[o] < yb[n] ? yb[o] : yb[n], y1 = yb[o] > yb[n] ? yb[o] : yb[n];
    xa = clampi(xa - 8, 0, GR_W); xb = clampi(xb + 8, 0, GR_W);
    y0 = clampi(y0 - 8, MAIN_Y, BAR_Y); y1 = clampi(y1 + 8, MAIN_Y, BAR_Y);
    gfx_render(xa, y0, xb - xa, y1 - y0, aa_col.bg, tile_smith);
    return;
  }
  int a = idx_to_x(clampi(st.old_cursor, 0, npts - 1)), b = idx_to_x(st.cursor);
  int x0 = (a < b ? a : b) - 5, x1 = (a > b ? a : b) + 6;
  x0 = clampi(x0, 0, GR_W);
  x1 = clampi(x1, 0, GR_W);
  render_graph_region(x0, x1 - x0);
}

//==============================================================================
// Info panels
//==============================================================================
#define PL(y, h) PAN_X, (y), PAN_W, (h)

static void panel_sep(int y) {
  gfx_fill(PAN_X, y, PAN_W, 1, aa_col.line);
}

static void panel_row(int y, const char *label, const char *value, pixel_t vc) {
  // label left (small), value right (medium)
  gfx_text_box(PAN_X, y, 34, FNT_M->height, label, FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  gfx_text_box(PAN_X + 34, y, PAN_W - 34, FNT_M->height, value, FNT_M, vc, aa_col.bg, AL_RIGHT);
}

static void fmt_z(char *b, float r, float x) {
  char *p = aa_fmt_fixed(b, r, r < 99.95f ? 1 : 0);
  p = aa_cat(p, x < 0 ? " -j" : " +j");
  float ax = x < 0 ? -x : x;
  p = aa_fmt_fixed(p, ax, ax < 99.95f ? 1 : 0);
}

static void fmt_lc(char *b, float x, float f) {
  bool cap;
  float v = aa_x_to_lc(x, f, &cap);
  if (x > -0.05f && x < 0.05f) { aa_cat(b, "-"); return; }
  aa_fmt_si(b, v, 3, cap ? "F" : "H");
}

static void panel_cursor_block(int y) {
  char b[32];
  float f = cursor_freq();
  const float *g = measured[0][st.cursor];
  float r, x;
  aa_gamma_to_z(g, &r, &x);
  float swr = aa_swr(g, zref());
  int dec = aa_freq_auto_dec((float)(d_stop - d_start), f);
  gfx_text_box(PAN_X, y, 52, FNT_S->height, "CURSOR", FNT_S, aa_col.cursor, aa_col.bg, AL_LEFT);
  aa_fmt_freq(b, f, dec, true);
  gfx_text_box(PAN_X + 52, y, PAN_W - 52, FNT_S->height, b, FNT_S, aa_col.text, aa_col.bg, AL_RIGHT);
  y += FNT_S->height + 1;
  aa_fmt_swr(b, swr);
  panel_row(y, "SWR", b, gfx_swr_color(swr)); y += FNT_M->height;
  fmt_z(b, r, x);
  aa_cat(b + strlen(b), AA_S_OHM);
  panel_row(y, "Z", b, aa_col.text); y += FNT_M->height;
  aa_fmt_fixed(b, aa_return_loss_db(aa_gamma_ref_mag(g, zref())), 1);
  aa_cat(b + strlen(b), " dB");
  panel_row(y, "RL", b, aa_col.text); y += FNT_M->height;
  fmt_lc(b, x, f);
  panel_row(y, x < 0 ? "C" : "L", b, aa_col.text); y += FNT_M->height;
  if (y < BAR_Y - 2) gfx_fill(PAN_X, y, PAN_W, BAR_Y - 2 - y, aa_col.bg);
}

static void panel_swr(void) {
  char b[32], *p;
  int y = MAIN_Y + 2;
  if (!st.data_ok) {
    gfx_text_box(PL(y, BAR_Y - y), "", FNT_M, aa_col.text, aa_col.bg, AL_LEFT);
    return;
  }
  // minimum
  gfx_text_box(PL(y, FNT_S->height), "MIN SWR", FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  aa_fmt_swr(b, an.min_swr);
  gfx_text_box(PAN_X, y, 76, FNT_L->height, b, FNT_L, gfx_swr_color(an.min_swr), aa_col.bg, AL_LEFT);
  const char *edge = an.min_edge == 1 ? AA_S_LARROW " edge" : (an.min_edge == 2 ? "edge " AA_S_RARROW : "");
  gfx_text_box(PAN_X + 76, y, PAN_W - 76, FNT_L->height, edge, FNT_S, aa_col.warn, aa_col.bg, AL_RIGHT);
  y += FNT_L->height;
  int dec = aa_freq_auto_dec((float)(d_stop - d_start), an.min_freq);
  aa_fmt_freq(b, an.min_freq, dec, true);
  gfx_text_box(PL(y, FNT_M->height), b, FNT_M, aa_col.text, aa_col.bg, AL_LEFT);
  y += FNT_M->height + 2;
  panel_sep(y); y += 3;
  // bandwidth
  p = aa_cat(b, thr_label());
  aa_cat(p, " BANDWIDTH");
  gfx_text_box(PL(y, FNT_S->height), b, FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  if (an.bw_hi > an.bw_lo) {
    float bw = an.bw_hi - an.bw_lo;
    p = an.bw_clip ? aa_cat(b, ">") : b;
    aa_fmt_freq(p, bw, bw >= 1.0e6f ? 3 : (bw >= 1.0e5f ? 0 : 1), true);
    gfx_text_box(PL(y, FNT_M->height), b, FNT_M, aa_col.thr, aa_col.bg, AL_LEFT);
    y += FNT_M->height;
    fmt_range(b, an.bw_lo, an.bw_hi, dec, false);
    gfx_text_box(PL(y, FNT_S->height), b, FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
    y += FNT_S->height;
  } else {
    gfx_text_box(PL(y, FNT_M->height), "none", FNT_M, aa_col.dim, aa_col.bg, AL_LEFT);
    y += FNT_M->height;
    gfx_text_box(PL(y, FNT_S->height), "", FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
    y += FNT_S->height;
  }
  y += 2;
  panel_sep(y); y += 3;
  // tuning hint
  float ft = target_freq();
  b[0] = 0;
  pixel_t hc = aa_col.dim;
  if (ft > 0.0f && an.min_swr < AA_SWR_INF) {
    if (an.min_edge == 1)      { aa_cat(b, AA_S_DOWN " res. below view"); hc = aa_col.warn; }
    else if (an.min_edge == 2) { aa_cat(b, AA_S_UP " res. above view"); hc = aa_col.warn; }
    else {
      float pc = aa_trim_percent(an.min_freq, ft);
      if (pc > 0.25f)       { p = aa_cat(b, "LENGTHEN "); p = aa_fmt_fixed(p, pc, 1); aa_cat(p, "%"); hc = aa_col.warn; }
      else if (pc < -0.25f) { p = aa_cat(b, "SHORTEN ");  p = aa_fmt_fixed(p, -pc, 1); aa_cat(p, "%"); hc = aa_col.warn; }
      else                  { aa_cat(b, AA_S_CHECK " ON TARGET"); hc = aa_col.good; }
    }
  }
  gfx_text_box(PL(y, FNT_S->height), b, FNT_S, hc, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  b[0] = 0;
  if (an.res_count) {
    // resonance closest to the minimum
    int k = 0; float best = 1e30f;
    for (int i = 0; i < an.res_count; i++) {
      float d = an.res[i].f - an.min_freq; if (d < 0) d = -d;
      if (d < best) { best = d; k = i; }
    }
    p = aa_cat(b, "X=0 ");
    p = aa_fmt_freq(p, an.res[k].f, dec, false);
    p = aa_cat(p, " ");
    p = aa_fmt_fixed(p, an.res[k].r, 0);
    aa_cat(p, AA_S_OHM);
  } else if (an.q > 0.0f) {
    p = aa_cat(b, "Q ~ ");
    aa_fmt_fixed(p, an.q, 0);
  }
  gfx_text_box(PL(y, FNT_S->height), b, FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  y += FNT_S->height + 2;
  panel_sep(y); y += 3;
  panel_cursor_block(y);
}

static void panel_rx(void) {
  char b[32];
  int y = MAIN_Y + 2;
  if (!st.data_ok) { gfx_text_box(PL(y, BAR_Y - y), "", FNT_M, aa_col.text, aa_col.bg, AL_LEFT); return; }
  float f = cursor_freq();
  const float *g = measured[0][st.cursor];
  float r, x;
  aa_gamma_to_z(g, &r, &x);
  int dec = aa_freq_auto_dec((float)(d_stop - d_start), f);
  gfx_text_box(PL(y, FNT_S->height), "CURSOR", FNT_S, aa_col.cursor, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  aa_fmt_freq(b, f, dec > 6 ? 6 : dec, true);
  gfx_text_box(PL(y, FNT_M->height), b, FNT_M, aa_col.text, aa_col.bg, AL_LEFT);
  y += FNT_M->height + 2;
  aa_fmt_fixed(b, r, r < 99.95f ? 1 : 0); aa_cat(b + strlen(b), " " AA_S_OHM);
  panel_row(y, "R", b, aa_col.r); y += FNT_M->height;
  aa_fmt_signed(b, x, (x < 99.95f && x > -99.95f) ? 1 : 0); aa_cat(b + strlen(b), " " AA_S_OHM);
  panel_row(y, "X", b, aa_col.x); y += FNT_M->height;
  float zm = aa_sqrtf(r * r + x * x);
  aa_fmt_fixed(b, zm, zm < 99.95f ? 1 : 0); aa_cat(b + strlen(b), " " AA_S_OHM);
  panel_row(y, "|Z|", b, aa_col.text); y += FNT_M->height;
  aa_fmt_signed(b, aa_atan2f_deg(x, r), 1); aa_cat(b + strlen(b), AA_S_DEG);
  panel_row(y, AA_S_PHI, b, aa_col.text); y += FNT_M->height;
  fmt_lc(b, x, f);
  panel_row(y, x < 0 ? "C" : "L", b, aa_col.text); y += FNT_M->height;
  float swr = aa_swr(g, zref());
  aa_fmt_swr(b, swr);
  panel_row(y, "SWR", b, gfx_swr_color(swr)); y += FNT_M->height + 2;
  panel_sep(y); y += 3;
  gfx_text_box(PL(y, FNT_S->height), "RESONANCES (X=0)", FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  int ddec = aa_freq_auto_dec((float)(d_stop - d_start), f);
  for (int i = 0; i < 5; i++) {
    b[0] = 0;
    if (i < an.res_count) {
      char *p = aa_fmt_freq(b, an.res[i].f, ddec, false);
      p = aa_cat(p, an.res[i].type > 0 ? "  " : " p ");
      p = aa_fmt_fixed(p, an.res[i].r, 0);
      aa_cat(p, AA_S_OHM);
    } else if (i == 0) aa_cat(b, "none in view");
    gfx_text_box(PL(y, FNT_S->height), b, FNT_S, i < an.res_count ? aa_col.text : aa_col.dim, aa_col.bg, AL_LEFT);
    y += FNT_S->height;
  }
  if (y < BAR_Y - 2) gfx_fill(PAN_X, y, PAN_W, BAR_Y - 2 - y, aa_col.bg);
}

static void panel_smith(void) {
  char b[32], *p;
  int y = MAIN_Y + 2;
  if (!st.data_ok) { gfx_text_box(PL(y, BAR_Y - y), "", FNT_M, aa_col.text, aa_col.bg, AL_LEFT); return; }
  float f = cursor_freq();
  const float *g = measured[0][st.cursor];
  float r, x;
  aa_gamma_to_z(g, &r, &x);
  int dec = aa_freq_auto_dec((float)(d_stop - d_start), f);
  gfx_text_box(PL(y, FNT_S->height), "CURSOR", FNT_S, aa_col.cursor, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  aa_fmt_freq(b, f, dec > 6 ? 6 : dec, true);
  gfx_text_box(PL(y, FNT_M->height), b, FNT_M, aa_col.text, aa_col.bg, AL_LEFT);
  y += FNT_M->height + 2;
  fmt_z(b, r, x);
  aa_cat(b + strlen(b), AA_S_OHM);
  panel_row(y, "Z", b, aa_col.text); y += FNT_M->height;
  float m = aa_gamma_mag(g);
  p = aa_fmt_fixed(b, m, 3);
  p = aa_cat(p, " ");
  p = aa_fmt_fixed(p, aa_atan2f_deg(g[1], g[0]), 0);
  aa_cat(p, AA_S_DEG);
  panel_row(y, AA_S_GAMMA, b, aa_col.text); y += FNT_M->height;
  float swr = aa_swr(g, zref());
  aa_fmt_swr(b, swr);
  panel_row(y, "SWR", b, gfx_swr_color(swr)); y += FNT_M->height;
  aa_fmt_fixed(b, aa_return_loss_db(aa_gamma_ref_mag(g, zref())), 1); aa_cat(b + strlen(b), " dB");
  panel_row(y, "RL", b, aa_col.text); y += FNT_M->height + 2;
  panel_sep(y); y += 3;
  gfx_text_box(PL(y, FNT_S->height), "PARALLEL EQUIVALENT", FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  float z2 = r * r + x * x;
  float rp = r > 1e-6f ? z2 / r : 1e9f, xp = (x > 1e-6f || x < -1e-6f) ? z2 / x : 1e9f;
  aa_fmt_fixed(b, rp, rp < 99.95f ? 1 : 0); aa_cat(b + strlen(b), " " AA_S_OHM);
  panel_row(y, "Rp", b, aa_col.text); y += FNT_M->height;
  aa_fmt_signed(b, xp, (xp < 99.95f && xp > -99.95f) ? 1 : 0); aa_cat(b + strlen(b), " " AA_S_OHM);
  panel_row(y, "Xp", b, aa_col.text); y += FNT_M->height + 2;
  panel_sep(y); y += 3;
  gfx_text_box(PL(y, FNT_S->height), "MIN SWR", FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  p = aa_fmt_swr(b, an.min_swr);
  p = aa_cat(p, " @ ");
  aa_fmt_freq(p, an.min_freq, aa_freq_auto_dec((float)(d_stop - d_start), f), false);
  gfx_text_box(PL(y, FNT_M->height), b, FNT_M, gfx_swr_color(an.min_swr), aa_col.bg, AL_LEFT);
  y += FNT_M->height;
  if (y < BAR_Y - 2) gfx_fill(PAN_X, y, PAN_W, BAR_Y - 2 - y, aa_col.bg);
}

//==============================================================================
// Meter screen
//==============================================================================
#define MT_FY   (MAIN_Y + 4)
#define MT_HX   8
#define MT_HY   (BAR_Y - 70)
#define MT_HW   228
#define MT_HH   62
#define MH_N    114
static uint8_t mh[MH_N];          // SWR trend, |gamma| * 255
static uint8_t mh_n;

static int mh_y(uint8_t v) { return MT_HY + MT_HH - 1 - v * (MT_HH - 1) / 255; }

static void tile_trend(void) {
  int y2 = mh_y((uint8_t)(255.0f / 3.0f));
  t_hline(MT_HX, MT_HX + MT_HW - 1, y2, aa_col.thr, 4);
  t_hline(MT_HX, MT_HX + MT_HW - 1, MT_HY + MT_HH - 1, aa_col.grid2, 0);
  int px = 0, py = 0;
  for (int i = 0; i < mh_n; i++) {
    int x = MT_HX + MT_HW - 1 - (mh_n - 1 - i) * 2;
    int y = mh_y(mh[i]);
    if (i) t_line_thick(px, py, x, y, aa_col.swr);
    px = x; py = y;
  }
  t_text(MT_HX + 2, MT_HY, "SWR TREND", FNT_S, aa_col.dim);
  t_text(MT_HX + MT_HW - 22, y2 - FNT_S->height, "2:1", FNT_S, aa_col.thr);
}

static void draw_meter(uint8_t d) {
  char b[32], *p;
  if (d & D_MAIN) gfx_fill(0, MAIN_Y, LCD_WIDTH, MAIN_H, aa_col.bg);
  // frequency line
  aa_fmt_fixed(b, (float)st.meter_f / 1.0e6f, 6);
  gfx_text_box(8, MT_FY, 196, FNT_L->height, b, FNT_L, aa_col.text, aa_col.bg, AL_LEFT);
  gfx_text_box(204, MT_FY + 5, 50, FNT_M->height, "MHz", FNT_M, aa_col.dim, aa_col.bg, AL_LEFT);
  p = aa_cat(b, "STEP ");
  aa_fmt_freq(p, (float)step_tab[st.meter_step], 0, true);
  gfx_text_box(300, MT_FY + 5, 172, FNT_M->height, b, FNT_M, aa_col.accent, aa_col.bg, AL_RIGHT);
  int y0 = MT_FY + FNT_L->height + 6;
  gfx_fill(4, y0 - 3, LCD_WIDTH - 8, 1, aa_col.line);
  float r = 0, x = 0, swr = AA_SWR_INF, m = 1.0f, mr = 1.0f;
  if (meter_ok) {
    aa_gamma_to_z(meter_g, &r, &x);
    swr = aa_swr(meter_g, zref());
    m = aa_gamma_mag(meter_g);
    mr = aa_gamma_ref_mag(meter_g, zref());
  }
  // left column: SWR value, bar, RL
  gfx_text_box(8, y0, 120, FNT_M->height, "SWR", FNT_M, aa_col.dim, aa_col.bg, AL_LEFT);
  if (meter_ok) aa_fmt_swr(b, swr); else aa_cat(b, "--");
  gfx_text_box(8, y0 + FNT_M->height, 228, FNT_XL->height, b, FNT_XL, meter_ok ? gfx_swr_color(swr) : aa_col.dim, aa_col.bg, AL_LEFT);
  int by = y0 + FNT_M->height + FNT_XL->height + 4, bx = MT_HX, bw = MT_HW, bh = 12;
  float t = meter_ok ? (swr - 1.0f) / 2.0f : 0.0f;
  if (t > 1.0f) t = 1.0f;
  int fill = (int)(t * bw);
  gfx_fill(bx, by, fill, bh, gfx_swr_color(swr));
  gfx_fill(bx + fill, by, bw - fill, bh, aa_col.panel2);
  gfx_fill(bx, by + bh, bw, 16, aa_col.bg);
  static const char *const tl[5] = {"1", "1.5", "2", "2.5", "3"};
  for (int i = 0; i < 5; i++) {
    int tx = bx + i * (bw - 1) / 4;
    gfx_fill(tx, by + bh, 1, 3, aa_col.dim);
    int w = gfx_text_width(FNT_S, tl[i]);
    gfx_text(clampi(tx - w / 2, bx, bx + bw - w), by + bh + 3, tl[i], FNT_S, aa_col.dim, aa_col.bg);
  }
  int ly = by + bh + 18;
  b[0] = 0;
  if (meter_ok) { p = aa_cat(b, "RL "); p = aa_fmt_fixed(p, aa_return_loss_db(mr), 1); p = aa_cat(p, " dB   loss "); p = aa_fmt_fixed(p, aa_mismatch_loss_db(mr), 2); aa_cat(p, " dB"); }
  gfx_text_box(8, ly, 232, FNT_S->height, b, FNT_S, aa_col.text, aa_col.bg, AL_LEFT);
  if (ly + FNT_S->height < MT_HY) gfx_fill(8, ly + FNT_S->height, 232, MT_HY - ly - FNT_S->height, aa_col.bg);
  gfx_render(MT_HX, MT_HY, MT_HW, MT_HH, aa_col.bg, tile_trend);
  // right column
  int rx = 250, ry = y0, rw = LCD_WIDTH - rx - 8;
  struct { const char *l; pixel_t c; } rows[8] = {
    {"R", aa_col.r}, {"X", aa_col.x}, {"|Z|", aa_col.text}, {AA_S_PHI, aa_col.text},
    {"L/C", aa_col.text}, {AA_S_GAMMA, aa_col.text}, {"Q", aa_col.text}, {"Rp", aa_col.text}};
  for (int i = 0; i < 8; i++) {
    b[0] = 0;
    if (meter_ok) switch (i) {
      case 0: p = aa_fmt_fixed(b, r, r < 99.95f ? 2 : 1); aa_cat(p, " " AA_S_OHM); break;
      case 1: p = aa_fmt_signed(b, x, (x < 99.95f && x > -99.95f) ? 2 : 1); aa_cat(p, " " AA_S_OHM); break;
      case 2: { float zm = aa_sqrtf(r * r + x * x); p = aa_fmt_fixed(b, zm, zm < 99.95f ? 2 : 1); aa_cat(p, " " AA_S_OHM); break; }
      case 3: p = aa_fmt_signed(b, aa_atan2f_deg(x, r), 1); aa_cat(p, AA_S_DEG); break;
      case 4: fmt_lc(b, x, (float)st.meter_f); break;
      case 5: p = aa_fmt_fixed(b, m, 3); p = aa_cat(p, "  "); p = aa_fmt_fixed(p, aa_atan2f_deg(meter_g[1], meter_g[0]), 0); aa_cat(p, AA_S_DEG); break;
      case 6: aa_fmt_fixed(b, r > 0.01f ? (x < 0 ? -x : x) / r : 0.0f, 2); break;
      case 7: { float rp = r > 1e-3f ? (r * r + x * x) / r : 0.0f; p = aa_fmt_fixed(b, rp, rp < 99.95f ? 1 : 0); aa_cat(p, " " AA_S_OHM); break; }
    }
    gfx_text_box(rx, ry, 44, 25, rows[i].l, FNT_M, aa_col.dim, aa_col.bg, AL_LEFT);
    gfx_text_box(rx + 44, ry, rw - 44, 25, b, FNT_M, rows[i].c, aa_col.bg, AL_RIGHT);
    ry += 26;
  }
}

//==============================================================================
// Multi-band scan screen
//==============================================================================
#define MB_TOP   (MAIN_Y + 22)
#define MB_BOT   (BAR_Y - 52)
static void multi_build(void) {
  uint8_t r = region();
  int n = aa_band_count(r);
  mb.count = 0;
  for (int i = 0; i < n && mb.count < MB_MAX; i++) {
    const aa_band_t *b = aa_band_get(r, i);
    if (!mb.all && (b->group == AA_BG_LF || b->f0 > 500000000u)) continue;
    mb.idx[mb.count] = i;
    mb.have[mb.count] = 0;
    mb.count++;
  }
  mb.cur = 0;
  mb.done = 0;
  if (mb.sel >= mb.count) mb.sel = 0;
}

static void multi_start_band(void) {
  const aa_band_t *b = aa_band_get(region(), mb.idx[mb.cur]);
  set_range(b->f0, b->f1, 51);
}

static int mb_col_w(void) { return mb.count ? LCD_WIDTH / mb.count : LCD_WIDTH; }

static void draw_multi_chart(void) {
  char b[16];
  int cw = mb_col_w();
  int x0 = (LCD_WIDTH - cw * mb.count) / 2;
  gfx_fill(0, MAIN_Y, LCD_WIDTH, MB_TOP - MAIN_Y, aa_col.bg);
  gfx_text_box(6, MAIN_Y + 2, LCD_WIDTH - 12, 18, "BEST SWR IN EACH BAND  (taller bar = better match)", FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  int H = MB_BOT - MB_TOP - FNT_S->height - 2;
  int y2 = MB_BOT - (int)((1.0f - aa_mag_from_swr(2.0f)) * H);
  for (int i = 0; i < mb.count; i++) {
    int x = x0 + i * cw;
    pixel_t colbg = (i == mb.sel) ? aa_col.panel2 : aa_col.bg;
    float swr = mb.have[i] ? mb.swr[i] : 0.0f;
    int bh = mb.have[i] ? (int)((1.0f - aa_mag_from_swr(swr)) * H) : 0;
    if (mb.have[i] && bh < 3) bh = 3;
    int bx = x + 4, bw = cw - 8;
    int top = MB_BOT - bh;
    // background above bar
    gfx_fill(x, MB_TOP, cw, top - MB_TOP, colbg);
    if (y2 > MB_TOP && y2 < top) gfx_fill(x, y2, cw, 1, aa_col.thr);
    gfx_fill(x, top, 4, bh, colbg);
    gfx_fill(bx, top, bw, bh, mb.have[i] ? gfx_swr_color(swr) : colbg);
    gfx_fill(bx + bw, top, cw - bw - 4, bh, colbg);
    // value label above the bar
    if (mb.have[i]) {
      aa_fmt_swr(b, swr);
      int ty = top - FNT_S->height - 1;
      if (ty < MB_TOP) ty = MB_TOP;
      gfx_text_box(x + 1, ty, cw - 2, FNT_S->height, b, FNT_S, aa_col.text, colbg, AL_CENTER);
    } else if (!mb.done && i == mb.cur) {
      gfx_text_box(x + 1, MB_BOT - FNT_S->height - 2, cw - 2, FNT_S->height, "...", FNT_S, aa_col.accent, colbg, AL_CENTER);
    }
    // band name
    const aa_band_t *bd = aa_band_get(region(), mb.idx[i]);
    gfx_fill(x, MB_BOT, cw, 2, aa_col.grid2);
    gfx_text_box(x, MB_BOT + 2, cw, FNT_S->height + 2, bd->name, FNT_S, i == mb.sel ? aa_col.accent : aa_col.dim, aa_col.bg, AL_CENTER);
  }
  if (x0 > 0) { gfx_fill(0, MB_TOP, x0, MB_BOT - MB_TOP + FNT_S->height + 4, aa_col.bg); gfx_fill(x0 + cw * mb.count, MB_TOP, LCD_WIDTH - x0 - cw * mb.count, MB_BOT - MB_TOP + FNT_S->height + 4, aa_col.bg); }
}

static void draw_multi_detail(void) {
  char b[48], *p;
  int y = MB_BOT + FNT_S->height + 6;
  gfx_fill(0, y - 2, LCD_WIDTH, 2, aa_col.bg);
  b[0] = 0;
  if (mb.count) {
    const aa_band_t *bd = aa_band_get(region(), mb.idx[mb.sel]);
    p = aa_cat(b, bd->name);
    if (mb.have[mb.sel] && mb.swr[mb.sel] >= 20.0f) {
      aa_cat(p, ": no usable match in band");
    } else if (mb.have[mb.sel]) {
      p = aa_cat(p, ": best SWR ");
      p = aa_fmt_swr(p, mb.swr[mb.sel]);
      p = aa_cat(p, " at ");
      aa_fmt_freq(p, mb.f[mb.sel], 3, true);
    } else aa_cat(p, ": waiting for scan");
  }
  gfx_text_box(8, y, LCD_WIDTH - 16, BAR_Y - y - 2, b, FNT_M, aa_col.text, aa_col.bg, AL_LEFT);
  gfx_fill(0, BAR_Y - 2, LCD_WIDTH, 2, aa_col.bg);
}

//==============================================================================
// TDR (distance to fault) screen
//==============================================================================
static int dist_to_x(float d) {
  float range = tdr.m_per_bin * (tdr.points - 1);
  if (range <= 0.0f) return PL_X;
  return PL_X + (int)(d * (PL_W - 1) / range + 0.5f);
}

static int rho_to_y(float v) {
  float t = 0.5f + 0.5f * v / tdr_scale;
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  return PL_Y1 - (int)(t * (PL_H - 1) + 0.5f);
}

static void tile_tdr(void) {
  char b[12];
  // horizontal grid: -scale .. +scale
  for (int k = -2; k <= 2; k++) {
    float v = tdr_scale * k / 2.0f;
    int y = rho_to_y(v);
    t_hline(PL_X, PL_X1, y, k == 0 ? aa_col.grid2 : aa_col.grid, 0);
    if (k) {
      aa_fmt_signed(b, v, tdr_scale < 0.95f ? 2 : 1);
      if (b[1] == '0' && b[2] == '.') memmove(b + 1, b + 2, strlen(b + 1));   // "+0.25" -> "+.25"
      t_text(PL_X - 3 - gfx_text_width(FNT_S, b), y - 6, b, FNT_S, aa_col.axis);
    }
  }
  t_text(PL_X - 3 - gfx_text_width(FNT_S, "0"), rho_to_y(0) - 6, "0", FNT_S, aa_col.axis);
  // distance grid
  float range = tdr.m_per_bin * (tdr.points - 1);
  float k = feet() ? 3.2808399f : 1.0f;
  float step = nice125(range * k / 5.0f);
  for (float d = step; d <= range * k + 0.01f; d += step) {
    int x = dist_to_x(d / k);
    t_vline(x, PL_Y, PL_Y1, aa_col.grid, 0);
    aa_fmt_fixed(b, d, step < 1.0f ? 1 : 0);
    int w = gfx_text_width(FNT_S, b);
    t_text(clampi(x - w / 2, PL_X, PL_X1 + 4 - w), PL_Y1 + 4, b, FNT_S, aa_col.axis);
  }
  t_text(GR_W - 20, PL_Y1 + 4 + FNT_S->height, feet() ? "ft" : "m", FNT_S, aa_col.dim);
  tile_frame();
  if (!tdr_ok) { tile_message(waiting_text()); return; }
  const float *h = TDR_H;
  int px = PL_X, py = rho_to_y(h[0]);
  for (int i = 1; i < tdr.points; i++) {
    int x = dist_to_x(i * tdr.m_per_bin), y = rho_to_y(h[2 * i]);
    if (!((px < t_x && x < t_x) || (px >= t_x + t_w && x >= t_x + t_w)))
      t_line_thick(px, py, x, y, aa_col.swr);
    px = x; py = y;
  }
  for (int i = 0; i < tpk.count; i++) {
    int x = dist_to_x(tpk.p[i].dist);
    int y = rho_to_y(tpk.p[i].rho);
    bool up = tpk.p[i].rho > 0;
    t_triangle(x, up ? y - 8 : y + 8, 4, !up, i == 0 ? aa_col.marker : aa_col.thr);
    b[0] = '1' + i; b[1] = 0;
    t_text(x + 6, up ? y - 16 : y + 4, b, FNT_S, i == 0 ? aa_col.marker : aa_col.thr);
  }
  tile_cursor_x(dist_to_x(st.cursor * tdr.m_per_bin));
}

static void panel_tdr(void) {
  char b[32], *p;
  int y = MAIN_Y + 2;
  gfx_text_box(PL(y, FNT_S->height), "REFLECTIONS", FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  y += FNT_S->height + 1;
  for (int i = 0; i < 3; i++) {
    b[0] = 0;
    pixel_t c = aa_col.text;
    if (tdr_ok && i < tpk.count) {
      b[0] = '1' + i; b[1] = ' '; b[2] = 0;
      p = aa_fmt_len(b + 2, tpk.p[i].dist, feet(), tpk.p[i].dist * (feet() ? 3.28f : 1.0f) < 100.0f ? 2 : 1);
      c = i == 0 ? aa_col.marker : aa_col.thr;
    } else if (i == 0) aa_cat(b, tdr_ok ? "none found" : "");
    gfx_text_box(PL(y, FNT_M->height), b, FNT_M, c, aa_col.bg, AL_LEFT);
    y += FNT_M->height;
    b[0] = 0;
    if (tdr_ok && i < tpk.count) {
      float rho = tpk.p[i].rho;
      p = aa_cat(b, rho > 0.3f ? "  high-Z/open " : (rho < -0.3f ? "  low-Z/short " : "  bump "));
      aa_fmt_signed(p, rho, 2);
    }
    gfx_text_box(PL(y, FNT_S->height), b, FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
    y += FNT_S->height + 1;
  }
  panel_sep(y); y += 3;
  gfx_text_box(PL(y, FNT_S->height), "CURSOR", FNT_S, aa_col.cursor, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  b[0] = 0;
  if (tdr_ok) aa_fmt_len(b, st.cursor * tdr.m_per_bin, feet(), 2);
  gfx_text_box(PL(y, FNT_M->height), b, FNT_M, aa_col.text, aa_col.bg, AL_LEFT);
  y += FNT_M->height;
  b[0] = 0;
  if (tdr_ok) { p = aa_cat(b, AA_S_GAMMA " "); aa_fmt_signed(p, TDR_H[2 * st.cursor], 3); }
  gfx_text_box(PL(y, FNT_M->height), b, FNT_M, aa_col.text, aa_col.bg, AL_LEFT);
  y += FNT_M->height + 2;
  panel_sep(y); y += 3;
  p = aa_cat(b, "sweep ");
  p = aa_fmt_freq(p, (float)tdr.stop, 0, true);
  gfx_text_box(PL(y, FNT_S->height), b, FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  gfx_text_box(PL(y, FNT_S->height), "far end open or", FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  gfx_text_box(PL(y, FNT_S->height), "shorted, no load", FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  y += FNT_S->height;
  if (y < BAR_Y - 2) gfx_fill(PAN_X, y, PAN_W, BAR_Y - 2 - y, aa_col.bg);
}

static void tdr_start(void) {
  uint32_t fmin = 50000, fmax = 900000000;
  if ((cal_status & CALSTAT_APPLY) && cal_frequency1 < fmax) fmax = cal_frequency1;
  if ((cal_status & CALSTAT_APPLY) && cal_frequency0 > fmin && cal_frequency0 < 1000000) fmin = cal_frequency0;
  aa_tdr_plan(&tdr, tdr_range_m(), vf(), fmin, fmax, SWEEP_POINTS_MAX, SWEEP_POINTS_MIN, FFT_SIZE);
  tdr_ok = false;
  tdr_scale = 1.0f;
  set_range(tdr.start, tdr.stop, tdr.points);
}

//==============================================================================
// Sweep completion processing
//==============================================================================
static void process_graph(void) {
  if (frequency1 > frequency0 && (frequency0 != st.g_start || frequency1 != st.g_stop)) {
    // range changed from the USB shell: adopt it
    st.g_start = frequency0;
    st.g_stop  = frequency1;
  }
  aa_analyze(&an, measured[0], npts, d_start, d_stop, zref(), bw_thr());
  st.data_ok = true;
  if (st.follow && an.min_idx >= 0) st.cursor = an.min_idx;
  else if (st.cursor_f > 0.0f && d_stop > d_start) {
    // keep a manually placed cursor at the same frequency after zoom / range change
    st.cursor = (int16_t)((st.cursor_f - (float)d_start) * (npts - 1) / (float)(d_stop - d_start) + 0.5f);
    st.cursor_f = 0.0f;
  }
  st.cursor = clampi(st.cursor, 0, npts - 1);
  st.old_cursor = st.cursor;
  compute_coords();
  st.dirty |= D_MAIN | D_PANEL;
}

static void process_meter(void) {
  float re = 0.0f, im = 0.0f;
  for (int i = 0; i < npts; i++) { re += measured[0][i][0]; im += measured[0][i][1]; }
  meter_g[0] = re / npts;
  meter_g[1] = im / npts;
  meter_ok = true;
  float mg = aa_gamma_ref_mag(meter_g, zref());
  uint8_t v = (uint8_t)(mg >= 1.0f ? 255 : mg * 255.0f);
  if (mh_n < MH_N) mh[mh_n++] = v;
  else { memmove(mh, mh + 1, MH_N - 1); mh[MH_N - 1] = v; }
  st.dirty |= D_PANEL;
}

static void process_multi(void) {
  if (mb.cur >= mb.count) return;
  aa_analysis_t a;
  aa_analyze(&a, measured[0], npts, d_start, d_stop, zref(), bw_thr());
  mb.swr[mb.cur] = a.min_swr;
  mb.f[mb.cur]   = a.min_freq;
  mb.have[mb.cur] = 1;
  mb.cur++;
  if (mb.cur >= mb.count) { mb.cur = 0; mb.done = 1; }
  multi_start_band();
  st.dirty |= D_MAIN | D_PANEL;
}

static void process_tdr(void) {
  if (npts != tdr.points || d_start != tdr.start) { tdr_start(); return; }
  float *h = TDR_H;
  float (*work)[2] = aa_port_scratch();
  // impulse into a compact array (stride 1) then spread to stride 2 in place (backwards)
  aa_tdr_impulse((const float (*)[2])measured[0], npts, work, FFT_SIZE, aa_port_ifft, h);
  for (int i = npts - 1; i >= 0; i--) { h[2 * i] = h[i]; }
  // peak search on a stride-1 copy in the work buffer
  float *tmp = &work[0][0];
  for (int i = 0; i < npts; i++) tmp[i] = h[2 * i];
  aa_tdr_find_peaks(tmp, npts, tdr.m_per_bin, &tpk);
  float mx = 0.05f;
  for (int i = 2; i < npts; i++) { float v = tmp[i] < 0 ? -tmp[i] : tmp[i]; if (v > mx) mx = v; }
  tdr_scale = mx > 0.5f ? 1.0f : (mx > 0.2f ? 0.5f : (mx > 0.1f ? 0.2f : 0.1f));
  tdr_ok = true;
  st.data_ok = true;
  if (st.follow && tpk.count) st.cursor = (int16_t)(tpk.p[0].dist / tdr.m_per_bin + 0.5f);
  st.cursor = clampi(st.cursor, 0, npts - 1);
  st.dirty |= D_MAIN | D_PANEL;
}

void aa_sweep_done(void) {
  if (!aa_active) return;
  npts = sweep_points;
  d_start = frequency0;
  d_stop = frequency1;
  switch (st.screen) {
    case SCR_METER: process_meter(); break;
    case SCR_MULTI: process_multi(); break;
    case SCR_TDR:   process_tdr();   break;
    default:        process_graph(); break;
  }
}

//==============================================================================
// Screen switching
//==============================================================================
static void enter_screen(uint8_t s) {
  uint8_t prev = st.screen;
  st.screen = s;
  st.dirty |= D_ALL;
  if (IS_GRAPH(s)) {
    st.last_graph = s;
    if (!IS_GRAPH(prev) || frequency0 != st.g_start || frequency1 != st.g_stop || sweep_points != graph_points()) {
      st.follow = 1;
      set_range(st.g_start, st.g_stop, graph_points());
    } else {
      compute_coords();
    }
  } else if (s == SCR_METER) {
    if (IS_GRAPH(prev) && st.data_ok) st.meter_f = ((uint32_t)cursor_freq() + 500) / 1000 * 1000;
    meter_ok = false;
    set_range(st.meter_f, st.meter_f, SWEEP_POINTS_MIN);
  } else if (s == SCR_MULTI) {
    multi_build();
    multi_start_band();
  } else if (s == SCR_TDR) {
    st.follow = 1;
    tdr_start();
  }
  save_state();
}

static void back_to_graph(void) {
  enter_screen(st.last_graph);
}

//==============================================================================
// Modal UI helpers
//==============================================================================
static void wait_event(aa_event_t *ev) {
  while (!aa_port_poll_event(ev)) aa_port_sleep(15);
}

static bool track_press(int x, int y, int w, int h, int16_t tx, int16_t ty) {
  bool in = true;
  while (aa_port_touch_held(&tx, &ty))
    in = tx >= x - 6 && tx < x + w + 6 && ty >= y - 6 && ty < y + h + 6;
  return in;
}

static void modal_title(const char *title, const char *right) {
  gfx_fill(0, 0, 6, SB_H - 1, aa_col.panel);
  gfx_text_box(6, 0, 300, SB_H - 1, title, FNT_M, aa_col.accent, aa_col.panel, AL_LEFT);
  gfx_text_box(306, 0, LCD_WIDTH - 312, SB_H - 1, right ? right : "", FNT_S, aa_col.dim, aa_col.panel, AL_RIGHT);
  gfx_fill(LCD_WIDTH - 6, 0, 6, SB_H - 1, aa_col.panel);
  gfx_fill(0, SB_H - 1, LCD_WIDTH, 1, aa_col.line);
}

// Generic grid of buttons. Returns item index, or -1 for BACK.
// extra (optional) = labels for an extra bottom row of up to 5 buttons after BACK,
// returned as 100 + index.
#define GRID_TOP (SB_H + 4)
static int modal_grid(const char *title, const char *right, aa_item_t *it, int n, int cols,
                      int rows, int focus, const char *const *extra, int nextra) {
  int area_h = BAR_Y - GRID_TOP - 2;
  int cw = LCD_WIDTH / cols, ch = area_h / rows;
  int total = n + 1 + nextra;                // items + BACK + extra
  if (focus < 0 || focus >= total) focus = 0;
  gfx_clear(aa_col.bg);
  modal_title(title, right);
  bool redraw = true;
  while (1) {
    if (redraw) {
      for (int i = 0; i < n; i++) {
        int x = (i % cols) * cw, y = GRID_TOP + (i / cols) * ch;
        if (!it[i].label) continue;
        gfx_button(x + 3, y + 2, cw - 6, ch - 4, it[i].label, it[i].sub, it[i].state | (i == focus ? BTN_FOCUS : 0));
      }
      gfx_button(3, BAR_Y + 3, BTN_W - 6, BAR_H - 5, "BACK", 0, focus == n ? BTN_FOCUS : 0);
      for (int i = 0; i < nextra; i++)
        gfx_button((i + 1) * BTN_W + 3, BAR_Y + 3, BTN_W - 6, BAR_H - 5, extra[i], 0, focus == n + 1 + i ? BTN_FOCUS : 0);
      redraw = false;
    }
    aa_event_t ev;
    wait_event(&ev);
    if (ev.type == AA_EV_LEVER) {
      if (ev.lever & AA_LV_UP)   { focus = (focus + 1) % total; redraw = true; }
      if (ev.lever & AA_LV_DOWN) { focus = (focus + total - 1) % total; redraw = true; }
      if (ev.lever & AA_LV_CLICK) {
        if (focus == n) return -1;
        if (focus > n) return 100 + focus - n - 1;
        if (it[focus].label && !(it[focus].state & BTN_DISABLED)) return focus;
      }
      continue;
    }
    if (ev.type != AA_EV_TOUCH) continue;
    int x = ev.x, y = ev.y;
    if (y >= BAR_Y) {
      int b = x / BTN_W;
      if (b > nextra) continue;
      int bx = b * BTN_W + 3;
      gfx_button(bx, BAR_Y + 3, BTN_W - 6, BAR_H - 5, b ? extra[b - 1] : "BACK", 0, BTN_PRESSED);
      bool ok = track_press(bx, BAR_Y + 3, BTN_W - 6, BAR_H - 5, ev.x, ev.y);
      if (ok) return b ? 100 + b - 1 : -1;
      redraw = true;
      continue;
    }
    if (y < GRID_TOP) continue;
    int c = x / cw, r = (y - GRID_TOP) / ch;
    int i = r * cols + c;
    if (c >= cols || i >= n || !it[i].label || (it[i].state & BTN_DISABLED)) continue;
    int bx = c * cw + 3, by = GRID_TOP + r * ch + 2;
    gfx_button(bx, by, cw - 6, ch - 4, it[i].label, it[i].sub, (it[i].state & ~BTN_ON) | BTN_PRESSED);
    bool ok = track_press(bx, by, cw - 6, ch - 4, ev.x, ev.y);
    if (ok) return i;
    redraw = true;
  }
}

static void modal_finish(void) {
  aa_port_input_done();
  st.dirty |= D_ALL;
}

// Message box; ms = 0 waits for a tap or click
static void message(const char *title, const char *l1, const char *l2, uint32_t ms) {
  int w = 360, h = 110, x = (LCD_WIDTH - w) / 2, y = (LCD_HEIGHT - h) / 2;
  gfx_frame(x - 1, y - 1, w + 2, h + 2, aa_col.accent);
  gfx_text_box(x, y, w, 26, title, FNT_M, aa_col.btn_on_text, aa_col.accent, AL_CENTER);
  gfx_text_box(x, y + 26, w, 8, "", FNT_S, aa_col.text, aa_col.panel, AL_CENTER);
  gfx_text_box(x, y + 34, w, 24, l1 ? l1 : "", FNT_M, aa_col.text, aa_col.panel, AL_CENTER);
  gfx_text_box(x, y + 58, w, 22, l2 ? l2 : "", FNT_S, aa_col.dim, aa_col.panel, AL_CENTER);
  gfx_text_box(x, y + 80, w, h - 80, ms ? "" : "tap to continue", FNT_S, aa_col.dim, aa_col.panel, AL_CENTER);
  aa_event_t ev;
  if (ms) {
    uint32_t t0 = aa_port_ms();
    while (aa_port_ms() - t0 < ms) {
      if (aa_port_poll_event(&ev)) break;
      aa_port_sleep(20);
    }
  } else {
    do { wait_event(&ev); } while (!(ev.type == AA_EV_TOUCH || (ev.lever & AA_LV_CLICK)));
    if (ev.type == AA_EV_TOUCH) { int16_t tx = ev.x, ty = ev.y; while (aa_port_touch_held(&tx, &ty)) {} }
  }
  st.dirty |= D_ALL;
}

//------------------------------------------------------------------------------
// Numeric keypad
//------------------------------------------------------------------------------
#define KP_FREQ   0
#define KP_NUMBER 1
#define KP_Y      (SB_H + 52)
static uint32_t kp_hz;            // exact result of the last frequency entry
static bool keypad(const char *title, uint8_t kind, const char *unit, float *value) {
  char buf[14];
  int len = 0;
  buf[0] = 0;
  static const char *const keys_f[16] = {"7", "8", "9", AA_S_LARROW, "4", "5", "6", "MHz", "1", "2", "3", "kHz", "0", ".", "CANCEL", "Hz"};
  static const char *const keys_n[16] = {"7", "8", "9", AA_S_LARROW, "4", "5", "6", "CLR", "1", "2", "3", "CANCEL", "0", ".", "", "OK"};
  const char *const *keys = kind == KP_FREQ ? keys_f : keys_n;
  int kw = LCD_WIDTH / 4, kh = (LCD_HEIGHT - KP_Y) / 4;
  int focus = 15;
  gfx_clear(aa_col.bg);
  modal_title(title, "lever: move  push: press");
  bool redraw_keys = true, redraw_val = true;
  while (1) {
    if (redraw_val) {
      char show[24];
      char *p = aa_cat(show, len ? buf : "_");
      if (kind == KP_NUMBER && unit) { p = aa_cat(p, " "); aa_cat(p, unit); }
      gfx_text_box(10, SB_H + 8, LCD_WIDTH - 20, 38, show, FNT_L, aa_col.text, aa_col.panel2, AL_RIGHT);
      gfx_fill(0, SB_H + 8, 10, 38, aa_col.panel2);
      gfx_fill(LCD_WIDTH - 10, SB_H + 8, 10, 38, aa_col.panel2);
      redraw_val = false;
    }
    if (redraw_keys) {
      for (int i = 0; i < 16; i++) {
        int x = (i % 4) * kw, y = KP_Y + (i / 4) * kh;
        if (!*keys[i]) { gfx_fill(x, y, kw, kh, aa_col.bg); continue; }
        uint8_t s = (i % 4 == 3 && i != 3) ? BTN_ON : 0;
        if (!strcmp(keys[i], "CANCEL") || !strcmp(keys[i], "CLR")) s = 0;
        if (!keys[i][1] && ((keys[i][0] >= '0' && keys[i][0] <= '9') || keys[i][0] == '.')) s |= BTN_BIG;
        gfx_button(x + 3, y + 3, kw - 6, kh - 6, keys[i], 0, s | (i == focus ? BTN_FOCUS : 0));
      }
      redraw_keys = false;
    }
    aa_event_t ev;
    wait_event(&ev);
    int key = -1;
    if (ev.type == AA_EV_LEVER) {
      if (ev.lever & AA_LV_UP)   { focus = (focus + 1) & 15; redraw_keys = true; }
      if (ev.lever & AA_LV_DOWN) { focus = (focus + 15) & 15; redraw_keys = true; }
      if (ev.lever & AA_LV_CLICK) key = focus;
    } else if (ev.type == AA_EV_TOUCH && ev.y >= KP_Y) {
      int c = ev.x / kw, r = (ev.y - KP_Y) / kh;
      if (c > 3 || r > 3) continue;
      key = r * 4 + c;
      if (!*keys[key]) continue;
      int x = c * kw, y = KP_Y + r * kh;
      gfx_button(x + 3, y + 3, kw - 6, kh - 6, keys[key], 0, BTN_PRESSED | ((!keys[key][1] && ((keys[key][0] >= '0' && keys[key][0] <= '9') || keys[key][0] == '.')) ? BTN_BIG : 0));
      if (!track_press(x + 3, y + 3, kw - 6, kh - 6, ev.x, ev.y)) key = -1;
      redraw_keys = true;
    }
    if (key < 0 || !*keys[key]) continue;
    const char *k = keys[key];
    if (k[0] >= '0' && k[0] <= '9' && !k[1]) {
      if (len < 11) { buf[len++] = k[0]; buf[len] = 0; }
    } else if (k[0] == '.' ) {
      if (!strchr(buf, '.') && len < 11) { buf[len++] = '.'; buf[len] = 0; }
    } else if (k[0] == AA_S_LARROW[0]) {
      if (len) buf[--len] = 0;
    } else if (!strcmp(k, "CLR")) {
      len = 0; buf[0] = 0;
    } else if (!strcmp(k, "CANCEL")) {
      return false;
    } else {
      // unit / OK keys: parse as integer part + fraction digits (exact for Hz)
      if (!len) continue;
      uint32_t mult = !strcmp(k, "MHz") ? 1000000u : (!strcmp(k, "kHz") ? 1000u : 1u);
      uint32_t ip = 0, fp = 0, fdiv = 1;
      bool dot = false;
      for (int i = 0; i < len; i++) {
        if (buf[i] == '.') { dot = true; continue; }
        if (dot) { if (fdiv < 1000000u) { fp = fp * 10 + (buf[i] - '0'); fdiv *= 10; } }
        else if (ip < 400000000u) ip = ip * 10 + (buf[i] - '0');
      }
      if (kind == KP_FREQ) {
        uint32_t hz = ip * mult + (uint32_t)((uint64_t)fp * mult / fdiv);
        if (ip > 4000000000u / mult) hz = 4000000000u;
        *value = (float)hz;
        kp_hz = hz;
      } else {
        *value = (float)ip + (float)fp / (float)fdiv;
      }
      return true;
    }
    redraw_val = true;
  }
}

//==============================================================================
// Modal screens
//==============================================================================
static void band_picker(void) {
  uint8_t r = region();
  int n = aa_band_count(r);
  aa_item_t *it = g_it;
  char (*sub)[24] = g_sub;
  int cur = band_idx();
  while (1) {
    int k = 0;
    for (int i = 0; i < n && k < 22; i++, k++) {
      const aa_band_t *b = aa_band_get(r, i);
      it[k].label = b->name;
      aa_fmt_freq(sub[k], (float)b->f0, b->f0 >= 1.0e9f ? 2 : (b->f0 >= 1.0e8f ? 0 : 1), true);
      it[k].sub = sub[k];
      it[k].state = (i == cur) ? BTN_ON : 0;
    }
    it[k].label = "HF"; it[k].sub = "1.8 - 30"; it[k].state = 0; k++;
    it[k].label = "CUSTOM"; it[k].sub = "start/stop"; it[k].state = (cur < 0) ? BTN_ON : 0; k++;
    static const char *extra[2];
    extra[0] = st.wide ? "WIDE" : "EDGES";
    extra[1] = aa_region_name(r);
    char right[24];
    aa_cat(aa_cat(right, "view: "), st.wide ? "band + margins" : "band edges");
    int sel = modal_grid("SELECT BAND", right, it, k, 5, 4, cur >= 0 ? cur : k - 1, extra, 2);
    if (sel == 100) { st.wide ^= 1; continue; }
    if (sel == 101) {
      uint8_t nr = (r + 1) % 3;
      config._reserved[0] = (config._reserved[0] & ~AA_CFG_REGION_MASK) | (nr << AA_CFG_REGION_SHIFT);
      r = nr; n = aa_band_count(r); cur = band_idx();
      aa_port_config_save();
      continue;
    }
    if (sel < 0) break;
    if (sel < n) { select_band(sel); break; }
    if (sel == n) { st.follow = 1; graph_set_range(1800000, 30000000); break; }
    // custom
    float fv;
    uint32_t f0, f1;
    if (keypad("START FREQUENCY", KP_FREQ, 0, &fv)) {
      f0 = kp_hz;
      if (keypad("STOP FREQUENCY", KP_FREQ, 0, &fv)) {
        f1 = kp_hz;
        if (f1 < f0) { uint32_t t = f0; f0 = f1; f1 = t; }
        if (f1 - f0 < 1000) f1 = f0 + 1000;
        st.follow = 1;
        graph_set_range(f0, f1);
        break;
      }
    }
  }
  if (!IS_GRAPH(st.screen)) enter_screen(st.last_graph);
  modal_finish();
}

static void settings_screen(void);
static void cal_wizard(void);
static void match_screen(void);
static void about_screen(void);
static void bar_action(int b);

static void menu_screen(void) {
  aa_item_t *it = g_it;
  memset(it, 0, sizeof(aa_item_t) * 9);
  it[0].label = "METER";      it[0].sub = "single freq";
  it[1].label = "MULTI-BAND"; it[1].sub = "SWR all bands";
  it[2].label = "CABLE";      it[2].sub = "TDR / fault";
  it[3].label = "L-MATCH";    it[3].sub = "at cursor";
  it[4].label = "COMPARE";    it[4].sub = ref.on ? "clear ref" : "store ref";
  it[5].label = "CALIBRATE";  it[5].sub = "open/short/load";
  it[6].label = "SAVE";       it[6].sub = "S1P + screen";
  it[7].label = "SETTINGS";   it[7].sub = "sweep, display";
  it[8].label = "VNA MODE";   it[8].sub = "classic UI";
  if (!st.data_ok || !IS_GRAPH(st.screen)) { it[3].state = BTN_DISABLED; }
  if (!ref.on && (!st.data_ok || st.screen != SCR_SWR)) it[4].state = BTN_DISABLED;
  if (ref.on) it[4].state = BTN_ON;
  // Bottom row: the current screen's own bar actions, so that everything is
  // reachable with the jog switch alone (push opens this menu).
  static const char *const ex_graph[5] = {"BAND", "VIEW", "ZOOM-", "ZOOM+", "HOLD"};
  static const uint8_t     bx_graph[5] = {0, 1, 2, 3, 4};
  static const char *const ex_meter[4] = {"GRAPH", "FREQ", "STEP", "HOLD"};
  static const uint8_t     bx_meter[4] = {5, 0, 3, 4};
  static const char *const ex_multi[5] = {"OPEN", "RESCAN", "BANDS", "GRAPH", "HOLD"};
  static const uint8_t     bx_multi[5] = {2, 0, 1, 5, 4};
  static const char *const ex_tdr[5]   = {"GRAPH", "CABLE", "VF", "RANGE", "HOLD"};
  static const uint8_t     bx_tdr[5]   = {5, 0, 1, 2, 4};
  const char *const *extra = ex_graph;
  const uint8_t *bmap = bx_graph;
  int nextra = 5, focus = 0;
  if (st.screen == SCR_METER)      { extra = ex_meter; bmap = bx_meter; nextra = 4; }
  else if (st.screen == SCR_MULTI) { extra = ex_multi; bmap = bx_multi; nextra = 5; if (mb.count) focus = 10; }  // push, push opens the band
  else if (st.screen == SCR_TDR)   { extra = ex_tdr;   bmap = bx_tdr;   nextra = 5; }
  int sel = modal_grid("MENU", AA_NAME " " AA_VERSION, it, 9, 3, 3, focus, extra, nextra);
  if (sel >= 100 && sel < 100 + nextra) {
    modal_finish();
    bar_action(bmap[sel - 100]);
    return;
  }
  switch (sel) {
    case 0: enter_screen(SCR_METER); break;
    case 1: enter_screen(SCR_MULTI); break;
    case 2: enter_screen(SCR_TDR); break;
    case 3: match_screen(); break;
    case 4:
      if (ref.on) ref.on = false;
      else if (st.data_ok) {
        ref.f0 = d_start; ref.f1 = d_stop; ref.n = npts;
        for (int i = 0; i < npts; i++) {
          float m = aa_gamma_ref_mag(measured[0][i], zref());
          ref.g[i] = (uint16_t)(m >= 1.0f ? 65535 : m * 65535.0f);
        }
        ref.on = true;
      }
      break;
    case 5: cal_wizard(); break;
    case 6: st.pending |= PEND_SAVE; break;
    case 7: settings_screen(); break;
    case 8:
      modal_finish();
      aa_port_enter_classic();
      return;
    default: break;
  }
  modal_finish();
}

static void settings_screen(void) {
  static const char *const thr_txt[2] = {"SWR 2.0", "SWR 1.5"};
  int focus = 0;
  bool changed = false;
  while (1) {
    aa_item_t *it = g_it;
    char (*sub)[24] = g_sub;
    memset(it, 0, sizeof(aa_item_t) * 15);
    for (int i = 0; i < 15; i++) { sub[i][0] = 0; it[i].sub = sub[i]; }
    uint8_t c0 = config._reserved[0];
    it[0].label = "POINTS";     aa_fmt_u(sub[0], graph_points());
    it[1].label = "IF BW";      { uint32_t bw = aa_port_ifbw_hz(aa_port_ifbw()); char *p = aa_fmt_u(sub[1], bw); aa_cat(p, " Hz"); }
    it[2].label = "SWR REF";    aa_cat(sub[2], (c0 & AA_CFG_ZREF75) ? "75 " AA_S_OHM : "50 " AA_S_OHM);
    it[3].label = "BW LIMIT";   aa_cat(sub[3], thr_txt[(c0 & AA_CFG_SWR_THR15) ? 1 : 0]);
    it[4].label = "REGION";     aa_cat(sub[4], region() == 0 ? "R2 Americas" : (region() == 1 ? "R1 EU/AF" : "R3 Asia/Pac"));
    it[5].label = "UNITS";      aa_cat(sub[5], feet() ? "feet" : "metres");
    it[6].label = "THEME";      aa_cat(sub[6], (c0 & AA_CFG_DAYLIGHT) ? "daylight" : "dark");
    it[7].label = "BRIGHTNESS"; { char *p = aa_fmt_u(sub[7], config._brightness); aa_cat(p, "%"); }
    it[8].label = "SWEEP";      aa_cat(sub[8], (c0 & AA_CFG_BOTH_CH) ? "S11 + S21" : "S11 only (fast)");
    it[9].label = "TOUCH CAL";  aa_cat(sub[9], "calibrate panel");
    it[10].label = "FLIP";      aa_cat(sub[10], aa_port_flip() ? "rotated 180" : "normal");
    it[11].label = "START IN";  aa_cat(sub[11], (c0 & AA_CFG_BOOT_CLASSIC) ? "classic VNA" : "analyzer");
    it[12].label = "CAL RESET"; aa_cat(sub[12], "clear in RAM");
    it[13].label = "DFU";       aa_cat(sub[13], "firmware update");
    it[14].label = "SAVE";      aa_cat(sub[14], changed ? "unsaved" : "saved");
    if (changed) it[14].state = BTN_ON;
    static const char *const extra[1] = {"ABOUT"};
    int sel = modal_grid("SETTINGS", "saved to flash on exit", it, 15, 3, 5, focus, extra, 1);
    if (sel < 0) break;
    if (sel == 100) { about_screen(); focus = 16; continue; }
    focus = sel;
    bool was_changed = changed;
    changed = true;
    switch (sel) {
      case 0: config._reserved[1] = (config._reserved[1] & ~3) | (((config._reserved[1] & 3) + 1) & 3); break;
      case 1: {
        static const uint16_t bws[5] = {0, 1, 3, 11, 39};      // indexes giving 4k/2k/1k/333/100 Hz on the H4
        uint16_t cur = aa_port_ifbw(); int k = 0;
        for (int i = 0; i < 5; i++) if (bws[i] == cur) k = i;
        aa_port_set_ifbw(bws[(k + 1) % 5]);
        break;
      }
      case 2: config._reserved[0] ^= AA_CFG_ZREF75; break;
      case 3: config._reserved[0] ^= AA_CFG_SWR_THR15; break;
      case 4: { uint8_t nr = (region() + 1) % 3; config._reserved[0] = (config._reserved[0] & ~AA_CFG_REGION_MASK) | (nr << AA_CFG_REGION_SHIFT); break; }
      case 5: config._reserved[0] ^= AA_CFG_FEET; break;
      case 6: config._reserved[0] ^= AA_CFG_DAYLIGHT; gfx_set_theme(config._reserved[0] & AA_CFG_DAYLIGHT); break;
      case 7: { uint8_t b = config._brightness; b = b >= 100 ? 10 : b + 10; b = b / 10 * 10; if (b < 10) b = 10; aa_port_set_brightness(b); break; }
      case 8: config._reserved[0] ^= AA_CFG_BOTH_CH; break;
      case 9: aa_port_touch_cal(); break;
      case 10: aa_port_set_flip(!aa_port_flip()); break;
      case 11: config._reserved[0] ^= AA_CFG_BOOT_CLASSIC; break;
      case 12: aa_port_cal_reset(); break;
      case 13: {
        aa_item_t *c = &g_it[0];
        memset(c, 0, sizeof(*c));
        c->label = "ENTER DFU";
        c->sub = "power-cycle to leave";
        if (modal_grid("FIRMWARE UPDATE", "USB DFU bootloader", c, 1, 1, 1, 1, 0, 0) == 0) aa_port_enter_dfu();
        changed = was_changed;      // nothing new to save
        break;
      }
      case 14: aa_port_config_save(); changed = false; break;
    }
  }
  if (changed) aa_port_config_save();
  // re-apply sweep settings to the current screen
  enter_screen(st.screen);
}

//------------------------------------------------------------------------------
// Calibration wizard
//------------------------------------------------------------------------------
static int16_t prog_y = -1;
static uint16_t prog_last;

void aa_sweep_progress(uint16_t done, uint16_t total) {
  if (!aa_active || prog_y < 0 || total == 0) return;
  int w = LCD_WIDTH - 80;
  int x = done * w / total;
  if (x == prog_last) return;
  gfx_fill(40 + prog_last, prog_y, x - prog_last, 8, aa_col.accent);
  prog_last = x;
}

static bool cal_step(const char *std_name, uint16_t type, int step) {
  char t[32], *p;
  p = aa_cat(t, "CALIBRATE  ");
  *p++ = '0' + step; *p = 0;
  aa_cat(p, "/3");
  gfx_clear(aa_col.bg);
  modal_title(t, "port CH0 / S11");
  gfx_text_box(0, 50, LCD_WIDTH, 30, "Connect the", FNT_M, aa_col.dim, aa_col.bg, AL_CENTER);
  gfx_text_box(0, 82, LCD_WIDTH, 36, std_name, FNT_L, aa_col.accent, aa_col.bg, AL_CENTER);
  gfx_text_box(0, 120, LCD_WIDTH, 30, "standard to the CH0 port, then press MEASURE", FNT_S, aa_col.dim, aa_col.bg, AL_CENTER);
  gfx_button(LCD_WIDTH / 2 - 90, 170, 180, 56, "MEASURE", "push lever", BTN_ON | BTN_FOCUS);
  gfx_button(3, BAR_Y + 3, BTN_W - 6, BAR_H - 5, "CANCEL", 0, 0);
  while (1) {
    aa_event_t ev;
    wait_event(&ev);
    bool go = false;
    if (ev.type == AA_EV_LEVER && (ev.lever & AA_LV_CLICK)) go = true;
    if (ev.type == AA_EV_TOUCH) {
      if (ev.y >= BAR_Y && ev.x < BTN_W) { if (track_press(0, BAR_Y, BTN_W, BAR_H, ev.x, ev.y)) return false; continue; }
      if (ev.x > LCD_WIDTH / 2 - 100 && ev.x < LCD_WIDTH / 2 + 100 && ev.y > 160 && ev.y < 236)
        go = track_press(LCD_WIDTH / 2 - 90, 170, 180, 56, ev.x, ev.y);
    }
    if (!go) continue;
    gfx_fill(0, 160, LCD_WIDTH, 100, aa_col.bg);
    p = aa_cat(t, "Measuring ");
    aa_cat(p, std_name);
    gfx_text_box(0, 170, LCD_WIDTH, 30, t, FNT_M, aa_col.text, aa_col.bg, AL_CENTER);
    gfx_frame(39, 209, LCD_WIDTH - 78, 10, aa_col.line);
    prog_y = 210; prog_last = 0;
    aa_port_cal_collect(type);
    prog_y = -1;
    return true;
  }
}

static void cal_wizard(void) {
  aa_item_t *it = g_it;
  char (*sub)[24] = g_sub;
  memset(it, 0, sizeof(aa_item_t) * 6);
  static const uint32_t r0[5] = {50000, 50000, 50000, 50000, 0};
  static const uint32_t r1[5] = {60000000, 200000000, 450000000, 900000000, 0};
  it[0].label = "HF";      aa_cat(sub[0], "0.05 - 60 MHz");
  it[1].label = "HF+VHF";  aa_cat(sub[1], "0.05 - 200 MHz");
  it[2].label = "WIDE";    aa_cat(sub[2], "0.05 - 450 MHz");
  it[3].label = "FULL";    aa_cat(sub[3], "0.05 - 900 MHz");
  it[4].label = "THIS VIEW";
  { char *p = aa_fmt_freq(sub[4], (float)st.g_start, 3, false); p = aa_cat(p, "-"); aa_fmt_freq(p, (float)st.g_stop, 3, true); }
  for (int i = 0; i < 5; i++) it[i].sub = sub[i];
  int sel = modal_grid("CALIBRATION RANGE", "401 points, then O/S/L", it, 5, 3, 2, 0, 0, 0);
  if (sel < 0) return;
  uint32_t a = r0[sel], b = r1[sel];
  if (sel == 4) { a = st.g_start; b = st.g_stop; }
  uint16_t bw = aa_port_ifbw();
  aa_port_set_sweep(a, b, SWEEP_POINTS_MAX);
  aa_port_cal_reset();
  bool ok = cal_step("OPEN", CAL_OPEN, 1) && cal_step("SHORT", CAL_SHORT, 2) && cal_step("LOAD", CAL_LOAD, 3);
  aa_port_set_ifbw(bw);
  if (!ok) {
    // restore the previous calibration from flash
    if (lastsaveid != NO_SAVE_SLOT) aa_port_cal_load(lastsaveid);
    message("CALIBRATION", "Cancelled", "previous calibration restored", 1500);
    enter_screen(st.screen);
    return;
  }
  aa_port_cal_done();
  // choose a save slot
  aa_item_t *sl = g_it;
  char (*ss)[24] = g_sub;
  static const char *slot_names[SAVEAREA_MAX] = {"SLOT 0", "SLOT 1", "SLOT 2", "SLOT 3", "SLOT 4", "SLOT 5", "SLOT 6"};
  for (int i = 0; i < SAVEAREA_MAX; i++) {
    sl[i].label = slot_names[i];
    sl[i].sub = ss[i];
    ss[i][0] = 0;
    if (i == 0) aa_cat(ss[i], "loads at boot");
    sl[i].state = 0;
  }
  int s = modal_grid("SAVE CALIBRATION", "BACK = use without saving", sl, SAVEAREA_MAX, 4, 2, 0, 0, 0);
  if (s >= 0) {
    aa_port_cal_save(s);
    char t[24];
    aa_cat(aa_cat(t, "Saved to slot "), slot_names[s] + 5);
    message("CALIBRATION", "Done", t, 1500);
  } else {
    message("CALIBRATION", "Done", "not saved - lost at power off", 1800);
  }
  enter_screen(st.screen);
}

//------------------------------------------------------------------------------
// L-network matching
//------------------------------------------------------------------------------
static void draw_component(int x, int y, bool is_l, bool vertical) {
  // compact symbols, 24 px long: L = three bumps, C = two plates
  pixel_t c = aa_col.text;
  if (!vertical) {
    if (is_l) {
      for (int i = 0; i < 3; i++) {
        gfx_fill(x + i * 8 + 1, y - 4, 6, 2, c);
        gfx_fill(x + i * 8, y - 3, 1, 4, c);
        gfx_fill(x + i * 8 + 7, y - 3, 1, 4, c);
      }
    } else {
      gfx_fill(x, y, 9, 2, c);
      gfx_fill(x + 9, y - 7, 2, 16, c);
      gfx_fill(x + 14, y - 7, 2, 16, c);
      gfx_fill(x + 16, y, 8, 2, c);
    }
  } else {
    if (is_l) {
      for (int i = 0; i < 3; i++) {
        gfx_fill(x + 3, y + i * 8 + 1, 2, 6, c);
        gfx_fill(x, y + i * 8, 4, 1, c);
        gfx_fill(x, y + i * 8 + 7, 4, 1, c);
      }
    } else {
      gfx_fill(x, y, 2, 9, c);
      gfx_fill(x - 7, y + 9, 16, 2, c);
      gfx_fill(x - 7, y + 14, 16, 2, c);
      gfx_fill(x, y + 16, 2, 8, c);
    }
  }
}

static void draw_ground(int x, int y) {
  gfx_fill(x - 7, y, 16, 2, aa_col.dim);
  gfx_fill(x - 4, y + 4, 10, 2, aa_col.dim);
  gfx_fill(x - 1, y + 8, 4, 2, aa_col.dim);
}

static void draw_match_box(int x, int y, int w, int h, int num, const aa_lmatch_t *m, float f) {
  char b[24], *p;
  bool s_cap = false, p_cap = false;
  float sv = m->xs != 0.0f ? aa_x_to_lc(m->xs, f, &s_cap) : 0.0f;
  float pv = m->bp != 0.0f ? aa_b_to_lc(m->bp, f, &p_cap) : 0.0f;
  bool has_s = m->xs > 0.01f || m->xs < -0.01f;
  bool has_p = m->bp > 1e-6f || m->bp < -1e-6f;
  gfx_fill(x, y, w, h, aa_col.panel);
  b[0] = '#'; b[1] = '1' + num; b[2] = ' '; b[3] = 0;
  const char *kind = "";
  if (has_s && has_p) kind = (!s_cap && p_cap) ? "low-pass" : ((s_cap && !p_cap) ? "high-pass" : "");
  else if (has_s) kind = "series only";
  aa_cat(b + 3, kind);
  gfx_text_box(x + 6, y + 2, w - 12, FNT_S->height, b, FNT_S, aa_col.accent, aa_col.panel, AL_LEFT);
  // schematic: TX left, ANT right
  int yl = y + 26, xl = x + 30, xr = x + w - 36;
  gfx_text_box(x + 6, yl - 6, 22, FNT_S->height, "TX", FNT_S, aa_col.dim, aa_col.panel, AL_LEFT);
  gfx_text_box(xr + 4, yl - 6, 30, FNT_S->height, "ANT", FNT_S, aa_col.dim, aa_col.panel, AL_LEFT);
  bool shunt_left = m->topology == AA_LM_SHUNT_AT_SRC;
  int xs = x + w / 2 - 12;
  int xp = shunt_left ? xl + 16 : xr - 16;
  if (has_s) {
    gfx_fill(xl, yl, xs - xl, 2, aa_col.text);
    draw_component(xs, yl, !s_cap, false);
    gfx_fill(xs + 24, yl, xr - xs - 24, 2, aa_col.text);
  } else gfx_fill(xl, yl, xr - xl, 2, aa_col.text);
  if (has_p) {
    gfx_fill(xp - 1, yl - 1, 4, 4, aa_col.text);
    gfx_fill(xp, yl, 2, 4, aa_col.text);
    draw_component(xp, yl + 4, !p_cap, true);
    gfx_fill(xp, yl + 28, 2, 2, aa_col.text);
    draw_ground(xp, yl + 30);
  }
  // values
  int ty = y + h - 2 * FNT_M->height - 4;
  b[0] = 0;
  if (has_s) { p = aa_cat(b, "series "); aa_fmt_si(p, sv, 3, s_cap ? "F" : "H"); }
  gfx_text_box(x + 6, ty, w - 12, FNT_M->height, b, FNT_M, aa_col.text, aa_col.panel, AL_CENTER);
  b[0] = 0;
  if (has_p) { p = aa_cat(b, "shunt "); p = aa_fmt_si(p, pv, 3, p_cap ? "F" : "H"); aa_cat(p, shunt_left ? " at TX" : " at ANT"); }
  gfx_text_box(x + 6, ty + FNT_M->height, w - 12, FNT_M->height, b, FNT_M, aa_col.text, aa_col.panel, AL_CENTER);
}

static void match_screen(void) {
  if (!st.data_ok) return;
  float f = cursor_freq();
  float r, x;
  aa_gamma_to_z(measured[0][st.cursor], &r, &x);
  float r0 = zref();
  aa_lmatch_t m[4];
  bool no_need;
  int n = aa_lmatch(r, x, r0, m, &no_need);
  char b[48], *p;
  gfx_clear(aa_col.bg);
  p = aa_cat(b, "L-MATCH  ");
  aa_fmt_freq(p, f, 4, true);
  p = aa_cat(b + 30, "to ");
  p = aa_fmt_fixed(p, r0, 0);
  aa_cat(p, " " AA_S_OHM);
  modal_title(b, b + 30);
  p = aa_cat(b, "Load Z = ");
  fmt_z(p, r, x);
  aa_cat(b + strlen(b), " " AA_S_OHM "   SWR ");
  aa_fmt_swr(b + strlen(b), aa_swr(measured[0][st.cursor], r0));
  gfx_text_box(6, SB_H + 2, LCD_WIDTH - 12, 22, b, FNT_M, aa_col.text, aa_col.bg, AL_LEFT);
  int top = SB_H + 26, bw = LCD_WIDTH / 2 - 6, bh = (BAR_Y - top - 6) / 2;
  if (no_need || n == 0) {
    gfx_text_box(0, top + 40, LCD_WIDTH, 30, no_need ? "Already matched - no network needed" : "No L-network possible (R too small)", FNT_M, no_need ? aa_col.good : aa_col.bad, aa_col.bg, AL_CENTER);
  } else {
    for (int i = 0; i < n; i++)
      draw_match_box(4 + (i & 1) * (bw + 4), top + (i >> 1) * (bh + 4), bw, bh, i, &m[i], f);
  }
  gfx_button(3, BAR_Y + 3, BTN_W - 6, BAR_H - 5, "BACK", 0, BTN_FOCUS);
  gfx_text_box(BTN_W + 6, BAR_Y + 3, LCD_WIDTH - BTN_W - 12, BAR_H - 5, "Component values for the cursor frequency", FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  aa_event_t ev;
  while (1) {
    wait_event(&ev);
    if (ev.type == AA_EV_LEVER && (ev.lever & AA_LV_CLICK)) break;
    if (ev.type == AA_EV_TOUCH && ev.y >= BAR_Y && ev.x < BTN_W) {
      if (track_press(0, BAR_Y, BTN_W, BAR_H, ev.x, ev.y)) break;
    }
  }
}

static void about_screen(void) {
  char b[48], *p;
  gfx_clear(aa_col.bg);
  modal_title(AA_NAME " " AA_VERSION, "for NanoVNA-H4");
  int y = SB_H + 10;
  static const char *const lines[] = {
    "Antenna analysis firmware for the NanoVNA-H4.",
    "Built on NanoVNA-D by DiSlord (hardware drivers,",
    "DSP and calibration) and the original NanoVNA",
    "by edy555. Licensed under GPL-3.0-or-later.",
    "",
    "Lever: move cursor / tune.  Push: menu.",
    "Tap the graph to move the cursor, tap MIN SWR",
    "to follow the minimum, tap 2:1 BW to zoom in.",
  };
  for (unsigned i = 0; i < sizeof(lines) / sizeof(lines[0]); i++, y += FNT_M->height + 1)
    gfx_text_box(12, y, LCD_WIDTH - 24, FNT_M->height, lines[i], FNT_M, i < 4 ? aa_col.text : aa_col.dim, aa_col.bg, AL_LEFT);
  y += 6;
  p = aa_cat(b, "Base: NanoVNA-D ");
  aa_cat(p, aa_port_base_version());
  gfx_text_box(12, y, LCD_WIDTH - 24, FNT_S->height, b, FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  y += FNT_S->height + 2;
  p = aa_cat(b, "Calibration: ");
  if (cal_status & CALSTAT_APPLY) {
    p = aa_fmt_freq(p, (float)cal_frequency0, 3, true);
    p = aa_cat(p, " - ");
    p = aa_fmt_freq(p, (float)cal_frequency1, 3, true);
    p = aa_cat(p, ", ");
    p = aa_fmt_u(p, cal_sweep_points);
    p = aa_cat(p, " pts");
    if (lastsaveid != NO_SAVE_SLOT) { p = aa_cat(p, ", slot "); *p++ = '0' + lastsaveid; *p = 0; }
  } else aa_cat(p, "none");
  gfx_text_box(12, y, LCD_WIDTH - 24, FNT_S->height, b, FNT_S, aa_col.dim, aa_col.bg, AL_LEFT);
  gfx_button(3, BAR_Y + 3, BTN_W - 6, BAR_H - 5, "BACK", 0, BTN_FOCUS);
  aa_event_t ev;
  do { wait_event(&ev); } while (!(ev.type == AA_EV_TOUCH || (ev.lever & AA_LV_CLICK)));
}

//==============================================================================
// Drawing entry point
//==============================================================================
static void draw_main(uint8_t d) {
  switch (st.screen) {
    case SCR_SWR: case SCR_RX: case SCR_SMITH:
      if (d & D_MAIN) render_graph_region(0, GR_W);
      else if ((d & D_CURSOR) && st.data_ok) draw_graph_cursor_update();
      if (d & (D_MAIN | D_CLEAR)) gfx_fill(GR_W, MAIN_Y, PAN_X - GR_W, MAIN_H, aa_col.bg);
      if (d & (D_PANEL | D_CURSOR | D_MAIN)) {
        if (st.screen == SCR_SWR) panel_swr();
        else if (st.screen == SCR_RX) panel_rx();
        else panel_smith();
      }
      break;
    case SCR_METER:
      if (d & (D_MAIN | D_PANEL | D_CURSOR)) draw_meter(d);
      break;
    case SCR_MULTI:
      if (d & (D_MAIN | D_PANEL)) { draw_multi_chart(); draw_multi_detail(); }
      break;
    case SCR_TDR:
      if (d & D_MAIN) gfx_render(0, MAIN_Y, GR_W, MAIN_H, aa_col.bg, tile_tdr);
      else if (d & D_CURSOR) {
        int x = dist_to_x(st.cursor * tdr.m_per_bin), o = dist_to_x(st.old_cursor * tdr.m_per_bin);
        int x0 = clampi((x < o ? x : o) - 4, 0, GR_W), x1 = clampi((x > o ? x : o) + 5, 0, GR_W);
        gfx_render(x0, MAIN_Y, x1 - x0, MAIN_H, aa_col.bg, tile_tdr);
      }
      if (d & (D_MAIN | D_CLEAR)) gfx_fill(GR_W, MAIN_Y, PAN_X - GR_W, MAIN_H, aa_col.bg);
      if (d & (D_PANEL | D_CURSOR | D_MAIN)) panel_tdr();
      break;
  }
}

void aa_draw(void) {
  if (!aa_active) return;
  uint32_t now = aa_port_ms();
  if (now - st.vbat_t > 3000 || st.vbat_t == 0) {
    st.vbat_t = now ? now : 1;
    int v = aa_port_vbat_mv();
    if (v / 10 != st.vbat / 10) { st.vbat = v; st.dirty |= D_STATUS; }
  }
  uint8_t d = st.dirty;
  if (!d) return;
  st.dirty = 0;
  if (d & D_CLEAR) { gfx_clear(aa_col.bg); d |= D_ALL; }
  if (d & D_STATUS) draw_status();
  if (d & D_BAR) draw_bar();
  draw_main(d);
  if (st.pending & PEND_SAVE) {
    st.pending &= ~PEND_SAVE;
    char n1[32], n2[32];
    int r1 = aa_port_sd_save(1, n2, sizeof(n2));   // screenshot first, screen is clean
    int r2 = aa_port_sd_save(0, n1, sizeof(n1));
    if (r1 == 0 && r2 == 0) message("SAVED TO SD CARD", n1, n2, 2500);
    else message("SD CARD", "Save failed", "card missing or full?", 2500);
    aa_port_input_done();
  }
}

void aa_request_redraw(void) {
  st.dirty |= D_ALL;
}

//==============================================================================
// Live screen input
//==============================================================================
static void lever_cursor(uint16_t status) {
  int count = 0;
  do {
    int d = (status & AA_LV_UP) ? 1 : ((status & AA_LV_DOWN) ? -1 : 0);
    if (!d) break;
    int step = 1;
    if (count > 10) step = npts / 50 + 1;
    if (count > 30) step = npts / 20 + 1;
    st.follow = 0;
    cursor_set(st.cursor + d * step);
    aa_draw();
    count++;
  } while ((status = aa_port_lever_repeat()) != 0);
}

static void meter_tune(int dir) {
  uint32_t s = step_tab[st.meter_step];
  uint32_t f = st.meter_f;
  f = (f / s) * s;                    // snap to the step grid
  if (dir > 0) f += s;
  else if (f > s + AA_F_MIN) f -= (st.meter_f % s) ? 0 : s;
  if (f < AA_F_MIN) f = AA_F_MIN;
  if (f > AA_F_MAX) f = AA_F_MAX;
  st.meter_f = f;
  meter_ok = false;
  set_range(f, f, SWEEP_POINTS_MIN);
  save_state();
}

void aa_on_lever(uint16_t status) {
  if (!aa_active) return;
  if (status & AA_LV_CLICK) {
    menu_screen();
    return;
  }
  switch (st.screen) {
    case SCR_METER:
      do {
        if (!(status & (AA_LV_UP | AA_LV_DOWN))) break;
        meter_tune((status & AA_LV_UP) ? 1 : -1);
        st.dirty |= D_PANEL;
        aa_draw();
      } while ((status = aa_port_lever_repeat()) != 0);
      break;
    case SCR_MULTI:
      if (!mb.count) break;
      if (status & AA_LV_UP) mb.sel = (mb.sel + 1) % mb.count;
      if (status & AA_LV_DOWN) mb.sel = (mb.sel + mb.count - 1) % mb.count;
      st.dirty |= D_MAIN | D_BAR;
      break;
    default:
      if (st.data_ok) lever_cursor(status);
      break;
  }
}

static int bar_press(int x, int y) {
  int i = x / BTN_W;
  if (i >= BTN_N) return -1;
  bar_labels();
  aa_item_t *it = bar_it;
  if (!it[i].label || !*it[i].label) return -1;
  draw_bar_btn(i, BTN_PRESSED);
  bool ok = track_press(i * BTN_W, BAR_Y, BTN_W, BAR_H, x, y);
  draw_bar_btn(i, 0);
  return ok ? i : -1;
}

static void toggle_hold(void) {
  bool run = !aa_port_sweep_running();
  if (run) {
    // re-apply the range in case a PC program changed the sweep while held
    switch (st.screen) {
      case SCR_METER: set_range(st.meter_f, st.meter_f, SWEEP_POINTS_MIN); break;
      case SCR_MULTI: multi_start_band(); break;
      case SCR_TDR:   tdr_start(); break;
      default:        set_range(st.g_start, st.g_stop, graph_points()); break;
    }
  }
  aa_port_sweep_run(run);
  st.dirty |= D_STATUS | D_BAR | D_MAIN;
}

static void zoom(int dir) {
  uint32_t span = st.g_stop - st.g_start;
  uint32_t c = st.data_ok ? (uint32_t)cursor_freq() : st.g_start + span / 2;
  if (!st.follow && st.data_ok) st.cursor_f = cursor_freq();
  if (dir > 0) span /= 2; else span = span > AA_F_MAX / 2 ? AA_F_MAX : span * 2;
  if (span < 2000) span = 2000;
  uint32_t s = c > span / 2 + AA_F_MIN ? c - span / 2 : AA_F_MIN;
  graph_set_range(s, s + span);
}

static void auto_zoom(void) {
  if (!st.data_ok || an.min_idx < 0) return;
  uint32_t span = st.g_stop - st.g_start;
  uint32_t c = (uint32_t)an.min_freq;
  if (an.min_edge) {
    // minimum at the edge: slide the window toward it
    c = an.min_edge == 1 ? st.g_start : st.g_stop;
  } else if (an.bw_hi > an.bw_lo && !an.bw_clip) {
    span = (uint32_t)(2.5f * (an.bw_hi - an.bw_lo));
  } else {
    span /= 3;
  }
  if (span < 2000) span = 2000;
  uint32_t s = c > span / 2 + AA_F_MIN ? c - span / 2 : AA_F_MIN;
  st.follow = 1;
  graph_set_range(s, s + span);
}

static void touch_graph(int x, int y) {
  int16_t tx = x, ty = y;
  if (st.screen != SCR_SMITH && x < PL_X - 2 && st.screen == SCR_SWR) {
    // y-axis labels: cycle SWR scale
    track_press(0, PL_Y, PL_X, PL_H, tx, ty);
    st.swr_scale = (st.swr_scale + 1) % 5;
    compute_coords();
    save_state();
    st.dirty |= D_MAIN;
    return;
  }
  st.follow = 0;
  do {
    int idx;
    if (st.screen == SCR_SMITH) {
      int best = 0x7FFFFFFF; idx = st.cursor;
      for (int i = 0; i < npts; i++) {
        int dx = ya[i] - tx, dy = yb[i] - ty, d2 = dx * dx + dy * dy;
        if (d2 < best) { best = d2; idx = i; }
      }
    } else idx = x_to_idx(tx);
    cursor_set(idx);
    aa_draw();
  } while (aa_port_touch_held(&tx, &ty));
}

static void touch_panel_swr(int x, int y) {
  int16_t tx = x, ty = y;
  track_press(PAN_X, MAIN_Y, PAN_W, MAIN_H, tx, ty);
  if (y < MAIN_Y + 62) {            // MIN SWR block: follow the minimum
    st.follow = 1;
    if (an.min_idx >= 0) cursor_set(an.min_idx);
  } else if (y < MAIN_Y + 112) {    // bandwidth block: zoom to the resonance
    auto_zoom();
  } else if (y < MAIN_Y + 146) {    // tuning hint: set target frequency
    float f;
    if (keypad("TARGET FREQUENCY (0 = band centre)", KP_FREQ, 0, &f)) {
      st.target = kp_hz;
      save_state();
    }
    modal_finish();
  } else {                          // cursor block: L-match at cursor
    match_screen();
    modal_finish();
  }
}

static void touch_meter(int x, int y) {
  int16_t tx = x, ty = y;
  if (y < MT_FY + FNT_L->height + 4) {
    track_press(0, MAIN_Y, LCD_WIDTH, 40, tx, ty);
    if (x > 300) { st.meter_step = (st.meter_step + 1) % 6; st.dirty |= D_PANEL | D_BAR; save_state(); return; }
    float f;
    if (keypad("METER FREQUENCY", KP_FREQ, 0, &f) && kp_hz >= AA_F_MIN && kp_hz <= AA_F_MAX) {
      st.meter_f = kp_hz;
      meter_ok = false;
      set_range(st.meter_f, st.meter_f, SWEEP_POINTS_MIN);
      save_state();
    }
    modal_finish();
  }
}

static void touch_multi(int x, int y) {
  int16_t tx = x, ty = y;
  if (!mb.count || y > BAR_Y) return;
  int cw = mb_col_w(), x0 = (LCD_WIDTH - cw * mb.count) / 2;
  int i = (x - x0) / cw;
  if (i < 0 || i >= mb.count) return;
  track_press(0, MAIN_Y, LCD_WIDTH, MAIN_H, tx, ty);
  if (i == mb.sel) {               // second tap opens the band
    st.last_graph = SCR_SWR;
    select_band(mb.idx[mb.sel]);
    enter_screen(SCR_SWR);
    return;
  }
  mb.sel = i;
  st.dirty |= D_MAIN | D_BAR;
}

static void touch_tdr(int x, int y) {
  int16_t tx = x, ty = y;
  if (x >= GR_W || !tdr_ok) return;
  st.follow = 0;
  do {
    float range = tdr.m_per_bin * (tdr.points - 1);
    int idx = (int)((tx - PL_X) * range / (PL_W - 1) / tdr.m_per_bin + 0.5f);
    idx = clampi(idx, 0, tdr.points - 1);
    if (idx != st.cursor) { st.old_cursor = st.cursor; st.cursor = idx; st.dirty |= D_CURSOR; }
    aa_draw();
  } while (aa_port_touch_held(&tx, &ty));
}

static void cable_picker(void) {
  aa_item_t *it = g_it;
  char (*sub)[24] = g_sub;
  for (int i = 0; i < CABLE_N; i++) {
    it[i].label = cables[i].name;
    aa_fmt_fixed(sub[i], cables[i].vf / 100.0f, 2);
    it[i].sub = sub[i];
    it[i].state = cables[i].vf == current_props._velocity_factor ? BTN_ON : 0;
  }
  int s = modal_grid("CABLE TYPE", "velocity factor", it, CABLE_N, 4, 3, 0, 0, 0);
  if (s >= 0) current_props._velocity_factor = cables[s].vf;
  tdr_start();
  modal_finish();
}

static void bar_action(int b) {
  switch (st.screen) {
    case SCR_SWR: case SCR_RX: case SCR_SMITH:
      switch (b) {
        case 0: band_picker(); break;
        case 1: enter_screen(st.screen == SCR_SMITH ? SCR_SWR : st.screen + 1); break;
        case 2: zoom(-1); break;
        case 3: zoom(1); break;
        case 4: toggle_hold(); break;
        case 5: menu_screen(); break;
      }
      break;
    case SCR_METER:
      switch (b) {
        case 0: touch_meter(10, MT_FY + 4); break;
        case 1: meter_tune(-1); st.dirty |= D_PANEL; break;
        case 2: meter_tune(1); st.dirty |= D_PANEL; break;
        case 3: st.meter_step = (st.meter_step + 1) % 6; st.dirty |= D_PANEL | D_BAR; save_state(); break;
        case 4: toggle_hold(); break;
        case 5: back_to_graph(); break;
      }
      break;
    case SCR_MULTI:
      switch (b) {
        case 0: multi_build(); multi_start_band(); break;
        case 1: mb.all ^= 1; multi_build(); multi_start_band(); break;
        case 2: if (mb.count) { st.last_graph = SCR_SWR; select_band(mb.idx[mb.sel]); enter_screen(SCR_SWR); } break;
        case 4: toggle_hold(); break;
        case 5: back_to_graph(); break;
      }
      break;
    case SCR_TDR:
      switch (b) {
        case 0: cable_picker(); break;
        case 1: {
          float v;
          if (keypad("VELOCITY FACTOR (0.10 - 1.00)", KP_NUMBER, 0, &v)) {
            if (v > 1.0f) v /= 100.0f;           // allow 66 for 0.66
            if (v >= 0.1f && v <= 1.0f) current_props._velocity_factor = (uint8_t)(v * 100.0f + 0.5f);
          }
          tdr_start();
          modal_finish();
          break;
        }
        case 2: st.tdr_range = (st.tdr_range + 1) & 7; save_state(); tdr_start(); break;
        case 4: toggle_hold(); break;
        case 5: back_to_graph(); break;
      }
      break;
  }
}

void aa_on_touch(int x, int y) {
  if (!aa_active) return;
  if (y >= BAR_Y) {
    int b = bar_press(x, y);
    if (b >= 0) bar_action(b);
    return;
  }
  if (y < SB_H) {
    int16_t tx = x, ty = y;
    track_press(0, 0, LCD_WIDTH, SB_H, tx, ty);
    if (x >= 340 && x < 404) { cal_wizard(); modal_finish(); }
    else if (IS_GRAPH(st.screen) && x < 242) band_picker();
    else if (x >= 298 && x < 340) toggle_hold();
    return;
  }
  switch (st.screen) {
    case SCR_SWR: case SCR_RX: case SCR_SMITH:
      if (x < GR_W) { if (st.data_ok || x < PL_X) touch_graph(x, y); }
      else if (st.data_ok) {
        if (st.screen == SCR_SWR) touch_panel_swr(x, y);
        else { int16_t tx = x, ty = y; track_press(PAN_X, MAIN_Y, PAN_W, MAIN_H, tx, ty); match_screen(); modal_finish(); }
      }
      break;
    case SCR_METER: touch_meter(x, y); break;
    case SCR_MULTI: touch_multi(x, y); break;
    case SCR_TDR:   touch_tdr(x, y); break;
  }
}

bool aa_s11_only(void) {
  if (st.screen == SCR_TDR) return true;
  return !(config._reserved[0] & AA_CFG_BOTH_CH);
}

//==============================================================================
// Init / mode switching
//==============================================================================
void aa_enter(void) {
  aa_active = 1;
  gfx_set_theme(config._reserved[0] & AA_CFG_DAYLIGHT);
  st.dirty = D_ALL;
  enter_screen(IS_GRAPH(st.screen) ? st.screen : st.last_graph);
  aa_port_sweep_run(true);
}

void aa_init(void) {
  memset(&st, 0, sizeof(st));
  st.swr_scale = 2;
  st.meter_step = 2;
  st.tdr_range = 3;
  st.wide = 1;
  st.meter_f = 14200000;
  gfx_set_theme(config._reserved[0] & AA_CFG_DAYLIGHT);
  if (!load_state()) {
    // first start: 20 m band
    int b = aa_band_match(region(), 14000000, 14350000);
    const aa_band_t *bp = b >= 0 ? aa_band_get(region(), b) : 0;
    if (bp) aa_band_range(bp, true, &st.g_start, &st.g_stop);
    else { st.g_start = 13500000; st.g_stop = 14850000; }
    st.last_graph = SCR_SWR;
  }
  st.screen = st.last_graph;
  st.follow = 1;
  st.dirty = D_ALL;
  if (config._reserved[0] & AA_CFG_BOOT_CLASSIC) {
    aa_active = 0;
    return;
  }
  aa_active = 1;
  set_range(st.g_start, st.g_stop, graph_points());
}
