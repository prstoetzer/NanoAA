/*
 * NanoAA - graphics layer: themes, bitmap fonts, widgets and a tile
 * renderer that draws flicker-free regions through the LCD DMA buffers.
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors. GPL-3.0-or-later.
 */
#pragma once
#include "aa_port.h"

typedef struct {
  uint8_t height, first, last;
  const uint16_t *offs;
  const uint8_t  *width;
  const uint8_t  *bits;
} aa_font_t;

extern const aa_font_t aa_font_s, aa_font_m, aa_font_l, aa_font_xl;
#define FNT_S  (&aa_font_s)
#define FNT_M  (&aa_font_m)
#define FNT_L  (&aa_font_l)
#define FNT_XL (&aa_font_xl)

typedef struct {
  pixel_t bg, panel, panel2, line, grid, grid2, axis;
  pixel_t text, dim, accent, good, warn, bad;
  pixel_t swr, r, x, z, ref, band, thr, cursor, marker;
  pixel_t btn, btn_edge, btn_text, btn_on, btn_on_text, btn_press;
} aa_theme_t;
extern aa_theme_t aa_col;
void gfx_set_theme(bool daylight);
pixel_t gfx_swr_color(float swr);        // green / amber / red rating

// ---- direct drawing ----------------------------------------------------------
#define AL_LEFT   0
#define AL_CENTER 1
#define AL_RIGHT  2
void gfx_fill(int x, int y, int w, int h, pixel_t c);
void gfx_frame(int x, int y, int w, int h, pixel_t c);
void gfx_clear(pixel_t c);
int  gfx_text_width(const aa_font_t *f, const char *s);
int  gfx_text(int x, int y, const char *s, const aa_font_t *f, pixel_t fg, pixel_t bg);
// text in a box: fills the box around the text, so redraws never flicker
void gfx_text_box(int x, int y, int w, int h, const char *s, const aa_font_t *f,
                  pixel_t fg, pixel_t bg, uint8_t align);
// label (small, dim) above a value line inside one box
void gfx_label_value(int x, int y, int w, const char *label, const char *value,
                     const aa_font_t *vf, pixel_t vcol, pixel_t bg);

#define BTN_NORMAL  0
#define BTN_PRESSED 1
#define BTN_ON      2
#define BTN_FOCUS   4
#define BTN_DISABLED 8
#define BTN_BIG      16      // large font label
void gfx_button(int x, int y, int w, int h, const char *label, const char *sub, uint8_t state);

// ---- tile renderer -----------------------------------------------------------
typedef void (*gfx_tile_fn)(void);
// render region tile by tile; fn() draws into the current tile using t_* helpers
void gfx_render(int x, int y, int w, int h, pixel_t bg, gfx_tile_fn fn);
extern pixel_t *t_buf;
extern int t_x, t_y, t_w, t_h;            // current tile in screen coordinates

void t_pixel(int x, int y, pixel_t c);
void t_fill(int x, int y, int w, int h, pixel_t c);
void t_hline(int x0, int x1, int y, pixel_t c, uint8_t dash);   // dash: 0 solid, else on/off pattern length
void t_vline(int x, int y0, int y1, pixel_t c, uint8_t dash);
void t_line(int x0, int y0, int x1, int y1, pixel_t c);
void t_line_thick(int x0, int y0, int x1, int y1, pixel_t c);
int  t_text(int x, int y, const char *s, const aa_font_t *f, pixel_t c);
void t_text_shadow(int x, int y, const char *s, const aa_font_t *f, pixel_t c, pixel_t sh);
void t_disc(int cx, int cy, int r, pixel_t c);
void t_ring(int cx, int cy, int r, pixel_t c);
void t_triangle(int cx, int cy, int size, bool up, pixel_t c);
static inline bool t_hits(int x, int y, int w, int h) {
  return x < t_x + t_w && y < t_y + t_h && x + w > t_x && y + h > t_y;
}
