/*
 * NanoAA - graphics layer
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors. GPL-3.0-or-later.
 */
#include <string.h>
#include "aa_gfx.h"

#ifndef AA_HOST
#pragma GCC optimize ("O2")
#endif

#define TILE_PIX   (CELLWIDTH * CELLHEIGHT)   // pixels in one DMA half buffer
#define TILE_W     CELLWIDTH
#define TILE_H     CELLHEIGHT

aa_theme_t aa_col;

static const aa_theme_t theme_dark = {
  .bg        = RGBHEX(0x000000), .panel   = RGBHEX(0x0E1620), .panel2  = RGBHEX(0x16212D),
  .line      = RGBHEX(0x2B3A4A), .grid    = RGBHEX(0x26313C), .grid2   = RGBHEX(0x3A4856),
  .axis      = RGBHEX(0x8C99A6),
  .text      = RGBHEX(0xFFFFFF), .dim     = RGBHEX(0x8FA0B0), .accent  = RGBHEX(0x39A8FF),
  .good      = RGBHEX(0x34D058), .warn    = RGBHEX(0xFFC21A), .bad     = RGBHEX(0xFF4D4D),
  .swr       = RGBHEX(0xFFE135), .r       = RGBHEX(0x3EE07A), .x       = RGBHEX(0xFF5FD2),
  .z         = RGBHEX(0x7FB2FF), .ref     = RGBHEX(0x7D8794), .band    = RGBHEX(0x0F2B1A),
  .thr       = RGBHEX(0xFF8C1A), .cursor  = RGBHEX(0x22E5FF), .marker  = RGBHEX(0xFF4D4D),
  .btn       = RGBHEX(0x1B2733), .btn_edge= RGBHEX(0x3C4D5E), .btn_text= RGBHEX(0xFFFFFF),
  .btn_on    = RGBHEX(0x39A8FF), .btn_on_text = RGBHEX(0x000000), .btn_press = RGBHEX(0x5C7A96),
};

static const aa_theme_t theme_day = {
  .bg        = RGBHEX(0xFFFFFF), .panel   = RGBHEX(0xEEF2F6), .panel2  = RGBHEX(0xE2E8EF),
  .line      = RGBHEX(0xB8C4D0), .grid    = RGBHEX(0xD5DDE5), .grid2   = RGBHEX(0xA9B6C3),
  .axis      = RGBHEX(0x404C58),
  .text      = RGBHEX(0x000000), .dim     = RGBHEX(0x55626F), .accent  = RGBHEX(0x0060C0),
  .good      = RGBHEX(0x008A2E), .warn    = RGBHEX(0xB07000), .bad     = RGBHEX(0xD00000),
  .swr       = RGBHEX(0x0040FF), .r       = RGBHEX(0x008A2E), .x       = RGBHEX(0xC0007A),
  .z         = RGBHEX(0x5060A0), .ref     = RGBHEX(0x9AA4AE), .band    = RGBHEX(0xDDF3E2),
  .thr       = RGBHEX(0xE06000), .cursor  = RGBHEX(0xE00000), .marker  = RGBHEX(0xD00000),
  .btn       = RGBHEX(0xE4EAF0), .btn_edge= RGBHEX(0x9AA8B6), .btn_text= RGBHEX(0x000000),
  .btn_on    = RGBHEX(0x0060C0), .btn_on_text = RGBHEX(0xFFFFFF), .btn_press = RGBHEX(0xA8BCD0),
};

void gfx_set_theme(bool daylight) {
  aa_col = daylight ? theme_day : theme_dark;
}

pixel_t gfx_swr_color(float swr) {
  if (swr <= 1.5f) return aa_col.good;
  if (swr <= 2.0f) return aa_col.warn;
  return aa_col.bad;
}

//------------------------------------------------------------------------------
// direct drawing
//------------------------------------------------------------------------------
void gfx_fill(int x, int y, int w, int h, pixel_t c) {
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > LCD_WIDTH) w = LCD_WIDTH - x;
  if (y + h > LCD_HEIGHT) h = LCD_HEIGHT - y;
  if (w <= 0 || h <= 0) return;
  background_color = c;
  lcd_fill(x, y, w, h);
}

void gfx_frame(int x, int y, int w, int h, pixel_t c) {
  gfx_fill(x, y, w, 1, c);
  gfx_fill(x, y + h - 1, w, 1, c);
  gfx_fill(x, y + 1, 1, h - 2, c);
  gfx_fill(x + w - 1, y + 1, 1, h - 2, c);
}

void gfx_clear(pixel_t c) {
  gfx_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, c);
}

static inline uint8_t glyph_w(const aa_font_t *f, uint8_t ch) {
  if (ch < f->first || ch > f->last) return 0;
  return f->width[ch - f->first];
}

int gfx_text_width(const aa_font_t *f, const char *s) {
  int w = 0;
  while (*s) w += glyph_w(f, (uint8_t)*s++);
  return w;
}

// Render text as column chunks straight into the DMA half buffers
int gfx_text(int x, int y, const char *s, const aa_font_t *f, pixel_t fg, pixel_t bg) {
  const int H = f->height;
  int chunk = TILE_PIX / H;           // columns per chunk
  if (x >= LCD_WIDTH || y >= LCD_HEIGHT) return x;
  if (y + H > LCD_HEIGHT) return x;
  pixel_t *buf = lcd_get_cell_buffer();
  int cx = 0, x0 = x;                 // columns in current chunk, chunk start
  for (; *s; s++) {
    uint8_t ch = (uint8_t)*s;
    int w = glyph_w(f, ch);
    if (!w) continue;
    const uint8_t *bmp = f->bits + f->offs[ch - f->first];
    int bpr = (w + 7) >> 3;
    for (int col = 0; col < w; col++) {
      if (x0 + cx >= LCD_WIDTH) break;
      const uint8_t *p = bmp + (col >> 3);
      uint8_t mask = 0x80 >> (col & 7);
      pixel_t *d = buf + cx;
      for (int row = 0; row < H; row++, p += bpr, d += chunk)
        *d = (*p & mask) ? fg : bg;
      if (++cx == chunk) {
        lcd_bulk_continue(x0, y, chunk, H);
        x0 += chunk; cx = 0;
        buf = lcd_get_cell_buffer();
      }
    }
  }
  if (cx) {
    // compact rows to the actual chunk width before sending
    for (int row = 1; row < H; row++)
      memmove(buf + row * cx, buf + row * chunk, cx * sizeof(pixel_t));
    lcd_bulk_continue(x0, y, cx, H);
  }
  lcd_bulk_finish();
  return x0 + cx;
}

void gfx_text_box(int x, int y, int w, int h, const char *s, const aa_font_t *f,
                  pixel_t fg, pixel_t bg, uint8_t align) {
  int tw = gfx_text_width(f, s);
  if (tw > w) tw = w;
  int tx = x;
  if (align == AL_CENTER) tx = x + (w - tw) / 2;
  else if (align == AL_RIGHT) tx = x + w - tw;
  int ty = y + (h - f->height) / 2;
  if (ty < y) ty = y;
  if (ty > y) gfx_fill(x, y, w, ty - y, bg);
  int bottom = ty + f->height;
  if (bottom < y + h) gfx_fill(x, bottom, w, y + h - bottom, bg);
  if (tx > x) gfx_fill(x, ty, tx - x, f->height, bg);
  // draw clipped to box width
  char tmp[72];
  int n = 0, acc = 0;
  while (s[n] && n < (int)sizeof(tmp) - 1) {
    int gw = glyph_w(f, (uint8_t)s[n]);
    if (acc + gw > w) break;
    acc += gw; tmp[n] = s[n]; n++;
  }
  tmp[n] = 0;
  int end = gfx_text(tx, ty, tmp, f, fg, bg);
  if (end < x + w) gfx_fill(end, ty, x + w - end, f->height, bg);
}

void gfx_label_value(int x, int y, int w, const char *label, const char *value,
                     const aa_font_t *vf, pixel_t vcol, pixel_t bg) {
  gfx_text_box(x, y, w, FNT_S->height, label, FNT_S, aa_col.dim, bg, AL_LEFT);
  gfx_text_box(x, y + FNT_S->height, w, vf->height, value, vf, vcol, bg, AL_LEFT);
}

void gfx_button(int x, int y, int w, int h, const char *label, const char *sub, uint8_t state) {
  pixel_t face = aa_col.btn, edge = aa_col.btn_edge, txt = aa_col.btn_text;
  if (state & BTN_ON)      { face = aa_col.btn_on; txt = aa_col.btn_on_text; edge = aa_col.btn_on; }
  if (state & BTN_PRESSED) { face = aa_col.btn_press; txt = aa_col.btn_text; }
  if (state & BTN_DISABLED){ txt = aa_col.dim; }
  if (state & BTN_FOCUS)   edge = aa_col.cursor;
  // border with clipped corners
  pixel_t bg = aa_col.bg;
  gfx_fill(x, y, 2, 1, bg); gfx_fill(x + w - 2, y, 2, 1, bg);
  gfx_fill(x, y + h - 1, 2, 1, bg); gfx_fill(x + w - 2, y + h - 1, 2, 1, bg);
  gfx_fill(x, y + 1, 1, 1, bg); gfx_fill(x + w - 1, y + 1, 1, 1, bg);
  gfx_fill(x, y + h - 2, 1, 1, bg); gfx_fill(x + w - 1, y + h - 2, 1, 1, bg);
  int bw = (state & BTN_FOCUS) ? 2 : 1;
  gfx_fill(x + 2, y, w - 4, bw, edge);
  gfx_fill(x + 2, y + h - bw, w - 4, bw, edge);
  gfx_fill(x, y + 2, bw, h - 4, edge);
  gfx_fill(x + w - bw, y + 2, bw, h - 4, edge);
  if (bw == 1) {
    gfx_fill(x + 1, y + 1, 1, 1, edge); gfx_fill(x + w - 2, y + 1, 1, 1, edge);
    gfx_fill(x + 1, y + h - 2, 1, 1, edge); gfx_fill(x + w - 2, y + h - 2, 1, 1, edge);
    // inner columns: also erases the second pixel of a previous focus border
    gfx_fill(x + 1, y + 2, 1, h - 4, face); gfx_fill(x + w - 2, y + 2, 1, h - 4, face);
  }
  int ix = x + bw, iy = y + bw, iw = w - 2 * bw, ih = h - 2 * bw;
  if (bw == 1) { ix++; iw -= 2; }
  if (sub && *sub) {
    int lh = FNT_M->height, sh = FNT_S->height;
    int top = iy + (ih - lh - sh) / 2;
    gfx_fill(ix, iy, iw, top - iy, face);
    gfx_text_box(ix, top, iw, lh, label, FNT_M, txt, face, AL_CENTER);
    gfx_text_box(ix, top + lh, iw, iy + ih - top - lh, sub, FNT_S,
                 (state & BTN_ON) ? txt : aa_col.dim, face, AL_CENTER);
  } else {
    gfx_text_box(ix, iy, iw, ih, label, (state & BTN_BIG) ? FNT_L : FNT_M, txt, face, AL_CENTER);
  }
}

//------------------------------------------------------------------------------
// tile renderer
//------------------------------------------------------------------------------
pixel_t *t_buf;
int t_x, t_y, t_w, t_h;

void gfx_render(int x, int y, int w, int h, pixel_t bg, gfx_tile_fn fn) {
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > LCD_WIDTH) w = LCD_WIDTH - x;
  if (y + h > LCD_HEIGHT) h = LCD_HEIGHT - y;
  if (w <= 0 || h <= 0) return;
  uint32_t bg2 = (uint32_t)bg | ((uint32_t)bg << 16);
  for (int ty = y; ty < y + h; ty += TILE_H) {
    for (int tx = x; tx < x + w; tx += TILE_W) {
      t_buf = lcd_get_cell_buffer();
      t_x = tx; t_y = ty;
      t_w = (x + w - tx) < TILE_W ? (x + w - tx) : TILE_W;
      t_h = (y + h - ty) < TILE_H ? (y + h - ty) : TILE_H;
      uint32_t *p = (uint32_t *)t_buf;
      for (int i = 0; i < TILE_PIX / 2; i++) p[i] = bg2;
      fn();
      if (t_w < TILE_W) {
        // pack rows to the clipped width
        for (int r = 1; r < t_h; r++)
          memmove(t_buf + r * t_w, t_buf + r * TILE_W, t_w * sizeof(pixel_t));
      }
      lcd_bulk_continue(t_x, t_y, t_w, t_h);
    }
  }
  lcd_bulk_finish();
}

void t_pixel(int x, int y, pixel_t c) {
  x -= t_x; y -= t_y;
  if ((unsigned)x < (unsigned)t_w && (unsigned)y < (unsigned)t_h) t_buf[y * TILE_W + x] = c;
}

void t_fill(int x, int y, int w, int h, pixel_t c) {
  x -= t_x; y -= t_y;
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > t_w) w = t_w - x;
  if (y + h > t_h) h = t_h - y;
  if (w <= 0 || h <= 0) return;
  for (int r = 0; r < h; r++) {
    pixel_t *p = t_buf + (y + r) * TILE_W + x;
    for (int i = 0; i < w; i++) p[i] = c;
  }
}

void t_hline(int x0, int x1, int y, pixel_t c, uint8_t dash) {
  if (y < t_y || y >= t_y + t_h) return;
  if (x1 < x0) { int t = x0; x0 = x1; x1 = t; }
  int a = x0 < t_x ? t_x : x0;
  int b = x1 >= t_x + t_w ? t_x + t_w - 1 : x1;
  pixel_t *p = t_buf + (y - t_y) * TILE_W;
  for (int x = a; x <= b; x++)
    if (!dash || ((x / dash) & 1) == 0) p[x - t_x] = c;
}

void t_vline(int x, int y0, int y1, pixel_t c, uint8_t dash) {
  if (x < t_x || x >= t_x + t_w) return;
  if (y1 < y0) { int t = y0; y0 = y1; y1 = t; }
  int a = y0 < t_y ? t_y : y0;
  int b = y1 >= t_y + t_h ? t_y + t_h - 1 : y1;
  for (int y = a; y <= b; y++)
    if (!dash || ((y / dash) & 1) == 0) t_buf[(y - t_y) * TILE_W + x - t_x] = c;
}

void t_line(int x0, int y0, int x1, int y1, pixel_t c) {
  // trivial reject
  if ((x0 < t_x && x1 < t_x) || (x0 >= t_x + t_w && x1 >= t_x + t_w)) return;
  if ((y0 < t_y && y1 < t_y) || (y0 >= t_y + t_h && y1 >= t_y + t_h)) return;
  int dx = x1 - x0, dy = y1 - y0;
  int sx = dx < 0 ? -1 : 1, sy = dy < 0 ? -1 : 1;
  if (dx < 0) dx = -dx;
  if (dy < 0) dy = -dy;
  int err = dx - dy;
  int n = (dx > dy ? dx : dy) + 1;
  // clip long lines cheaply: skip while far outside on the major axis
  while (n--) {
    t_pixel(x0, y0, c);
    int e2 = 2 * err;
    if (e2 > -dy) { err -= dy; x0 += sx; }
    if (e2 <  dx) { err += dx; y0 += sy; }
  }
}

void t_line_thick(int x0, int y0, int x1, int y1, pixel_t c) {
  int dx = x1 - x0, dy = y1 - y0;
  if (dx < 0) dx = -dx;
  if (dy < 0) dy = -dy;
  t_line(x0, y0, x1, y1, c);
  if (dx >= dy) t_line(x0, y0 + 1, x1, y1 + 1, c);
  else          t_line(x0 + 1, y0, x1 + 1, y1, c);
}

int t_text(int x, int y, const char *s, const aa_font_t *f, pixel_t c) {
  const int H = f->height;
  if (y >= t_y + t_h || y + H <= t_y) return x + gfx_text_width(f, s);
  for (; *s; s++) {
    uint8_t ch = (uint8_t)*s;
    int w = glyph_w(f, ch);
    if (!w) continue;
    if (x < t_x + t_w && x + w > t_x) {
      const uint8_t *bmp = f->bits + f->offs[ch - f->first];
      int bpr = (w + 7) >> 3;
      for (int row = 0; row < H; row++) {
        int yy = y + row - t_y;
        if ((unsigned)yy >= (unsigned)t_h) continue;
        const uint8_t *p = bmp + row * bpr;
        for (int col = 0; col < w; col++) {
          int xx = x + col - t_x;
          if ((unsigned)xx >= (unsigned)t_w) continue;
          if (p[col >> 3] & (0x80 >> (col & 7))) t_buf[yy * TILE_W + xx] = c;
        }
      }
    }
    x += w;
  }
  return x;
}

void t_text_shadow(int x, int y, const char *s, const aa_font_t *f, pixel_t c, pixel_t sh) {
  t_text(x + 1, y, s, f, sh);
  t_text(x - 1, y, s, f, sh);
  t_text(x, y + 1, s, f, sh);
  t_text(x, y - 1, s, f, sh);
  t_text(x, y, s, f, c);
}

void t_disc(int cx, int cy, int r, pixel_t c) {
  if (!t_hits(cx - r, cy - r, 2 * r + 1, 2 * r + 1)) return;
  for (int dy = -r; dy <= r; dy++)
    for (int dx = -r; dx <= r; dx++)
      if (dx * dx + dy * dy <= r * r + r / 2) t_pixel(cx + dx, cy + dy, c);
}

void t_ring(int cx, int cy, int r, pixel_t c) {
  if (!t_hits(cx - r, cy - r, 2 * r + 1, 2 * r + 1)) return;
  int lo = (r - 1) * (r - 1) + (r - 1) / 2, hi = r * r + r / 2;
  for (int dy = -r; dy <= r; dy++)
    for (int dx = -r; dx <= r; dx++) {
      int d = dx * dx + dy * dy;
      if (d <= hi && d > lo) t_pixel(cx + dx, cy + dy, c);
    }
}

void t_triangle(int cx, int cy, int size, bool up, pixel_t c) {
  if (!t_hits(cx - size, cy - size, 2 * size + 1, 2 * size + 1)) return;
  for (int i = 0; i <= size; i++) {
    int y = up ? cy - size + i : cy + size - i;
    t_hline(cx - i, cx + i, y, c, 0);
  }
}
