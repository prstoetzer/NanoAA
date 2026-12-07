/*
 * NanoAA - number formatting
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors. GPL-3.0-or-later.
 */
#include "aa_fmt.h"
#include "aa_core.h"

#ifndef AA_HOST
#pragma GCC optimize ("Os")
#endif

char *aa_cat(char *p, const char *s) {
  while (*s) *p++ = *s++;
  *p = 0;
  return p;
}

char *aa_fmt_u(char *p, uint32_t v) {
  char tmp[11];
  int n = 0;
  do { tmp[n++] = '0' + v % 10; v /= 10; } while (v);
  while (n) *p++ = tmp[--n];
  *p = 0;
  return p;
}

char *aa_fmt_i(char *p, int32_t v) {
  if (v < 0) { *p++ = '-'; v = -v; }
  return aa_fmt_u(p, (uint32_t)v);
}

static const uint32_t pow10_tab[7] = {1, 10, 100, 1000, 10000, 100000, 1000000};

char *aa_fmt_fixed(char *p, float v, int dec) {
  if (v != v) return aa_cat(p, "--");
  if (dec < 0) dec = 0;
  if (dec > 6) dec = 6;
  if (v < 0.0f) { *p++ = '-'; v = -v; }
  if (v > 4.0e9f / (float)pow10_tab[dec]) return aa_cat(p, AA_S_INF);
  uint32_t scale = pow10_tab[dec];
  uint32_t iv = (uint32_t)(v * (float)scale + 0.5f);
  p = aa_fmt_u(p, iv / scale);
  if (dec) {
    *p++ = '.';
    uint32_t frac = iv % scale;
    for (int i = dec - 1; i >= 0; i--) *p++ = '0' + (frac / pow10_tab[i]) % 10;
    *p = 0;
  }
  return p;
}

char *aa_fmt_signed(char *p, float v, int dec) {
  if (v >= 0.0f) *p++ = '+';
  return aa_fmt_fixed(p, v, dec);
}

char *aa_fmt_freq(char *p, float hz, int dec, bool unit) {
  const char *u;
  float v;
  if (hz >= 1.0e9f)      { v = hz * 1.0e-9f; u = " GHz"; }
  else if (hz >= 1.0e6f) { v = hz * 1.0e-6f; u = " MHz"; }
  else                   { v = hz * 1.0e-3f; u = " kHz"; }
  p = aa_fmt_fixed(p, v, dec);
  return unit ? aa_cat(p, u) : p;
}

int aa_freq_auto_dec(float span, float f) {
  // unit scale used by aa_fmt_freq
  float unit = f >= 1.0e9f ? 1.0e9f : (f >= 1.0e6f ? 1.0e6f : 1.0e3f);
  float res = span / 500.0f / unit;   // wanted resolution in display units
  int dec = 0;
  while (dec < 6 && res < 0.95f) { res *= 10.0f; dec++; }
  if (dec < 1 && unit > 1.0e3f) dec = 1;
  return dec;
}

char *aa_fmt_mhz(char *p, float hz, int dec) {
  return aa_fmt_fixed(p, hz * 1.0e-6f, dec);
}

char *aa_fmt_si(char *p, float v, int sig, const char *unit) {
  static const char prefix[] = {'p', 'n', AA_S_MICRO[0], 'm', 0, 'k', 'M', 'G'};
  if (v != v) return aa_cat(p, "--");
  if (v < 0.0f) { *p++ = '-'; v = -v; }
  int e = 4;  // index of no prefix
  if (v != 0.0f) {
    while (v >= 999.5f && e < 7) { v *= 1.0e-3f; e++; }
    while (v < 0.9995f && e > 0) { v *= 1.0e3f; e--; }
  }
  int dec = sig - 1;
  if (v >= 9.995f) dec--;
  if (v >= 99.95f) dec--;
  if (dec < 0) dec = 0;
  p = aa_fmt_fixed(p, v, dec);
  *p++ = ' ';
  if (prefix[e]) *p++ = prefix[e];
  return aa_cat(p, unit);
}

char *aa_fmt_len(char *p, float m, bool feet, int dec) {
  if (feet) { p = aa_fmt_fixed(p, m * 3.2808399f, dec); return aa_cat(p, " ft"); }
  p = aa_fmt_fixed(p, m, dec);
  return aa_cat(p, " m");
}

char *aa_fmt_swr(char *p, float swr) {
  if (swr >= AA_SWR_INF) return aa_cat(p, AA_S_INF);
  return aa_fmt_fixed(p, swr, swr < 9.995f ? 2 : 1);
}
