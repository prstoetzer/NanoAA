/*
 * NanoAA - antenna analyzer firmware for NanoVNA-H4
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors
 * Kaiser window helpers adapted from NanoVNA-D (c) 2019-2024 DiSlord.
 *
 * This is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 3, or (at your option)
 * any later version.
 */
#include <string.h>
#include "aa_core.h"
#include "aa_math.h"

#ifndef AA_HOST
#pragma GCC optimize ("Os")
#endif

aa_freq_t aa_point_freq(aa_freq_t start, aa_freq_t stop, uint16_t n, uint16_t i) {
  if (n < 2 || stop <= start) return start;
  uint32_t pts  = n - 1;
  aa_freq_t span = stop - start;
  aa_freq_t delta = span / pts;
  aa_freq_t err   = span % pts;
  return start + delta * i + (pts / 2 + err * i) / pts;
}

//---------------------------------------------------------------------------
// Point math
//---------------------------------------------------------------------------
#define AA_Z_MAX  1.0e6f

void aa_gamma_to_z(const float *g, float *r, float *x) {
  float a = 1.0f - g[0];
  float d = a * a + g[1] * g[1];
  if (d < 1.0e-12f) { *r = AA_Z_MAX; *x = 0.0f; return; }
  float k = AA_Z0 / d;
  *r = k * (1.0f - g[0] * g[0] - g[1] * g[1]);
  *x = k * 2.0f * g[1];
}

float aa_gamma_mag(const float *g) {
  return aa_sqrtf(g[0] * g[0] + g[1] * g[1]);
}

float aa_gamma_ref_mag(const float *g, float zref) {
  float d = zref - AA_Z0;
  if (d < 0.01f && d > -0.01f) return aa_gamma_mag(g);
  float r, x;
  aa_gamma_to_z(g, &r, &x);
  float num = (r - zref) * (r - zref) + x * x;
  float den = (r + zref) * (r + zref) + x * x;
  if (den <= 0.0f) return 1.0f;
  return aa_sqrtf(num / den);
}

float aa_swr_from_mag(float m) {
  const float m_inf = (AA_SWR_INF - 1.0f) / (AA_SWR_INF + 1.0f);
  if (m >= m_inf) return AA_SWR_INF;
  if (m < 0.0f) m = 0.0f;
  return (1.0f + m) / (1.0f - m);
}

float aa_mag_from_swr(float swr) {
  if (swr <= 1.0f) return 0.0f;
  return (swr - 1.0f) / (swr + 1.0f);
}

float aa_swr(const float *g, float zref) {
  return aa_swr_from_mag(aa_gamma_ref_mag(g, zref));
}

float aa_return_loss_db(float m) {
  if (m < 1.0e-6f) return 120.0f;
  return -2.0f * aa_log10x10(m);
}

float aa_mismatch_loss_db(float m) {
  float t = 1.0f - m * m;
  if (t < 1.0e-12f) return 120.0f;
  return -aa_log10x10(t);
}

float aa_x_to_lc(float x, float f, bool *is_cap) {
  float w = 2.0f * AA_PI * f;
  if (x < 0.0f) { *is_cap = true; return -1.0f / (w * x); }
  *is_cap = false;
  return x / w;
}

float aa_b_to_lc(float b, float f, bool *is_cap) {
  float w = 2.0f * AA_PI * f;
  if (b > 0.0f) { *is_cap = true; return b / w; }
  *is_cap = false;
  return -1.0f / (w * b);
}

//---------------------------------------------------------------------------
// Sweep analysis
//---------------------------------------------------------------------------
static float point_mag(const float (*d)[2], uint16_t i, float zref) {
  return aa_gamma_ref_mag(d[i], zref);
}

static void add_resonance(aa_analysis_t *a, float f, float r, int8_t type) {
  if (a->res_count >= AA_MAX_RES) return;
  a->res[a->res_count].f = f;
  a->res[a->res_count].r = r;
  a->res[a->res_count].type = type;
  a->res_count++;
}

void aa_analyze(aa_analysis_t *a, const float (*d)[2], uint16_t n,
                aa_freq_t start, aa_freq_t stop, float zref, float thr) {
  memset(a, 0, sizeof(*a));
  a->min_idx = -1;
  a->bw_thr = thr;
  if (n < 3 || stop <= start) return;

  // --- minimum SWR (search on |gamma|^2, smooth near a match) ---
  uint16_t m = 0;
  float best = 1.0e9f;
  for (uint16_t i = 0; i < n; i++) {
    float g = point_mag(d, i, zref);
    g *= g;
    if (g < best) { best = g; m = i; }
  }
  a->min_idx = m;
  float step = (float)(stop - start) / (float)(n - 1);
  float fm = (float)aa_point_freq(start, stop, n, m);
  float g2 = best;
  if (m > 0 && m < n - 1) {
    float y1 = point_mag(d, m - 1, zref); y1 *= y1;
    float y3 = point_mag(d, m + 1, zref); y3 *= y3;
    float A = 0.5f * (y1 + y3) - best;
    float B = 0.5f * (y3 - y1);
    if (A > 1.0e-12f) {
      float dx = -B / (2.0f * A);
      if (dx > 1.0f) dx = 1.0f;
      if (dx < -1.0f) dx = -1.0f;
      g2 = best - B * B / (4.0f * A);
      if (g2 < 0.0f) g2 = 0.0f;
      if (g2 > best) g2 = best;
      fm += dx * step;
    }
  } else {
    a->min_edge = (m == 0) ? 1 : 2;
  }
  a->min_swr  = aa_swr_from_mag(aa_sqrtf(g2));
  a->min_freq = fm;
  aa_gamma_to_z(d[m], &a->min_r, &a->min_x);

  // --- SWR bandwidth around the minimum ---
  float gthr = aa_mag_from_swr(thr);
  if (point_mag(d, m, zref) <= gthr) {
    int i = m;
    while (i > 0 && point_mag(d, i - 1, zref) <= gthr) i--;
    if (i == 0) {
      a->bw_lo = (float)start;
      a->bw_clip |= 1;
    } else {
      float ga = point_mag(d, i - 1, zref), gb = point_mag(d, i, zref);
      float t = (ga - gthr) / (ga - gb);
      float fa = (float)aa_point_freq(start, stop, n, i - 1);
      a->bw_lo = fa + t * step;
    }
    i = m;
    while (i < n - 1 && point_mag(d, i + 1, zref) <= gthr) i++;
    if (i == n - 1) {
      a->bw_hi = (float)stop;
      a->bw_clip |= 2;
    } else {
      float ga = point_mag(d, i, zref), gb = point_mag(d, i + 1, zref);
      float t = (gthr - ga) / (gb - ga);
      float fa = (float)aa_point_freq(start, stop, n, i);
      a->bw_hi = fa + t * step;
    }
    // Q estimate (Yaghjian & Best): Q = (s-1)/(FBW * sqrt(s)), valid near a match
    if (a->bw_clip == 0 && a->min_swr < 1.5f && a->bw_hi > a->bw_lo) {
      float fbw = (a->bw_hi - a->bw_lo) / fm;
      a->q = (thr - 1.0f) / (fbw * aa_sqrtf(thr));
    }
  }

  // --- resonances: X zero crossings with hysteresis ---
  int sign = 0;
  for (uint16_t i = 0; i < n; i++) {
    float r, x;
    aa_gamma_to_z(d[i], &r, &x);
    float h = 0.02f * aa_fabsf(r);
    if (h < 0.5f) h = 0.5f;
    int s = x > h ? 1 : (x < -h ? -1 : 0);
    if (s == 0) continue;
    if (sign != 0 && s != sign) {
      // find the raw crossing nearest to i (search back for last sample with old sign)
      int j = i - 1;
      float rj = 0, xj = 0, rk = r, xk = x;
      for (; j >= 0; j--) {
        aa_gamma_to_z(d[j], &rj, &xj);
        if ((xj > 0.0f ? 1 : -1) == sign) break;
        rk = rj; xk = xj;
      }
      if (j >= 0) {
        // reject poles (X passing through infinity rather than zero)
        bool pole = aa_fabsf(xj) > 3.0f * (aa_fabsf(rj) + AA_Z0) && aa_fabsf(xk) > 3.0f * (aa_fabsf(rk) + AA_Z0);
        float t = xj / (xj - xk);
        float fj = (float)aa_point_freq(start, stop, n, j);
        float rr = rj + t * (rk - rj);
        if (!pole && rr < 10000.0f)
          add_resonance(a, fj + t * step, rr, s > 0 ? 1 : -1);
      }
    }
    sign = s;
  }
  a->valid = true;
}

float aa_trim_percent(float f_res, float f_target) {
  if (f_target <= 0.0f) return 0.0f;
  return (f_res / f_target - 1.0f) * 100.0f;
}

//---------------------------------------------------------------------------
// L-network matching
//---------------------------------------------------------------------------
static float swr_z(float r, float x, float r0) {
  float num = (r - r0) * (r - r0) + x * x;
  float den = (r + r0) * (r + r0) + x * x;
  return aa_swr_from_mag(aa_sqrtf(num / den));
}

int aa_lmatch(float rl, float xl, float r0, aa_lmatch_t out[4], bool *no_need) {
  *no_need = false;
  if (rl <= 0.05f || r0 <= 0.0f) return 0;
  if (swr_z(rl, xl, r0) <= 1.05f) { *no_need = true; return 0; }
  int n = 0;
  float dr = rl - r0;
  if (dr < 0.02f * r0 && dr > -0.02f * r0) {
    out[0].topology = AA_LM_SERIES_ONLY;
    out[0].xs = -xl;
    out[0].bp = 0.0f;
    return 1;
  }
  // Topology A: shunt across the load (needs G <= 1/R0)
  float d = rl * rl + xl * xl;
  float g = rl / d, b = -xl / d;
  if (g <= 1.0f / r0) {
    float k = g / r0 - g * g;
    if (k < 0.0f) k = 0.0f;
    float s = aa_sqrtf(k);
    for (int sg = 0; sg < 2; sg++) {
      float bt = sg ? -s : s;
      if (sg && s < 1.0e-9f) break;
      float den = g * g + bt * bt;
      out[n].topology = AA_LM_SHUNT_AT_LOAD;
      out[n].bp = bt - b;
      out[n].xs = bt / den;          // cancels X = -bt/den
      n++;
    }
  }
  // Topology B: series next to the load, shunt across the source (needs R <= R0)
  if (rl <= r0) {
    float s = aa_sqrtf(rl * (r0 - rl));
    for (int sg = 0; sg < 2; sg++) {
      float xt = sg ? -s : s;
      if (sg && s < 1.0e-9f) break;
      float den = rl * rl + xt * xt;
      out[n].topology = AA_LM_SHUNT_AT_SRC;
      out[n].xs = xt - xl;
      out[n].bp = xt / den;          // cancels B = -xt/den
      n++;
    }
  }
  return n;
}

static void cinv(float r, float x, float *ro, float *xo) {
  float d = r * r + x * x;
  if (d < 1.0e-30f) { *ro = 1.0e15f; *xo = 0.0f; return; }
  *ro = r / d;
  *xo = -x / d;
}

void aa_lmatch_zin(const aa_lmatch_t *m, float rl, float xl, float *rin, float *xin) {
  float r, x, gr, gx;
  switch (m->topology) {
    case AA_LM_SHUNT_AT_LOAD:
      cinv(rl, xl, &gr, &gx);              // Y load
      gx += m->bp;
      cinv(gr, gx, &r, &x);
      *rin = r; *xin = x + m->xs;
      break;
    case AA_LM_SHUNT_AT_SRC:
      cinv(rl, xl + m->xs, &gr, &gx);
      gx += m->bp;
      cinv(gr, gx, rin, xin);
      break;
    default:
      *rin = rl; *xin = xl + m->xs;
      break;
  }
}

//---------------------------------------------------------------------------
// TDR
//---------------------------------------------------------------------------
void aa_tdr_plan(aa_tdr_plan_t *p, float range_m, float vf, aa_freq_t fmin, aa_freq_t fmax,
                 uint16_t max_points, uint16_t min_points, uint16_t fft_size) {
  if (vf < 0.05f) vf = 0.05f;
  if (range_m < 0.5f) range_m = 0.5f;
  aa_freq_t start = fmin;
  // displayed bins N cover the range: N * c*vf / (2*fft*df) = range  ->  df = N * k
  float k = AA_C0 * vf / (2.0f * (float)fft_size * range_m);
  float avail = (float)(fmax - start);
  // (N-1) * N * k <= avail
  float nmax = 0.5f + aa_sqrtf(0.25f + avail / k);
  uint16_t N = max_points;
  if (nmax < (float)N) N = (uint16_t)nmax;
  if (N < min_points) N = min_points;
  float df = (float)N * k;
  float stop = (float)start + df * (float)(N - 1);
  if (stop > (float)fmax) {
    stop = (float)fmax;
    df = (stop - (float)start) / (float)(N - 1);
  }
  p->start = start;
  p->stop = (aa_freq_t)stop;
  p->points = N;
  p->m_per_bin = AA_C0 * vf / (2.0f * (float)fft_size * df);
  p->resolution = 1.5f * AA_C0 * vf / (2.0f * (stop - (float)start));
}

// Kaiser window, see NanoVNA-D main.c for derivation
static float bessel_I0_ext(float z) {
  static const float k[11] = {
    2.5000000000000000e-01f, 2.7777777777777778e-02f, 1.7361111111111111e-03f,
    6.9444444444444444e-05f, 1.9290123456790123e-06f, 3.9367598891408415e-08f,
    6.1511873267825649e-10f, 7.5940584281266233e-12f, 7.5940584281266233e-14f,
    6.2760813455591928e-16f, 4.3583898233049950e-18f };
  int i = 9;
  float ret = k[10];
  do { ret = ret * z + k[i]; } while (i--);
  return z * (z * ret + 1.0f) + 1.0f;
}

static float kaiser_ext(uint32_t kk, uint32_t n, uint16_t beta) {
  if (beta == 0) return 1.0f;
  n = n - 1;
  kk = kk * (n - kk) * beta * beta;
  n = n * n;
  return bessel_I0_ext((float)kk / n);
}

void aa_tdr_impulse(const float (*in)[2], uint16_t n, float (*work)[2], uint16_t fft_size,
                    aa_ifft_fn ifft, float *out) {
  const uint16_t beta = 6;
  uint16_t offset = n, wsize = 2 * n;
  float scale = 0.0f;
  for (uint16_t i = 0; i < n; i++) scale += kaiser_ext(i + offset, wsize, beta);
  scale = 1.0f / (2.0f * scale);
  uint16_t i;
  for (i = 0; i < n; i++) {
    float w = kaiser_ext(i + offset, wsize, beta) * scale;
    work[i][0] = in[i][0] * w;
    work[i][1] = in[i][1] * w;
  }
  for (; i < fft_size; i++) { work[i][0] = 0.0f; work[i][1] = 0.0f; }
  for (i = 1; i < n; i++) {
    work[fft_size - i][0] =  work[i][0];
    work[fft_size - i][1] = -work[i][1];
  }
  ifft(work);
  for (i = 0; i < n; i++) out[i] = work[i][0];
}

void aa_tdr_find_peaks(const float *h, uint16_t n, float m_per_bin, aa_tdr_peaks_t *pk) {
  memset(pk, 0, sizeof(*pk));
  float maxv = 0.0f;
  for (uint16_t i = 2; i < n; i++) if (aa_fabsf(h[i]) > maxv) maxv = aa_fabsf(h[i]);
  float thr = maxv * 0.12f;
  if (thr < 0.02f) thr = 0.02f;
  for (uint16_t i = 2; i + 1 < n; i++) {
    float a = aa_fabsf(h[i - 1]), b = aa_fabsf(h[i]), c = aa_fabsf(h[i + 1]);
    if (b < thr || b < a || b <= c) continue;
    float A = 0.5f * (a + c) - b, B = 0.5f * (c - a);
    float dx = 0.0f, peak = b;
    if (A < -1.0e-9f) {
      dx = -B / (2.0f * A);
      if (dx > 0.5f) dx = 0.5f;
      if (dx < -0.5f) dx = -0.5f;
      peak = b - B * B / (4.0f * A);
    }
    float rho = h[i] < 0.0f ? -peak : peak;
    float dist = ((float)i + dx) * m_per_bin;
    // insert sorted by magnitude
    int k = pk->count;
    if (k < AA_MAX_PEAKS) pk->count++;
    else if (peak <= aa_fabsf(pk->p[AA_MAX_PEAKS - 1].rho)) continue;
    else k = AA_MAX_PEAKS - 1;
    while (k > 0 && aa_fabsf(pk->p[k - 1].rho) < peak) { pk->p[k] = pk->p[k - 1]; k--; }
    pk->p[k].dist = dist;
    pk->p[k].rho = rho;
  }
}

float aa_stub_length(float f_quarter, float vf) {
  if (f_quarter <= 0.0f) return 0.0f;
  return vf * AA_C0 / (4.0f * f_quarter);
}
