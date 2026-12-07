/*
 * NanoAA - antenna analyzer firmware for NanoVNA-H4
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors
 *
 * Analysis core: impedance / SWR math, sweep analysis (minimum SWR,
 * SWR bandwidth, resonances), L-network matching, time-domain (TDR)
 * helpers. This file has no hardware dependencies so it can be unit
 * tested on a PC (see sim/).
 *
 * This is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 3, or (at your option)
 * any later version.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifndef AA_FREQ_T_DEFINED
#define AA_FREQ_T_DEFINED
typedef uint32_t aa_freq_t;
#endif

#define AA_Z0            50.0f          // system (calibration) impedance
#define AA_C0            299792458.0f   // speed of light, m/s
#define AA_MAX_RES       6              // resonances kept per sweep
#define AA_MAX_PEAKS     4              // TDR peaks kept
#define AA_SWR_INF       99.9f          // displayed as infinity above this

// Frequency of sweep point i for a linear sweep start..stop with n points
// (same rounding as the firmware's getFrequency())
aa_freq_t aa_point_freq(aa_freq_t start, aa_freq_t stop, uint16_t n, uint16_t i);

// ---------------------------------------------------------------------------
// Per point math. g = complex reflection coefficient {re, im} referenced to 50 ohm
// ---------------------------------------------------------------------------
void  aa_gamma_to_z(const float *g, float *r, float *x);       // Z = 50 (1+g)/(1-g)
float aa_gamma_mag(const float *g);
// Reflection magnitude referenced to zref (renormalizes if zref != 50)
float aa_gamma_ref_mag(const float *g, float zref);
float aa_swr_from_mag(float mag);                               // clamps to AA_SWR_INF
float aa_swr(const float *g, float zref);
float aa_return_loss_db(float mag);                             // positive dB
float aa_mismatch_loss_db(float mag);                           // positive dB
float aa_mag_from_swr(float swr);

// Series equivalent component for reactance x at frequency f.
// Returns value in henry (x > 0) or farad (x < 0); *is_cap tells which.
float aa_x_to_lc(float x, float f, bool *is_cap);

// ---------------------------------------------------------------------------
// Sweep analysis
// ---------------------------------------------------------------------------
typedef struct {
  bool     valid;
  int16_t  min_idx;          // index of minimum SWR point (-1 = none)
  float    min_swr;          // interpolated minimum SWR
  float    min_freq;         // interpolated frequency of the minimum, Hz
  float    min_r, min_x;     // impedance at the minimum sample
  uint8_t  min_edge;         // 0 = inside, 1 = at sweep start, 2 = at sweep stop
  float    bw_thr;           // SWR threshold used for bandwidth (e.g. 2.0)
  float    bw_lo, bw_hi;     // SWR <= threshold region around the minimum (0 = none)
  uint8_t  bw_clip;          // bit0: low edge clipped by sweep start, bit1: high edge clipped
  float    q;                // Q estimated from bandwidth (0 = unknown)
  uint8_t  res_count;
  struct {
    float  f;                // frequency where X crosses 0, Hz
    float  r;                // resistance there
    int8_t type;             // +1 series resonance (X rising), -1 anti-resonance (X falling)
  } res[AA_MAX_RES];
} aa_analysis_t;

// data: n points of {re, im}; freq of point i is aa_point_freq(start, stop, n, i)
void aa_analyze(aa_analysis_t *a, const float (*data)[2], uint16_t n,
                aa_freq_t start, aa_freq_t stop, float zref, float swr_threshold);

// Antenna trim hint: percent the element length should change to move the
// minimum-SWR frequency f_res to f_target (positive = lengthen).
float aa_trim_percent(float f_res, float f_target);

// ---------------------------------------------------------------------------
// L-network matching
// ---------------------------------------------------------------------------
#define AA_LM_SHUNT_AT_LOAD   0   // shunt element across the load, series element toward the source
#define AA_LM_SHUNT_AT_SRC    1   // series element next to the load, shunt element across the source
#define AA_LM_SERIES_ONLY     2   // only a series reactance is needed
typedef struct {
  uint8_t topology;
  float   xs;                // series reactance, ohm (0 = none)
  float   bp;                // shunt susceptance, siemens (0 = none)
} aa_lmatch_t;

// Returns number of solutions (0..4), 0 also when no match is needed (sets *no_need)
int aa_lmatch(float rl, float xl, float r0, aa_lmatch_t out[4], bool *no_need);
// Input impedance seen by the source for a solution (for verification)
void aa_lmatch_zin(const aa_lmatch_t *m, float rl, float xl, float *rin, float *xin);
// Shunt susceptance b to component value at f (returns henry or farad)
float aa_b_to_lc(float b, float f, bool *is_cap);

// ---------------------------------------------------------------------------
// TDR / distance to fault
// ---------------------------------------------------------------------------
typedef struct {
  aa_freq_t start, stop;     // sweep to run (lowpass mode: start ~ 0, uniform step)
  uint16_t  points;
  float     m_per_bin;       // one-way distance per output bin, metres
  float     resolution;      // approximate two-point resolution, metres
} aa_tdr_plan_t;

// Plan a lowpass TDR sweep that shows 0..range_m (one way) for cable velocity factor vf.
// fmin/fmax limit the usable frequencies (calibration range / hardware).
void aa_tdr_plan(aa_tdr_plan_t *p, float range_m, float vf, aa_freq_t fmin, aa_freq_t fmax,
                 uint16_t max_points, uint16_t min_points, uint16_t fft_size);

typedef void (*aa_ifft_fn)(float (*buf)[2]);
// Windowed lowpass impulse transform. in: n points {re,im}; work: fft_size complex
// scratch; out: n real impulse values (written to out[i]).
void aa_tdr_impulse(const float (*in)[2], uint16_t n, float (*work)[2], uint16_t fft_size,
                    aa_ifft_fn ifft, float *out);

typedef struct {
  uint8_t count;
  struct { float dist; float rho; } p[AA_MAX_PEAKS];   // dist in metres, rho signed (+open-like, -short-like)
} aa_tdr_peaks_t;
void aa_tdr_find_peaks(const float *h, uint16_t n, float m_per_bin, aa_tdr_peaks_t *pk);

// Quarter-wave stub: physical length from first series resonance of an open stub
float aa_stub_length(float f_quarter, float vf);
