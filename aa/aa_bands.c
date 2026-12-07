/*
 * NanoAA - amateur band tables (IARU Regions 1-3)
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors. GPL-3.0-or-later.
 *
 * Edges follow the ITU allocations / common national rules. Where a band
 * differs between regions it is listed once per region. These are used for
 * band shading, sweep ranges, the multi-band scan and the tuning hint, not
 * for any transmit decision.
 */
#include "aa_bands.h"

#ifndef AA_HOST
#pragma GCC optimize ("Os")
#endif

#define R1 AA_REG_R1
#define R2 AA_REG_R2
#define R3 AA_REG_R3
#define ALL (R1 | R2 | R3)

static const aa_band_t bands[] = {
  {"2200m", ALL,     AA_BG_LF,      135700,     137800},
  {"630m",  ALL,     AA_BG_LF,      472000,     479000},
  {"160m",  R1,      AA_BG_HF,     1810000,    2000000},
  {"160m",  R2 | R3, AA_BG_HF,     1800000,    2000000},
  {"80m",   R1,      AA_BG_HF,     3500000,    3800000},
  {"80m",   R2,      AA_BG_HF,     3500000,    4000000},
  {"80m",   R3,      AA_BG_HF,     3500000,    3900000},
  {"60m",   R1 | R3, AA_BG_HF,     5351500,    5366500},
  {"60m",   R2,      AA_BG_HF,     5330500,    5406500},
  {"40m",   R1 | R3, AA_BG_HF,     7000000,    7200000},
  {"40m",   R2,      AA_BG_HF,     7000000,    7300000},
  {"30m",   ALL,     AA_BG_HF,    10100000,   10150000},
  {"20m",   ALL,     AA_BG_HF,    14000000,   14350000},
  {"17m",   ALL,     AA_BG_HF,    18068000,   18168000},
  {"15m",   ALL,     AA_BG_HF,    21000000,   21450000},
  {"12m",   ALL,     AA_BG_HF,    24890000,   24990000},
  {"10m",   ALL,     AA_BG_HF,    28000000,   29700000},
  {"6m",    R1,      AA_BG_VHF,   50000000,   52000000},
  {"6m",    R2 | R3, AA_BG_VHF,   50000000,   54000000},
  {"4m",    R1,      AA_BG_VHF,   70000000,   70500000},
  {"2m",    R1,      AA_BG_VHF,  144000000,  146000000},
  {"2m",    R2 | R3, AA_BG_VHF,  144000000,  148000000},
  {"1.25m", R2,      AA_BG_VHF,  222000000,  225000000},
  {"70cm",  R1 | R3, AA_BG_UHF,  430000000,  440000000},
  {"70cm",  R2,      AA_BG_UHF,  420000000,  450000000},
  {"33cm",  R2,      AA_BG_UHF,  902000000,  928000000},
  {"23cm",  ALL,     AA_BG_UHF, 1240000000, 1300000000},
};
#define BAND_TOTAL (int)(sizeof(bands) / sizeof(bands[0]))

static const uint8_t region_masks[3] = {R2, R1, R3};
static const char region_names[3][3] = {"R2", "R1", "R3"};

uint8_t aa_region_mask(uint8_t r) { return region_masks[r < 3 ? r : 0]; }
const char *aa_region_name(uint8_t r) { return region_names[r < 3 ? r : 0]; }

int aa_band_count(uint8_t r) {
  uint8_t m = aa_region_mask(r);
  int n = 0;
  for (int i = 0; i < BAND_TOTAL; i++) if (bands[i].regions & m) n++;
  return n;
}

const aa_band_t *aa_band_get(uint8_t r, int idx) {
  uint8_t m = aa_region_mask(r);
  for (int i = 0; i < BAND_TOTAL; i++) {
    if (!(bands[i].regions & m)) continue;
    if (idx-- == 0) return &bands[i];
  }
  return 0;
}

int aa_band_match(uint8_t r, uint32_t f0, uint32_t f1) {
  int n = aa_band_count(r), best = -1;
  uint32_t best_ov = 0;
  for (int i = 0; i < n; i++) {
    const aa_band_t *b = aa_band_get(r, i);
    uint32_t lo = b->f0 > f0 ? b->f0 : f0;
    uint32_t hi = b->f1 < f1 ? b->f1 : f1;
    if (hi <= lo) continue;
    // require the band to be a sizeable part of the view (avoid "HF" matching 160 m)
    uint32_t ov = hi - lo;
    uint32_t view = f1 - f0;
    if (view > 8u * (b->f1 - b->f0) && view > 4000000u) continue;
    if (ov > best_ov) { best_ov = ov; best = i; }
  }
  return best;
}

void aa_band_range(const aa_band_t *b, bool wide, uint32_t *start, uint32_t *stop) {
  uint32_t w = b->f1 - b->f0;
  uint32_t c = b->f0 + w / 2;
  uint32_t half;
  if (wide) {
    uint32_t a = w;                 // band width each side
    uint32_t p = c / 100 * 6;       // or +-6 % of centre
    half = a > p ? a : p;
  } else {
    half = w / 2 + w / 10;          // band plus 10 % margins
  }
  // round the edges outward to tidy numbers (two significant digits of half)
  uint32_t q = 1;
  while (q * 100 <= half) q *= 10;
  uint32_t s = c > half ? c - half : 1000;
  *start = s / q * q;
  if (*start < 1000) *start = 1000;
  *stop  = (c + half + q - 1) / q * q;
}
