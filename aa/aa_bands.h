/*
 * NanoAA - amateur band tables (IARU Regions 1-3)
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors. GPL-3.0-or-later.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define AA_REG_R1  1
#define AA_REG_R2  2
#define AA_REG_R3  4

// band groups
#define AA_BG_LF   0   // 2200 m, 630 m
#define AA_BG_HF   1   // 160 m - 10 m
#define AA_BG_VHF  2   // 6 m - 1.25 m
#define AA_BG_UHF  3   // 70 cm and up

typedef struct {
  char     name[6];
  uint8_t  regions;
  uint8_t  group;
  uint32_t f0, f1;
} aa_band_t;

// region index as stored in settings: 0 = Region 2 (Americas), 1 = Region 1, 2 = Region 3
uint8_t          aa_region_mask(uint8_t region_index);
const char      *aa_region_name(uint8_t region_index);
int              aa_band_count(uint8_t region_index);
const aa_band_t *aa_band_get(uint8_t region_index, int idx);
// index of the band whose edges overlap [f0,f1] best (-1 if none)
int              aa_band_match(uint8_t region_index, uint32_t f0, uint32_t f1);
// sweep range used when a band is selected. wide=true shows the band with
// generous margins so an out-of-band resonance is still visible.
void             aa_band_range(const aa_band_t *b, bool wide, uint32_t *start, uint32_t *stop);
