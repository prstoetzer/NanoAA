/*
 * NanoAA - number formatting (no printf dependency, identical on PC and H4)
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors. GPL-3.0-or-later.
 *
 * All functions write at p and return a pointer to the terminating NUL so
 * calls can be chained.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

// font special codes (see tools/gen_fonts.py)
#define AA_S_UP     "\x10"
#define AA_S_DOWN   "\x11"
#define AA_S_PM     "\x12"
#define AA_S_CHECK  "\x13"
#define AA_S_DOT    "\x14"
#define AA_S_DASH   "\x15"
#define AA_S_GAMMA  "\x16"
#define AA_S_DELTA  "\x17"
#define AA_S_PHI    "\x18"
#define AA_S_INF    "\x19"
#define AA_S_LARROW "\x1A"
#define AA_S_RARROW "\x1B"
#define AA_S_PI     "\x1C"
#define AA_S_MICRO  "\x1D"
#define AA_S_OHM    "\x1E"
#define AA_S_DEG    "\x1F"

char *aa_cat(char *p, const char *s);
char *aa_fmt_u(char *p, uint32_t v);
char *aa_fmt_i(char *p, int32_t v);
char *aa_fmt_fixed(char *p, float v, int dec);          // inf -> infinity sign, nan -> "--"
char *aa_fmt_signed(char *p, float v, int dec);         // always prints a sign
char *aa_fmt_freq(char *p, float hz, int dec, bool unit); // auto kHz/MHz/GHz, dec decimals in that unit
int   aa_freq_auto_dec(float span_hz, float f_hz);      // decimals for ~1/500 of span resolution
char *aa_fmt_mhz(char *p, float hz, int dec);           // value in MHz, no unit
char *aa_fmt_si(char *p, float v, int sig, const char *unit); // 3 significant digits with SI prefix
char *aa_fmt_len(char *p, float metres, bool feet, int dec);
char *aa_fmt_swr(char *p, float swr);                   // "1.23", "12.3", infinity
