/*
 * NanoAA - antenna analyzer application for the NanoVNA-H4.
 * Public hooks used by the NanoVNA-D core (main.c, ui.c, plot.c).
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors. GPL-3.0-or-later.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define AA_NAME     "NanoAA"
#define AA_VERSION  "1.0.0"

extern uint8_t aa_active;                // 1 while the analyzer UI owns the screen

void aa_init(void);                      // after LCD/touch init, before the first sweep
void aa_enter(void);                     // switch to analyzer UI (from classic menu)
void aa_sweep_done(void);                // a full sweep has completed (sweep thread)
void aa_draw(void);                      // redraw whatever is dirty
void aa_on_lever(uint16_t status);       // lever event (EVT_* bits from ui.c)
void aa_on_touch(int x, int y);          // touch pressed at x,y
bool aa_s11_only(void);                  // sweep only the reflection channel
void aa_sweep_progress(uint16_t done, uint16_t total);
void aa_request_redraw(void);            // full repaint (e.g. after a shell 'refresh')

// settings stored in config._reserved[0] (kept compatible with NanoVNA-D config)
#define AA_CFG_BOOT_CLASSIC  0x01
#define AA_CFG_DAYLIGHT      0x02
#define AA_CFG_FEET          0x04
#define AA_CFG_REGION_SHIFT  3        // 2 bits: 0 = R2, 1 = R1, 2 = R3
#define AA_CFG_REGION_MASK   0x18
#define AA_CFG_BOTH_CH       0x20     // also sweep S21 (slower)
#define AA_CFG_ZREF75        0x40
#define AA_CFG_SWR_THR15     0x80     // bandwidth threshold 1.5 instead of 2.0
// config._reserved[1]: low 2 bits = points preset (0 = 101, 1 = 51, 2 = 201, 3 = 401)
