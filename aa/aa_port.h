/*
 * NanoAA - platform port layer.
 * On the NanoVNA-H4 this maps onto NanoVNA-D firmware internals
 * (aa_port_nanovna.c); on a PC the simulator in sim/ implements it.
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors. GPL-3.0-or-later.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifdef AA_HOST
#include "sim_port.h"
#else
#include "../nanovna.h"
#endif

// ---- input events ----------------------------------------------------------
#define AA_EV_NONE    0
#define AA_EV_TOUCH   1      // touch pressed at x,y
#define AA_EV_LEVER   2      // lever event, see AA_LV_*

#define AA_LV_CLICK   0x01   // push (single click)
#define AA_LV_LONG    0x04   // push held
#define AA_LV_UP      0x10   // lever toward "up" (right / increase)
#define AA_LV_DOWN    0x20   // lever toward "down" (left / decrease)
#define AA_LV_REPEAT  0x40   // auto-repeat while held

typedef struct {
  uint8_t  type;
  uint8_t  lever;
  int16_t  x, y;
} aa_event_t;

bool     aa_port_poll_event(aa_event_t *ev);        // non-blocking, used in modal loops
bool     aa_port_touch_held(int16_t *x, int16_t *y); // true while still pressed (updates position)
uint16_t aa_port_lever_repeat(void);                // while lever held: repeat status, 0 once released
void     aa_port_input_done(void);                  // re-arm interrupt driven input after a modal loop
void     aa_port_sleep(uint32_t ms);
uint32_t aa_port_ms(void);

// ---- sweep / measurement control --------------------------------------------
void     aa_port_set_sweep(uint32_t start, uint32_t stop, uint16_t points);
void     aa_port_sweep_run(bool on);
bool     aa_port_sweep_running(void);
void     aa_port_set_ifbw(uint16_t bw_index);
uint16_t aa_port_ifbw(void);
uint32_t aa_port_ifbw_hz(uint16_t bw_index);
void     aa_port_cal_collect(uint16_t type);        // CAL_OPEN / CAL_SHORT / CAL_LOAD
void     aa_port_cal_done(void);
int      aa_port_cal_save(uint16_t slot);
int      aa_port_cal_load(uint16_t slot);
void     aa_port_cal_reset(void);
void     aa_port_ifft(float (*buf)[2]);             // FFT_SIZE points, unnormalized inverse
float  (*aa_port_scratch(void))[2];                 // FFT_SIZE complex scratch (shares LCD buffer)

// ---- device ------------------------------------------------------------------
int      aa_port_vbat_mv(void);
void     aa_port_config_save(void);
void     aa_port_set_brightness(uint8_t pct);
void     aa_port_set_flip(bool flip);
bool     aa_port_flip(void);
void     aa_port_touch_cal(void);
void     aa_port_enter_classic(void);
void     aa_port_enter_dfu(void);
int      aa_port_sd_save(uint8_t what, char *name, int len);   // what: 0 = S1P, 1 = screenshot; returns 0 ok
uint32_t aa_port_bk_read(uint8_t idx);              // RTC backup registers (persist across power off)
void     aa_port_bk_write(uint8_t idx, uint32_t v);
const char *aa_port_base_version(void);
