/*
 * NanoAA - port layer on top of the NanoVNA-D firmware (H4 / STM32F303).
 * Input helpers, SD card saving and brightness live in ui.c because they
 * need that file's static touch/lever functions.
 * Copyright (c) 2026 Paul Stoetzer, N8HM and contributors. GPL-3.0-or-later.
 */
#include "ch.h"
#include "hal.h"
#include "../nanovna.h"
#include "aa.h"
#include "aa_port.h"

#pragma GCC optimize ("Os")

void aa_port_sleep(uint32_t ms) {
  chThdSleepMilliseconds(ms);
}

uint32_t aa_port_ms(void) {
  return chVTGetSystemTimeX() / (CH_CFG_ST_FREQUENCY / 1000);
}

void aa_port_set_sweep(uint32_t start, uint32_t stop, uint16_t points) {
  set_sweep_range(start, stop, points);
}

void aa_port_sweep_run(bool on) {
  if (on) resume_sweep();
  else pause_sweep();
}

bool aa_port_sweep_running(void) {
  return (sweep_mode & SWEEP_ENABLE) != 0;
}

void aa_port_set_ifbw(uint16_t bw_index) {
  set_bandwidth(bw_index);
}

uint16_t aa_port_ifbw(void) {
  return config._bandwidth;
}

uint32_t aa_port_ifbw_hz(uint16_t bw_index) {
  return get_bandwidth_frequency(bw_index);
}

void aa_port_cal_collect(uint16_t type) {
  cal_collect(type);
}

void aa_port_cal_done(void) {
  cal_done();
}

int aa_port_cal_save(uint16_t slot) {
  return caldata_save(slot);
}

int aa_port_cal_load(uint16_t slot) {
  freq_t f0 = frequency0, f1 = frequency1;
  uint16_t n = sweep_points;
  int r = load_properties(slot);
  set_sweep_range(f0, f1, n);   // keep the analyzer view
  return r;
}

void aa_port_cal_reset(void) {
  cal_status = 0;
}

void aa_port_ifft(float (*buf)[2]) {
  fft_inverse(buf);
}

float (*aa_port_scratch(void))[2] {
  return (float (*)[2])spi_buffer;
}

int aa_port_vbat_mv(void) {
  return adc_vbat_read();
}

void aa_port_config_save(void) {
  config_save();
}

void aa_port_set_flip(bool flip) {
  apply_VNA_mode(VNA_MODE_FLIP_DISPLAY, flip ? VNA_MODE_SET : VNA_MODE_CLR);
}

bool aa_port_flip(void) {
  return VNA_MODE(VNA_MODE_FLIP_DISPLAY) != 0;
}

void aa_port_touch_cal(void) {
  ui_touch_cal_exec();
}

void aa_port_enter_dfu(void) {
  ui_enter_dfu();
}

// Analyzer state lives in RTC backup registers BKP5R..BKP9R (BKP0..4 are used by NanoVNA-D)
uint32_t aa_port_bk_read(uint8_t idx) {
  if (idx > 4) return 0;
  return (&RTC->BKP0R)[5 + idx];
}

void aa_port_bk_write(uint8_t idx, uint32_t v) {
  if (idx > 4) return;
  (&RTC->BKP0R)[5 + idx] = v;
}

extern const char NANOVNA_VERSION[];
const char *aa_port_base_version(void) {
  return NANOVNA_VERSION;
}
