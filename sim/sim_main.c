/*
 * NanoAA host simulator.
 *
 * Runs the real analyzer UI code (aa/ sources) against a framebuffer LCD, a
 * synthetic sweep engine with antenna / cable models, and a scripted input
 * queue. Writes screenshots as PPM (convert with sim/ppm2png.py).
 *
 * usage: sim script.txt outdir
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <complex.h>
#include "sim_port.h"
#include "../aa/aa.h"
#include "../aa/aa_port.h"
#include "../aa/aa_core.h"

//------------------------------------------------------------------ firmware stand-ins
pixel_t spi_buffer[SPI_BUFFER_SIZE];
pixel_t background_color, foreground_color;
float measured[2][SWEEP_POINTS_MAX][2];
config_t config = { {0, 0, 0}, 70, 3 };
properties_t current_props;
uint16_t lastsaveid = 0;

static pixel_t fb[LCD_HEIGHT][LCD_WIDTH];
static int buf_sel = 0;
static long pixels_sent = 0;

void lcd_fill(int x, int y, int w, int h) {
  if (x < 0 || y < 0 || x + w > LCD_WIDTH || y + h > LCD_HEIGHT || w < 0 || h < 0) {
    fprintf(stderr, "lcd_fill out of range %d %d %d %d\n", x, y, w, h);
    exit(2);
  }
  for (int r = 0; r < h; r++)
    for (int c = 0; c < w; c++) fb[y + r][x + c] = background_color;
  pixels_sent += w * h;
}

pixel_t *lcd_get_cell_buffer(void) {
  return &spi_buffer[buf_sel ? SPI_BUFFER_SIZE / 2 : 0];
}

void lcd_bulk_continue(int x, int y, int w, int h) {
  if (x < 0 || y < 0 || x + w > LCD_WIDTH || y + h > LCD_HEIGHT || w * h > SPI_BUFFER_SIZE / 2) {
    fprintf(stderr, "lcd_bulk out of range %d %d %d %d\n", x, y, w, h);
    exit(2);
  }
  pixel_t *src = lcd_get_cell_buffer();
  for (int r = 0; r < h; r++)
    for (int c = 0; c < w; c++) fb[y + r][x + c] = src[r * w + c];
  buf_sel ^= 1;
  pixels_sent += w * h;
}
void lcd_bulk_finish(void) {}

//------------------------------------------------------------------ models
typedef double complex cplx;
static int model = 0;
static const char *model_names[] = {"dipole20", "fan", "efhw", "vertical40", "cable_open", "cable_short", "load50", NULL};

static cplx rlc(double f, double f0, double R, double Q) {
  double w = 2 * M_PI * f, w0 = 2 * M_PI * f0;
  double L = Q * R / w0, C = 1 / (w0 * w0 * L);
  return R + I * (w * L - 1 / (w * C));
}

static cplx through_line(cplx zl, double f, double len, double vf, double db_per_100m_at_10mhz) {
  double beta = 2 * M_PI * f / (vf * 299792458.0);
  double alpha = db_per_100m_at_10mhz / 8.686 / 100.0 * sqrt(f / 10e6);
  cplx gl = (zl - 50) / (zl + 50);
  cplx g = gl * cexp(-2.0 * (alpha + I * beta) * len);
  return 50 * (1 + g) / (1 - g);
}

static cplx model_z(double f) {
  switch (model) {
    case 0: {   // 20 m dipole, 15 m RG-58
      double f0 = 14.18e6;
      cplx z = rlc(f, f0, 64.0 * (f / f0) * (f / f0), 11.0);
      return through_line(z, f, 15.0, 0.66, 4.5);
    }
    case 1: {   // fan dipole 40/20/15/10
      static const double fr[4] = {7.12e6, 14.21e6, 21.28e6, 28.45e6};
      static const double R[4] = {58, 66, 72, 80}, Q[4] = {12, 11, 10, 9};
      cplx y = 0;
      for (int k = 0; k < 4; k++) y += 1.0 / rlc(f, fr[k], R[k], Q[k]);
      return through_line(1.0 / y, f, 10.0, 0.78, 3.0);
    }
    case 2: {   // EFHW with 49:1 transformer, 40 m half wave
      static const double fr[4] = {7.08e6, 14.25e6, 21.35e6, 28.62e6};
      static const double R[4] = {52, 61, 78, 95}, Q[4] = {9, 9, 8, 7};
      cplx y = 0;
      for (int k = 0; k < 4; k++) y += 1.0 / rlc(f, fr[k], R[k], Q[k]);
      y += I * 2 * M_PI * f * 18e-12;   // transformer capacitance
      return 1.0 / y;
    }
    case 3: {   // 40 m quarter-wave vertical, R = 36
      return through_line(rlc(f, 7.12e6, 36.0, 9.0), f, 20.0, 0.66, 4.5);
    }
    case 4: case 5: {   // 23.4 m RG-58 open / short
      double beta = 2 * M_PI * f / (0.66 * 299792458.0);
      double alpha = 4.5 / 8.686 / 100.0 * sqrt(f / 10e6);
      cplx g = (model == 4 ? 1.0 : -1.0) * cexp(-2.0 * (alpha + I * beta) * 23.4);
      // small connector bump at 1.2 m (adapter)
      double b2 = 2 * M_PI * f / (0.66 * 299792458.0);
      g += 0.04 * cexp(-2.0 * I * b2 * 1.2);
      return 50 * (1 + g) / (1 - g);
    }
    default:
      return 50.5 + I * 2 * M_PI * f * 3e-9;
  }
}

static unsigned rng = 12345;
static double noise(void) {
  rng = rng * 1103515245u + 12345u;
  return ((rng >> 8) & 0xFFFF) / 65535.0 - 0.5;
}

static bool sweep_on = true;
static uint32_t sim_ms = 1;

static void sim_sweep(void) {
  for (int i = 0; i < sweep_points; i++) {
    double f = aa_point_freq(frequency0, frequency1, sweep_points, i);
    cplx z = model_z(f);
    cplx g = (z - 50) / (z + 50);
    g += 0.0015 * (noise() + I * noise());
    measured[0][i][0] = creal(g);
    measured[0][i][1] = cimag(g);
  }
  sim_ms += 180;
}

//------------------------------------------------------------------ script
typedef struct { char cmd[16]; char arg[64]; int v[5]; int nv; } ev_t;
static ev_t script[1024];
static int nscript, pos;
static const char *outdir = ".";
static int drag_active = 0, drag_n = 0, drag_i = 0;
static int drag_x0, drag_y0, drag_x1, drag_y1;
static int lever_repeat = 0, lever_status = 0;

static void snap(const char *name) {
  char path[256];
  snprintf(path, sizeof path, "%s/%s.ppm", outdir, name);
  FILE *f = fopen(path, "wb");
  fprintf(f, "P6\n%d %d\n255\n", LCD_WIDTH, LCD_HEIGHT);
  for (int y = 0; y < LCD_HEIGHT; y++)
    for (int x = 0; x < LCD_WIDTH; x++) {
      uint32_t rgb = HEXRGB(fb[y][x]);
      unsigned char p[3] = {(rgb >> 16) & 0xF8, (rgb >> 8) & 0xFC, rgb & 0xF8};
      fwrite(p, 1, 3, f);
    }
  fclose(f);
  printf("snap %s\n", name);
}

static void apply_meta(ev_t *e) {
  if (!strcmp(e->cmd, "snap")) snap(e->arg);
  else if (!strcmp(e->cmd, "model")) {
    for (int i = 0; model_names[i]; i++) if (!strcmp(model_names[i], e->arg)) model = i;
  } else if (!strcmp(e->cmd, "cal")) {
    if (e->v[0]) { cal_status = CALSTAT_APPLY; cal_frequency0 = 50000; cal_frequency1 = e->nv > 1 ? e->v[1] : 450000000; cal_sweep_points = 401; }
    else cal_status = 0;
  } else if (!strcmp(e->cmd, "cfg")) {
    config._reserved[e->v[0]] = e->v[1];
  }
}

static uint16_t lever_bits(const char *a) {
  if (!strcmp(a, "up")) return AA_LV_UP;
  if (!strcmp(a, "down")) return AA_LV_DOWN;
  return AA_LV_CLICK;
}

static int idle_polls = 0;
bool aa_port_poll_event(aa_event_t *ev) {
  while (pos < nscript) {
    ev_t *e = &script[pos];
    // let timed modal screens (message boxes) expire before the next sweep
    if (!strcmp(e->cmd, "sweep") && ++idle_polls < 400) return false;
    idle_polls = 0;
    pos++;
    if (!strcmp(e->cmd, "tap")) {
      ev->type = AA_EV_TOUCH; ev->x = e->v[0]; ev->y = e->v[1]; drag_active = 0; return true;
    }
    if (!strcmp(e->cmd, "drag")) {
      drag_active = 1; drag_x0 = e->v[0]; drag_y0 = e->v[1]; drag_x1 = e->v[2]; drag_y1 = e->v[3];
      drag_n = e->nv > 4 ? e->v[4] : 8; drag_i = 0;
      ev->type = AA_EV_TOUCH; ev->x = drag_x0; ev->y = drag_y0; return true;
    }
    if (!strcmp(e->cmd, "lever")) {
      ev->type = AA_EV_LEVER; ev->lever = lever_bits(e->arg);
      lever_status = ev->lever; lever_repeat = e->nv ? e->v[0] - 1 : 0;
      return true;
    }
    if (!strcmp(e->cmd, "sweep") || !strcmp(e->cmd, "draw")) continue;   // no sweeping inside modal screens
    apply_meta(e);
  }
  snap("zz_end_in_modal");
  printf("script ended inside a modal screen\n");
  exit(0);
}

bool aa_port_touch_held(int16_t *x, int16_t *y) {
  if (!drag_active) return false;
  if (drag_i >= drag_n) { drag_active = 0; return false; }
  drag_i++;
  *x = drag_x0 + (drag_x1 - drag_x0) * drag_i / drag_n;
  *y = drag_y0 + (drag_y1 - drag_y0) * drag_i / drag_n;
  return true;
}

uint16_t aa_port_lever_repeat(void) {
  if (lever_repeat > 0) { lever_repeat--; return lever_status | AA_LV_REPEAT; }
  return 0;
}

void aa_port_input_done(void) {}
void aa_port_sleep(uint32_t ms) { sim_ms += ms; }
uint32_t aa_port_ms(void) { return sim_ms; }

//------------------------------------------------------------------ port: sweep / device
static uint16_t ifbw = 3;
void aa_port_set_sweep(uint32_t start, uint32_t stop, uint16_t points) {
  frequency0 = start; frequency1 = stop; sweep_points = points;
}
void aa_port_sweep_run(bool on) { sweep_on = on; }
bool aa_port_sweep_running(void) { return sweep_on; }
void aa_port_set_ifbw(uint16_t i) { ifbw = i; }
uint16_t aa_port_ifbw(void) { return ifbw; }
uint32_t aa_port_ifbw_hz(uint16_t i) { return 4000 / (i + 1); }
void aa_port_cal_collect(uint16_t type) {
  (void)type;
  for (int i = 0; i <= 40; i++) aa_sweep_progress(i * 10, 400);
}
void aa_port_cal_done(void) {
  cal_status = CALSTAT_APPLY; cal_frequency0 = frequency0; cal_frequency1 = frequency1; cal_sweep_points = sweep_points;
  lastsaveid = NO_SAVE_SLOT;
}
int aa_port_cal_save(uint16_t slot) { lastsaveid = slot; return 0; }
int aa_port_cal_load(uint16_t slot) { lastsaveid = slot; return 0; }
void aa_port_cal_reset(void) { cal_status = 0; }

#define NFFT 512
void aa_port_ifft(float (*a)[2]) {
  // iterative radix-2, exp(+j), unnormalized (matches firmware fft(..., 1))
  for (unsigned i = 1, j = 0; i < NFFT; i++) {
    unsigned bit = NFFT >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { float t0 = a[i][0], t1 = a[i][1]; a[i][0] = a[j][0]; a[i][1] = a[j][1]; a[j][0] = t0; a[j][1] = t1; }
  }
  for (unsigned len = 2; len <= NFFT; len <<= 1) {
    double ang = 2 * M_PI / len;
    for (unsigned i = 0; i < NFFT; i += len)
      for (unsigned k = 0; k < len / 2; k++) {
        double c = cos(ang * k), s = sin(ang * k);
        float *u = a[i + k], *v = a[i + k + len / 2];
        float tr = v[0] * c - v[1] * s, ti = v[0] * s + v[1] * c;
        v[0] = u[0] - tr; v[1] = u[1] - ti;
        u[0] += tr; u[1] += ti;
      }
  }
}
float (*aa_port_scratch(void))[2] { return (float (*)[2])spi_buffer; }

int  aa_port_vbat_mv(void) { return 3970; }
void aa_port_config_save(void) {}
void aa_port_set_brightness(uint8_t pct) { config._brightness = pct; }
static bool flip;
void aa_port_set_flip(bool f) { flip = f; }
bool aa_port_flip(void) { return flip; }
void aa_port_touch_cal(void) {}
void aa_port_enter_classic(void) { aa_active = 0; printf("entered classic mode\n"); }
void aa_port_enter_dfu(void) { printf("DFU\n"); }
int  aa_port_sd_save(uint8_t what, char *name, int len) {
  snprintf(name, len, what ? "AA_251203_1402.bmp" : "AA_251203_1402.s1p");
  return 0;
}
static uint32_t bk[8];
uint32_t aa_port_bk_read(uint8_t i) { return bk[i & 7]; }
void aa_port_bk_write(uint8_t i, uint32_t v) { bk[i & 7] = v; }
const char *aa_port_base_version(void) { return "1.2.52"; }

//------------------------------------------------------------------ main
static void load_script(const char *path) {
  FILE *f = fopen(path, "r");
  if (!f) { perror(path); exit(1); }
  char line[256];
  while (fgets(line, sizeof line, f)) {
    char *h = strchr(line, '#'); if (h) *h = 0;
    ev_t e; memset(&e, 0, sizeof e);
    char a[5][32];
    int n = sscanf(line, "%15s %31s %31s %31s %31s %31s", e.cmd, a[0], a[1], a[2], a[3], a[4]);
    if (n < 1) continue;
    if (n > 1) strncpy(e.arg, a[0], sizeof e.arg - 1);
    for (int i = 0; i < n - 1; i++) {
      char *end; long v = strtol(a[i], &end, 10);
      if (*end == 0) e.v[e.nv++] = (int)v;
    }
    script[nscript++] = e;
  }
  fclose(f);
}

int main(int argc, char **argv) {
  if (argc < 2) { fprintf(stderr, "usage: %s script [outdir]\n", argv[0]); return 1; }
  if (argc > 2) outdir = argv[2];
  load_script(argv[1]);
  current_props._velocity_factor = 66;
  // apply leading meta commands (cfg/cal/model) before init
  while (pos < nscript && (!strcmp(script[pos].cmd, "cfg") || !strcmp(script[pos].cmd, "cal") || !strcmp(script[pos].cmd, "model")))
    apply_meta(&script[pos++]);
  aa_init();
  aa_draw();
  while (pos < nscript) {
    ev_t *e = &script[pos++];
    if (!strcmp(e->cmd, "sweep")) {
      int n = e->nv ? e->v[0] : 1;
      for (int k = 0; k < n; k++) {
        if (sweep_on && aa_active) { sim_sweep(); aa_sweep_done(); }
        aa_draw();
      }
    } else if (!strcmp(e->cmd, "tap")) {
      drag_active = 0;
      aa_on_touch(e->v[0], e->v[1]); aa_draw();
    } else if (!strcmp(e->cmd, "drag")) {
      drag_active = 1; drag_x0 = e->v[0]; drag_y0 = e->v[1]; drag_x1 = e->v[2]; drag_y1 = e->v[3];
      drag_n = e->nv > 4 ? e->v[4] : 8; drag_i = 0;
      aa_on_touch(drag_x0, drag_y0); aa_draw();
    } else if (!strcmp(e->cmd, "lever")) {
      lever_status = lever_bits(e->arg); lever_repeat = e->nv ? e->v[0] - 1 : 0;
      aa_on_lever(lever_status); aa_draw();
    } else if (!strcmp(e->cmd, "draw")) {
      aa_draw();
    } else apply_meta(e);
  }
  printf("done, %ld pixels sent\n", pixels_sent);
  return 0;
}
