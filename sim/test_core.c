/*
 * NanoAA host unit tests for the analysis core and formatting.
 * Build: make -C sim test
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <complex.h>
#include "../aa/aa_core.h"
#include "../aa/aa_fmt.h"
#include "../aa/aa_bands.h"

static int fails = 0, checks = 0;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void z_to_gamma(double complex z, float *g) {
  double complex G = (z - 50.0) / (z + 50.0);
  g[0] = (float)creal(G); g[1] = (float)cimag(G);
}

#define FFT_N 512
static void ref_fft(float (*a)[2]) {  // unnormalized inverse (exp +j), same convention as firmware dir=1
  double complex tmp[FFT_N];
  for (int k = 0; k < FFT_N; k++) {
    double complex s = 0;
    for (int n = 0; n < FFT_N; n++) {
      double ang = 2 * M_PI * k * n / FFT_N;
      s += (a[n][0] + I * a[n][1]) * cexp(I * ang);
    }
    tmp[k] = s;
  }
  for (int k = 0; k < FFT_N; k++) { a[k][0] = creal(tmp[k]); a[k][1] = cimag(tmp[k]); }
}

static float data[401][2];

static void test_point_math(void) {
  float g[2], r, x;
  z_to_gamma(75 + 25 * I, g);
  aa_gamma_to_z(g, &r, &x);
  CHECK(fabsf(r - 75) < 0.01f && fabsf(x - 25) < 0.01f, "z roundtrip r=%f x=%f", r, x);
  z_to_gamma(100, g);
  CHECK(fabsf(aa_swr(g, 50) - 2.0f) < 1e-4f, "swr 100 ohm = %f", aa_swr(g, 50));
  CHECK(fabsf(aa_swr(g, 100) - 1.0f) < 1e-4f, "swr 100 ohm ref 100 = %f", aa_swr(g, 100));
  z_to_gamma(75, g);
  CHECK(fabsf(aa_swr(g, 75) - 1.0f) < 1e-4f, "swr 75 ref 75");
  CHECK(fabsf(aa_return_loss_db(1.0f / 3.0f) - 9.542f) < 0.01f, "RL at SWR 2");
  CHECK(fabsf(aa_mismatch_loss_db(1.0f / 3.0f) - 0.5115f) < 0.01f, "ML at SWR 2");
  bool cap;
  float c = aa_x_to_lc(-100.0f, 10e6f, &cap);
  CHECK(cap && fabsf(c - 159.15e-12f) < 0.1e-12f, "C from X: %g", c);
  float l = aa_x_to_lc(62.83f, 10e6f, &cap);
  CHECK(!cap && fabsf(l - 1.0e-6f) < 0.01e-6f, "L from X: %g", l);
}

// series RLC antenna: resonance f0, R, Q
static double complex rlc(double f, double f0, double R, double Q) {
  double w = 2 * M_PI * f, w0 = 2 * M_PI * f0;
  double L = Q * R / w0, C = 1 / (w0 * w0 * L);
  return R + I * (w * L - 1 / (w * C));
}

static void test_analyze(void) {
  aa_freq_t start = 13000000, stop = 15500000;
  uint16_t n = 101;
  double f0 = 14.2e6, R = 55, Q = 12;
  for (int i = 0; i < n; i++) z_to_gamma(rlc(aa_point_freq(start, stop, n, i), f0, R, Q), data[i]);
  aa_analysis_t a;
  aa_analyze(&a, data, n, start, stop, 50.0f, 2.0f);
  CHECK(a.valid, "valid");
  double step = (stop - start) / (double)(n - 1);
  CHECK(fabs(a.min_freq - f0) < step * 0.15, "min freq %f vs %f", a.min_freq, f0);
  CHECK(fabsf(a.min_swr - 1.1f) < 0.01f, "min swr %f", a.min_swr);
  CHECK(a.min_edge == 0, "edge");
  // analytic 2:1 edges: find numerically
  double lo = 0, hi = 0;
  for (double f = 13e6; f < 15.5e6; f += 10) {
    double complex z = rlc(f, f0, R, Q);
    double m = cabs((z - 50) / (z + 50));
    double s = (1 + m) / (1 - m);
    if (s <= 2 && lo == 0) lo = f;
    if (s <= 2) hi = f;
  }
  CHECK(fabs(a.bw_lo - lo) < step * 0.2 && fabs(a.bw_hi - hi) < step * 0.2, "bw %f-%f vs %f-%f", a.bw_lo, a.bw_hi, lo, hi);
  CHECK(a.res_count == 1 && fabs(a.res[0].f - f0) < step * 0.1 && a.res[0].type == 1, "resonance count %d f %f", a.res_count, a.res_count ? a.res[0].f : 0);
  CHECK(a.q > 0, "q %f", a.q);
  printf("  analyze: min %.4f MHz SWR %.3f  2:1 %.4f-%.4f MHz  Q~%.1f (true Q %.1f)\n",
         a.min_freq / 1e6, a.min_swr, a.bw_lo / 1e6, a.bw_hi / 1e6, a.q, Q * 50 / 55.0 * 1.0);

  // edge minimum
  start = 14.5e6; stop = 15.5e6;
  for (int i = 0; i < n; i++) z_to_gamma(rlc(aa_point_freq(start, stop, n, i), f0, R, Q), data[i]);
  aa_analyze(&a, data, n, start, stop, 50.0f, 2.0f);
  CHECK(a.min_edge == 1, "edge left");
  CHECK(aa_trim_percent(14.35e6f, 14.175e6f) > 1.2f, "trim");

  // pure 50 ohm with noise: no spurious resonances
  srand(1);
  for (int i = 0; i < n; i++) {
    data[i][0] = (rand() / (float)RAND_MAX - 0.5f) * 0.004f;
    data[i][1] = (rand() / (float)RAND_MAX - 0.5f) * 0.004f;
  }
  aa_analyze(&a, data, n, 1000000, 30000000, 50.0f, 2.0f);
  CHECK(a.res_count == 0, "dummy load resonances %d", a.res_count);
  CHECK(a.bw_clip == 3, "dummy load bw clip %d", a.bw_clip);

  // open stub through infinity: no resonances counted for poles
  start = 1e6; stop = 30e6;
  for (int i = 0; i < n; i++) {
    double f = aa_point_freq(start, stop, n, i);
    double bl = 2 * M_PI * f * 10.0 / (0.66 * 299792458.0);   // 10 m line
    double complex z = -I * 50.0 / tan(bl);                     // open stub
    z += 0.5;                                                    // a little loss
    z_to_gamma(z, data[i]);
  }
  aa_analyze(&a, data, n, start, stop, 50.0f, 2.0f);
  // quarter wave at f = 0.66c/(4*10) = 4.947 MHz (series), half wave 9.89 MHz is a pole/antiresonance
  printf("  open stub: %d resonances:", a.res_count);
  for (int i = 0; i < a.res_count; i++) printf(" %.3f MHz(%s, R=%.1f)", a.res[i].f / 1e6, a.res[i].type > 0 ? "ser" : "par", a.res[i].r);
  printf("\n");
  CHECK(a.res_count >= 1 && fabs(a.res[0].f - 4.947e6) < 0.05e6 && a.res[0].type == 1, "stub first resonance");
  CHECK(fabsf(aa_stub_length(a.res[0].f, 0.66f) - 10.0f) < 0.1f, "stub length %f", aa_stub_length(a.res[0].f, 0.66f));
}

static void test_lmatch(void) {
  srand(7);
  int total = 0;
  for (int t = 0; t < 2000; t++) {
    float rl = 2.0f + (rand() % 100000) / 100.0f;       // 2 .. 1002 ohm
    float xl = -800.0f + (rand() % 160000) / 100.0f;    // -800 .. 800
    aa_lmatch_t m[4];
    bool no_need;
    int n = aa_lmatch(rl, xl, 50.0f, m, &no_need);
    if (n == 0 && !no_need) { CHECK(0, "no solution for %f %+f", rl, xl); continue; }
    for (int i = 0; i < n; i++) {
      float r, x;
      aa_lmatch_zin(&m[i], rl, xl, &r, &x);
      if (m[i].topology == AA_LM_SERIES_ONLY)
        CHECK(fabsf(r - 50.0f) < 1.01f && fabsf(x) < 0.05f, "series match of %f%+fj gives %f%+fj", rl, xl, r, x);
      else
        CHECK(fabsf(r - 50.0f) < 0.05f && fabsf(x) < 0.05f, "match %d of %f%+fj gives %f%+fj (topo %d)", i, rl, xl, r, x, m[i].topology);
      total++;
    }
  }
  printf("  lmatch: %d solutions verified\n", total);
}

static float h[401];
static float work[FFT_N][2];

static void test_tdr(void) {
  aa_tdr_plan_t p;
  aa_tdr_plan(&p, 50.0f, 0.66f, 50000, 900000000, 401, 21, FFT_N);
  printf("  tdr plan: %u..%u Hz %u pts, %.3f m/bin, res %.2f m\n", p.start, p.stop, p.points, p.m_per_bin, p.resolution);
  CHECK(p.points <= 401 && p.stop <= 900000000, "plan limits");
  CHECK(fabsf(p.m_per_bin * p.points - 50.0f) < 3.0f, "plan range %f", p.m_per_bin * p.points);
  for (int term = 0; term < 2; term++) {
    double len = 23.4;
    for (int i = 0; i < p.points; i++) {
      double f = aa_point_freq(p.start, p.stop, p.points, i);
      double beta = 2 * M_PI * f / (0.66 * 299792458.0);
      double alpha = 0.0005 * sqrt(f / 1e6);            // nepers/m, small loss
      double complex gl = term ? -1.0 : 1.0;           // open / short
      double complex G = gl * cexp(-2.0 * (alpha + I * beta) * len);
      data[i][0] = creal(G); data[i][1] = cimag(G);
    }
    aa_tdr_impulse(data, p.points, work, FFT_N, ref_fft, h);
    aa_tdr_peaks_t pk;
    aa_tdr_find_peaks(h, p.points, p.m_per_bin, &pk);
    CHECK(pk.count >= 1, "peaks");
    if (pk.count) {
      printf("  tdr %s: peak %.2f m rho %+.3f\n", term ? "short" : "open", pk.p[0].dist, pk.p[0].rho);
      CHECK(fabs(pk.p[0].dist - len) < 0.3, "tdr dist %f", pk.p[0].dist);
      CHECK(term ? pk.p[0].rho < -0.5f : pk.p[0].rho > 0.5f, "tdr sign %f", pk.p[0].rho);
    }
  }
}

static void test_fmt(void) {
  char b[48];
  aa_fmt_fixed(b, 1.2345f, 2);  CHECK(!strcmp(b, "1.23"), "%s", b);
  aa_fmt_fixed(b, -0.006f, 2);  CHECK(!strcmp(b, "-0.01"), "%s", b);
  aa_fmt_signed(b, 8.94f, 1);   CHECK(!strcmp(b, "+8.9"), "%s", b);
  aa_fmt_freq(b, 14183400.0f, 3, true); CHECK(!strcmp(b, "14.183 MHz"), "%s", b);
  aa_fmt_freq(b, 136750.0f, 2, true);   CHECK(!strcmp(b, "136.75 kHz"), "%s", b);
  aa_fmt_freq(b, 1296.0e6f, 3, true);   CHECK(!strcmp(b, "1.296 GHz"), "%s", b);
  aa_fmt_si(b, 1.234e-6f, 3, "H");      CHECK(!strcmp(b, "1.23 \x1dH"), "%s", b);
  aa_fmt_si(b, 356.4e-12f, 3, "F");     CHECK(!strcmp(b, "356 pF"), "%s", b);
  aa_fmt_si(b, 47.0e-9f, 3, "F");       CHECK(!strcmp(b, "47.0 nF"), "%s", b);
  aa_fmt_swr(b, 1.184f);                CHECK(!strcmp(b, "1.18"), "%s", b);
  aa_fmt_swr(b, 12.34f);                CHECK(!strcmp(b, "12.3"), "%s", b);
  aa_fmt_swr(b, 200.0f);                CHECK(!strcmp(b, "\x19"), "%s", b);
  aa_fmt_len(b, 23.4f, true, 1);        CHECK(!strcmp(b, "76.8 ft"), "%s", b);
  CHECK(aa_freq_auto_dec(2.0e6f, 14e6f) == 3, "auto dec %d", aa_freq_auto_dec(2.0e6f, 14e6f));
  CHECK(aa_freq_auto_dec(30.0e6f, 14e6f) == 2, "auto dec2 %d", aa_freq_auto_dec(30.0e6f, 14e6f));
  CHECK(aa_freq_auto_dec(16.0e3f, 137e3f) == 2, "auto dec3 %d", aa_freq_auto_dec(16.0e3f, 137e3f));
}

static void test_bands(void) {
  CHECK(aa_band_count(0) == 18, "R2 band count %d", aa_band_count(0));
  CHECK(aa_band_count(1) == 17, "R1 band count %d", aa_band_count(1));
  int i20 = aa_band_match(0, 13300000, 15000000);
  CHECK(i20 >= 0 && !strcmp(aa_band_get(0, i20)->name, "20m"), "match 20m");
  CHECK(aa_band_match(0, 1000000, 30000000) < 0, "HF matches nothing");
  uint32_t s, e;
  aa_band_range(aa_band_get(0, i20), true, &s, &e);
  CHECK(s == 13320000 && e == 15030000, "20m wide %u %u", s, e);
  const aa_band_t *b40 = aa_band_get(0, aa_band_match(0, 7000000, 7300000));
  CHECK(b40 && b40->f1 == 7300000, "R2 40m");
  b40 = aa_band_get(1, aa_band_match(1, 7000000, 7200000));
  CHECK(b40 && b40->f1 == 7200000, "R1 40m");
}

int main(void) {
  test_point_math();
  test_analyze();
  test_lmatch();
  test_tdr();
  test_fmt();
  test_bands();
  printf("%d checks, %d failures\n", checks, fails);
  return fails ? 1 : 0;
}
