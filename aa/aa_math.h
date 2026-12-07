/*
 * NanoAA - math shim: hardware-accelerated helpers on the H4, libm on a PC.
 */
#pragma once
#ifdef AA_HOST
#include <math.h>
#define aa_sqrtf(x)        sqrtf(x)
#define aa_fabsf(x)        fabsf(x)
#define aa_log10x10(x)     (10.0f * log10f(x))
#define aa_atan2f_deg(y,x) (atan2f((y),(x)) * (180.0f / 3.14159265358979f))
#else
#include "../nanovna.h"
#define aa_sqrtf(x)        vna_sqrtf(x)
#define aa_fabsf(x)        vna_fabsf(x)
#define aa_log10x10(x)     vna_log10f_x_10(x)
#define aa_atan2f_deg(y,x) vna_atan2f_deg((y),(x))
#endif
#define AA_PI 3.14159265358979323846f
