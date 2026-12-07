/*
 * NanoAA host simulator: stand-ins for the NanoVNA-D firmware symbols the
 * analyzer code uses. Values mirror the NanoVNA-H4 build (480x320, 401 pts).
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

typedef uint16_t pixel_t;
typedef uint32_t freq_t;

#define LCD_WIDTH         480
#define LCD_HEIGHT        320
#define CELLWIDTH         32
#define CELLHEIGHT        32
#define SPI_BUFFER_SIZE   (CELLWIDTH * CELLHEIGHT * 2)
#define SWEEP_POINTS_MAX  401
#define SWEEP_POINTS_MIN  21
#define FFT_SIZE          512
#define SAVEAREA_MAX      7

// SPI byte order RGB565 exactly as nanovna.h
#define RGBHEX(hex) ( (((hex)&0x001c00)<<3) | (((hex)&0x0000f8)<<5) | (((hex)&0xf80000)>>16) | (((hex)&0x00e000)>>13) )
#define HEXRGB(hex) ( (((hex)>>3)&0x001c00) | (((hex)>>5)&0x0000f8) | (((hex)<<16)&0xf80000) | (((hex)<<13)&0x00e000) )

extern pixel_t spi_buffer[SPI_BUFFER_SIZE];
extern pixel_t background_color, foreground_color;
void     lcd_fill(int x, int y, int w, int h);
void     lcd_bulk_continue(int x, int y, int w, int h);
void     lcd_bulk_finish(void);
pixel_t *lcd_get_cell_buffer(void);

extern float measured[2][SWEEP_POINTS_MAX][2];

typedef struct {
  uint8_t  _reserved[3];
  uint8_t  _brightness;
  uint16_t _bandwidth;
} config_t;
extern config_t config;

typedef struct {
  freq_t   _frequency0, _frequency1, _cal_frequency0, _cal_frequency1;
  uint16_t _sweep_points, _cal_sweep_points, _cal_status;
  uint8_t  _velocity_factor;
} properties_t;
extern properties_t current_props;

#define frequency0        current_props._frequency0
#define frequency1        current_props._frequency1
#define cal_frequency0    current_props._cal_frequency0
#define cal_frequency1    current_props._cal_frequency1
#define sweep_points      current_props._sweep_points
#define cal_sweep_points  current_props._cal_sweep_points
#define cal_status        current_props._cal_status

#define CAL_LOAD   0
#define CAL_OPEN   1
#define CAL_SHORT  2
#define CALSTAT_APPLY (1 << 8)
#define NO_SAVE_SLOT  ((uint16_t)(-1))
extern uint16_t lastsaveid;
