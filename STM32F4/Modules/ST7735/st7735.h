#pragma once

/* Sitronix ST7735S 1.8" 160x128 TFT (RGB565) on a transmit-only SPI master, mode 0, 8-bit frames.
 * Drawn landscape: x 0..159 left to right, y 0..127 top to bottom. Blocking HAL_SPI_Transmit; call
 * from one task only (the text renderer shares one static buffer). */

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

#define ST7735_WIDTH   160U
#define ST7735_HEIGHT  128U

/* RGB565 colours. */
#define ST7735_BLACK   0x0000U
#define ST7735_WHITE   0xFFFFU
#define ST7735_RED     0xF800U
#define ST7735_GREEN   0x07E0U
#define ST7735_BLUE    0x001FU
#define ST7735_YELLOW  0xFFE0U
#define ST7735_CYAN    0x07FFU

/* Panel variant, the only place to tune if the picture is shifted, mirrored or has red/blue swapped.
 * 1.8" modules differ by the colour of the screen-protector tab:
 *   red tab (ST7735S, most common)  X_OFFSET 0, Y_OFFSET 0, BGR order
 *   green tab                       X_OFFSET 1, Y_OFFSET 2, BGR order
 *   black tab                       X_OFFSET 0, Y_OFFSET 0, RGB order (set ST7735_COLOR_BGR 0)
 * Symptoms: a 1-2 px line of noise along an edge -> offsets; red shows as blue -> ST7735_COLOR_BGR;
 * picture upside down -> ST7735_ROTATE_180 1. Override from the compiler (-DST7735_X_OFFSET=1) or here. */
#ifndef ST7735_X_OFFSET
#define ST7735_X_OFFSET    0U   /* added to every column (landscape x) */
#endif
#ifndef ST7735_Y_OFFSET
#define ST7735_Y_OFFSET    0U   /* added to every row (landscape y) */
#endif
#ifndef ST7735_COLOR_BGR
#define ST7735_COLOR_BGR   1    /* 1 = panel wired BGR (red/green tab), 0 = RGB (black tab) */
#endif
#ifndef ST7735_ROTATE_180
#define ST7735_ROTATE_180  0    /* 1 = the other landscape, for a module mounted upside down */
#endif

typedef struct {
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port, *dc_port, *rst_port;
    uint16_t cs_pin, dc_pin, rst_pin;
} st7735_t;

/* Hardware reset, ST7735S init (red and green tab), landscape 160x128, RGB565, then clears to black.
 * False if dev is incomplete or an SPI transfer fails (there is no MISO, so the panel is not probed). */
bool ST7735_Init(const st7735_t *dev);

/* Fills the rectangle with an RGB565 colour, clipped to the screen. */
void ST7735_FillRect(const st7735_t *dev, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);

/* Draws str with its top-left at (x, y), each character a 6x8 cell times scale (1..4, clamped),
 * background included so text overwrites in place. Characters outside 0x20..0x7E draw as '?'.
 * Clipped at the right and bottom edges. */
void ST7735_DrawString(const st7735_t *dev, uint16_t x, uint16_t y, const char *str, uint16_t fg, uint16_t bg, uint8_t scale);
