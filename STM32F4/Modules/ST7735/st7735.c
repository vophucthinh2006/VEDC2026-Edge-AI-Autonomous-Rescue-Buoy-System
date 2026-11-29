#include "st7735.h"
#include "font5x7.h"

#define CMD_SWRESET  0x01U
#define CMD_SLPOUT   0x11U
#define CMD_NORON    0x13U
#define CMD_INVOFF   0x20U
#define CMD_DISPON   0x29U
#define CMD_CASET    0x2AU
#define CMD_RASET    0x2BU
#define CMD_RAMWR    0x2CU
#define CMD_MADCTL   0x36U
#define CMD_COLMOD   0x3AU
#define CMD_FRMCTR1  0xB1U
#define CMD_FRMCTR2  0xB2U
#define CMD_FRMCTR3  0xB3U
#define CMD_INVCTR   0xB4U
#define CMD_PWCTR1   0xC0U
#define CMD_PWCTR2   0xC1U
#define CMD_PWCTR3   0xC2U
#define CMD_PWCTR4   0xC3U
#define CMD_PWCTR5   0xC4U
#define CMD_VMCTR1   0xC5U
#define CMD_GMCTRP1  0xE0U
#define CMD_GMCTRN1  0xE1U

#define MADCTL_MY    0x80U
#define MADCTL_MX    0x40U
#define MADCTL_MV    0x20U   /* row/column exchange = landscape */
#define MADCTL_BGR   0x08U

#if ST7735_ROTATE_180
#define MADCTL_ROT   (MADCTL_MX | MADCTL_MV)
#else
#define MADCTL_ROT   (MADCTL_MY | MADCTL_MV)
#endif
#if ST7735_COLOR_BGR
#define MADCTL_VALUE (MADCTL_ROT | MADCTL_BGR)
#else
#define MADCTL_VALUE MADCTL_ROT
#endif

#define SPI_TIMEOUT_MS  20U
#define MAX_SCALE       4U
#define FILL_CHUNK_PX   64U

typedef struct {
    uint8_t cmd;
    uint8_t n;          /* argument bytes */
    uint8_t delay_ms;   /* wait after the command */
    uint8_t arg[16];
} init_cmd_t;

/* ST7735S power-up sequence shared by the red- and green-tab 1.8" modules (frame rate ~60 Hz,
 * 4.6 V AVDD, panel gamma); SLPOUT needs 120 ms before the next command. */
static const init_cmd_t INIT_SEQ[] = {
    {CMD_SWRESET, 0, 150, {0}},
    {CMD_SLPOUT,  0, 120, {0}},
    {CMD_FRMCTR1, 3, 0, {0x01, 0x2C, 0x2D}},
    {CMD_FRMCTR2, 3, 0, {0x01, 0x2C, 0x2D}},
    {CMD_FRMCTR3, 6, 0, {0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D}},
    {CMD_INVCTR,  1, 0, {0x07}},
    {CMD_PWCTR1,  3, 0, {0xA2, 0x02, 0x84}},
    {CMD_PWCTR2,  1, 0, {0xC5}},
    {CMD_PWCTR3,  2, 0, {0x0A, 0x00}},
    {CMD_PWCTR4,  2, 0, {0x8A, 0x2A}},
    {CMD_PWCTR5,  2, 0, {0x8A, 0xEE}},
    {CMD_VMCTR1,  1, 0, {0x0E}},
    {CMD_INVOFF,  0, 0, {0}},
    {CMD_MADCTL,  1, 0, {MADCTL_VALUE}},
    {CMD_COLMOD,  1, 0, {0x05}},   /* 16 bit/pixel */
    {CMD_GMCTRP1, 16, 0, {0x02, 0x1C, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2D,
                          0x29, 0x25, 0x2B, 0x39, 0x00, 0x01, 0x03, 0x10}},
    {CMD_GMCTRN1, 16, 0, {0x03, 0x1D, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D,
                          0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00, 0x02, 0x10}},
    {CMD_NORON,   0, 10, {0}},
    {CMD_DISPON,  0, 100, {0}},
};

/* One character cell at the largest scale, big-endian RGB565. */
static uint8_t char_buf[FONT5X7_CELL_W * MAX_SCALE * FONT5X7_CELL_H * MAX_SCALE * 2U];

static void cs(const st7735_t *d, GPIO_PinState level) { HAL_GPIO_WritePin(d->cs_port, d->cs_pin, level); }

static bool send(const st7735_t *d, bool data, const uint8_t *buf, uint16_t n)
{
    HAL_GPIO_WritePin(d->dc_port, d->dc_pin, data ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return HAL_SPI_Transmit(d->spi, (uint8_t *)buf, n, SPI_TIMEOUT_MS) == HAL_OK;
}

static bool command(const st7735_t *d, uint8_t cmd, const uint8_t *arg, uint16_t n)
{
    bool ok = send(d, false, &cmd, 1);
    if (ok && n) ok = send(d, true, arg, n);
    return ok;
}

/* Opens a RAM write to the inclusive window; CS must already be low. */
static bool window(const st7735_t *d, uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    const uint16_t x0 = x + ST7735_X_OFFSET, x1 = x0 + w - 1U;
    const uint16_t y0 = y + ST7735_Y_OFFSET, y1 = y0 + h - 1U;
    const uint8_t ca[4] = {(uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1};
    const uint8_t ra[4] = {(uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1};
    return command(d, CMD_CASET, ca, 4) && command(d, CMD_RASET, ra, 4) && command(d, CMD_RAMWR, NULL, 0);
}

bool ST7735_Init(const st7735_t *dev)
{
    if (!dev || !dev->spi || !dev->cs_port || !dev->dc_port || !dev->rst_port) return false;

    cs(dev, GPIO_PIN_SET);
    HAL_GPIO_WritePin(dev->rst_port, dev->rst_pin, GPIO_PIN_SET);
    HAL_Delay(5);
    HAL_GPIO_WritePin(dev->rst_port, dev->rst_pin, GPIO_PIN_RESET);
    HAL_Delay(20);   /* datasheet: >= 10 us low */
    HAL_GPIO_WritePin(dev->rst_port, dev->rst_pin, GPIO_PIN_SET);
    HAL_Delay(150);  /* datasheet: up to 120 ms before commands are accepted */

    bool ok = true;
    for (uint32_t i = 0; ok && i < sizeof INIT_SEQ / sizeof INIT_SEQ[0]; i++) {
        cs(dev, GPIO_PIN_RESET);
        ok = command(dev, INIT_SEQ[i].cmd, INIT_SEQ[i].arg, INIT_SEQ[i].n);
        cs(dev, GPIO_PIN_SET);
        if (INIT_SEQ[i].delay_ms) HAL_Delay(INIT_SEQ[i].delay_ms);
    }
    if (ok) ST7735_FillRect(dev, 0, 0, ST7735_WIDTH, ST7735_HEIGHT, ST7735_BLACK);
    return ok;
}

void ST7735_FillRect(const st7735_t *dev, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    if (x >= ST7735_WIDTH || y >= ST7735_HEIGHT || w == 0U || h == 0U) return;
    if (w > ST7735_WIDTH - x) w = ST7735_WIDTH - x;
    if (h > ST7735_HEIGHT - y) h = ST7735_HEIGHT - y;

    uint8_t line[FILL_CHUNK_PX * 2U];
    for (uint32_t i = 0; i < FILL_CHUNK_PX; i++) {
        line[2U * i] = (uint8_t)(color >> 8);
        line[2U * i + 1U] = (uint8_t)color;
    }

    cs(dev, GPIO_PIN_RESET);
    if (window(dev, x, y, w, h)) {
        HAL_GPIO_WritePin(dev->dc_port, dev->dc_pin, GPIO_PIN_SET);
        for (uint32_t left = (uint32_t)w * h; left;) {
            const uint32_t n = left < FILL_CHUNK_PX ? left : FILL_CHUNK_PX;
            if (HAL_SPI_Transmit(dev->spi, line, (uint16_t)(n * 2U), SPI_TIMEOUT_MS) != HAL_OK) break;
            left -= n;
        }
    }
    cs(dev, GPIO_PIN_SET);
}

void ST7735_DrawString(const st7735_t *dev, uint16_t x, uint16_t y, const char *str, uint16_t fg, uint16_t bg, uint8_t scale)
{
    if (!str || y >= ST7735_HEIGHT) return;
    if (scale == 0U) scale = 1U;
    if (scale > MAX_SCALE) scale = MAX_SCALE;

    const uint16_t cw = FONT5X7_CELL_W * scale, ch = FONT5X7_CELL_H * scale;
    const uint16_t h = ch < ST7735_HEIGHT - y ? ch : ST7735_HEIGHT - y;

    for (; *str && x < ST7735_WIDTH; str++, x += cw) {
        const uint16_t w = cw < ST7735_WIDTH - x ? cw : ST7735_WIDTH - x;
        unsigned char c = (unsigned char)*str;
        if (c < FONT5X7_FIRST || c > FONT5X7_LAST) c = '?';
        const uint8_t *glyph = font5x7[c - FONT5X7_FIRST];

        uint8_t *p = char_buf;
        for (uint16_t row = 0; row < h; row++) {
            const uint8_t bit = (uint8_t)(1U << (row / scale));   /* row 7 of the cell: bit 7, always 0 */
            for (uint16_t col = 0; col < w; col++) {
                const uint16_t gc = col / scale;
                const uint16_t px = (gc < FONT5X7_W && (glyph[gc] & bit)) ? fg : bg;
                *p++ = (uint8_t)(px >> 8);
                *p++ = (uint8_t)px;
            }
        }

        cs(dev, GPIO_PIN_RESET);
        if (window(dev, x, y, w, h)) send(dev, true, char_buf, (uint16_t)(p - char_buf));
        cs(dev, GPIO_PIN_SET);
    }
}
