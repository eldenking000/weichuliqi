#ifndef SSD1306_H
#define SSD1306_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define SSD1306_I2C_ADDR       0x3C
#define SSD1306_I2C_TIMEOUT    50U
#define SSD1306_WIDTH          128
#define SSD1306_HEIGHT         64
#define SSD1306_PAGES          8

#define SSD1306_I2C_ADDR_ALT   0x3D

typedef struct {
  I2C_HandleTypeDef *i2c;
  uint8_t device_addr;
  uint8_t framebuf[SSD1306_PAGES][SSD1306_WIDTH];
  uint8_t cursor_x;
  uint8_t cursor_y;
  bool buffer_dirty;
} SSD1306_Handle_t;

typedef enum {
  SSD1306_COLOR_BLACK = 0,
  SSD1306_COLOR_WHITE = 1,
  SSD1306_COLOR_INVERT = 2
} SSD1306_Color_t;

typedef enum {
  SSD1306_ALIGN_LEFT = 0,
  SSD1306_ALIGN_CENTER = 1,
  SSD1306_ALIGN_RIGHT = 2
} SSD1306_Align_t;

#define SSD1306_CMD_SET_MEM_MODE       0x20
#define SSD1306_CMD_SET_COL_ADDR       0x21
#define SSD1306_CMD_SET_PAGE_ADDR      0x22
#define SSD1306_CMD_SET_DISP_START_LINE 0x40
#define SSD1306_CMD_SET_CONTRAST       0x81
#define SSD1306_CMD_SET_CHARGE_PUMP    0x8D
#define SSD1306_CMD_SET_SEG_REMAP      0xA0
#define SSD1306_CMD_SET_ENTIRE_ON      0xA4
#define SSD1306_CMD_SET_INV_OFF        0xA6
#define SSD1306_CMD_SET_INV_ON          0xA7
#define SSD1306_CMD_SET_MUX_RATIO      0xA8
#define SSD1306_CMD_SET_DISP_OFFSET    0xD3
#define SSD1306_CMD_SET_DISP_OFF       0xAE
#define SSD1306_CMD_SET_DISP_ON        0xAF
#define SSD1306_CMD_SET_PAGE_START     0xB0
#define SSD1306_CMD_SET_COM_OUT_DIR    0xC0
#define SSD1306_CMD_SET_COM_PIN_CFG    0xDA
#define SSD1306_CMD_SET_DISP_CLK_DIV   0xD5
#define SSD1306_CMD_SET_PRECHARGE      0xD9
#define SSD1306_CMD_SET_VCOM_DESEL     0xDB

bool SSD1306_Init(SSD1306_Handle_t *handle, I2C_HandleTypeDef *i2c, uint8_t device_addr);
void SSD1306_DeInit(SSD1306_Handle_t *handle);

void SSD1306_Clear(SSD1306_Handle_t *handle);
void SSD1306_UpdateScreen(SSD1306_Handle_t *handle);

void SSD1306_DrawPixel(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, SSD1306_Color_t color);
void SSD1306_DrawLine(SSD1306_Handle_t *handle, uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, SSD1306_Color_t color);
void SSD1306_DrawRect(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, uint8_t w, uint8_t h, SSD1306_Color_t color);
void SSD1306_FillRect(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, uint8_t w, uint8_t h, SSD1306_Color_t color);
void SSD1306_DrawCircle(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, uint8_t r, SSD1306_Color_t color);
void SSD1306_FillCircle(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, uint8_t r, SSD1306_Color_t color);

void SSD1306_SetCursor(SSD1306_Handle_t *handle, uint8_t x, uint8_t y);
void SSD1306_PrintChar(SSD1306_Handle_t *handle, char c);
void SSD1306_PrintString(SSD1306_Handle_t *handle, const char *str);
void SSD1306_PrintInt(SSD1306_Handle_t *handle, int32_t value);
void SSD1306_PrintFloat(SSD1306_Handle_t *handle, float value, uint8_t decimals);
void SSD1306_Printf(SSD1306_Handle_t *handle, const char *fmt, ...);

void SSD1306_DrawBitmap(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, const uint8_t *bitmap, uint8_t w, uint8_t h);

void SSD1306_SetContrast(SSD1306_Handle_t *handle, uint8_t contrast);
void SSD1306_DisplayOn(SSD1306_Handle_t *handle);
void SSD1306_DisplayOff(SSD1306_Handle_t *handle);
void SSD1306_InvertDisplay(SSD1306_Handle_t *handle, bool invert);

extern const uint8_t ssd1306_font_8x5[][5];

#endif /* SSD1306_H */
