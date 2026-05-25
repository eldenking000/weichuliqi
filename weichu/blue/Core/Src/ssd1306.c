#include "ssd1306.h"
#include <string.h>
#include <stdlib.h>

#define SSD1306_CMD  0x00
#define SSD1306_DATA 0x40

static bool SSD1306_WriteCommand(SSD1306_Handle_t *handle, uint8_t cmd)
{
  uint8_t tx_data[2] = {SSD1306_CMD, cmd};
  return (HAL_I2C_Master_Transmit(handle->i2c,
                                   (uint16_t)(handle->device_addr << 1),
                                   tx_data, 2, SSD1306_I2C_TIMEOUT) == HAL_OK);
}

static bool SSD1306_WriteMultiData(SSD1306_Handle_t *handle, const uint8_t *data, uint16_t len)
{
  if (len > SSD1306_WIDTH) len = SSD1306_WIDTH;
  uint8_t tx_buf[SSD1306_WIDTH + 1];
  tx_buf[0] = SSD1306_DATA;
  memcpy(&tx_buf[1], data, len);
  return (HAL_I2C_Master_Transmit(handle->i2c,
                                   (uint16_t)(handle->device_addr << 1),
                                   tx_buf, len + 1, SSD1306_I2C_TIMEOUT) == HAL_OK);
}

bool SSD1306_Init(SSD1306_Handle_t *handle, I2C_HandleTypeDef *i2c, uint8_t device_addr)
{
  if (handle == NULL || i2c == NULL) return false;

  memset(handle, 0, sizeof(SSD1306_Handle_t));
  handle->i2c = i2c;
  handle->device_addr = device_addr;
  handle->buffer_dirty = false;
  handle->cursor_x = 0;
  handle->cursor_y = 0;

  if (HAL_I2C_IsDeviceReady(i2c, (uint16_t)(device_addr << 1), 2, SSD1306_I2C_TIMEOUT) != HAL_OK)
  {
    return false;
  }

  HAL_Delay(100);

  // Official Adafruit SSD1306 init sequence for 128x64
  SSD1306_WriteCommand(handle, 0xAE);  // display off
  SSD1306_WriteCommand(handle, 0xD5); // clock div
  SSD1306_WriteCommand(handle, 0x80);  // 0x80 = recommended
  SSD1306_WriteCommand(handle, 0xA8); // multiplex
  SSD1306_WriteCommand(handle, 0x3F); // 64 rows
  SSD1306_WriteCommand(handle, 0xD3); // display offset
  SSD1306_WriteCommand(handle, 0x00); // no offset
  SSD1306_WriteCommand(handle, 0x40 | 0x00); // start line 0
  SSD1306_WriteCommand(handle, 0x8D); // charge pump
  SSD1306_WriteCommand(handle, 0x14); // charge pump on
  SSD1306_WriteCommand(handle, 0x20); // memory mode
  SSD1306_WriteCommand(handle, 0x00); // horizontal addressing
  SSD1306_WriteCommand(handle, 0xA1); // segment remap (column 127 = seg0)
  SSD1306_WriteCommand(handle, 0xC8); // com scan dir (reverse)
  SSD1306_WriteCommand(handle, 0xDA); // com pins
  SSD1306_WriteCommand(handle, 0x12); // alternative com pin config
  SSD1306_WriteCommand(handle, 0x81); // contrast
  SSD1306_WriteCommand(handle, 0xCF); // contrast (was 0xCF)
  SSD1306_WriteCommand(handle, 0xD9); // pre-charge
  SSD1306_WriteCommand(handle, 0xF1); // pre-charge (was 0xF1)
  SSD1306_WriteCommand(handle, 0xDB); // VCOMH
  SSD1306_WriteCommand(handle, 0x40); // VCOMH level
  SSD1306_WriteCommand(handle, 0xA4); // output follow RAM
  SSD1306_WriteCommand(handle, 0xA6); // normal display (not inverted)
  SSD1306_WriteCommand(handle, 0xAF); // display ON

  HAL_Delay(100);

  SSD1306_Clear(handle);
  SSD1306_UpdateScreen(handle);

  return true;
}

void SSD1306_Clear(SSD1306_Handle_t *handle)
{
  if (handle == NULL) return;
  memset(handle->framebuf, 0, sizeof(handle->framebuf));
  handle->buffer_dirty = true;
}

void SSD1306_UpdateScreen(SSD1306_Handle_t *handle)
{
  if (handle == NULL) return;

  for (uint8_t page = 0; page < SSD1306_PAGES; page++)
  {
    SSD1306_WriteCommand(handle, 0xB0 + page); // page start
    SSD1306_WriteCommand(handle, 0x00);        // column low nibble
    SSD1306_WriteCommand(handle, 0x10);        // column high nibble
    SSD1306_WriteMultiData(handle, handle->framebuf[page], SSD1306_WIDTH);
  }
  handle->buffer_dirty = false;
}

void SSD1306_DrawPixel(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, SSD1306_Color_t color)
{
  if (handle == NULL || x >= SSD1306_WIDTH || y >= SSD1306_HEIGHT) return;

  if (color == SSD1306_COLOR_INVERT)
    handle->framebuf[y / 8][x] ^= (1 << (y % 8));
  else if (color == SSD1306_COLOR_WHITE)
    handle->framebuf[y / 8][x] |= (1 << (y % 8));
  else
    handle->framebuf[y / 8][x] &= ~(1 << (y % 8));

  handle->buffer_dirty = true;
}

void SSD1306_SetCursor(SSD1306_Handle_t *handle, uint8_t x, uint8_t y)
{
  if (handle == NULL) return;
  if (x >= SSD1306_WIDTH) x = 0;
  if (y >= SSD1306_PAGES) y = 0;
  handle->cursor_x = x;
  handle->cursor_y = y;
}

void SSD1306_PrintChar(SSD1306_Handle_t *handle, char c)
{
  if (handle == NULL) return;

  if (c < ' ' || c > '~') {
    c = '?';
  }

  if (handle->cursor_x > SSD1306_WIDTH - 6) return;

  const uint8_t *glyph = ssd1306_font_8x5[(uint8_t)c - ' '];
  for (uint8_t col = 0; col < 5; col++) {
    uint8_t line = glyph[col];
    for (uint8_t row = 0; row < 8; row++) {
      if (line & (1 << row)) {
        uint8_t px = handle->cursor_x + col;
        uint8_t py = handle->cursor_y * 8 + row;
        if (px < SSD1306_WIDTH && py < SSD1306_HEIGHT) {
          handle->framebuf[py / 8][px] |= (1 << (py % 8));
        }
      }
    }
  }
  handle->cursor_x += 6;
}

void SSD1306_PrintString(SSD1306_Handle_t *handle, const char *str)
{
  if (handle == NULL || str == NULL) return;
  while (*str) {
    if (*str == '\n') {
      handle->cursor_x = 0;
      handle->cursor_y++;
      if (handle->cursor_y >= SSD1306_PAGES) handle->cursor_y = SSD1306_PAGES - 1;
    } else {
      SSD1306_PrintChar(handle, *str);
    }
    str++;
  }
}

// Print a signed integer by building string then calling PrintString
static void local_itoa(int32_t val, char *buf, uint8_t bufsize)
{
  uint8_t i = 0;
  uint8_t j;
  uint8_t neg = 0;
  char tmp;

  if (val < 0) { neg = 1; val = -val; }
  if (val == 0) { buf[i++] = '0'; }
  else {
    while (val > 0 && i < 14) {
      buf[i++] = '0' + (val % 10);
      val /= 10;
    }
  }
  if (neg) buf[i++] = '-';
  if (i >= bufsize) i = bufsize - 1;
  buf[i] = '\0';
  // reverse
  for (j = 0; j < i / 2; j++) {
    tmp = buf[j];
    buf[j] = buf[i - 1 - j];
    buf[i - 1 - j] = tmp;
  }
}

void SSD1306_PrintInt(SSD1306_Handle_t *handle, int32_t val)
{
  if (handle == NULL) return;
  char buf[16];
  local_itoa(val, buf, sizeof(buf));
  SSD1306_PrintString(handle, buf);
}

void SSD1306_PrintFloat(SSD1306_Handle_t *handle, float value, uint8_t decimals)
{
  if (handle == NULL) return;
  int32_t int_part = (int32_t)value;
  float frac = value - int_part;
  if (frac < 0) frac = -frac;
  uint32_t frac_part = (uint32_t)(frac * 1000.0f);
  for (uint8_t d = 0; d < decimals; d++) frac_part /= 10;
  char ibuf[12], fbuf[12];
  local_itoa(int_part, ibuf, sizeof(ibuf));
  local_itoa((int32_t)frac_part, fbuf, sizeof(fbuf));
  SSD1306_PrintString(handle, ibuf);
  SSD1306_PrintString(handle, ".");
  for (uint8_t i = 0; i < decimals - strlen(fbuf); i++) SSD1306_PrintString(handle, "0");
  SSD1306_PrintString(handle, fbuf);
}

void SSD1306_Printf(SSD1306_Handle_t *handle, const char *fmt, ...)
{
  (void)handle; (void)fmt;
  // Stub: not used in this project
}

// Draw a horizontal line (optimized)
void SSD1306_DrawHLine(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, uint8_t w, SSD1306_Color_t color)
{
  if (handle == NULL) return;
  for (uint8_t i = 0; i < w; i++) {
    uint8_t px = x + i;
    uint8_t py = y;
    if (px < SSD1306_WIDTH && py < SSD1306_HEIGHT) {
      if (color == SSD1306_COLOR_WHITE)
        handle->framebuf[py / 8][px] |= (1 << (py % 8));
      else
        handle->framebuf[py / 8][px] &= ~(1 << (py % 8));
    }
  }
  handle->buffer_dirty = true;
}

void SSD1306_DrawRect(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, uint8_t w, uint8_t h, SSD1306_Color_t color)
{
  if (handle == NULL || w == 0 || h == 0) return;
  SSD1306_DrawHLine(handle, x, y, w, color);
  SSD1306_DrawHLine(handle, x, y + h - 1, w, color);
  for (uint8_t i = 0; i < h; i++) {
    uint8_t py = y + i;
    uint8_t px_left = x;
    uint8_t px_right = x + w - 1;
    if (px_left < SSD1306_WIDTH && py < SSD1306_HEIGHT) {
      if (color == SSD1306_COLOR_WHITE)
        handle->framebuf[py / 8][px_left] |= (1 << (py % 8));
      else
        handle->framebuf[py / 8][px_left] &= ~(1 << (py % 8));
    }
    if (px_right < SSD1306_WIDTH && py < SSD1306_HEIGHT) {
      if (color == SSD1306_COLOR_WHITE)
        handle->framebuf[py / 8][px_right] |= (1 << (py % 8));
      else
        handle->framebuf[py / 8][px_right] &= ~(1 << (py % 8));
    }
  }
}

void SSD1306_FillRect(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, uint8_t w, uint8_t h, SSD1306_Color_t color)
{
  if (handle == NULL || w == 0 || h == 0) return;
  for (uint8_t i = 0; i < h; i++) {
    SSD1306_DrawHLine(handle, x, y + i, w, color);
  }
}

void SSD1306_DrawCircle(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, uint8_t r, SSD1306_Color_t color)
{
  if (handle == NULL || r == 0) return;
  int16_t x_pos = r;
  int16_t y_pos = 0;
  int16_t err = 0;
  while (x_pos >= y_pos) {
    SSD1306_DrawPixel(handle, x + x_pos, y + y_pos, color);
    SSD1306_DrawPixel(handle, x + y_pos, y + x_pos, color);
    SSD1306_DrawPixel(handle, x - y_pos, y + x_pos, color);
    SSD1306_DrawPixel(handle, x - x_pos, y + y_pos, color);
    SSD1306_DrawPixel(handle, x - x_pos, y - y_pos, color);
    SSD1306_DrawPixel(handle, x - y_pos, y - x_pos, color);
    SSD1306_DrawPixel(handle, x + y_pos, y - x_pos, color);
    SSD1306_DrawPixel(handle, x + x_pos, y - y_pos, color);
    if (err <= 0) { y_pos += 1; err += 2 * y_pos + 1; }
    if (err > 0)  { x_pos -= 1; err -= 2 * x_pos + 1; }
  }
}

void SSD1306_FillCircle(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, uint8_t r, SSD1306_Color_t color)
{
  if (handle == NULL || r == 0) return;
  int16_t x_pos = r;
  int16_t y_pos = 0;
  int16_t err = 0;
  while (x_pos >= y_pos) {
    SSD1306_DrawHLine(handle, x - x_pos, y + y_pos, 2 * x_pos + 1, color);
    SSD1306_DrawHLine(handle, x - x_pos, y - y_pos, 2 * x_pos + 1, color);
    SSD1306_DrawHLine(handle, x - y_pos, y + x_pos, 2 * y_pos + 1, color);
    SSD1306_DrawHLine(handle, x - y_pos, y - x_pos, 2 * y_pos + 1, color);
    if (err <= 0) { y_pos += 1; err += 2 * y_pos + 1; }
    if (err > 0)  { x_pos -= 1; err -= 2 * x_pos + 1; }
  }
}

void SSD1306_DrawLine(SSD1306_Handle_t *handle, uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, SSD1306_Color_t color)
{
  if (handle == NULL) return;
  int16_t dx = abs((int16_t)x2 - (int16_t)x1);
  int16_t dy = -abs((int16_t)y2 - (int16_t)y1);
  int8_t sx = (x1 < x2) ? 1 : -1;
  int8_t sy = (y1 < y2) ? 1 : -1;
  int16_t err = dx + dy;
  while (1) {
    SSD1306_DrawPixel(handle, x1, y1, color);
    if (x1 == x2 && y1 == y2) break;
    int16_t e2 = 2 * err;
    if (e2 >= dy) { if (x1 == x2) break; err += dy; x1 += sx; }
    if (e2 <= dx) { if (y1 == y2) break; err += dx; y1 += sy; }
  }
}

void SSD1306_DrawBitmap(SSD1306_Handle_t *handle, uint8_t x, uint8_t y, const uint8_t *bitmap, uint8_t w, uint8_t h)
{
  if (handle == NULL || bitmap == NULL) return;
  uint8_t byte_width = (w + 7) / 8;
  for (uint8_t py = 0; py < h; py++) {
    for (uint8_t px = 0; px < w; px++) {
      uint8_t byte = bitmap[py * byte_width + px / 8];
      if (byte & (0x80 >> (px % 8))) {
        SSD1306_DrawPixel(handle, x + px, y + py, SSD1306_COLOR_WHITE);
      }
    }
  }
}

void SSD1306_DeInit(SSD1306_Handle_t *handle)
{
  if (handle == NULL) return;
  SSD1306_DisplayOff(handle);
  memset(handle, 0, sizeof(SSD1306_Handle_t));
}

void SSD1306_SetContrast(SSD1306_Handle_t *handle, uint8_t contrast)
{
  if (handle == NULL) return;
  SSD1306_WriteCommand(handle, 0x81);
  SSD1306_WriteCommand(handle, contrast);
}

void SSD1306_DisplayOn(SSD1306_Handle_t *handle)
{
  if (handle == NULL) return;
  SSD1306_WriteCommand(handle, 0xAF);
}

void SSD1306_DisplayOff(SSD1306_Handle_t *handle)
{
  if (handle == NULL) return;
  SSD1306_WriteCommand(handle, 0xAE);
}

void SSD1306_InvertDisplay(SSD1306_Handle_t *handle, bool invert)
{
  if (handle == NULL) return;
  SSD1306_WriteCommand(handle, invert ? 0xA7 : 0xA6);
}

// Standard 8x5 ASCII font (32..126 in ASCII = index 0..94)
const uint8_t __attribute__((aligned(4))) ssd1306_font_8x5[][5] = {
  {0x00,0x00,0x00,0x00,0x00}, // space
  {0x00,0x00,0x5F,0x00,0x00}, // !
  {0x00,0x07,0x00,0x07,0x00}, // "
  {0x14,0x7F,0x14,0x7F,0x14}, // #
  {0x24,0x2A,0x7F,0x2A,0x12}, // $
  {0x23,0x13,0x08,0x64,0x62}, // %
  {0x37,0x49,0x55,0x22,0x50}, // &
  {0x00,0x05,0x03,0x00,0x00}, // '
  {0x00,0x1C,0x22,0x41,0x00}, // (
  {0x00,0x41,0x22,0x1C,0x00}, // )
  {0x08,0x2A,0x1C,0x2A,0x08}, // *
  {0x08,0x08,0x3E,0x08,0x08}, // +
  {0x00,0x50,0x30,0x00,0x00}, // ,
  {0x08,0x08,0x08,0x08,0x08}, // -
  {0x00,0x30,0x30,0x00,0x00}, // .
  {0x20,0x10,0x08,0x04,0x02}, // /
  {0x3E,0x51,0x49,0x45,0x3E}, // 0
  {0x00,0x42,0x7F,0x40,0x00}, // 1
  {0x42,0x61,0x51,0x49,0x46}, // 2
  {0x21,0x41,0x45,0x4B,0x31}, // 3
  {0x18,0x14,0x12,0x7F,0x10}, // 4
  {0x27,0x45,0x45,0x45,0x39}, // 5
  {0x3C,0x4A,0x49,0x49,0x30}, // 6
  {0x01,0x71,0x09,0x05,0x03}, // 7
  {0x36,0x49,0x49,0x49,0x36}, // 8
  {0x06,0x49,0x49,0x29,0x1E}, // 9
  {0x00,0x36,0x36,0x00,0x00}, // :
  {0x00,0x56,0x36,0x00,0x00}, // ;
  {0x08,0x14,0x22,0x41,0x00}, // <
  {0x14,0x14,0x14,0x14,0x14}, // =
  {0x00,0x41,0x22,0x14,0x08}, // >
  {0x02,0x01,0x51,0x09,0x06}, // ?
  {0x32,0x4D,0x49,0x59,0x26}, // @
  {0x7E,0x11,0x11,0x11,0x7E}, // A
  {0x7F,0x49,0x49,0x49,0x36}, // B
  {0x3E,0x41,0x41,0x41,0x22}, // C
  {0x7F,0x41,0x41,0x22,0x1C}, // D
  {0x7F,0x49,0x49,0x49,0x41}, // E
  {0x7F,0x09,0x09,0x09,0x01}, // F
  {0x3E,0x41,0x49,0x49,0x7A}, // G
  {0x7F,0x08,0x08,0x08,0x7F}, // H
  {0x00,0x41,0x7F,0x41,0x00}, // I
  {0x20,0x40,0x41,0x3F,0x01}, // J
  {0x7F,0x08,0x14,0x22,0x41}, // K
  {0x7F,0x40,0x40,0x40,0x40}, // L
  {0x7F,0x02,0x0C,0x02,0x7F}, // M
  {0x7F,0x04,0x08,0x10,0x7F}, // N
  {0x3E,0x41,0x41,0x41,0x3E}, // O
  {0x7F,0x09,0x09,0x09,0x06}, // P
  {0x3E,0x41,0x51,0x21,0x5E}, // Q
  {0x7F,0x09,0x19,0x29,0x46}, // R
  {0x46,0x49,0x49,0x49,0x31}, // S
  {0x01,0x01,0x7F,0x01,0x01}, // T
  {0x3F,0x40,0x40,0x40,0x3F}, // U
  {0x1F,0x20,0x40,0x20,0x1F}, // V
  {0x3F,0x40,0x30,0x40,0x3F}, // W
  {0x63,0x14,0x08,0x14,0x63}, // X
  {0x07,0x08,0x70,0x08,0x07}, // Y
  {0x61,0x51,0x49,0x45,0x43}, // Z
  {0x00,0x00,0x7F,0x00,0x00}, // [
  {0x02,0x04,0x08,0x10,0x20}, // backslash
  {0x00,0x41,0x7F,0x41,0x00}, // ]
  {0x08,0x08,0x2A,0x1C,0x08}, // ^
  {0x80,0x80,0x80,0x80,0x80}, // _
  {0x00,0x01,0x02,0x04,0x00}, // `
  {0x20,0x54,0x54,0x54,0x78}, // a
  {0x7F,0x48,0x48,0x48,0x30}, // b
  {0x38,0x44,0x44,0x44,0x20}, // c
  {0x30,0x48,0x48,0x48,0x7F}, // d
  {0x38,0x54,0x54,0x54,0x08}, // e
  {0x48,0x7E,0x48,0x40,0x00}, // f
  {0x98,0xA4,0xA4,0xA4,0x7C}, // g
  {0x7F,0x08,0x08,0x08,0x7F}, // h
  {0x00,0x44,0x7D,0x40,0x00}, // i
  {0x40,0x80,0x84,0x7D,0x00}, // j
  {0x7F,0x10,0x28,0x44,0x00}, // k
  {0x00,0x41,0x7F,0x41,0x00}, // l
  {0x7C,0x04,0x18,0x04,0x78}, // m
  {0x7C,0x08,0x04,0x04,0x78}, // n
  {0x38,0x44,0x44,0x44,0x38}, // o
  {0x7C,0x14,0x14,0x14,0x08}, // p
  {0x08,0x14,0x14,0x14,0x7C}, // q
  {0x7C,0x08,0x04,0x04,0x08}, // r
  {0x48,0x54,0x54,0x54,0x20}, // s
  {0x04,0x3F,0x44,0x40,0x20}, // t
  {0x3C,0x40,0x40,0x20,0x7C}, // u
  {0x1C,0x20,0x40,0x20,0x1C}, // v
  {0x3C,0x40,0x30,0x40,0x3C}, // w
  {0x44,0x28,0x10,0x28,0x44}, // x
  {0x0C,0x50,0x50,0x50,0x3C}, // y
  {0x44,0x64,0x54,0x4C,0x44}, // z
  {0x00,0x08,0x36,0x41,0x00}, // {
  {0x00,0x00,0x7F,0x00,0x00}, // |
  {0x00,0x41,0x36,0x08,0x00}, // }
  {0x08,0x08,0x2A,0x1C,0x08}, // ~
  {0x7E,0x11,0x11,0x11,0x7E}, // DEL (127, shown as box)
};
