#include "lidar.h"
#include "lidar_scan.h"
#include <math.h>
#include <string.h>

#define LIDAR_RING_SIZE       1024U
#define LIDAR_DMA_RX_SIZE     512U
#define LIDAR_CHECK_OK        0U
#define LIDAR_CHECK_ERR       1U
#define LIDAR_TIMEOUT_MS      500U
#define LIDAR_FILTER_WINDOW   3U    // 鍧囧€兼护娉㈢獥鍙?
#define LIDAR_DEFAULT_TIMEOUT 500U

typedef enum {
  LIDAR_STATE_IDLE = 0,
  LIDAR_STATE_WAIT_START_RESP,
  LIDAR_STATE_RECEIVE_DATA
} LidarState_t;

typedef struct {
  uint8_t state;
  uint8_t frame_buf[5];
  uint8_t frame_count;
  uint8_t prev_byte;
  uint8_t expect_second;
} LidarParser_t;

static UART_HandleTypeDef *s_lidar_uart;
static uint8_t s_rx_byte;
static uint8_t s_dma_rx_buf[LIDAR_DMA_RX_SIZE];
static uint16_t s_dma_last_pos;
static volatile bool s_dma_enabled;
static volatile uint32_t s_dma_byte_count;
static volatile uint16_t s_ring_head;
static volatile uint16_t s_ring_tail;
static uint8_t s_ring_buf[LIDAR_RING_SIZE];
static LidarState_t s_state;
static uint8_t s_start_resp_buf[7];
static uint16_t s_start_resp_cnt;
static LidarParser_t s_parser;
static volatile uint32_t s_frame_count;
static volatile uint32_t s_error_count;
static volatile uint32_t s_timeout_count;

static LidarMeasurement_t s_latest;
static volatile bool s_measurement_ready;

// 鎵弿缂撳啿
static LidarScan_t s_scan;
static float s_angle_buffer[360][LIDAR_FILTER_WINDOW];
static uint8_t s_angle_buffer_idx[360];
static bool s_angle_buffer_valid[360];

static uint32_t s_timeout_ms = LIDAR_DEFAULT_TIMEOUT;
static uint32_t s_last_update_ms;

// 鍧囧€兼护娉?
static float MeanFilterDistance(uint16_t angle_idx);
static void Lidar_PollDma(void);

static void Lidar_RingPush(uint8_t byte)
{
  uint16_t next_head = (uint16_t)((s_ring_head + 1U) % LIDAR_RING_SIZE);
  if (next_head == s_ring_tail)
  {
    s_ring_tail = (uint16_t)((s_ring_tail + 1U) % LIDAR_RING_SIZE);
  }
  s_ring_buf[s_ring_head] = byte;
  s_ring_head = next_head;
}

static bool Lidar_RingPop(uint8_t *out_byte)
{
  if (s_ring_tail == s_ring_head)
  {
    return false;
  }
  *out_byte = s_ring_buf[s_ring_tail];
  s_ring_tail = (uint16_t)((s_ring_tail + 1U) % LIDAR_RING_SIZE);
  return true;
}

static void Lidar_PollDma(void)
{
  if (!s_dma_enabled || s_lidar_uart == NULL || s_lidar_uart->hdmarx == NULL)
  {
    return;
  }

  uint16_t pos = (uint16_t)(LIDAR_DMA_RX_SIZE -
                            __HAL_DMA_GET_COUNTER(s_lidar_uart->hdmarx));
  if (pos >= LIDAR_DMA_RX_SIZE)
  {
    pos = 0U;
  }

  if (pos == s_dma_last_pos)
  {
    return;
  }

  if (pos > s_dma_last_pos)
  {
    for (uint16_t i = s_dma_last_pos; i < pos; i++)
    {
      Lidar_RingPush(s_dma_rx_buf[i]);
      s_dma_byte_count++;
    }
  }
  else
  {
    for (uint16_t i = s_dma_last_pos; i < LIDAR_DMA_RX_SIZE; i++)
    {
      Lidar_RingPush(s_dma_rx_buf[i]);
      s_dma_byte_count++;
    }
    for (uint16_t i = 0U; i < pos; i++)
    {
      Lidar_RingPush(s_dma_rx_buf[i]);
      s_dma_byte_count++;
    }
  }

  s_dma_last_pos = pos;
}

static uint8_t Lidar_CheckFrame(uint8_t b0, uint8_t b1)
{
  uint8_t s     = b0 & 0x01U;
  uint8_t not_s = (b0 >> 1U) & 0x01U;
  uint8_t c     = b1 & 0x01U;

  if (not_s != (!s)) return LIDAR_CHECK_ERR;
  if (c != 1U)       return LIDAR_CHECK_ERR;
  return LIDAR_CHECK_OK;
}

static void Lidar_ParseFrame(uint8_t *buf)
{
  uint8_t b0 = buf[0];
  uint8_t b1 = buf[1];
  uint8_t b2 = buf[2];
  uint8_t b3 = buf[3];
  uint8_t b4 = buf[4];

  uint16_t angle_q6 = (((uint16_t)b2) << 7U) | ((b1 >> 1U) & 0x7FU);
  uint16_t dist_q2  = ((uint16_t)b4 << 8U) | b3;

  float angle_deg   = angle_q6 / 64.0f;
  float dist_mm     = dist_q2 / 4.0f;
  uint8_t quality   = (b0 >> 2U) & 0x3FU;
  bool   is_new     = ((b0 & 0x01U) != 0U);

  // 杩囨护鏄庢樉寮傚父鍊?
  if (quality < 10 || dist_mm < 20.0f || dist_mm > 3000.0f)
  {
    return;
  }

  int16_t angle_idx = (int16_t)floorf(angle_deg + 0.5f);
  if (angle_idx < 0) angle_idx += 360;
  if (angle_idx >= 360) angle_idx -= 360;

  // 鏇存柊鐜舰缂撳啿
  uint8_t buf_idx = s_angle_buffer_idx[angle_idx];
  s_angle_buffer[angle_idx][buf_idx] = dist_mm;
  s_angle_buffer_idx[angle_idx] = (buf_idx + 1U) % LIDAR_FILTER_WINDOW;
  s_angle_buffer_valid[angle_idx] = true;

  s_latest.angle_deg   = angle_deg;
  s_latest.distance_mm = dist_mm;
  s_latest.quality     = quality;
  s_latest.is_new_circle = is_new;
  s_frame_count++;
  s_measurement_ready = true;
  s_last_update_ms = HAL_GetTick();
  LidarScan_UpdatePoint(angle_deg, dist_mm, quality, s_last_update_ms);

  // 鏂颁竴鍦堟爣蹇楋細娓呮壂鎵弿缂撳啿
  if (is_new)
  {
    // 鏇存柊鎵弿缁撴瀯
    for (int i = 0; i < 360; i++)
    {
      if (s_angle_buffer_valid[i])
      {
        s_scan.angles[i]    = (float)i;
        s_scan.distances[i] = MeanFilterDistance((uint16_t)i);
        s_scan.count++;
      }
      else
      {
        s_scan.distances[i] = 0.0f;
      }
      s_angle_buffer_valid[i] = false;
      s_angle_buffer_idx[i] = 0;
    }
    s_scan.complete = true;
    s_scan.count = 0;
    for (int i = 0; i < 360; i++)
    {
      if (s_scan.distances[i] > 0.0f) s_scan.count++;
    }
    s_scan.timestamp_ms = HAL_GetTick();
  }
}

static float MeanFilterDistance(uint16_t angle_idx)
{
  float sum = 0.0f;
  uint8_t cnt = 0;
  for (uint8_t i = 0; i < LIDAR_FILTER_WINDOW; i++)
  {
    if (s_angle_buffer[angle_idx][i] > 0.0f)
    {
      sum += s_angle_buffer[angle_idx][i];
      cnt++;
    }
  }
  return (cnt > 0) ? (sum / (float)cnt) : 0.0f;
}

void Lidar_Init(UART_HandleTypeDef *uart)
{
  s_lidar_uart = uart;
  s_ring_head = 0U;
  s_ring_tail = 0U;
  s_state = LIDAR_STATE_IDLE;
  s_start_resp_cnt = 0U;
  s_frame_count = 0U;
  s_error_count = 0U;
  s_timeout_count = 0U;
  s_dma_last_pos = 0U;
  s_dma_enabled = false;
  s_dma_byte_count = 0U;
  s_measurement_ready = false;
  s_last_update_ms = 0U;
  memset(&s_parser, 0, sizeof(s_parser));
  memset(&s_latest, 0, sizeof(s_latest));
  memset(&s_scan, 0, sizeof(s_scan));
  memset(s_angle_buffer, 0, sizeof(s_angle_buffer));
  memset(s_angle_buffer_valid, 0, sizeof(s_angle_buffer_valid));
  memset(s_dma_rx_buf, 0, sizeof(s_dma_rx_buf));

  if (HAL_UART_Receive_DMA(s_lidar_uart, s_dma_rx_buf, LIDAR_DMA_RX_SIZE) == HAL_OK)
  {
    s_dma_enabled = true;
    if (s_lidar_uart->hdmarx != NULL)
    {
      __HAL_DMA_DISABLE_IT(s_lidar_uart->hdmarx, DMA_IT_HT);
      __HAL_DMA_DISABLE_IT(s_lidar_uart->hdmarx, DMA_IT_TC);
    }
  }
  else
  {
    HAL_UART_Receive_IT(s_lidar_uart, &s_rx_byte, 1);
  }
}

void Lidar_StartScan(void)
{
  uint8_t stop_cmd[] = {0xA5, 0x25};
  uint8_t scan_cmd[] = {0xA5, 0x20};

  HAL_UART_Transmit(s_lidar_uart, stop_cmd, 2, 100);
  HAL_Delay(10);
  HAL_UART_Transmit(s_lidar_uart, scan_cmd, 2, 100);

  s_state = LIDAR_STATE_WAIT_START_RESP;
  s_start_resp_cnt = 0U;
  memset(s_start_resp_buf, 0, sizeof(s_start_resp_buf));
  s_last_update_ms = HAL_GetTick();
}

void Lidar_OnRxCplt(UART_HandleTypeDef *uart)
{
  if (uart != s_lidar_uart) return;
  if (s_dma_enabled) return;
  Lidar_RingPush(s_rx_byte);
  HAL_UART_Receive_IT(s_lidar_uart, &s_rx_byte, 1);
}

void Lidar_OnError(UART_HandleTypeDef *uart)
{
  if (uart != s_lidar_uart) return;
  s_error_count++;
  __HAL_UART_CLEAR_OREFLAG(uart);
  __HAL_UART_CLEAR_FEFLAG(uart);
  __HAL_UART_CLEAR_NEFLAG(uart);
  __HAL_UART_CLEAR_PEFLAG(uart);
  if (s_dma_enabled)
  {
    if (s_lidar_uart->RxState != HAL_UART_STATE_BUSY_RX)
    {
      s_dma_last_pos = 0U;
      HAL_UART_Receive_DMA(s_lidar_uart, s_dma_rx_buf, LIDAR_DMA_RX_SIZE);
      if (s_lidar_uart->hdmarx != NULL)
      {
        __HAL_DMA_DISABLE_IT(s_lidar_uart->hdmarx, DMA_IT_HT);
        __HAL_DMA_DISABLE_IT(s_lidar_uart->hdmarx, DMA_IT_TC);
      }
    }
  }
  else
  {
    HAL_UART_Receive_IT(s_lidar_uart, &s_rx_byte, 1);
  }
}

void Lidar_Process(void)
{
  uint8_t byte;

  Lidar_PollDma();

  while (Lidar_RingPop(&byte))
  {
    if (s_state == LIDAR_STATE_WAIT_START_RESP)
    {
      if (s_start_resp_cnt == 0U)
      {
        if (byte == 0xA5U) s_start_resp_buf[s_start_resp_cnt++] = byte;
      }
      else if (s_start_resp_cnt == 1U)
      {
        if (byte == 0x5AU) s_start_resp_buf[s_start_resp_cnt++] = byte;
        else s_start_resp_cnt = (byte == 0xA5U) ? 1U : 0U;
      }
      else
      {
        s_start_resp_buf[s_start_resp_cnt++] = byte;
        if (s_start_resp_cnt >= 7U)
        {
          uint32_t field = (uint32_t)s_start_resp_buf[2]
                         | ((uint32_t)s_start_resp_buf[3] << 8U)
                         | ((uint32_t)s_start_resp_buf[4] << 16U)
                         | ((uint32_t)s_start_resp_buf[5] << 24U);
          uint8_t mode = (field >> 30U) & 0x03U;
          if (s_start_resp_buf[0] == 0xA5U && s_start_resp_buf[1] == 0x5AU &&
              (mode == 0x01U || mode == 0x02U))
          {
            s_state = LIDAR_STATE_RECEIVE_DATA;
            memset(&s_parser, 0, sizeof(s_parser));
          }
          s_start_resp_cnt = 0U;
        }
      }
    }
    else if (s_state == LIDAR_STATE_RECEIVE_DATA)
    {
      if (s_parser.state == 0U)
      {
        if (s_parser.expect_second != 0U)
        {
          if (Lidar_CheckFrame(s_parser.prev_byte, byte) == LIDAR_CHECK_OK)
          {
            s_parser.frame_buf[0] = s_parser.prev_byte;
            s_parser.frame_buf[1] = byte;
            s_parser.frame_count = 2U;
            s_parser.state = 1U;
          }
          s_parser.expect_second = 0U;
        }
        else
        {
          s_parser.prev_byte = byte;
          s_parser.expect_second = 1U;
        }
      }
      else
      {
        s_parser.frame_buf[s_parser.frame_count++] = byte;
        if (s_parser.frame_count >= 5U)
        {
          Lidar_ParseFrame(s_parser.frame_buf);
          s_parser.state = 0U;
          s_parser.frame_count = 0U;
        }
      }
    }
  }
}

bool Lidar_GetLatestMeasurement(LidarMeasurement_t *measurement)
{
  if (!s_measurement_ready) return false;
  __disable_irq();
  *measurement = s_latest;
  s_measurement_ready = false;
  __enable_irq();
  return true;
}

bool Lidar_GetScan(LidarScan_t *scan)
{
  if (scan == NULL) return false;
  if (!s_scan.complete) return false;
  *scan = s_scan;
  s_scan.complete = false;
  return true;
}

LidarStatus_t Lidar_GetStatus(void)
{
  LidarStatus_t st;
  st.frame_count = s_frame_count;
  st.error_count = s_error_count;
  st.timeout_count = s_timeout_count;
  st.last_update_ms = s_last_update_ms;
  st.dma_enabled = s_dma_enabled;
  st.dma_bytes = s_dma_byte_count;

  uint32_t now = HAL_GetTick();
  uint32_t elapsed = (now >= s_last_update_ms)
                     ? (now - s_last_update_ms)
                     : (0xFFFFFFFFU - s_last_update_ms + now);
  st.connected = (elapsed < s_timeout_ms);
  return st;
}

uint32_t Lidar_GetFrameCount(void) { return s_frame_count; }
uint32_t Lidar_GetErrorCount(void) { return s_error_count; }
bool     Lidar_IsConnected(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed = (now >= s_last_update_ms)
                     ? (now - s_last_update_ms)
                     : (0xFFFFFFFFU - s_last_update_ms + now);
  return (elapsed < s_timeout_ms);
}

void Lidar_SetTimeout(uint32_t timeout_ms)
{
  s_timeout_ms = timeout_ms;
}


