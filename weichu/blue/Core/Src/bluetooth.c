#include "bluetooth.h"
#include "avoidance.h"
#include "motor.h"
#include "slam.h"
#include <stdio.h>
#include <string.h>

#define BT_LINE_BUF_SIZE 32U
#define BT_TX_BUF_SIZE   280U

static UART_HandleTypeDef *s_bt_uart;
static uint8_t s_rx_byte;
static char s_line_buf[BT_LINE_BUF_SIZE];
static uint8_t s_line_len;
static volatile BluetoothCommand_t s_pending_cmd = {BT_CMD_NONE, 0, ""};
static volatile bool s_cmd_ready;

typedef enum {
  BT_PWM_PARSE_NONE = 0,
  BT_PWM_PARSE_LEFT,
  BT_PWM_PARSE_RIGHT
} BluetoothPwmParse_t;

static BluetoothPwmParse_t s_pwm_parse;
static uint16_t s_pwm_value;

static void Bluetooth_NormalizeLine(const char *src, char *dst, size_t dst_size);
static void Bluetooth_ParseLine(const char *line);
static void Bluetooth_QueueCommandWithStr(BluetoothCommandType_t type, uint16_t value, const char *str);

static bool Bluetooth_IsImmediateFixedCommand(const char *line)
{
  char normalized[BT_LINE_BUF_SIZE];
  Bluetooth_NormalizeLine(line, normalized, sizeof(normalized));

  return (strcmp(normalized, "RTOS") == 0 ||
          strcmp(normalized, "FREERTOS") == 0 ||
          strcmp(normalized, "TELEMETRY") == 0 ||
          strcmp(normalized, "GETPOSE") == 0 ||
          strcmp(normalized, "GETMAP") == 0 ||
          strcmp(normalized, "RESETMAP") == 0 ||
          strcmp(normalized, "NAVSTATUS") == 0 ||
          strcmp(normalized, "NAVCANCEL") == 0 ||
          strcmp(normalized, "NAVRUN") == 0 ||
          strcmp(normalized, "EXPLORE") == 0 ||
          strcmp(normalized, "EXPSTART") == 0 ||
          strcmp(normalized, "EXPSTOP") == 0 ||
          strcmp(normalized, "EXPEND") == 0 ||
          strcmp(normalized, "FAULTS") == 0 ||
          strcmp(normalized, "CLEARFAULT") == 0 ||
          strcmp(normalized, "RESETFAULT") == 0 ||
          strcmp(normalized, "CALIBRATE") == 0 ||
          strcmp(normalized, "RESETYAW") == 0);
}

static bool Bluetooth_ParseImmediateSingleByte(uint8_t byte)
{
  switch (byte)
  {
    case 'f':
      Bluetooth_QueueCommandWithStr(BT_CMD_FORWARD, 0, "F");
      return true;
    case 'a':
      Bluetooth_QueueCommandWithStr(BT_CMD_START_EXPLORE, 0, "A");
      return true;
    case 'b':
    case 'B':
      Bluetooth_QueueCommandWithStr(BT_CMD_BACKWARD, 0, "B");
      return true;
    case 's':
      Bluetooth_QueueCommandWithStr(BT_CMD_STOP, 0, "S");
      return true;
    case '1':
      Bluetooth_QueueCommandWithStr(BT_CMD_TEST_LEFT_FORWARD, 0, "1");
      return true;
    case '2':
      Bluetooth_QueueCommandWithStr(BT_CMD_TEST_RIGHT_FORWARD, 0, "2");
      return true;
    case '3':
      Bluetooth_QueueCommandWithStr(BT_CMD_TEST_LEFT_BACKWARD, 0, "3");
      return true;
    case '4':
      Bluetooth_QueueCommandWithStr(BT_CMD_TEST_RIGHT_BACKWARD, 0, "4");
      return true;
    default:
      return false;
  }
}

static void Bluetooth_NormalizeLine(const char *src, char *dst, size_t dst_size)
{
  if (dst_size == 0U)
  {
    return;
  }

  size_t i = 0U;
  while (src != NULL && src[i] != '\0' && i < dst_size - 1U)
  {
    char c = src[i];
    if (c >= 'a' && c <= 'z')
    {
      c = (char)(c - 'a' + 'A');
    }
    dst[i] = c;
    i++;
  }
  dst[i] = '\0';
}

static void Bluetooth_QueueCommand(BluetoothCommandType_t type, uint16_t value)
{
  s_pending_cmd.type = type;
  s_pending_cmd.value = value;
  s_pending_cmd.cmd_str[0] = '\0';
  s_cmd_ready = true;
}

static void Bluetooth_QueueCommandWithStr(BluetoothCommandType_t type, uint16_t value, const char *str)
{
  s_pending_cmd.type = type;
  s_pending_cmd.value = value;
  if (str != NULL)
  {
    // 使用memcpy避免volatile警告
    size_t len = strlen(str);
    if (len >= sizeof(s_pending_cmd.cmd_str))
      len = sizeof(s_pending_cmd.cmd_str) - 1;
    memcpy((char*)s_pending_cmd.cmd_str, str, len);
    ((char*)s_pending_cmd.cmd_str)[len] = '\0';
  }
  else
  {
    ((char*)s_pending_cmd.cmd_str)[0] = '\0';
  }
  s_cmd_ready = true;
}

static void Bluetooth_ParseLine(const char *line)
{
  char normalized[BT_LINE_BUF_SIZE];
  Bluetooth_NormalizeLine(line, normalized, sizeof(normalized));
  line = normalized;

  if (strcmp(line, "F") == 0 || strcmp(line, "f") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_FORWARD, 0, line);
  }
  else if (strcmp(line, "A") == 0 || strcmp(line, "a") == 0 ||
           strcmp(line, "START") == 0 || strcmp(line, "AUTO") == 0 ||
           strcmp(line, "EXPLORE") == 0 || strcmp(line, "EXPSTART") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_START_EXPLORE, 0, line);
  }
  else if (strcmp(line, "EXPSTOP") == 0 || strcmp(line, "EXPEND") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_STOP_EXPLORE, 0, line);
  }
  else if (strcmp(line, "B") == 0 || strcmp(line, "b") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_BACKWARD, 0, line);
  }
  else if (strcmp(line, "L") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_LEFT, 0, line);
  }
  else if (strcmp(line, "R") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_RIGHT, 0, line);
  }
  else if (strcmp(line, "S") == 0 || strcmp(line, "s") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_STOP, 0, line);
  }
  else if (strcmp(line, "1") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_TEST_LEFT_FORWARD, 0, line);
  }
  else if (strcmp(line, "2") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_TEST_RIGHT_FORWARD, 0, line);
  }
  else if (strcmp(line, "3") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_TEST_LEFT_BACKWARD, 0, line);
  }
  else if (strcmp(line, "4") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_TEST_RIGHT_BACKWARD, 0, line);
  }
  else if ((line[0] == 'L' || line[0] == 'R') &&
           line[1] >= '0' && line[1] <= '9')
  {
    unsigned value = 0;
    if (sscanf(line + 1, "%u", &value) == 1)
    {
      Bluetooth_QueueCommandWithStr((line[0] == 'L') ? BT_CMD_SET_LEFT_PWM : BT_CMD_SET_RIGHT_PWM,
          Motor_ClampSpeed((uint16_t)value), line);
    }
  }
  else if (strcmp(line, "RETURN") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_RETURN_HOME, 0, line);
  }
  else if (strcmp(line, "ESTOP") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_ESTOP, 0, line);
  }
  else if (strcmp(line, "MANUAL") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_MANUAL_MODE, 0, line);
  }
  else if (strcmp(line, "GETPOSE") == 0 ||
           strcmp(line, "GETMAP") == 0 ||
           strcmp(line, "RESETMAP") == 0 ||
           strcmp(line, "GETCELL") == 0 ||
           strcmp(line, "NAVSTATUS") == 0 ||
           strcmp(line, "NAVCANCEL") == 0 ||
           strcmp(line, "NAVRUN") == 0 ||
           strcmp(line, "EXPLORE") == 0 ||
           strcmp(line, "EXPSTART") == 0 ||
           strcmp(line, "EXPSTOP") == 0 ||
           strcmp(line, "EXPEND") == 0 ||
           strcmp(line, "FAULTS") == 0 ||
           strcmp(line, "CLEARFAULT") == 0 ||
           strcmp(line, "RESETFAULT") == 0 ||
           strcmp(line, "RTOS") == 0 ||
           strcmp(line, "FREERTOS") == 0 ||
           strcmp(line, "TELEMETRY") == 0 ||
           strcmp(line, "CALIBRATE") == 0 ||
           strcmp(line, "RESETYAW") == 0)
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_NONE, 0, line);
  }
  else if (strncmp(line, "SPEED=", 6) == 0)
  {
    unsigned value = 0;
    if (sscanf(line + 6, "%u", &value) == 1)
    {
      Bluetooth_QueueCommandWithStr(BT_CMD_MANUAL_MODE,
          Motor_ClampSpeed((uint16_t)value), line);
    }
  }
  else
  {
    Bluetooth_QueueCommandWithStr(BT_CMD_NONE, 0, line);
  }
}

static void Bluetooth_ParseByte(uint8_t byte)
{
  if (s_line_len == 0U && Bluetooth_ParseImmediateSingleByte(byte))
  {
    return;
  }

  if (s_pwm_parse != BT_PWM_PARSE_NONE)
  {
    if (byte >= (uint8_t)'0' && byte <= (uint8_t)'9')
    {
      uint32_t value = ((uint32_t)s_pwm_value * 10U) + (uint32_t)(byte - (uint8_t)'0');
      s_pwm_value = Motor_ClampSpeed((uint16_t)((value > MOTOR_PWM_MAX) ? MOTOR_PWM_MAX : value));
      Bluetooth_QueueCommand((s_pwm_parse == BT_PWM_PARSE_LEFT) ? BT_CMD_SET_LEFT_PWM : BT_CMD_SET_RIGHT_PWM,
                             s_pwm_value);
      return;
    }

    s_pwm_parse = BT_PWM_PARSE_NONE;
    s_pwm_value = 0U;
  }

  switch (byte)
  {
    case '\r': case '\n':
      if (s_line_len > 0U)
      {
        s_line_buf[s_line_len] = '\0';
        Bluetooth_ParseLine(s_line_buf);
        s_line_len = 0U;
      }
      return;
    default:
      if (byte < 32U || byte > 126U)
      {
        return;
      }
      if (s_line_len < (BT_LINE_BUF_SIZE - 1U))
      {
        s_line_buf[s_line_len++] = (char)byte;
        s_line_buf[s_line_len] = '\0';
        if (Bluetooth_IsImmediateFixedCommand(s_line_buf))
        {
          Bluetooth_ParseLine(s_line_buf);
          s_line_len = 0U;
        }
      }
      else
      {
        s_line_len = 0U;
      }
      return;
  }
}

void Bluetooth_Init(UART_HandleTypeDef *uart)
{
  s_bt_uart = uart;
  s_line_len = 0U;
  s_pwm_parse = BT_PWM_PARSE_NONE;
  s_pwm_value = 0U;
  s_cmd_ready = false;
  s_pending_cmd.cmd_str[0] = '\0';
  HAL_UART_Receive_IT(s_bt_uart, &s_rx_byte, 1);
}

void Bluetooth_OnRxCplt(UART_HandleTypeDef *uart)
{
  if (uart != s_bt_uart)
  {
    return;
  }

  Bluetooth_ParseByte(s_rx_byte);
  HAL_UART_Receive_IT(s_bt_uart, &s_rx_byte, 1);
}

void Bluetooth_OnError(UART_HandleTypeDef *uart)
{
  if (uart != s_bt_uart)
  {
    return;
  }

  __HAL_UART_CLEAR_OREFLAG(uart);
  __HAL_UART_CLEAR_FEFLAG(uart);
  __HAL_UART_CLEAR_NEFLAG(uart);
  __HAL_UART_CLEAR_PEFLAG(uart);
  HAL_UART_Receive_IT(s_bt_uart, &s_rx_byte, 1);
}

bool Bluetooth_GetCommand(BluetoothCommand_t *cmd)
{
  if (!s_cmd_ready)
  {
    return false;
  }

  if (cmd == NULL)
  {
    s_cmd_ready = false;
    return false;
  }

  __disable_irq();
  cmd->type = s_pending_cmd.type;
  cmd->value = s_pending_cmd.value;
  // 使用memcpy避免volatile警告
  size_t len = strlen((char*)s_pending_cmd.cmd_str);
  if (len >= sizeof(cmd->cmd_str))
    len = sizeof(cmd->cmd_str) - 1;
  memcpy(cmd->cmd_str, (char*)s_pending_cmd.cmd_str, len);
  cmd->cmd_str[len] = '\0';
  s_pending_cmd.type = BT_CMD_NONE;
  s_pending_cmd.value = 0;
  ((char*)s_pending_cmd.cmd_str)[0] = '\0';
  s_cmd_ready = false;
  __enable_irq();
  return true;
}

void Bluetooth_SendLine(const char *line)
{
  if (s_bt_uart == NULL || line == NULL)
  {
    return;
  }

  HAL_UART_Transmit(s_bt_uart, (uint8_t *)line, (uint16_t)strlen(line), 30);
}

void Bluetooth_SendTelemetry(const RobotStatus_t *status)
{
  if (s_bt_uart == NULL || status == NULL)
  {
    return;
  }

  char tx[BT_TX_BUF_SIZE];
  int len = snprintf(tx, sizeof(tx),
                     "MODE=%s,NAV=%s,FLT=%s,AST=%s,A=%.1f,D=%.0f,F=%u,FL=%u,FR=%u,L=%u,R=%u,FC=%lu,LT=%lu,LENC=%ld,RENC=%ld,LPWM=%d,RPWM=%d,ODOM:X=%.0f,Y=%.0f,TH=%.1f,ERR=%lu\r\n",
                     RobotMode_ToString(status->mode),
                     NavState_ToString(status->nav_state),
                     FaultType_ToString(status->active_fault),
                     Avoidance_GetStateString(),
                     status->lidar_angle_deg,
                     status->lidar_distance_mm,
                     (unsigned int)status->obstacle_front_mm,
                     (unsigned int)status->obstacle_front_left_mm,
                     (unsigned int)status->obstacle_front_right_mm,
                     (unsigned int)status->obstacle_left_mm,
                     (unsigned int)status->obstacle_right_mm,
                     (unsigned long)status->lidar_frames,
                     (unsigned long)status->lidar_last_update_ms,
                     (long)status->left_encoder_count,
                     (long)status->right_encoder_count,
                     (int)status->left_pwm,
                     (int)status->right_pwm,
                     status->odometry.x,
                     status->odometry.y,
                     status->odometry.theta_deg,
                     (unsigned long)status->uart_errors);
  if (len > 0)
  {
    if (len >= (int)sizeof(tx))
    {
      len = (int)sizeof(tx) - 1;
    }
    HAL_UART_Transmit(s_bt_uart, (uint8_t *)tx, (uint16_t)len, 30);
  }
}

void Bluetooth_SendMap(void)
{
  if (s_bt_uart == NULL)
  {
    return;
  }

  // 发送地图头部信息
  char header[64];
  int len = snprintf(header, sizeof(header),
                     "MAP:W=%d,H=%d,S=%.2f\r\n",
                     OGM_WIDTH, OGM_HEIGHT, OGM_CELL_SIZE);
  HAL_UART_Transmit(s_bt_uart, (uint8_t *)header, (uint16_t)len, 100);

  // 逐行发送地图数据（ASCII艺术格式，方便调试）
  // 每行格式: "Y:XX:xxxxxxxx..." (Y坐标:值:行数据)
  for (uint16_t y = 0; y < OGM_HEIGHT; y++)
  {
    char line[OGM_WIDTH + 16];
    int pos = snprintf(line, sizeof(line), "Y:%03d:", y);

    for (uint16_t x = 0; x < OGM_WIDTH && pos < (int)(sizeof(line) - 2); x++)
    {
      uint8_t val = SLAM_GetCell((int16_t)x, (int16_t)y);
      if (val > 65)
      {
        line[pos++] = '#';  // 墙壁
      }
      else if (val < 35)
      {
        line[pos++] = '.';  // 空白
      }
      else
      {
        line[pos++] = '?';  // 未知
      }
    }
    line[pos++] = '\r';
    line[pos++] = '\n';
    line[pos] = '\0';

    HAL_UART_Transmit(s_bt_uart, (uint8_t *)line, (uint16_t)pos, 50);
  }

  // 发送机器人位置
  Pose2D_t pose = SLAM_GetPose();
  char footer[64];
  len = snprintf(footer, sizeof(footer),
                 "ROBOT:X=%.2f,Y=%.2f,TH=%.1f\r\n",
                 pose.x, pose.y, pose.theta * 180.0f / 3.14159f);
  HAL_UART_Transmit(s_bt_uart, (uint8_t *)footer, (uint16_t)len, 100);

  // 发送完成标记
  Bluetooth_SendLine("MAP:END\r\n");
}




