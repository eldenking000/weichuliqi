#include "oled_ui.h"
#include "main.h"
#include "slam.h"
#include "lidar.h"
#include "robot_state.h"
#include <string.h>

#define OLED_UPDATE_INTERVAL_MS  200U
#define KEY_FEEDBACK_DURATION_MS 1500U

// 页面名称
static const char* g_page_names[] = {
  "STATUS",
  "SENSORS",
  "ODOMETRY",
  "PID",
  "BATTERY",
  "FAULT",
  "MAP"
};

// 内部函数声明
static void OLED_DrawStatusPage(OLED_UI_t *ui, const RobotStatus_t *status);
static void OLED_DrawSensorsPage(OLED_UI_t *ui, const RobotStatus_t *status);
static void OLED_DrawOdometryPage(OLED_UI_t *ui, const RobotStatus_t *status);
static void OLED_DrawPidPage(OLED_UI_t *ui, const RobotStatus_t *status);
static void OLED_DrawBatteryPage(OLED_UI_t *ui, const RobotStatus_t *status);
static void OLED_DrawFaultPage(OLED_UI_t *ui, const RobotStatus_t *status);
static void OLED_DrawMapPage(OLED_UI_t *ui, const RobotStatus_t *status);
static void OLED_DrawKeyFeedback(OLED_UI_t *ui);
static void OLED_DrawHeader(OLED_UI_t *ui, const RobotStatus_t *status, const char *page_name);
static void OLED_DrawProgressBar(OLED_UI_t *ui, uint8_t x, uint8_t y, uint8_t width, uint8_t progress);

// 简单的整数转字符串（避免使用snprintf）
static void int_to_str(int32_t value, char *buf, uint8_t buf_size)
{
  char temp[16];
  uint8_t i = 0, j;
  uint8_t is_neg = 0;

  if (buf_size < 2) {
    buf[0] = '\0';
    return;
  }

  if (value < 0) {
    is_neg = 1;
    if (value == -2147483647 - 1) {  // INT32_MIN 防溢出
      temp[i++] = '8';
      value = 214748364;
    } else {
      value = -value;
    }
  }

  if (value == 0) {
    temp[i++] = '0';
  } else {
    while (value > 0 && i < 15) {
      temp[i++] = '0' + (value % 10);
      value /= 10;
    }
  }

  if (is_neg) {
    temp[i++] = '-';
  }

  if (i >= buf_size) i = buf_size - 1;

  // 反转字符串
  for (j = 0; j < i; j++) {
    buf[j] = temp[i - 1 - j];
  }
  buf[i] = '\0';
}

// 简单的浮点数转字符串
static void float_to_str(float value, uint8_t decimals, char *buf, uint8_t buf_size)
{
  int32_t int_part;
  uint32_t frac_part;
  uint32_t divisor;
  char int_buf[12];
  uint8_t pos = 0;

  if (buf_size < 2) {
    buf[0] = '\0';
    return;
  }

  if (value < 0) {
    buf[pos++] = '-';
    value = -value;
    if (pos >= buf_size - 1) { buf[buf_size-1] = '\0'; return; }
  }

  int_part = (int32_t)value;

  divisor = 1;
  for (uint8_t d = 0; d < decimals; d++) {
    divisor *= 10;
  }
  frac_part = (uint32_t)((value - int_part) * divisor + 0.5f);

  int_to_str(int_part, int_buf, sizeof(int_buf));

  uint8_t len = strlen(int_buf);
  for (uint8_t i = 0; i < len && pos < buf_size - 1; i++) {
    buf[pos++] = int_buf[i];
  }

  if (decimals > 0 && pos < buf_size - 1) {
    buf[pos++] = '.';
  }

  char frac_buf[12];
  int_to_str((int32_t)frac_part, frac_buf, sizeof(frac_buf));
  uint8_t frac_len = strlen(frac_buf);
  for (uint8_t i = 0; i < decimals - frac_len && pos < buf_size - 1; i++) {
    buf[pos++] = '0';
  }
  for (uint8_t i = 0; i < frac_len && pos < buf_size - 1; i++) {
    buf[pos++] = frac_buf[i];
  }

  buf[pos] = '\0';
}

void OLED_UI_Init(OLED_UI_t *ui, SSD1306_Handle_t *display)
{
  memset(ui, 0, sizeof(OLED_UI_t));
  ui->display = display;

  // 将原本的 OLED_PAGE_STATUS 改为 OLED_PAGE_MAP
  ui->current_page = OLED_PAGE_STATUS;

  ui->last_update_ms = 0;
  ui->dirty = true;
}

void OLED_UI_Update(OLED_UI_t *ui, const RobotStatus_t *status)
{
  uint32_t now = HAL_GetTick();

  // 节流：按固定间隔更新（地图页需要更高频率）
  uint32_t interval = (ui->current_page == OLED_PAGE_MAP) ? 100U : OLED_UPDATE_INTERVAL_MS;
  if ((now - ui->last_update_ms) < interval)
  {
    return;
  }
  ui->last_update_ms = now;

  switch (ui->current_page)
  {
    case OLED_PAGE_STATUS:   OLED_DrawStatusPage(ui, status);   break;
    case OLED_PAGE_SENSORS:  OLED_DrawSensorsPage(ui, status);  break;
    case OLED_PAGE_ODOMETRY: OLED_DrawOdometryPage(ui, status); break;
    case OLED_PAGE_PID:      OLED_DrawPidPage(ui, status);      break;
    case OLED_PAGE_BATTERY:  OLED_DrawBatteryPage(ui, status);  break;
    case OLED_PAGE_FAULT:    OLED_DrawFaultPage(ui, status);    break;
    case OLED_PAGE_MAP:      OLED_DrawMapPage(ui, status);      break;
    default:                                                    break;
  }
  
  // 绘制按键反馈（如果正在显示）
  if (ui->key_feedback_active)
  {
    OLED_DrawKeyFeedback(ui);
    if ((now - ui->key_feedback_ms) > KEY_FEEDBACK_DURATION_MS)
    {
      ui->key_feedback_active = false;
    }
  }
  
  SSD1306_UpdateScreen(ui->display);
  ui->last_update_ms = now;
  ui->dirty = false;
}

void OLED_UI_NextPage(OLED_UI_t *ui)
{
  ui->current_page = (OLED_Page_t)((ui->current_page + 1) % OLED_PAGE_COUNT);
  ui->dirty = true;
}

void OLED_UI_PrevPage(OLED_UI_t *ui)
{
  if (ui->current_page == 0)
  {
    ui->current_page = (OLED_Page_t)(OLED_PAGE_COUNT - 1);
  }
  else
  {
    ui->current_page = (OLED_Page_t)(ui->current_page - 1);
  }
  ui->dirty = true;
}

void OLED_UI_GoToPage(OLED_UI_t *ui, OLED_Page_t page)
{
  if (page < OLED_PAGE_COUNT)
  {
    ui->current_page = page;
    ui->dirty = true;
  }
}

OLED_Page_t OLED_UI_GetPage(const OLED_UI_t *ui)
{
  return ui->current_page;
}

KeyAction_t OLED_UI_HandleKeyPress(OLED_UI_t *ui, uint8_t key_index)
{
  KeyAction_t action = KEY_ACTION_NONE;

  // 根据当前任务阶段显示不同的按键反馈
  extern TaskPhase_t s_task_phase;

  switch (key_index)
  {
    case 0:  // K1: 开始/停止探索
      if (s_task_phase == TASK_PHASE_NONE)
      {
        action = KEY_ACTION_EXPLORE;
        OLED_UI_ShowKeyFeedback(ui, "START EXPLORE");
      }
      else if (s_task_phase == TASK_PHASE_EXPLORING)
      {
        // 手动停止探索
        action = KEY_ACTION_STOP;
        OLED_UI_ShowKeyFeedback(ui, "STOP EXPLORE");
      }
      else
      {
        OLED_UI_ShowKeyFeedback(ui, "BUSY!");
      }
      break;

    case 1:  // K2: 导航/确认
      if (s_task_phase == TASK_PHASE_EXPLORING)
      {
        // 停止探索，切换到导航模式
        action = KEY_ACTION_NAVIGATE;
        OLED_UI_ShowKeyFeedback(ui, "START NAV");
      }
      else if (s_task_phase == TASK_PHASE_NAVIGATING)
      {
        // 停止导航
        action = KEY_ACTION_STOP;
        OLED_UI_ShowKeyFeedback(ui, "STOP NAV");
      }
      else if (s_task_phase == TASK_PHASE_RETURN_HOME)
      {
        // 停止回家
        action = KEY_ACTION_STOP;
        OLED_UI_ShowKeyFeedback(ui, "STOP HOME");
      }
      else
      {
        OLED_UI_ShowKeyFeedback(ui, "NO GOAL!");
      }
      break;

    case 2:  // K3: 返回起点
      if (s_task_phase == TASK_PHASE_EXPLORING || s_task_phase == TASK_PHASE_NAVIGATING)
      {
        action = KEY_ACTION_RETURN_HOME;
        OLED_UI_ShowKeyFeedback(ui, "GO HOME");
      }
      else
      {
        OLED_UI_ShowKeyFeedback(ui, "NOT EXPLORED!");
      }
      break;

    case 3:  // K4: 急停
      action = KEY_ACTION_ESTOP;
      OLED_UI_ShowKeyFeedback(ui, "EMERGENCY STOP!");
      break;

    default: break;
  }

  return action;
}

void OLED_UI_ShowKeyFeedback(OLED_UI_t *ui, const char *message)
{
  if (message != NULL)
  {
    strncpy(ui->key_feedback_text, message, sizeof(ui->key_feedback_text) - 1);
    ui->key_feedback_text[sizeof(ui->key_feedback_text) - 1] = '\0';
  }
  ui->key_feedback_active = true;
  ui->key_feedback_ms = HAL_GetTick();
  ui->dirty = true;
}

const char* OLED_UI_GetPageName(OLED_Page_t page)
{
  if (page < OLED_PAGE_COUNT)
  {
    return g_page_names[page];
  }
  return "UNKNOWN";
}

void OLED_UI_ForceRefresh(OLED_UI_t *ui)
{
  ui->dirty = true;
}

// ==================== 页面绘制函数 ====================

static void OLED_DrawHeader(OLED_UI_t *ui, const RobotStatus_t *status, const char *page_name)
{
  SSD1306_SetCursor(ui->display, 0, 0);
  SSD1306_PrintString(ui->display, "[");
  SSD1306_PrintString(ui->display, page_name);
  SSD1306_PrintString(ui->display, "]");
  SSD1306_PrintString(ui->display, RobotMode_ToString(status->mode));
}

static void OLED_DrawProgressBar(OLED_UI_t *ui, uint8_t x, uint8_t y, uint8_t width, uint8_t progress)
{
  SSD1306_DrawRect(ui->display, x, y, width, 8, SSD1306_COLOR_WHITE);
  uint8_t fill_width = ((uint16_t)progress * (width - 2)) / 100;
  if (fill_width > 0 && fill_width <= (width - 2))
  {
    SSD1306_FillRect(ui->display, x + 1, y + 1, fill_width, 6, SSD1306_COLOR_WHITE);
  }
}

// 页面0: 主状态页面
static void OLED_DrawStatusPage(OLED_UI_t *ui, const RobotStatus_t *status)
{
  SSD1306_Clear(ui->display);

  // 行0: 模式
  SSD1306_SetCursor(ui->display, 0, 0);
  SSD1306_PrintString(ui->display, "MODE:");
  SSD1306_PrintString(ui->display, RobotMode_ToString(status->mode));

  SSD1306_SetCursor(ui->display, 0, 1);
  SSD1306_PrintString(ui->display, "NAV:");
  SSD1306_PrintString(ui->display, NavState_ToString(status->nav_state));

  // 行2: 电池
  SSD1306_SetCursor(ui->display, 0, 2);
  SSD1306_PrintString(ui->display, "BAT:");
  SSD1306_PrintInt(ui->display, (int32_t)status->battery_percent);
  SSD1306_PrintString(ui->display, "%");

  // 行3: LiDAR
  SSD1306_SetCursor(ui->display, 0, 3);
  SSD1306_PrintString(ui->display, "LID:");
  SSD1306_PrintInt(ui->display, (int32_t)(status->lidar_distance_mm / 100));
  SSD1306_PrintString(ui->display, "CM");

  // 行4: 距离
  SSD1306_SetCursor(ui->display, 0, 4);
  SSD1306_PrintString(ui->display, "ODOM:");
  SSD1306_PrintInt(ui->display, (int32_t)status->odometry.distance);

  SSD1306_SetCursor(ui->display, 0, 5);
  SSD1306_PrintString(ui->display, "FLT:");
  SSD1306_PrintString(ui->display, FaultType_ToString(status->active_fault));

  // 行6: 左电机
  SSD1306_SetCursor(ui->display, 0, 6);
  SSD1306_PrintString(ui->display, "LP:");
  SSD1306_PrintInt(ui->display, (int32_t)status->left_pwm);
  SSD1306_PrintString(ui->display, " RP:");
  SSD1306_PrintInt(ui->display, (int32_t)status->right_pwm);

  // 行7: 导航
  SSD1306_SetCursor(ui->display, 0, 7);
  SSD1306_PrintString(ui->display, "SRC:ODOM");
}

// 页面1: 传感器状态页面
static void OLED_DrawSensorsPage(OLED_UI_t *ui, const RobotStatus_t *status)
{
  SSD1306_Clear(ui->display);
  OLED_DrawHeader(ui, status, g_page_names[OLED_PAGE_SENSORS]);
  
  SSD1306_SetCursor(ui->display, 0, 1);
  SSD1306_PrintString(ui->display, "1:LIDAR  ");
  SSD1306_PrintString(ui->display, SensorStatus_ToString(status->sensor_health.lidar));
  
  SSD1306_SetCursor(ui->display, 0, 2);
  SSD1306_PrintString(ui->display, "2:IMU     ");
  SSD1306_PrintString(ui->display, SensorStatus_ToString(status->sensor_health.imu));
  
  SSD1306_SetCursor(ui->display, 0, 3);
  SSD1306_PrintString(ui->display, "3:L-ENC   ");
  SSD1306_PrintString(ui->display, SensorStatus_ToString(status->sensor_health.encoder_left));
  
  SSD1306_SetCursor(ui->display, 0, 4);
  SSD1306_PrintString(ui->display, "4:R-ENC   ");
  SSD1306_PrintString(ui->display, SensorStatus_ToString(status->sensor_health.encoder_right));
  
  SSD1306_SetCursor(ui->display, 0, 5);
  SSD1306_PrintString(ui->display, "5:BAT     ");
  SSD1306_PrintString(ui->display, SensorStatus_ToString(status->sensor_health.battery));
  
  SSD1306_SetCursor(ui->display, 0, 6);
  SSD1306_PrintString(ui->display, "IMU UPD:");
  {
    char buf[12];
    int_to_str((int32_t)status->imu_update_count, buf, sizeof(buf));
    SSD1306_PrintString(ui->display, buf);
  }
  
  SSD1306_SetCursor(ui->display, 0, 7);
  SSD1306_PrintString(ui->display, ">");
}

// 页面2: 里程计/位姿页面
static void OLED_DrawOdometryPage(OLED_UI_t *ui, const RobotStatus_t *status)
{
  char buf[16];
  
  SSD1306_Clear(ui->display);
  OLED_DrawHeader(ui, status, g_page_names[OLED_PAGE_ODOMETRY]);
  
  SSD1306_SetCursor(ui->display, 0, 1);
  SSD1306_PrintString(ui->display, "X:");
  float_to_str(status->odometry.x, 1, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  SSD1306_PrintString(ui->display, "mm");
  
  SSD1306_SetCursor(ui->display, 0, 2);
  SSD1306_PrintString(ui->display, "Y:");
  float_to_str(status->odometry.y, 1, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  SSD1306_PrintString(ui->display, "mm");
  
  SSD1306_SetCursor(ui->display, 0, 3);
  SSD1306_PrintString(ui->display, "TH:");
  float_to_str(status->odometry.theta * 180.0f / 3.14159f, 1, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  SSD1306_PrintString(ui->display, "d");
  
  SSD1306_SetCursor(ui->display, 0, 4);
  SSD1306_PrintString(ui->display, "V:");
  float_to_str(status->odometry.v_linear, 1, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  
  SSD1306_SetCursor(ui->display, 0, 5);
  SSD1306_PrintString(ui->display, "DIST:");
  if (status->odometry.distance > 1000.0f) {
    float_to_str(status->odometry.distance / 1000.0f, 2, buf, sizeof(buf));
    SSD1306_PrintString(ui->display, buf);
    SSD1306_PrintString(ui->display, "m");
  } else {
    float_to_str(status->odometry.distance, 0, buf, sizeof(buf));
    SSD1306_PrintString(ui->display, buf);
  }
  
  SSD1306_SetCursor(ui->display, 0, 6);
  SSD1306_PrintString(ui->display, "L:");
  int_to_str(status->left_encoder_count, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  SSD1306_PrintString(ui->display, " R:");
  int_to_str(status->right_encoder_count, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  
  SSD1306_SetCursor(ui->display, 0, 7);
  SSD1306_PrintString(ui->display, ">");
}

// 页面3: PID参数页面
static void OLED_DrawPidPage(OLED_UI_t *ui, const RobotStatus_t *status)
{
  char buf[16];
  
  SSD1306_Clear(ui->display);
  OLED_DrawHeader(ui, status, g_page_names[OLED_PAGE_PID]);
  
  SSD1306_SetCursor(ui->display, 0, 1);
  SSD1306_PrintString(ui->display, "L-PID:");
  
  SSD1306_SetCursor(ui->display, 0, 2);
  SSD1306_PrintString(ui->display, "Kp:");
  float_to_str(status->left_pid_params.kp, 2, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  SSD1306_PrintString(ui->display, " Ki:");
  float_to_str(status->left_pid_params.ki, 3, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  
  SSD1306_SetCursor(ui->display, 0, 3);
  SSD1306_PrintString(ui->display, "Kd:");
  float_to_str(status->left_pid_params.kd, 2, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  
  SSD1306_SetCursor(ui->display, 0, 4);
  SSD1306_PrintString(ui->display, "R-PID:");
  
  SSD1306_SetCursor(ui->display, 0, 5);
  SSD1306_PrintString(ui->display, "Kp:");
  float_to_str(status->right_pid_params.kp, 2, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  SSD1306_PrintString(ui->display, " Ki:");
  float_to_str(status->right_pid_params.ki, 3, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  
  SSD1306_SetCursor(ui->display, 0, 6);
  SSD1306_PrintString(ui->display, "Kd:");
  float_to_str(status->right_pid_params.kd, 2, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  
  SSD1306_SetCursor(ui->display, 0, 7);
  SSD1306_PrintString(ui->display, ">");
}

// 页面4: 电池/电源页面
static void OLED_DrawBatteryPage(OLED_UI_t *ui, const RobotStatus_t *status)
{
  char buf[16];
  
  SSD1306_Clear(ui->display);
  OLED_DrawHeader(ui, status, g_page_names[OLED_PAGE_BATTERY]);
  
  SSD1306_SetCursor(ui->display, 0, 1);
  SSD1306_PrintString(ui->display, "VOLT:");
  float_to_str(status->battery_voltage_mv / 1000.0f, 2, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  SSD1306_PrintString(ui->display, "V");
  
  SSD1306_SetCursor(ui->display, 0, 2);
  SSD1306_PrintString(ui->display, "LEVEL:");
  int_to_str(status->battery_percent, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  SSD1306_PrintString(ui->display, "%");
  
  OLED_DrawProgressBar(ui, 30, 25, 70, status->battery_percent);
  
  SSD1306_SetCursor(ui->display, 0, 4);
  if (status->battery_percent > 50) {
    SSD1306_PrintString(ui->display, "BATTERY OK");
  } else if (status->battery_percent > 20) {
    SSD1306_PrintString(ui->display, "BATTERY LOW");
  } else {
    SSD1306_PrintString(ui->display, "LOW BATTERY!");
  }
  
  SSD1306_SetCursor(ui->display, 0, 5);
  SSD1306_PrintString(ui->display, "PWR:");
  SSD1306_PrintString(ui->display, SensorStatus_ToString(status->sensor_health.battery));
  
  SSD1306_SetCursor(ui->display, 0, 6);
  SSD1306_PrintString(ui->display, "FAULT:");
  SSD1306_PrintString(ui->display, FaultType_ToString(status->active_fault));
  
  SSD1306_SetCursor(ui->display, 0, 7);
  SSD1306_PrintString(ui->display, ">");
}

// 页面5: 故障详情页面
static void OLED_DrawFaultPage(OLED_UI_t *ui, const RobotStatus_t *status)
{
  char buf[16];
  
  SSD1306_Clear(ui->display);
  OLED_DrawHeader(ui, status, g_page_names[OLED_PAGE_FAULT]);
  
  SSD1306_SetCursor(ui->display, 0, 1);
  SSD1306_PrintString(ui->display, "ERR:");
  SSD1306_PrintString(ui->display, FaultType_ToString(status->active_fault));
  
  SSD1306_SetCursor(ui->display, 0, 2);
  SSD1306_PrintString(ui->display, "COUNT:");
  int_to_str((int32_t)status->fault_count, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  
  SSD1306_SetCursor(ui->display, 0, 3);
  SSD1306_PrintString(ui->display, "SEN:");
  SSD1306_PrintString(ui->display, SensorStatus_ToString(status->sensor_health.lidar));
  SSD1306_PrintString(ui->display, "/");
  SSD1306_PrintString(ui->display, SensorStatus_ToString(status->sensor_health.imu));
  
  SSD1306_SetCursor(ui->display, 0, 4);
  SSD1306_PrintString(ui->display, "UART ERR:");
  int_to_str((int32_t)status->uart_errors, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  
  SSD1306_SetCursor(ui->display, 0, 5);
  SSD1306_PrintString(ui->display, "IMU UPD:");
  int_to_str((int32_t)status->imu_update_count, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  
  SSD1306_SetCursor(ui->display, 0, 6);
  SSD1306_PrintString(ui->display, "LIDAR:");
  int_to_str((int32_t)status->lidar_frames, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
  
  SSD1306_SetCursor(ui->display, 0, 7);
  SSD1306_PrintString(ui->display, ">");
}

// 按键反馈绘制
static void OLED_DrawKeyFeedback(OLED_UI_t *ui)
{
  SSD1306_FillRect(ui->display, 10, 20, 108, 24, SSD1306_COLOR_BLACK);
  SSD1306_DrawRect(ui->display, 10, 20, 108, 24, SSD1306_COLOR_WHITE);
  SSD1306_SetCursor(ui->display, 20, 2);
  SSD1306_PrintString(ui->display, ui->key_feedback_text);
}

// 紧急状态显示（ESTOP/FAULT）
void OLED_UI_ShowEmergency(OLED_UI_t *ui, const RobotStatus_t *status)
{
  SSD1306_Clear(ui->display);
  
  if (status->mode == ROBOT_MODE_ESTOP)
  {
    SSD1306_SetCursor(ui->display, 25, 2);
    SSD1306_PrintString(ui->display, "!!!ESTOP!!!");
    
    SSD1306_SetCursor(ui->display, 15, 4);
    SSD1306_PrintString(ui->display, "EMERGENCY STOP");
    
    SSD1306_FillCircle(ui->display, 20, 32, 5, SSD1306_COLOR_WHITE);
    SSD1306_FillCircle(ui->display, 108, 32, 5, SSD1306_COLOR_WHITE);
  }
  else if (status->active_fault != FAULT_NONE)
  {
    SSD1306_SetCursor(ui->display, 30, 2);
    SSD1306_PrintString(ui->display, "!!!FAULT!!!");
    
    SSD1306_SetCursor(ui->display, 0, 4);
    SSD1306_PrintString(ui->display, "ERR:");
    SSD1306_PrintString(ui->display, FaultType_ToString(status->active_fault));
  }
  
  SSD1306_SetCursor(ui->display, 0, 7);
  SSD1306_PrintString(ui->display, "KEY4=RESET");
  
  SSD1306_UpdateScreen(ui->display);
}

// ==================== SLAM 迷你地图页面 ====================
// 左侧：64x64 高精度像素地图
// 右侧：实时位姿与系统数据
// ==================== SLAM 迷你地图页面 ====================
#define PATH_HISTORY_MAX  128U  // 最大记录 128 个历史轨迹点

typedef struct {
  int16_t gx;
  int16_t gy;
} PathPoint_t;

// 静态轨迹环形缓冲区变量
static PathPoint_t s_path_history[PATH_HISTORY_MAX];
static uint16_t s_path_head = 0U;
static uint16_t s_path_count = 0U;

// ==================== SLAM 迷你地图页面（带路径显示版） ====================
static void OLED_DrawMapPage(OLED_UI_t *ui, const RobotStatus_t *status)
{
  SSD1306_Clear(ui->display);

  Pose2D_t pose = SLAM_GetPose();
  int16_t center_gx, center_gy;
  SLAM_GetPoseGrid(&center_gx, &center_gy);

  // ----------------------------------------------------------------
  // 轨迹记录逻辑：如果位置发生改变，记录进环形缓冲区
  // ----------------------------------------------------------------
  bool should_record = false;
  if (s_path_count == 0U)
  {
    should_record = true;
  }
  else
  {
    // 检查当前网格与上一次记录的网格是否不同（防重，且实现增量记录）
    uint16_t last_idx = (s_path_head == 0U) ? (PATH_HISTORY_MAX - 1U) : (s_path_head - 1U);
    if (s_path_history[last_idx].gx != center_gx || s_path_history[last_idx].gy != center_gy)
    {
      should_record = true;
    }
  }

  if (should_record && status->mode != ROBOT_MODE_IDLE)
  {
    s_path_history[s_path_head].gx = center_gx;
    s_path_history[s_path_head].gy = center_gy;
    s_path_head = (s_path_head + 1U) % PATH_HISTORY_MAX;
    if (s_path_count < PATH_HISTORY_MAX)
    {
      s_path_count++;
    }
  }

  // ----------------------------------------------------------------
  // 1. 绘制左侧 64x64 第一人称视角障碍物地图
  // ----------------------------------------------------------------
  const int16_t map_size = 64;
  const int16_t half_size = map_size / 2;

  for (int16_t dy = -half_size; dy < half_size; dy++)
  {
    for (int16_t dx = -half_size; dx < half_size; dx++)
    {
      int16_t map_x = center_gx + dx;
      int16_t map_y = center_gy + dy;

      uint8_t prob = SLAM_GetCell(map_x, map_y);

      if (prob > 55) // 墙壁障碍物
      {
        int16_t screen_x = half_size + dy;
        int16_t screen_y = half_size - dx;

        if (screen_x >= 0 && screen_x < 64 && screen_y >= 0 && screen_y < 64)
        {
          SSD1306_DrawPixel(ui->display, (uint8_t)screen_x, (uint8_t)screen_y, SSD1306_COLOR_WHITE);
        }
      }
    }
  }

  // ----------------------------------------------------------------
  // 2. 叠加绘制历史行驶轨迹（点阵形式）
  // ----------------------------------------------------------------
  for (uint16_t i = 0; i < s_path_count; i++)
  {
    // 计算历史点在环形缓冲区中的实际索引
    uint16_t idx = (s_path_head >= s_path_count) ?
                   (s_path_head - s_path_count + i) : i;

    int16_t hist_dx = s_path_history[idx].gx - center_gx;
    int16_t hist_dy = s_path_history[idx].gy - center_gy;

    // 转换为当前小车视角下的屏幕坐标
    int16_t path_screen_x = half_size + hist_dy;
    int16_t path_screen_y = half_size - hist_dx;

    // 只有当历史轨迹点在当前 64x64 视野范围内时才绘制
    if (path_screen_x >= 0 && path_screen_x < 64 && path_screen_y >= 0 && path_screen_y < 64)
    {
      // 为了让轨迹点和实线墙壁区分开，我们可以采用间歇点阵（只点亮偶数像素点）
      if ((path_screen_x + path_screen_y) % 2 == 0)
      {
        SSD1306_DrawPixel(ui->display, (uint8_t)path_screen_x, (uint8_t)path_screen_y, SSD1306_COLOR_WHITE);
      }
    }
  }

  // ----------------------------------------------------------------
  // 3. 绘制地图中心的小车本体 (十字形标识)
  // ----------------------------------------------------------------
  SSD1306_DrawPixel(ui->display, half_size, half_size, SSD1306_COLOR_WHITE);
  SSD1306_DrawPixel(ui->display, half_size - 1, half_size, SSD1306_COLOR_WHITE);
  SSD1306_DrawPixel(ui->display, half_size + 1, half_size, SSD1306_COLOR_WHITE);
  SSD1306_DrawPixel(ui->display, half_size, half_size - 1, SSD1306_COLOR_WHITE);
  SSD1306_DrawPixel(ui->display, half_size, half_size + 1, SSD1306_COLOR_WHITE);

  // 4. 绘制右侧文本状态信息
  char buf[16];
  SSD1306_SetCursor(ui->display, 68, 0);
  SSD1306_PrintString(ui->display, "SLAM MAP");

  SSD1306_SetCursor(ui->display, 68, 1);
  // 显示当前设置阶段
  extern uint8_t s_setup_step;
  extern TaskPhase_t s_task_phase;
  switch (s_setup_step)
  {
    case 0: SSD1306_PrintString(ui->display, "IDLE     "); break;
    case 1:
      switch (s_task_phase)
      {
        case TASK_PHASE_EXPLORING:  SSD1306_PrintString(ui->display, "EXPLORE "); break;
        case TASK_PHASE_NAVIGATING: SSD1306_PrintString(ui->display, "NAVIGATE "); break;
        case TASK_PHASE_RETURN_HOME: SSD1306_PrintString(ui->display, "RET.HOME "); break;
        default:                     SSD1306_PrintString(ui->display, "SET GOAL "); break;
      }
      break;
    default: SSD1306_PrintString(ui->display, "UNKNOWN  "); break;
  }

  SSD1306_SetCursor(ui->display, 68, 2);
  SSD1306_PrintString(ui->display, "X:");
  float_to_str(pose.x, 2, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);

  SSD1306_SetCursor(ui->display, 68, 4);
  SSD1306_PrintString(ui->display, "Y:");
  float_to_str(pose.y, 2, buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);

  SSD1306_SetCursor(ui->display, 68, 6);
  SSD1306_PrintString(ui->display, "Th:");
  int_to_str((int32_t)(pose.theta * 180.0f / 3.14159f), buf, sizeof(buf));
  SSD1306_PrintString(ui->display, buf);
}
