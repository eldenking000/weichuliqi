#ifndef OLED_UI_H
#define OLED_UI_H

#include "ssd1306.h"
#include "robot_state.h"
#include <stdbool.h>
#include <stdint.h>

// OLED显示页面枚举
typedef enum {
  OLED_PAGE_STATUS = 0,      // 主状态页面
  OLED_PAGE_SENSORS,          // 传感器状态页面
  OLED_PAGE_ODOMETRY,         // 里程计/位姿页面
  OLED_PAGE_PID,              // PID参数页面
  OLED_PAGE_BATTERY,          // 电池/电源页面
  OLED_PAGE_FAULT,            // 故障详情页面
  OLED_PAGE_MAP,              // SLAM 地图页面
  OLED_PAGE_COUNT             // 页面总数
} OLED_Page_t;

// 按键动作
typedef enum {
  KEY_ACTION_NONE = 0,
  KEY_ACTION_EXPLORE,
  KEY_ACTION_NAVIGATE,
  KEY_ACTION_RETURN_HOME,
  KEY_ACTION_STOP,
  KEY_ACTION_ESTOP,
  KEY_ACTION_MODE_CHANGE,
  KEY_ACTION_PAGE_NEXT,
  KEY_ACTION_PAGE_PREV
} KeyAction_t;

// OLED UI句柄
typedef struct {
  SSD1306_Handle_t *display;
  OLED_Page_t current_page;
  uint32_t last_update_ms;
  bool dirty;                    // 显示需要刷新
  bool key_feedback_active;       // 按键反馈显示
  uint32_t key_feedback_ms;       // 按键反馈时间戳
  char key_feedback_text[32];    // 按键反馈文本
  uint8_t cursor_cache[SSD1306_PAGES][SSD1306_WIDTH]; // 光标缓存
} OLED_UI_t;

// 初始化
void OLED_UI_Init(OLED_UI_t *ui, SSD1306_Handle_t *display);

// 更新显示（主循环调用，非阻塞）
void OLED_UI_Update(OLED_UI_t *ui, const RobotStatus_t *status);

// 页面切换
void OLED_UI_NextPage(OLED_UI_t *ui);
void OLED_UI_PrevPage(OLED_UI_t *ui);
void OLED_UI_GoToPage(OLED_UI_t *ui, OLED_Page_t page);
OLED_Page_t OLED_UI_GetPage(const OLED_UI_t *ui);

// 按键处理
KeyAction_t OLED_UI_HandleKeyPress(OLED_UI_t *ui, uint8_t key_index);

// 显示按键反馈
void OLED_UI_ShowKeyFeedback(OLED_UI_t *ui, const char *message);

// 获取当前页面名称
const char* OLED_UI_GetPageName(OLED_Page_t page);

// 强制刷新显示
void OLED_UI_ForceRefresh(OLED_UI_t *ui);

// 急停/故障紧急显示
void OLED_UI_ShowEmergency(OLED_UI_t *ui, const RobotStatus_t *status);

#endif /* OLED_UI_H */
