#ifndef BLUETOOTH_H
#define BLUETOOTH_H

#include "stm32f4xx_hal.h"
#include "robot_state.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
  BT_CMD_NONE = 0,
  BT_CMD_FORWARD,
  BT_CMD_BACKWARD,
  BT_CMD_LEFT,
  BT_CMD_RIGHT,
  BT_CMD_STOP,
  BT_CMD_START_AUTO,
  BT_CMD_START_EXPLORE,
  BT_CMD_STOP_EXPLORE,
  BT_CMD_RETURN_HOME,
  BT_CMD_ESTOP,
  BT_CMD_MANUAL_MODE,
  BT_CMD_TEST_LEFT_FORWARD,
  BT_CMD_TEST_RIGHT_FORWARD,
  BT_CMD_TEST_LEFT_BACKWARD,
  BT_CMD_TEST_RIGHT_BACKWARD,
  BT_CMD_SET_LEFT_PWM,
  BT_CMD_SET_RIGHT_PWM,
  BT_CMD_NAVIGATE_TO_GRID,   // 导航到网格坐标
  BT_CMD_NAVIGATE_TO_WORLD    // 导航到世界坐标
} BluetoothCommandType_t;

typedef struct {
  BluetoothCommandType_t type;
  uint16_t value;
  char     cmd_str[32];  // 原始字符串命令
} BluetoothCommand_t;

void Bluetooth_Init(UART_HandleTypeDef *uart);
void Bluetooth_OnRxCplt(UART_HandleTypeDef *uart);
void Bluetooth_OnError(UART_HandleTypeDef *uart);
bool Bluetooth_GetCommand(BluetoothCommand_t *cmd);
void Bluetooth_SendLine(const char *line);
void Bluetooth_SendTelemetry(const RobotStatus_t *status);
void Bluetooth_SendMap(void);  // 发送SLAM地图

#endif /* BLUETOOTH_H */
