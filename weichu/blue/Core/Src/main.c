/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bluetooth.h"
#include "avoidance.h"
#include "encoder.h"
#include "lidar.h"
#include "lidar_scan.h"
#include "motor.h"
#include "mpu6500.h"
#include "oled_ui.h"
#include "odometry.h"
#include "pid.h"
#include "robot_state.h"
#include "slam.h"
#include "ssd1306.h"
#include "astar.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ENCODER_PERIOD_MS 20U
#define LEFT_FEEDFORWARD_PWM_PER_DELTA 6.6f
#define LEFT_FORWARD_MAX_PWM MOTOR_PWM_MAX
#define LEFT_MIN_RUN_PWM 0.0f
#define MOTOR_CTRL_DT_S 0.02f
#define MOTOR_BACKWARD_LEFT_TARGET_DELTA -140
#define MOTOR_BACKWARD_RIGHT_TARGET_DELTA -70
#define MOTOR_FORWARD_LEFT_TARGET_DELTA 69
#define MOTOR_FORWARD_RIGHT_TARGET_DELTA 69
#define MOTOR_FORWARD_START_MS 500U
#define MOTOR_FORWARD_START_RIGHT_TARGET_DELTA 100
#define AUTO_FORWARD_START_MS 500U
#define AUTO_FORWARD_START_LEFT_TARGET_DELTA 60
#define AUTO_FORWARD_START_RIGHT_TARGET_DELTA 60
#define AUTO_FORWARD_START_RIGHT_MIN_PWM 400
#define MOTOR_TARGET_TURN_DELTA 45
#define MOTOR_TARGET_DELTA 70
#define RIGHT_FEEDFORWARD_PWM_PER_DELTA 5.9f
#define RIGHT_MIN_RUN_PWM 0.0f
#define TELEMETRY_PERIOD_MS 100U
#define RTOS_LIDAR_TASK_PERIOD_MS 1U
#define RTOS_CONTROL_TASK_PERIOD_MS ENCODER_PERIOD_MS
#define RTOS_IMU_TASK_PERIOD_MS 10U
#define RTOS_SLAM_TASK_PERIOD_MS 50U
#define RTOS_UI_TASK_PERIOD_MS 20U
#define RTOS_LIDAR_STACK_WORDS 256U
#define RTOS_CONTROL_STACK_WORDS 512U
#define RTOS_IMU_STACK_WORDS 384U
#define RTOS_SLAM_STACK_WORDS 1024U
#define RTOS_UI_STACK_WORDS 768U
#define NAV_HEADING_HARD_TURN_RAD 0.75f
#define NAV_TURN_DELTA_PER_RAD 45.0f
#define NAV_MAX_TURN_DELTA 35
#define NAV_FORWARD_DELTA 50
#define NAV_MIN_FORWARD_DELTA 18
#define NAV_FRONT_BLOCK_MM 180U
#define NAV_REPLAN_INTERVAL_MS 800U
#define NAV_LIDAR_TIMEOUT_MS 500U
#define EXPLORE_NODE_MAX 80U
#define EXPLORE_NODE_RADIUS_CELLS 5
#define EXPLORE_SIDE_OPEN_MM 650U
#define EXPLORE_FRONT_OPEN_MM 650U
#define EXPLORE_FRONT_BLOCK_MM 600U
#define EXPLORE_JUNCTION_COOLDOWN_MS 900U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart6_rx;

/* USER CODE BEGIN PV */
static RobotStatus_t g_robot_status;
static uint32_t g_last_encoder_ms = 0U;
static uint32_t g_forward_start_ms = 0U;
static uint8_t g_forward_start_active = 0U;
static uint32_t g_auto_forward_start_ms = 0U;
static uint8_t g_auto_forward_start_active = 0U;
static AvoidanceState_t g_last_avoidance_state = AVOIDANCE_STATE_FORWARD;
static PID_t g_left_pid;
static PID_t g_right_pid;
static MPU6500_Handle_t g_mpu6500;
static SSD1306_Handle_t g_oled;
static OLED_UI_t g_oled_ui;
uint16_t adc_val;
float    adc_vol;

// ADC 绉诲姩骞冲潎婊ゆ尝
#define ADC_FILTER_SIZE  8U
static uint16_t s_adc_filter_buf[3][ADC_FILTER_SIZE];
static uint8_t  s_adc_filter_idx[3];
static uint16_t s_adc_filter_sum[3];
static bool     s_adc_filter_init = false;

// 浼犳劅鍣ㄨ秴鏃惰鏁板櫒
static uint32_t g_lidar_timeout_cnt = 0U;
static uint32_t g_imu_timeout_cnt = 0U;
#define SENSOR_TIMEOUT_THRESHOLD  100U
#define KEY_PRESSED  GPIO_PIN_RESET

// 任务阶段状态
TaskPhase_t s_task_phase = TASK_PHASE_NONE;

// 设置阶段（0=空闲/设置起点，1=设置终点）
uint8_t s_setup_step = 0;

// 起点坐标
int16_t s_start_gx = 45;
int16_t s_start_gy = 45;

// 终点坐标
int16_t s_goal_gx = -1;
int16_t s_goal_gy = -1;
static volatile bool s_estop_notice_pending = false;
static TaskHandle_t s_lidar_task_handle = NULL;
static TaskHandle_t s_control_task_handle = NULL;
static TaskHandle_t s_imu_task_handle = NULL;
static TaskHandle_t s_slam_task_handle = NULL;
static TaskHandle_t s_ui_task_handle = NULL;
static SemaphoreHandle_t s_i2c_mutex = NULL;

typedef struct {
  int16_t gx;
  int16_t gy;
  uint8_t tried_mask;
  uint8_t visits;
} ExploreNode_t;

static ExploreNode_t s_explore_nodes[EXPLORE_NODE_MAX];
static uint8_t s_explore_node_count = 0U;
static uint32_t s_explore_last_decision_ms = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
void App_EStopCallback(void); // non-static: called from EXTI in stm32f4xx_it.c
static void App_HandleBluetoothCommand(const BluetoothCommand_t *cmd);
static int16_t App_ClampSignedPwm(float value);
static int16_t App_ApplyTargetDirectionLimit(int16_t pwm, int32_t target_delta);
static void App_SetMotorTargets(int32_t left_delta, int32_t right_delta);
static float App_TargetFeedForward(int32_t target_delta, float pwm_per_delta, float min_pwm);
static void App_UpdateEncoder(void);
static void App_UpdateTelemetry(void);
static void App_UpdateAvoidance(void);
static void App_UpdateIMU(void);
static void App_UpdateSLAM(void);    // SLAM 寤哄浘
static void App_UpdateNavigation(void);  // A* 导航
static void App_UpdateOLED_UI(void);  // 鏂癘LED UI绯荤粺
static void App_UpdateSensors(void);
static void App_UpdateADC(void);
static void App_CreateTasks(void);
static void App_LidarTask(void *argument);
static void App_ControlTask(void *argument);
static void App_ImuTask(void *argument);
static void App_SlamTask(void *argument);
static void App_UiCommsTask(void *argument);
static void App_SendRtosStatus(void);
static void App_HandlePendingEstopNotice(void);
static bool App_LockI2C(TickType_t timeout_ticks);
static void App_UnlockI2C(void);
static void App_StopMotion(void);
static void App_SafeStop(FaultType_t fault, const char *reason);
static bool App_CommandIsMotion(const BluetoothCommand_t *cmd);
static bool App_NavPlanToGrid(int16_t target_gx, int16_t target_gy, char *out, size_t out_size);
static bool App_NavPlanToWorld(float target_x, float target_y, char *out, size_t out_size);
static bool App_NavCanRun(char *reason, size_t reason_size);
static bool App_NavStartIfSafe(NavState_t nav_state, char *out, size_t out_size);
static void App_SendNavStatus(void);
static void App_SendFaultStatus(void);
static void App_SendPoseStatus(void);
static bool App_StartExplore(char *out, size_t out_size);
static bool App_StopExplore(char *out, size_t out_size);
static void App_ResetExploreMemory(void);
static AvoidanceCommand_t App_UpdateExploreDecision(const LidarScanSectors_t *sectors,
                                                    AvoidanceCommand_t base_cmd,
                                                    uint32_t now_ms);
// 按键处理函数
// ============================================================
// 按键功能定义:
//   KEY1(PC0)=返回原点  KEY2(PC1)=启动/停止自动避障  KEY3(PC2)=页面切换
//   KEY4(PC13)=急停, 通过 EXTI 中断单独处理
// ============================================================
#define KEY_DEBOUNCE_MS 200U

// ============================================================
// 按键处理函数 - 三阶段任务流程
// ============================================================
// 按键功能:
//   KEY1(PC0)=开始探索/停止探索
//   KEY2(PC1)=导航到终点/停止导航/确认位置
//   KEY3(PC2)=返回起点/取消/页面切换
//   KEY4(PC13)=急停
// ============================================================
static void App_HandleKeys(void)
{
  static uint32_t last_key1_time = 0;
  static uint32_t last_key2_time = 0;
  static uint32_t last_key3_time = 0;
  static uint32_t last_key4_time = 0;
  uint32_t now = HAL_GetTick();

  // ============================================================
  // KEY4 (PC3) = 清除急停/故障，恢复空闲
  // ============================================================
  if ((now - last_key4_time) >= KEY_DEBOUNCE_MS &&
      HAL_GPIO_ReadPin(GPIOC, KEY4_Pin) == KEY_PRESSED)
  {
    App_StopMotion();
    AStar_CancelPath();
    Avoidance_Reset();
    App_ResetExploreMemory();
    RobotStatus_ClearFault(&g_robot_status);
    g_robot_status.mode = ROBOT_MODE_IDLE;
    g_robot_status.nav_state = NAV_STATE_IDLE;
    s_task_phase = TASK_PHASE_NONE;
    s_setup_step = 0U;
    s_estop_notice_pending = false;
    Bluetooth_SendLine("FAULT: CLEARED BY KEY4\r\n");
    OLED_UI_ShowKeyFeedback(&g_oled_ui, "FAULT CLEARED");
    last_key4_time = now;
  }

  // ============================================================
  // KEY1 (PC0) = 开始探索并设置起点 / 停止并设置终点
  // ============================================================
  if ((now - last_key1_time) >= KEY_DEBOUNCE_MS &&
      HAL_GPIO_ReadPin(GPIOC, KEY1_Pin) == KEY_PRESSED)
  {
    if (g_robot_status.mode == ROBOT_MODE_ESTOP ||
        g_robot_status.active_fault != FAULT_NONE)
    {
      OLED_UI_ShowKeyFeedback(&g_oled_ui, "[K1] ESTOP! USE K4");
    }
    else if (s_task_phase == TASK_PHASE_EXPLORING ||
             g_robot_status.mode == ROBOT_MODE_EXPLORE ||
             g_robot_status.mode == ROBOT_MODE_AUTO_AVOID)
    {
      char buf[80];
      (void)App_StopExplore(buf, sizeof(buf));
      Bluetooth_SendLine(buf);
      OLED_UI_ShowKeyFeedback(&g_oled_ui, "GOAL SET");
    }
    else if (s_task_phase == TASK_PHASE_NONE)
    {
      char buf[80];
      if (App_StartExplore(buf, sizeof(buf)))
      {
        Bluetooth_SendLine(buf);
        OLED_UI_ShowKeyFeedback(&g_oled_ui, "EXPLORE");
      }
      else
      {
        Bluetooth_SendLine(buf);
        OLED_UI_ShowKeyFeedback(&g_oled_ui, "EXP FAIL");
      }
    }
    else
    {
      OLED_UI_ShowKeyFeedback(&g_oled_ui, "BUSY");
    }
    last_key1_time = now;
  }

  // ============================================================
  // KEY2 (PC1) = 导航到终点 / 停止
  // ============================================================
  if ((now - last_key2_time) >= KEY_DEBOUNCE_MS &&
      HAL_GPIO_ReadPin(GPIOC, KEY2_Pin) == KEY_PRESSED)
  {
    if (g_robot_status.mode == ROBOT_MODE_ESTOP ||
        g_robot_status.active_fault != FAULT_NONE)
    {
      OLED_UI_ShowKeyFeedback(&g_oled_ui, "[K2] ESTOP! USE K4");
    }
    else if (s_task_phase == TASK_PHASE_NAVIGATING)
    {
      // 停止导航
      App_SafeStop(FAULT_NONE, "NAV: CANCELLED\r\n");
      OLED_UI_ShowKeyFeedback(&g_oled_ui, "STOP NAV");
    }
    else if (s_task_phase == TASK_PHASE_RETURN_HOME)
    {
      // 停止回家
      App_SafeStop(FAULT_NONE, "NAV: CANCELLED\r\n");
      OLED_UI_ShowKeyFeedback(&g_oled_ui, "STOP HOME");
    }
    else if (s_goal_gx > 0 && s_goal_gy > 0)
    {
      // 有终点，开始导航
      char buf[64];
      if (App_NavPlanToGrid(s_goal_gx, s_goal_gy, buf, sizeof(buf)))
      {
        g_robot_status.mode = ROBOT_MODE_IDLE;
        Bluetooth_SendLine(buf);
        OLED_UI_ShowKeyFeedback(&g_oled_ui, "PLAN OK");
      }
      else
      {
        Bluetooth_SendLine(buf);
        OLED_UI_ShowKeyFeedback(&g_oled_ui, "NO PATH!");
      }
    }
    else
    {
      OLED_UI_ShowKeyFeedback(&g_oled_ui, "NO GOAL!");
    }
    last_key2_time = now;
  }

  // ============================================================
  // KEY3 (PC2) = 返回起点 / 页面切换
  // ============================================================
  if ((now - last_key3_time) >= KEY_DEBOUNCE_MS &&
      HAL_GPIO_ReadPin(GPIOC, KEY3_Pin) == KEY_PRESSED)
  {
    if (g_robot_status.mode == ROBOT_MODE_ESTOP ||
        g_robot_status.active_fault != FAULT_NONE)
    {
      OLED_UI_ShowKeyFeedback(&g_oled_ui, "[K3] ESTOP! USE K4");
    }
    else if (s_task_phase == TASK_PHASE_EXPLORING || s_task_phase == TASK_PHASE_NAVIGATING)
    {
      // 停止当前任务，开始返回起点
      g_robot_status.mode = ROBOT_MODE_IDLE;
      App_SetMotorTargets(0, 0);

      char buf[64];
      if (App_NavPlanToGrid(s_start_gx, s_start_gy, buf, sizeof(buf)))
      {
        Bluetooth_SendLine(buf);
        OLED_UI_ShowKeyFeedback(&g_oled_ui, "HOME PLAN OK");
      }
      else
      {
        Bluetooth_SendLine(buf);
        OLED_UI_ShowKeyFeedback(&g_oled_ui, "NO PATH!");
      }
    }
    else if (s_task_phase == TASK_PHASE_RETURN_HOME)
    {
      // 取消返回
      App_SafeStop(FAULT_NONE, "NAV: CANCELLED\r\n");
      OLED_UI_ShowKeyFeedback(&g_oled_ui, "CANCEL HOME");
    }
    else
    {
      // 空闲状态：页面切换
      OLED_UI_NextPage(&g_oled_ui);
      OLED_UI_ShowKeyFeedback(&g_oled_ui, "PAGE");
    }
    last_key3_time = now;
  }

  // KEY4(PC13/B1) 急停通过 EXTI 中断处理，不在此轮询
}
uint16_t ADC_Read(void);
static void App_CheckFaults(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART3_UART_Init();
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  MX_TIM6_Init();
  MX_USART6_UART_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  RobotStatus_Init(&g_robot_status);
  PID_Init(&g_left_pid, 0.4f, 0.0f, 0.0f, -120.0f, 120.0f);
  PID_Init(&g_right_pid, 0.4f, 0.0f, 0.0f, -120.0f, 120.0f);
  Motor_Init(&htim2);
  Encoder_Init(&htim3, &htim1);
  Odometry_Init();
  Bluetooth_Init(&huart3);
  Lidar_Init(&huart6);
  LidarScan_Init();
  Avoidance_Init();
  Lidar_StartScan();
  SLAM_Init();
  AStar_Init();

  if (MPU6500_Init(&g_mpu6500, &hi2c1, MPU6500_I2C_ADDR,
                   MPU6500_ACCEL_RANGE_2G, MPU6500_GYRO_RANGE_250DPS))
  {
    Bluetooth_SendLine("MPU6500 init OK\r\n");
  }
  else
  {
    Bluetooth_SendLine("MPU6500 init FAILED\r\n");
  }

  bool oled_ok = SSD1306_Init(&g_oled, &hi2c1, SSD1306_I2C_ADDR);
  if (!oled_ok)
  {
    oled_ok = SSD1306_Init(&g_oled, &hi2c1, SSD1306_I2C_ADDR_ALT);
  }

  if (oled_ok)
  {
    SSD1306_Clear(&g_oled);
    SSD1306_SetCursor(&g_oled, 0, 0);
    SSD1306_PrintString(&g_oled, "AMR Initializing...");
    SSD1306_UpdateScreen(&g_oled);
    
    // 鍒濆鍖朞LED UI绯荤粺
    OLED_UI_Init(&g_oled_ui, &g_oled);
    
    Bluetooth_SendLine("OLED init OK\r\n");
  }
  else
  {
    Bluetooth_SendLine("OLED init FAILED\r\n");
  }

  Bluetooth_SendLine("AMR telemetry ready\r\n");
  Bluetooth_SendLine("FreeRTOS task scheduler starting\r\n");
  App_CreateTasks();
  vTaskStartScheduler();
  Bluetooth_SendLine("RTOS: SCHEDULER FAILED\r\n");
  SSD1306_Clear(&g_oled);
  SSD1306_SetCursor(&g_oled, 0, 0);
  SSD1306_PrintString(&g_oled, "RTOS START FAIL");
  SSD1306_SetCursor(&g_oled, 0, 2);
  SSD1306_PrintString(&g_oled, "CHECK HEAP/STACK");
  SSD1306_UpdateScreen(&g_oled);
  Error_Handler();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 360;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8399;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 499;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 921600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 460800;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1|GPIO_PIN_4|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /* EXTI15_10 interrupt init for KEY4 (PC13 / EStop) */
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /*Configure GPIO pin : PC0 (KEY1) */
  GPIO_InitStruct.Pin = KEY1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : KEY2_Pin KEY3_Pin KEY4_Pin */
  GPIO_InitStruct.Pin = KEY2_Pin|KEY3_Pin|KEY4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA1 PA4 LD2_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_4|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void App_CreateTasks(void)
{
  BaseType_t ok = pdPASS;

  s_i2c_mutex = xSemaphoreCreateMutex();
  if (s_i2c_mutex == NULL)
  {
    Bluetooth_SendLine("RTOS: I2C MUTEX FAILED\r\n");
    Error_Handler();
  }

  if (xTaskCreate(App_LidarTask, "sense_lidar",
                  RTOS_LIDAR_STACK_WORDS, NULL,
                  tskIDLE_PRIORITY + 5U, &s_lidar_task_handle) != pdPASS)
  {
    ok = pdFAIL;
  }
  if (xTaskCreate(App_ControlTask, "act_ctrl",
                  RTOS_CONTROL_STACK_WORDS, NULL,
                  tskIDLE_PRIORITY + 4U, &s_control_task_handle) != pdPASS)
  {
    ok = pdFAIL;
  }
  if (xTaskCreate(App_ImuTask, "sense_imu",
                  RTOS_IMU_STACK_WORDS, NULL,
                  tskIDLE_PRIORITY + 3U, &s_imu_task_handle) != pdPASS)
  {
    ok = pdFAIL;
  }
  if (xTaskCreate(App_SlamTask, "think_slam",
                  RTOS_SLAM_STACK_WORDS, NULL,
                  tskIDLE_PRIORITY + 2U, &s_slam_task_handle) != pdPASS)
  {
    ok = pdFAIL;
  }
  if (xTaskCreate(App_UiCommsTask, "ui_comms",
                  RTOS_UI_STACK_WORDS, NULL,
                  tskIDLE_PRIORITY + 1U, &s_ui_task_handle) != pdPASS)
  {
    ok = pdFAIL;
  }

  if (ok != pdPASS)
  {
    Bluetooth_SendLine("RTOS: TASK CREATE FAILED\r\n");
    Error_Handler();
  }
}

static void App_LidarTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();

  for (;;)
  {
    Lidar_Process();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(RTOS_LIDAR_TASK_PERIOD_MS));
  }
}

static void App_ControlTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();

  for (;;)
  {
    App_UpdateAvoidance();
    App_UpdateNavigation();
    App_UpdateEncoder();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(RTOS_CONTROL_TASK_PERIOD_MS));
  }
}

static void App_ImuTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();

  for (;;)
  {
    if (App_LockI2C(pdMS_TO_TICKS(5U)))
    {
      App_UpdateIMU();
      App_UnlockI2C();
    }
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(RTOS_IMU_TASK_PERIOD_MS));
  }
}

static void App_SlamTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();

  for (;;)
  {
    App_UpdateSLAM();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(RTOS_SLAM_TASK_PERIOD_MS));
  }
}

static void App_UiCommsTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t last_boot_diag_ms = 0U;
  uint8_t boot_diag_count = 0U;

  for (;;)
  {
    BluetoothCommand_t bt_cmd;
    uint32_t now = HAL_GetTick();

    App_UpdateTelemetry();
    App_UpdateSensors();
    App_UpdateADC();
    App_UpdateOLED_UI();
    App_HandleKeys();
    App_HandlePendingEstopNotice();

    if (Bluetooth_GetCommand(&bt_cmd))
    {
      App_HandleBluetoothCommand(&bt_cmd);
    }

    if (boot_diag_count < 30U &&
        (uint32_t)(now - last_boot_diag_ms) >= 1000U)
    {
      LidarStatus_t lidar = Lidar_GetStatus();
      char boot_buf[96];
      snprintf(boot_buf, sizeof(boot_buf),
               "BOOT:RTOS OK,DMA=%u,BT=OK,HEAP=%lu\r\n",
               lidar.dma_enabled ? 1U : 0U,
               (unsigned long)xPortGetFreeHeapSize());
      Bluetooth_SendLine(boot_buf);
      last_boot_diag_ms = now;
      boot_diag_count++;
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(RTOS_UI_TASK_PERIOD_MS));
  }
}

static uint32_t App_TaskStackHighWater(TaskHandle_t handle)
{
  if (handle == NULL)
  {
    return 0U;
  }
  return (uint32_t)uxTaskGetStackHighWaterMark(handle);
}

static void App_SendRtosStatus(void)
{
  LidarStatus_t lidar = Lidar_GetStatus();
  char buf[200];
  snprintf(buf, sizeof(buf),
           "RTOS: heap=%lu,minheap=%lu,stacks[L=%lu,C=%lu,I=%lu,S=%lu,U=%lu],ldma=%u,ldb=%lu\r\n",
           (unsigned long)xPortGetFreeHeapSize(),
           (unsigned long)xPortGetMinimumEverFreeHeapSize(),
           (unsigned long)App_TaskStackHighWater(s_lidar_task_handle),
           (unsigned long)App_TaskStackHighWater(s_control_task_handle),
           (unsigned long)App_TaskStackHighWater(s_imu_task_handle),
           (unsigned long)App_TaskStackHighWater(s_slam_task_handle),
           (unsigned long)App_TaskStackHighWater(s_ui_task_handle),
           lidar.dma_enabled ? 1U : 0U,
           (unsigned long)lidar.dma_bytes);
  Bluetooth_SendLine(buf);
}

static void App_HandlePendingEstopNotice(void)
{
  if (!s_estop_notice_pending)
  {
    return;
  }

  s_estop_notice_pending = false;
  if (App_LockI2C(pdMS_TO_TICKS(20U)))
  {
    SSD1306_Clear(&g_oled);
    SSD1306_SetCursor(&g_oled, 0, 2);
    SSD1306_PrintString(&g_oled, "!! EMERGENCY !!");
    SSD1306_SetCursor(&g_oled, 0, 4);
    SSD1306_PrintString(&g_oled, "!!  STOP   !!");
    SSD1306_SetCursor(&g_oled, 0, 6);
    SSD1306_PrintString(&g_oled, "KEY4 ACTIVATED");
    SSD1306_UpdateScreen(&g_oled);
    App_UnlockI2C();
  }

  Bluetooth_SendLine("!! E-STOP ACTIVATED !!\r\n");
}

static bool App_LockI2C(TickType_t timeout_ticks)
{
  if (s_i2c_mutex == NULL)
  {
    return true;
  }
  return xSemaphoreTake(s_i2c_mutex, timeout_ticks) == pdTRUE;
}

static void App_UnlockI2C(void)
{
  if (s_i2c_mutex != NULL)
  {
    xSemaphoreGive(s_i2c_mutex);
  }
}

static void App_StopMotion(void)
{
  g_forward_start_active = 0U;
  g_auto_forward_start_active = 0U;
  g_robot_status.left_target_delta = 0;
  g_robot_status.right_target_delta = 0;
  g_robot_status.left_pwm = 0;
  g_robot_status.right_pwm = 0;
  PID_Reset(&g_left_pid);
  PID_Reset(&g_right_pid);
  Motor_Stop();
}

static void App_ResetExploreMemory(void)
{
  memset(s_explore_nodes, 0, sizeof(s_explore_nodes));
  s_explore_node_count = 0U;
  s_explore_last_decision_ms = 0U;
}

static bool App_StartExplore(char *out, size_t out_size)
{
  if (g_robot_status.mode == ROBOT_MODE_ESTOP ||
      g_robot_status.active_fault != FAULT_NONE)
  {
    if (out != NULL && out_size > 0U)
    {
      snprintf(out, out_size, "EXPLORE: REJECT fault=%s\r\n",
               FaultType_ToString(g_robot_status.active_fault));
    }
    return false;
  }

  if (s_task_phase == TASK_PHASE_NAVIGATING ||
      s_task_phase == TASK_PHASE_RETURN_HOME ||
      g_robot_status.mode == ROBOT_MODE_NAVIGATE ||
      g_robot_status.mode == ROBOT_MODE_RETURN_HOME)
  {
    if (out != NULL && out_size > 0U)
    {
      snprintf(out, out_size, "EXPLORE: REJECT busy mode=%s\r\n",
               RobotMode_ToString(g_robot_status.mode));
    }
    return false;
  }

  App_StopMotion();
  AStar_CancelPath();
  Avoidance_Reset();
  App_ResetExploreMemory();
  SLAM_GetPoseGrid(&s_start_gx, &s_start_gy);
  s_goal_gx = -1;
  s_goal_gy = -1;
  s_setup_step = 1U;
  s_task_phase = TASK_PHASE_EXPLORING;
  g_last_avoidance_state = AVOIDANCE_STATE_FORWARD;
  g_robot_status.mode = ROBOT_MODE_EXPLORE;
  g_robot_status.nav_state = NAV_STATE_EXPLORING;

  if (out != NULL && out_size > 0U)
  {
    snprintf(out, out_size, "EXPLORE: START start=[%d,%d]\r\n",
             (int)s_start_gx, (int)s_start_gy);
  }
  return true;
}

static bool App_StopExplore(char *out, size_t out_size)
{
  if (s_task_phase != TASK_PHASE_EXPLORING &&
      g_robot_status.mode != ROBOT_MODE_EXPLORE &&
      g_robot_status.mode != ROBOT_MODE_AUTO_AVOID)
  {
    if (out != NULL && out_size > 0U)
    {
      snprintf(out, out_size, "EXPLORE: NOT RUNNING\r\n");
    }
    return false;
  }

  App_StopMotion();
  AStar_CancelPath();
  Avoidance_Reset();
  SLAM_GetPoseGrid(&s_goal_gx, &s_goal_gy);
  s_setup_step = 0U;
  s_task_phase = TASK_PHASE_NONE;
  g_robot_status.mode = ROBOT_MODE_IDLE;
  g_robot_status.nav_state = NAV_STATE_IDLE;

  if (out != NULL && out_size > 0U)
  {
    snprintf(out, out_size, "EXPLORE: STOP goal=[%d,%d]\r\n",
             (int)s_goal_gx, (int)s_goal_gy);
  }
  return true;
}

static void App_SafeStop(FaultType_t fault, const char *reason)
{
  bool report = (reason != NULL) &&
                (fault == FAULT_NONE || g_robot_status.active_fault != fault);

  App_StopMotion();
  AStar_CancelPath();
  Avoidance_Reset();
  s_task_phase = TASK_PHASE_NONE;

  if (fault != FAULT_NONE)
  {
    RobotStatus_SetFault(&g_robot_status, fault);
    g_robot_status.mode = (fault == FAULT_ESTOP) ? ROBOT_MODE_ESTOP : ROBOT_MODE_FAULT;
    g_robot_status.nav_state = NAV_STATE_FAILED;
  }
  else if (g_robot_status.active_fault != FAULT_NONE)
  {
    g_robot_status.mode = (g_robot_status.active_fault == FAULT_ESTOP) ? ROBOT_MODE_ESTOP : ROBOT_MODE_FAULT;
    g_robot_status.nav_state = NAV_STATE_FAILED;
  }
  else if (g_robot_status.mode == ROBOT_MODE_NAVIGATE ||
           g_robot_status.mode == ROBOT_MODE_RETURN_HOME ||
           g_robot_status.mode == ROBOT_MODE_EXPLORE ||
           g_robot_status.mode == ROBOT_MODE_AUTO_AVOID)
  {
    g_robot_status.mode = ROBOT_MODE_IDLE;
    g_robot_status.nav_state = NAV_STATE_IDLE;
  }

  if (report)
  {
    Bluetooth_SendLine(reason);
  }
}

static bool App_CommandIsMotion(const BluetoothCommand_t *cmd)
{
  if (cmd == NULL)
  {
    return false;
  }

  switch (cmd->type)
  {
    case BT_CMD_FORWARD:
    case BT_CMD_BACKWARD:
    case BT_CMD_LEFT:
    case BT_CMD_RIGHT:
    case BT_CMD_START_AUTO:
    case BT_CMD_START_EXPLORE:
    case BT_CMD_RETURN_HOME:
    case BT_CMD_MANUAL_MODE:
    case BT_CMD_TEST_LEFT_FORWARD:
    case BT_CMD_TEST_RIGHT_FORWARD:
    case BT_CMD_TEST_LEFT_BACKWARD:
    case BT_CMD_TEST_RIGHT_BACKWARD:
    case BT_CMD_SET_LEFT_PWM:
    case BT_CMD_SET_RIGHT_PWM:
      return true;
    default:
      break;
  }

  if (strncmp(cmd->cmd_str, "NAVRUN", 6) == 0)
  {
    return true;
  }

  return false;
}

static bool App_NavPlanToGrid(int16_t target_gx, int16_t target_gy, char *out, size_t out_size)
{
  if (AStar_RequestPath(target_gx, target_gy))
  {
    g_robot_status.nav_state = NAV_STATE_PLANNING;
    s_task_phase = TASK_PHASE_NONE;
    const AStarPath_t *path = AStar_GetPath();
    if (out != NULL && out_size > 0U)
    {
      snprintf(out, out_size, "NAV: PLAN OK wp=%u target=[%d,%d]\r\n",
               (unsigned int)path->waypoint_count,
               (int)target_gx,
               (int)target_gy);
    }
    return true;
  }

  g_robot_status.nav_state = NAV_STATE_FAILED;
  s_task_phase = TASK_PHASE_NONE;
  if (out != NULL && out_size > 0U)
  {
    snprintf(out, out_size, "NAV: PLAN FAIL target=[%d,%d]\r\n",
             (int)target_gx,
             (int)target_gy);
  }
  return false;
}

static bool App_NavPlanToWorld(float target_x, float target_y, char *out, size_t out_size)
{
  int16_t target_gx = 0;
  int16_t target_gy = 0;
  if (!SLAM_WorldToGrid(target_x, target_y, &target_gx, &target_gy))
  {
    g_robot_status.nav_state = NAV_STATE_FAILED;
    if (out != NULL && out_size > 0U)
    {
      snprintf(out, out_size, "NAV: PLAN FAIL world out %.2f,%.2f\r\n", target_x, target_y);
    }
    return false;
  }
  return App_NavPlanToGrid(target_gx, target_gy, out, out_size);
}

static bool App_NavCanRun(char *reason, size_t reason_size)
{
  uint32_t now = HAL_GetTick();
  const AStarPath_t *path = AStar_GetPath();
  LidarScanSectors_t sectors;
  int16_t current_gx = 0;
  int16_t current_gy = 0;

  if (g_robot_status.mode == ROBOT_MODE_ESTOP ||
      g_robot_status.active_fault != FAULT_NONE)
  {
    snprintf(reason, reason_size, "NAV: REJECT fault=%s\r\n",
             FaultType_ToString(g_robot_status.active_fault));
    return false;
  }
  if (!g_robot_status.odometry.valid)
  {
    snprintf(reason, reason_size, "NAV: REJECT odom invalid\r\n");
    return false;
  }
  if (LidarScan_IsTimeout(now, NAV_LIDAR_TIMEOUT_MS))
  {
    snprintf(reason, reason_size, "NAV: REJECT lidar timeout\r\n");
    return false;
  }
  if (path->state != ASTAR_STATE_RUNNING || path->waypoint_count == 0U ||
      path->current_waypoint_index >= path->waypoint_count)
  {
    snprintf(reason, reason_size, "NAV: REJECT no planned path\r\n");
    return false;
  }
  Pose2D_t pose = SLAM_GetPose();
  SLAM_GetPoseGrid(&current_gx, &current_gy);
  if (!SLAM_WorldToGrid(pose.x, pose.y, NULL, NULL))
  {
    snprintf(reason, reason_size, "NAV: REJECT pose invalid\r\n");
    return false;
  }
  if (path->target_x < 0 || path->target_x >= (int16_t)OGM_WIDTH ||
      path->target_y < 0 || path->target_y >= (int16_t)OGM_HEIGHT)
  {
    snprintf(reason, reason_size, "NAV: REJECT target outside\r\n");
    return false;
  }
  if (SLAM_GetCell(current_gx, current_gy) > 65U ||
      SLAM_GetCell(path->target_x, path->target_y) > 65U)
  {
    snprintf(reason, reason_size, "NAV: REJECT blocked start/goal\r\n");
    return false;
  }
  if (LidarScan_GetSectors(&sectors) &&
      sectors.front_mm > 0U &&
      sectors.front_mm < NAV_FRONT_BLOCK_MM)
  {
    snprintf(reason, reason_size, "NAV: REJECT front=%umm\r\n",
             (unsigned int)sectors.front_mm);
    return false;
  }

  snprintf(reason, reason_size, "NAV: OK\r\n");
  return true;
}

static bool App_NavStartIfSafe(NavState_t nav_state, char *out, size_t out_size)
{
  char reason[64];
  if (!App_NavCanRun(reason, sizeof(reason)))
  {
    if (out != NULL && out_size > 0U)
    {
      snprintf(out, out_size, "%s", reason);
    }
    App_StopMotion();
    return false;
  }

  g_robot_status.mode = ROBOT_MODE_NAVIGATE;
  g_robot_status.nav_state = nav_state;
  s_task_phase = (nav_state == NAV_STATE_RETURNING) ? TASK_PHASE_RETURN_HOME : TASK_PHASE_NAVIGATING;
  if (out != NULL && out_size > 0U)
  {
    snprintf(out, out_size, "NAV: RUN\r\n");
  }
  return true;
}

static void App_SendNavStatus(void)
{
  const AStarPath_t *path = AStar_GetPath();
  char reason[64];
  bool can_run = App_NavCanRun(reason, sizeof(reason));
  char buf[128];
  snprintf(buf, sizeof(buf),
           "NAV: mode=%s,nav=%s,astar=%d,wp=%u/%u,target=[%d,%d],canrun=%u\r\n",
           RobotMode_ToString(g_robot_status.mode),
           NavState_ToString(g_robot_status.nav_state),
           (int)path->state,
           (unsigned int)path->current_waypoint_index,
           (unsigned int)path->waypoint_count,
           (int)path->target_x,
           (int)path->target_y,
           can_run ? 1U : 0U);
  Bluetooth_SendLine(buf);
  if (!can_run)
  {
    Bluetooth_SendLine(reason);
  }
}

static void App_SendFaultStatus(void)
{
  char buf[128];
  snprintf(buf, sizeof(buf),
           "FAULT: active=%s,count=%lu,LID=%s,IMU=%s,EL=%s,ER=%s\r\n",
           FaultType_ToString(g_robot_status.active_fault),
           (unsigned long)g_robot_status.fault_count,
           SensorStatus_ToString(g_robot_status.sensor_health.lidar),
           SensorStatus_ToString(g_robot_status.sensor_health.imu),
           SensorStatus_ToString(g_robot_status.sensor_health.encoder_left),
           SensorStatus_ToString(g_robot_status.sensor_health.encoder_right));
  Bluetooth_SendLine(buf);
}

static void App_SendPoseStatus(void)
{
  Pose2D_t slam_pose = SLAM_GetPose();
  RobotStatus_t snapshot = g_robot_status;
  char buf[160];
  snprintf(buf, sizeof(buf),
           "ODOM:X=%.0f,Y=%.0f,TH=%.1f;SLAM:X=%.2f,Y=%.2f,TH=%.1f\r\n",
           snapshot.odometry.x,
           snapshot.odometry.y,
           snapshot.odometry.theta_deg,
           slam_pose.x,
           slam_pose.y,
           slam_pose.theta * 180.0f / (float)M_PI);
  Bluetooth_SendLine(buf);
}

static void App_HandleBluetoothCommand(const BluetoothCommand_t *cmd)
{
  if (cmd == NULL)
  {
    return;
  }

  if (cmd->value > 0U)
  {
    g_robot_status.manual_speed = Motor_ClampSpeed(cmd->value);
  }

  if ((g_robot_status.mode == ROBOT_MODE_ESTOP ||
       g_robot_status.active_fault != FAULT_NONE) &&
      App_CommandIsMotion(cmd))
  {
    Bluetooth_SendLine("CMD: REJECT FAULT/ESTOP\r\n");
    App_StopMotion();
    return;
  }

  g_forward_start_active = 0U;

  switch (cmd->type)
  {
    case BT_CMD_FORWARD:
      g_robot_status.mode = ROBOT_MODE_MANUAL;
      g_forward_start_ms = HAL_GetTick();
      g_forward_start_active = 1U;
      App_SetMotorTargets(MOTOR_FORWARD_LEFT_TARGET_DELTA, MOTOR_FORWARD_START_RIGHT_TARGET_DELTA);
      break;
    case BT_CMD_BACKWARD:
      g_robot_status.mode = ROBOT_MODE_MANUAL;
      App_SetMotorTargets(MOTOR_BACKWARD_LEFT_TARGET_DELTA, MOTOR_BACKWARD_RIGHT_TARGET_DELTA);
      break;
    case BT_CMD_LEFT:
      g_robot_status.mode = ROBOT_MODE_MANUAL;
      App_SetMotorTargets(-MOTOR_TARGET_TURN_DELTA, MOTOR_TARGET_TURN_DELTA);
      break;
    case BT_CMD_RIGHT:
      g_robot_status.mode = ROBOT_MODE_MANUAL;
      App_SetMotorTargets(MOTOR_TARGET_TURN_DELTA, -MOTOR_TARGET_TURN_DELTA);
      break;
    case BT_CMD_STOP:
      if (g_robot_status.active_fault != FAULT_NONE)
      {
        App_SafeStop(FAULT_NONE, NULL);
      }
      else
      {
        g_robot_status.mode = ROBOT_MODE_IDLE;
        App_SetMotorTargets(0, 0);
      }
      break;
    case BT_CMD_START_AUTO:
    case BT_CMD_START_EXPLORE:
    {
      char buf[80];
      App_StartExplore(buf, sizeof(buf));
      Bluetooth_SendLine(buf);
      break;
    }
    case BT_CMD_STOP_EXPLORE:
    {
      char buf[80];
      App_StopExplore(buf, sizeof(buf));
      Bluetooth_SendLine(buf);
      break;
    }
    case BT_CMD_RETURN_HOME:
      g_robot_status.mode = ROBOT_MODE_RETURN_HOME;
      App_SetMotorTargets(0, 0);
      break;
    case BT_CMD_ESTOP:
      App_SafeStop(FAULT_ESTOP, "!! E-STOP ACTIVATED !!\r\n");
      break;
    case BT_CMD_MANUAL_MODE:
      g_robot_status.mode = ROBOT_MODE_MANUAL;
      App_SetMotorTargets(0, 0);
      break;
    case BT_CMD_TEST_LEFT_FORWARD:
      g_robot_status.mode = ROBOT_MODE_MANUAL;
      App_SetMotorTargets(MOTOR_TARGET_DELTA, 0);
      break;
    case BT_CMD_TEST_RIGHT_FORWARD:
      g_robot_status.mode = ROBOT_MODE_MANUAL;
      App_SetMotorTargets(0, MOTOR_TARGET_DELTA);
      break;
    case BT_CMD_TEST_LEFT_BACKWARD:
      g_robot_status.mode = ROBOT_MODE_MANUAL;
      App_SetMotorTargets(0, 0);
      Bluetooth_SendLine("TEST3_UNSUPPORTED_LEFT_BACKWARD\r\n");
      break;
    case BT_CMD_TEST_RIGHT_BACKWARD:
      g_robot_status.mode = ROBOT_MODE_MANUAL;
      App_SetMotorTargets(0, -MOTOR_TARGET_DELTA);
      break;
    case BT_CMD_SET_LEFT_PWM:
      g_robot_status.mode = ROBOT_MODE_PWM_TEST;
      PID_Reset(&g_left_pid);
      PID_Reset(&g_right_pid);
      g_robot_status.left_target_delta = 0;
      g_robot_status.right_target_delta = 0;
      g_robot_status.left_pwm = (int16_t)Motor_ClampSpeed(cmd->value);
      g_robot_status.right_pwm = 0;
      Motor_SetWheelPwm(g_robot_status.left_pwm, g_robot_status.right_pwm);
      break;
    case BT_CMD_SET_RIGHT_PWM:
      g_robot_status.mode = ROBOT_MODE_PWM_TEST;
      PID_Reset(&g_left_pid);
      PID_Reset(&g_right_pid);
      g_robot_status.left_target_delta = 0;
      g_robot_status.right_target_delta = 0;
      g_robot_status.left_pwm = 0;
      g_robot_status.right_pwm = (int16_t)Motor_ClampSpeed(cmd->value);
      Motor_SetWheelPwm(g_robot_status.left_pwm, g_robot_status.right_pwm);
      break;
    case BT_CMD_NONE:
    default:
    {
      // SLAM 璋冭瘯鍛戒护
      if (cmd->type == BT_CMD_NONE && cmd->value == 0)
      {
        // Empty command: no action
      }
      break;
    }
  }

  // SLAM 命令（通过字符串匹配）
  if (cmd->cmd_str[0] != '\0')
  {
    if (strcmp(cmd->cmd_str, "GETPOSE") == 0)
    {
      App_SendPoseStatus();
    }
    else if (strcmp(cmd->cmd_str, "RESETMAP") == 0)
    {
      SLAM_Reset();
      Bluetooth_SendLine("MAP RESET OK\r\n");
    }
    else if (strcmp(cmd->cmd_str, "GETCELL") == 0)
    {
      int16_t gx = (cmd->value >> 8) & 0xFF;
      int16_t gy = cmd->value & 0xFF;
      uint8_t val = SLAM_GetCell(gx, gy);
      char buf[32];
      snprintf(buf, sizeof(buf), "CELL[%d,%d]=%d\r\n", gx, gy, val);
      Bluetooth_SendLine(buf);
    }
    // 导航命令: NAVG,x,y  (网格坐标)
    else if (strncmp(cmd->cmd_str, "NAVG", 4) == 0)
    {
      int target_gx = 0;
      int target_gy = 0;
      char buf[80];
      if (sscanf(cmd->cmd_str, "NAVG,%d,%d", &target_gx, &target_gy) != 2)
      {
        Bluetooth_SendLine("NAV: FORMAT NAVG,x,y\r\n");
      }
      else if (App_NavPlanToGrid((int16_t)target_gx, (int16_t)target_gy, buf, sizeof(buf)))
      {
        Bluetooth_SendLine(buf);
      }
      else
      {
        Bluetooth_SendLine(buf);
      }
    }
    // 导航命令: NAVW,x_m,y_m  (世界坐标，米为单位)
    else if (strncmp(cmd->cmd_str, "NAVW", 4) == 0)
    {
      float target_x = 0.0f;
      float target_y = 0.0f;
      char buf[80];
      if (sscanf(cmd->cmd_str, "NAVW,%f,%f", &target_x, &target_y) != 2)
      {
        Bluetooth_SendLine("NAV: FORMAT NAVW,x,y\r\n");
      }
      else if (App_NavPlanToWorld(target_x, target_y, buf, sizeof(buf)))
      {
        Bluetooth_SendLine(buf);
      }
      else
      {
        Bluetooth_SendLine(buf);
      }
    }
    // 获取导航状态
    else if (strcmp(cmd->cmd_str, "NAVSTATUS") == 0)
    {
      App_SendNavStatus();
    }
    else if (strcmp(cmd->cmd_str, "NAVRUN") == 0)
    {
      char buf[80];
      App_NavStartIfSafe(NAV_STATE_NAVIGATING, buf, sizeof(buf));
      Bluetooth_SendLine(buf);
    }
    // 取消导航
    else if (strcmp(cmd->cmd_str, "NAVCANCEL") == 0)
    {
      App_SafeStop(FAULT_NONE, NULL);
      Bluetooth_SendLine("NAV: CANCELLED\r\n");
    }
    // 发送遥测数据（手动触发）
    else if (strcmp(cmd->cmd_str, "TELEMETRY") == 0)
    {
      RobotStatus_t snapshot = g_robot_status;
      Bluetooth_SendTelemetry(&snapshot);
    }
    else if (strcmp(cmd->cmd_str, "RTOS") == 0 ||
             strcmp(cmd->cmd_str, "FREERTOS") == 0)
    {
      App_SendRtosStatus();
    }
    // 发送完整SLAM地图
    else if (strcmp(cmd->cmd_str, "GETMAP") == 0)
    {
      Bluetooth_SendMap();
    }
    else if (strcmp(cmd->cmd_str, "FAULTS") == 0)
    {
      App_SendFaultStatus();
    }
    else if (strcmp(cmd->cmd_str, "CLEARFAULT") == 0 ||
             strcmp(cmd->cmd_str, "RESETFAULT") == 0)
    {
      App_StopMotion();
      AStar_CancelPath();
      RobotStatus_ClearFault(&g_robot_status);
      g_robot_status.mode = ROBOT_MODE_IDLE;
      g_robot_status.nav_state = NAV_STATE_IDLE;
      s_task_phase = TASK_PHASE_NONE;
      Bluetooth_SendLine("FAULT: CLEARED\r\n");
    }
  }
}

static int16_t App_ClampSignedPwm(float value)
{
  if (value > 999.0f)
  {
    return 999;
  }
  if (value < -999.0f)
  {
    return -999;
  }
  return (int16_t)value;
}

static int16_t App_ApplyTargetDirectionLimit(int16_t pwm, int32_t target_delta)
{
  if (target_delta > 0 && pwm < 0)
  {
    return 0;
  }
  if (target_delta < 0 && pwm > 0)
  {
    return 0;
  }
  if (target_delta == 0)
  {
    return 0;
  }
  return pwm;
}

static void App_SetMotorTargets(int32_t left_delta, int32_t right_delta)
{
  g_robot_status.left_target_delta = left_delta;
  g_robot_status.right_target_delta = right_delta;

  if (left_delta == 0 && right_delta == 0)
  {
    PID_Reset(&g_left_pid);
    PID_Reset(&g_right_pid);
    g_robot_status.left_pwm = 0;
    g_robot_status.right_pwm = 0;
    Motor_Stop();
  }
}

static float App_TargetFeedForward(int32_t target_delta, float pwm_per_delta, float min_pwm)
{
  if (target_delta == 0)
  {
    return 0.0f;
  }

  float sign = (target_delta > 0) ? 1.0f : -1.0f;
  float magnitude = (float)((target_delta > 0) ? target_delta : -target_delta);
  float pwm = magnitude * pwm_per_delta;
  if (pwm < min_pwm)
  {
    pwm = min_pwm;
  }
  return sign * pwm;
}

static void App_UpdateEncoder(void)
{
  uint32_t now = HAL_GetTick();
  if ((now - g_last_encoder_ms) < ENCODER_PERIOD_MS)
  {
    return;
  }

  Encoder_Update();
  EncoderState_t enc = Encoder_GetState();
  g_robot_status.left_encoder_count = enc.left_count;
  g_robot_status.right_encoder_count = enc.right_count;
  g_robot_status.left_encoder_delta = enc.left_delta;
  g_robot_status.right_encoder_delta = enc.right_delta;

  Odometry_Update(enc.left_delta, enc.right_delta, now);
  Odometry_CopyToRobotStatus(&g_robot_status);

  // SLAM 里程计更新（只有移动超过阈值才更新，避免噪声）
  float total_delta = (float)(abs(enc.left_delta) + abs(enc.right_delta));
  if (total_delta > 2.0f)  // 编码器脉冲阈值，过滤噪声
  {
    SLAM_UpdateOdometry((float)enc.left_delta, (float)enc.right_delta, 0.10f);
  }

  if (g_robot_status.mode == ROBOT_MODE_ESTOP ||
      g_robot_status.mode == ROBOT_MODE_FAULT ||
      g_robot_status.active_fault != FAULT_NONE)
  {
    App_SafeStop(FAULT_NONE, NULL);
    g_last_encoder_ms = now;
    return;
  }

  if (g_robot_status.mode == ROBOT_MODE_PWM_TEST)
  {
    Motor_SetWheelPwm(g_robot_status.left_pwm, g_robot_status.right_pwm);
    g_last_encoder_ms = now;
    return;
  }

  if (g_forward_start_active != 0U &&
      (now - g_forward_start_ms) >= MOTOR_FORWARD_START_MS)
  {
    g_forward_start_active = 0U;
    App_SetMotorTargets(MOTOR_FORWARD_LEFT_TARGET_DELTA, MOTOR_FORWARD_RIGHT_TARGET_DELTA);
  }

  float left_pwm = App_TargetFeedForward(g_robot_status.left_target_delta,
                                         LEFT_FEEDFORWARD_PWM_PER_DELTA,
                                         LEFT_MIN_RUN_PWM)
                 + PID_Update(&g_left_pid,
                              (float)g_robot_status.left_target_delta,
                              (float)g_robot_status.left_encoder_delta,
                              MOTOR_CTRL_DT_S);
  float right_pwm = App_TargetFeedForward(g_robot_status.right_target_delta,
                                          RIGHT_FEEDFORWARD_PWM_PER_DELTA,
                                          RIGHT_MIN_RUN_PWM)
                  + PID_Update(&g_right_pid,
                               (float)g_robot_status.right_target_delta,
                               (float)g_robot_status.right_encoder_delta,
                               MOTOR_CTRL_DT_S);

  g_robot_status.left_pwm = App_ApplyTargetDirectionLimit(
      App_ClampSignedPwm(left_pwm),
      g_robot_status.left_target_delta);
  g_robot_status.right_pwm = App_ApplyTargetDirectionLimit(
      App_ClampSignedPwm(right_pwm),
      g_robot_status.right_target_delta);

  if (g_robot_status.mode == ROBOT_MODE_AUTO_AVOID ||
      g_robot_status.mode == ROBOT_MODE_EXPLORE)
  {
    if (g_auto_forward_start_active != 0U)
    {
      if ((now - g_auto_forward_start_ms) >= AUTO_FORWARD_START_MS)
      {
        g_auto_forward_start_active = 0U;
      }
    }
  }

  if (g_robot_status.left_target_delta > 0 &&
      g_robot_status.right_target_delta > 0 &&
      g_robot_status.left_pwm > LEFT_FORWARD_MAX_PWM)
  {
    g_robot_status.left_pwm = LEFT_FORWARD_MAX_PWM;
  }

  if (g_robot_status.mode == ROBOT_MODE_IDLE ||
      g_robot_status.mode == ROBOT_MODE_ESTOP ||
      (g_robot_status.left_target_delta == 0 && g_robot_status.right_target_delta == 0))
  {
    g_robot_status.left_pwm = 0;
    g_robot_status.right_pwm = 0;
    Motor_Stop();
  }
  else
  {
    Motor_SetWheelPwm(g_robot_status.left_pwm, g_robot_status.right_pwm);
  }

  g_last_encoder_ms = now;
}

static void App_UpdateIMU(void)
{
  MPU6500_Data_t data;
  if (MPU6500_ReadFiltered(&g_mpu6500, &data))
  {
    g_robot_status.imu_accel_x = (int16_t)(data.accel_x_g * 1000.0f);
    g_robot_status.imu_accel_y = (int16_t)(data.accel_y_g * 1000.0f);
    g_robot_status.imu_accel_z = (int16_t)(data.accel_z_g * 1000.0f);
    g_robot_status.imu_gyro_x  = (int16_t)(data.gyro_x_dps * 10.0f);
    g_robot_status.imu_gyro_y  = (int16_t)(data.gyro_y_dps * 10.0f);
    g_robot_status.imu_gyro_z  = (int16_t)(data.gyro_z_dps * 10.0f);
    g_robot_status.imu_temperature = (int16_t)(data.temperature_c * 10.0f);
    g_robot_status.imu_update_count++;
  }

  /* 积分 yaw 角 */
  MPU6500_UpdateYaw(&g_mpu6500);
}

static void App_UpdateSLAM(void)
{
  LidarScan_t current_scan;

  // 获取完整的一圈 360 度扫描数据
  if (Lidar_GetScan(&current_scan))
  {
    // 1. 提取有效点构建匹配用的数组
    // LidarScan_t 里包含了 distances[360] 和 angles[360]
    static float valid_angles[360];
    static float valid_distances[360];
    uint16_t valid_count = 0;

    for (int i = 0; i < 360; i++)
    {
      if (current_scan.distances[i] >= 20.0f && current_scan.distances[i] <= 3000.0f)
      {
        valid_angles[valid_count] = (float)i; // 角度
        valid_distances[valid_count] = current_scan.distances[i]; // 距离(mm)
        valid_count++;
      }
    }

    if (valid_count < 20) return; // 有效点太少，跳过匹配和建图

    // 2. 执行爬山匹配法，修正里程计漂移。静止/故障状态不允许 scan match 拉动 pose。
    if (g_robot_status.mode != ROBOT_MODE_IDLE &&
        g_robot_status.mode != ROBOT_MODE_PWM_TEST &&
        g_robot_status.mode != ROBOT_MODE_ESTOP &&
        g_robot_status.mode != ROBOT_MODE_FAULT)
    {
      (void)SLAM_ScanMatch(valid_angles, valid_distances, valid_count);
    }

    // 3. 用【修正后】的位姿，将这一圈点阵真正写入地图中
    SLAM_UpdateScan(valid_angles, valid_distances, valid_count);
  }
}

static bool App_ExploreFrontBlocked(const LidarScanSectors_t *s)
{
  return (s->front_mm != 0U && s->front_mm <= EXPLORE_FRONT_BLOCK_MM);
}

static bool App_ExploreSideOpen(uint16_t distance_mm)
{
  return (distance_mm != 0U && distance_mm >= EXPLORE_SIDE_OPEN_MM);
}

static uint8_t App_ExploreHeadingDir(float theta_rad)
{
  const float quarter_turn = 1.57079633f;
  int32_t dir = (int32_t)floorf((theta_rad + (quarter_turn * 0.5f)) / quarter_turn);
  while (dir < 0)
  {
    dir += 4;
  }
  return (uint8_t)(dir & 0x03);
}

static uint8_t App_ExploreAbsDir(uint8_t heading_dir, uint8_t local_dir)
{
  /* local_dir: 0=front, 1=left, 2=right, 3=back */
  switch (local_dir)
  {
    case 1: return (uint8_t)((heading_dir + 1U) & 0x03U);
    case 2: return (uint8_t)((heading_dir + 3U) & 0x03U);
    case 3: return (uint8_t)((heading_dir + 2U) & 0x03U);
    case 0:
    default:
      return (uint8_t)(heading_dir & 0x03U);
  }
}

static int8_t App_ExploreFindNode(int16_t gx, int16_t gy)
{
  int8_t best = -1;
  int32_t best_dist2 = 0x7FFFFFFF;

  for (uint8_t i = 0U; i < s_explore_node_count; i++)
  {
    int32_t dx = (int32_t)gx - (int32_t)s_explore_nodes[i].gx;
    int32_t dy = (int32_t)gy - (int32_t)s_explore_nodes[i].gy;
    int32_t dist2 = dx * dx + dy * dy;
    if (dist2 < best_dist2)
    {
      best_dist2 = dist2;
      best = (int8_t)i;
    }
  }

  if (best >= 0 &&
      best_dist2 <= (int32_t)(EXPLORE_NODE_RADIUS_CELLS * EXPLORE_NODE_RADIUS_CELLS))
  {
    return best;
  }

  if (s_explore_node_count < EXPLORE_NODE_MAX)
  {
    uint8_t idx = s_explore_node_count++;
    s_explore_nodes[idx].gx = gx;
    s_explore_nodes[idx].gy = gy;
    s_explore_nodes[idx].tried_mask = 0U;
    s_explore_nodes[idx].visits = 0U;
    return (int8_t)idx;
  }

  return best;
}

static bool App_ExploreLocalOpen(uint8_t local_dir,
                                 bool front_open,
                                 bool left_open,
                                 bool right_open)
{
  switch (local_dir)
  {
    case 0: return front_open;
    case 1: return left_open;
    case 2: return right_open;
    case 3: return true;
    default: return false;
  }
}

static AvoidanceCommand_t App_UpdateExploreDecision(const LidarScanSectors_t *sectors,
                                                    AvoidanceCommand_t base_cmd,
                                                    uint32_t now_ms)
{
  if (sectors == NULL || !sectors->valid)
  {
    return base_cmd;
  }

  if (TurnByMPU_IsTurning() || TurnAround_IsTurning())
  {
    return base_cmd;
  }

  bool front_blocked = App_ExploreFrontBlocked(sectors);
  bool front_open = !front_blocked;
  bool left_open = App_ExploreSideOpen(sectors->left_mm);
  bool right_open = App_ExploreSideOpen(sectors->right_mm);

  if (!front_blocked && !left_open && !right_open)
  {
    return base_cmd;
  }

  if (!front_blocked &&
      s_explore_last_decision_ms != 0U &&
      (uint32_t)(now_ms - s_explore_last_decision_ms) < EXPLORE_JUNCTION_COOLDOWN_MS)
  {
    return base_cmd;
  }

  int16_t gx = 0;
  int16_t gy = 0;
  SLAM_GetPoseGrid(&gx, &gy);
  int8_t node_idx = App_ExploreFindNode(gx, gy);
  if (node_idx < 0)
  {
    return base_cmd;
  }

  Pose2D_t pose = SLAM_GetPose();
  uint8_t heading_dir = App_ExploreHeadingDir(pose.theta);
  ExploreNode_t *node = &s_explore_nodes[(uint8_t)node_idx];
  if (node->visits < 255U)
  {
    node->visits++;
  }

  const uint8_t first_pass_order[3] = {1U, 0U, 2U}; /* left, front, right */
  uint8_t chosen_local = 3U; /* backtrack by default */
  bool chose_untried = false;

  for (uint8_t i = 0U; i < 3U; i++)
  {
    uint8_t local = first_pass_order[i];
    if (!App_ExploreLocalOpen(local, front_open, left_open, right_open))
    {
      continue;
    }

    uint8_t abs_dir = App_ExploreAbsDir(heading_dir, local);
    uint8_t bit = (uint8_t)(1U << abs_dir);
    if ((node->tried_mask & bit) == 0U)
    {
      chosen_local = local;
      node->tried_mask |= bit;
      chose_untried = true;
      break;
    }
  }

  if (!chose_untried)
  {
    if (front_open)
    {
      chosen_local = 0U;
    }
    else if (right_open)
    {
      chosen_local = 2U;
    }
    else if (left_open)
    {
      chosen_local = 1U;
    }
    else
    {
      chosen_local = 3U;
    }

    uint8_t abs_dir = App_ExploreAbsDir(heading_dir, chosen_local);
    node->tried_mask |= (uint8_t)(1U << abs_dir);
  }

  s_explore_last_decision_ms = now_ms;

  switch (chosen_local)
  {
    case 1:
      base_cmd.state = AVOIDANCE_STATE_TURN_LEFT;
      base_cmd.turn_dir = TURN_DIR_LEFT;
      base_cmd.left_target_delta = 0;
      base_cmd.right_target_delta = 0;
      break;
    case 2:
      base_cmd.state = AVOIDANCE_STATE_TURN_RIGHT;
      base_cmd.turn_dir = TURN_DIR_RIGHT;
      base_cmd.left_target_delta = 0;
      base_cmd.right_target_delta = 0;
      break;
    case 3:
      base_cmd.state = AVOIDANCE_STATE_TURN_AROUND;
      base_cmd.turn_dir = TURN_DIR_LEFT;
      base_cmd.left_target_delta = 0;
      base_cmd.right_target_delta = 0;
      break;
    case 0:
    default:
      base_cmd.state = AVOIDANCE_STATE_FORWARD;
      break;
  }

  return base_cmd;
}

static void App_UpdateAvoidance(void)
{
  if (g_robot_status.mode == ROBOT_MODE_ESTOP ||
      g_robot_status.mode == ROBOT_MODE_FAULT)
  {
    App_SafeStop(FAULT_NONE, NULL);
    return;
  }

  if (g_robot_status.mode != ROBOT_MODE_AUTO_AVOID &&
      g_robot_status.mode != ROBOT_MODE_EXPLORE)
  {
    return;
  }

  LidarScanSectors_t sectors;
  if (!LidarScan_GetSectors(&sectors))
  {
    App_SetMotorTargets(0, 0);
    return;
  }

  uint32_t now = HAL_GetTick();
  AvoidanceCommand_t cmd = Avoidance_Update(&sectors, now);
  if (g_robot_status.mode == ROBOT_MODE_EXPLORE)
  {
    cmd = App_UpdateExploreDecision(&sectors, cmd, now);
  }

  /* ── 避障状态驱动的转弯控制 ── */
  switch (cmd.state)
  {
    /* ── 遇到前方障碍：按 avoidance.c 的决策原地转 90 度 ── */
    case AVOIDANCE_STATE_STOP:
    case AVOIDANCE_STATE_TURN_LEFT:
    case AVOIDANCE_STATE_TURN_RIGHT:
    {
      static bool s_avoid_turn_left = true;
      if (!TurnByMPU_IsTurning())
      {
        s_avoid_turn_left = (cmd.state == AVOIDANCE_STATE_TURN_LEFT) ||
                            (cmd.turn_dir == TURN_DIR_LEFT);
        TurnByMPU_Init(MPU6500_GetYawAngleDeg(&g_mpu6500));
      }
      bool done = false;
      int32_t lt = 0, rt = 0;
      TurnByMPU_Update(MPU6500_GetYawAngleDeg(&g_mpu6500), now,
                       &lt, &rt, &done, s_avoid_turn_left);
      cmd.left_target_delta  = lt;
      cmd.right_target_delta = rt;

      if (done)
      {
        /* 转弯完成 → 恢复 FORWARD 状态机，继续前进 */
        Avoidance_Reset();
      }
      break;
    }

    /* ── TURN_AROUND：左右都堵（或检测到死循环）→ 原地掉头 ── */
    case AVOIDANCE_STATE_TURN_AROUND:
    {
      if (!TurnAround_IsTurning())
      {
        TurnAround_Init(MPU6500_GetYawAngleDeg(&g_mpu6500));
      }
      bool done = false;
      int32_t lt = 0, rt = 0;
      TurnAround_Update(MPU6500_GetYawAngleDeg(&g_mpu6500), now,
                        &lt, &rt, &done);
      cmd.left_target_delta  = lt;
      cmd.right_target_delta = rt;

      if (done)
      {
        /* 掉头完成 → 恢复 FORWARD，方向已翻转可继续前进 */
        Avoidance_Reset();
      }
      break;
    }

    case AVOIDANCE_STATE_FORWARD:
    default:
      break;
  }

  /* ── FORWARD → STOP 切换时记录起始时间（用于启动加速曲线）── */
  if (cmd.state == AVOIDANCE_STATE_FORWARD &&
      g_last_avoidance_state != AVOIDANCE_STATE_FORWARD)
  {
    g_auto_forward_start_ms = now;
    g_auto_forward_start_active = 1U;
  }
  else if (cmd.state != AVOIDANCE_STATE_FORWARD)
  {
    g_auto_forward_start_active = 0U;
  }
  g_last_avoidance_state = cmd.state;

  /* ── 启动加速：前 AUTO_FORWARD_START_MS 内用较大差速起步 ── */
  if (cmd.state == AVOIDANCE_STATE_FORWARD &&
      g_auto_forward_start_active != 0U &&
      (uint32_t)(now - g_auto_forward_start_ms) < AUTO_FORWARD_START_MS)
  {
    cmd.left_target_delta  = AUTO_FORWARD_START_LEFT_TARGET_DELTA;
    cmd.right_target_delta = AUTO_FORWARD_START_RIGHT_TARGET_DELTA;
  }

  App_SetMotorTargets(cmd.left_target_delta, cmd.right_target_delta);
}
static void App_UpdateTelemetry(void)
{
  LidarStatus_t lidar_st = Lidar_GetStatus();
  g_robot_status.lidar_frames = lidar_st.frame_count;
  g_robot_status.uart_errors = lidar_st.error_count;

  LidarScanSectors_t sectors;
  if (LidarScan_GetSectors(&sectors))
  {
    g_robot_status.obstacle_front_mm = sectors.front_mm;
    g_robot_status.obstacle_front_left_mm = sectors.front_left_mm;
    g_robot_status.obstacle_front_right_mm = sectors.front_right_mm;
    g_robot_status.obstacle_left_mm = sectors.left_mm;
    g_robot_status.obstacle_right_mm = sectors.right_mm;
    g_robot_status.lidar_last_update_ms = sectors.last_update_ms;
  }
  else
  {
    g_robot_status.lidar_last_update_ms = lidar_st.last_update_ms;
  }

  LidarMeasurement_t measurement;
  if (Lidar_GetLatestMeasurement(&measurement))
  {
    g_robot_status.lidar_angle_deg = measurement.angle_deg;
    g_robot_status.lidar_distance_mm = measurement.distance_mm;
    g_lidar_timeout_cnt = 0;
    g_robot_status.sensor_health.lidar = SENSOR_OK;
  }
  // 查询模式：不再自动发送数据，需要时通过命令触发
}

static void App_UpdateSensors(void)
{
  g_lidar_timeout_cnt++;
  if (g_lidar_timeout_cnt > SENSOR_TIMEOUT_THRESHOLD)
  {
    g_robot_status.sensor_health.lidar = SENSOR_TIMEOUT;
  }
  
  g_imu_timeout_cnt++;
  if (g_imu_timeout_cnt > SENSOR_TIMEOUT_THRESHOLD)
  {
    g_robot_status.sensor_health.imu = SENSOR_TIMEOUT;
  }
  
  if (g_robot_status.left_encoder_delta == 0 && g_robot_status.right_encoder_delta == 0)
  {
    g_robot_status.sensor_health.encoder_left = SENSOR_OK;
    g_robot_status.sensor_health.encoder_right = SENSOR_OK;
  }
  
  if (g_robot_status.battery_voltage_mv < 10500)
  {
    g_robot_status.sensor_health.battery = SENSOR_ERROR;
    /* The teaching chassis often leaves the battery ADC divider unconnected or
       scaled differently. Show BAT:0% as a warning, but do not lock out
       exploration unless the battery measurement circuit is calibrated. */
  }
  else
  {
    g_robot_status.sensor_health.battery = SENSOR_OK;
  }
  
  App_CheckFaults();
}

// ADC閲囨牱鏇存柊
static void App_UpdateADC(void)
{
  static uint32_t last_adc_ms = 0;
  uint32_t now = HAL_GetTick();

  if ((now - last_adc_ms) >= 100)
  {
    uint16_t raw = ADC_Read();

    // 閫氶亾0 绉诲姩骞冲潎婊ゆ尝锛堢數姹狅級
    if (!s_adc_filter_init)
    {
      for (uint8_t ch = 0; ch < 3; ch++)
      {
        for (uint8_t i = 0; i < ADC_FILTER_SIZE; i++)
        {
          s_adc_filter_buf[ch][i] = raw;
        }
        s_adc_filter_sum[ch] = raw * ADC_FILTER_SIZE;
        s_adc_filter_idx[ch] = 0;
      }
      s_adc_filter_init = true;
    }

    // 鏇存柊鐜舰缂撳啿
    s_adc_filter_sum[0] = s_adc_filter_sum[0] - s_adc_filter_buf[0][s_adc_filter_idx[0]] + raw;
    s_adc_filter_buf[0][s_adc_filter_idx[0]] = raw;
    s_adc_filter_idx[0] = (s_adc_filter_idx[0] + 1U) % ADC_FILTER_SIZE;

    adc_val = s_adc_filter_sum[0] / ADC_FILTER_SIZE;

    adc_vol = (adc_val * 3.3f / 4096.0f) * 2.0f;

    g_robot_status.battery_voltage_mv = (uint16_t)(adc_vol * 1000.0f);

    if (g_robot_status.battery_voltage_mv > 12600)
    {
      g_robot_status.battery_percent = 100;
    }
    else if (g_robot_status.battery_voltage_mv < 10500)
    {
      g_robot_status.battery_percent = 0;
    }
    else
    {
      g_robot_status.battery_percent =
        (uint8_t)((g_robot_status.battery_voltage_mv - 10500) * 100 / 2100);
    }

    last_adc_ms = now;
  }
}

static uint8_t g_stall_count = 0;

static void App_CheckFaults(void)
{
  // 妫€鏌iDAR鏁呴殰
  if (g_robot_status.sensor_health.lidar == SENSOR_TIMEOUT)
  {
    App_SafeStop(FAULT_LIDAR_TIMEOUT, "FAULT: LIDAR TIMEOUT\r\n");
  }
  else if (g_robot_status.sensor_health.lidar == SENSOR_ERROR)
  {
    App_SafeStop(FAULT_LIDAR_ERROR, "FAULT: LIDAR ERROR\r\n");
  }
  
  // 妫€鏌MU鏁呴殰
  if (g_robot_status.sensor_health.imu == SENSOR_ERROR)
  {
    App_SafeStop(FAULT_IMU_ERROR, "FAULT: IMU ERROR\r\n");
  }
  
  if ((labs(g_robot_status.left_pwm) > 50 || labs(g_robot_status.right_pwm) > 50) &&
      labs(g_robot_status.left_encoder_delta) < 2 && labs(g_robot_status.right_encoder_delta) < 2)
  {
    // 杩炵画澶氭妫€娴嬪埌鎵嶅垽瀹氫负鍫佃浆
    g_stall_count++;
    if (g_stall_count > 10)
    {
      App_SafeStop(FAULT_MOTOR_STALL, "FAULT: MOTOR STALL\r\n");
      g_stall_count = 0;
    }
  }
  else
  {
    g_stall_count = 0;
  }
}

static void App_UpdateOLED_UI(void)
{
  RobotStatus_t snapshot = g_robot_status;
  if (App_LockI2C(pdMS_TO_TICKS(5U)))
  {
    OLED_UI_Update(&g_oled_ui, &snapshot);
    App_UnlockI2C();
  }
}

// ============================================================
// A* 导航控制
// ============================================================
static void App_UpdateNavigation(void)
{
  static uint32_t s_last_nav_replan_ms = 0U;

  // 只处理导航模式
  if (g_robot_status.mode != ROBOT_MODE_NAVIGATE)
  {
    return;
  }

  if (g_robot_status.active_fault != FAULT_NONE ||
      g_robot_status.mode == ROBOT_MODE_ESTOP ||
      g_robot_status.mode == ROBOT_MODE_FAULT)
  {
    App_SafeStop(FAULT_NONE, NULL);
    return;
  }

  uint32_t now = HAL_GetTick();
  if (LidarScan_IsTimeout(now, NAV_LIDAR_TIMEOUT_MS))
  {
    App_SafeStop(FAULT_LIDAR_TIMEOUT, "NAV: LIDAR TIMEOUT\r\n");
    return;
  }

  // 获取当前SLAM位姿
  int16_t current_gx, current_gy;
  SLAM_GetPoseGrid(&current_gx, &current_gy);
  Pose2D_t pose = SLAM_GetPose();

  LidarScanSectors_t sectors;
  if (LidarScan_GetSectors(&sectors) &&
      sectors.front_mm > 0U &&
      sectors.front_mm < NAV_FRONT_BLOCK_MM)
  {
    App_SetMotorTargets(0, 0);
    const AStarPath_t *path = AStar_GetPath();
    if (path->state == ASTAR_STATE_RUNNING &&
        (uint32_t)(now - s_last_nav_replan_ms) >= NAV_REPLAN_INTERVAL_MS)
    {
      s_last_nav_replan_ms = now;
      if (!AStar_RequestPath(path->target_x, path->target_y))
      {
        App_SafeStop(FAULT_PLANNING_FAILED, "NAV: BLOCKED NO PATH\r\n");
      }
      else
      {
        Bluetooth_SendLine("NAV: REPLAN\r\n");
      }
    }
    return;
  }

  // 更新A*状态
  AStarState_t state = AStar_Update(current_gx, current_gy, pose.theta);

  switch (state)
  {
    case ASTAR_STATE_IDLE:
      // 无路径，等待
      App_SetMotorTargets(0, 0);
      break;

    case ASTAR_STATE_RUNNING:
    {
      // 计算朝向目标航点的角度
      float target_angle = AStar_GetTargetAngle(current_gx, current_gy);

      // 计算角度误差
      float angle_error = target_angle - pose.theta;
      // 归一化到 [-PI, PI]
      while (angle_error > (float)M_PI) angle_error -= 2.0f * (float)M_PI;
      while (angle_error < -(float)M_PI) angle_error += 2.0f * (float)M_PI;

      float abs_error = fabsf(angle_error);
      float turn_output = angle_error * NAV_TURN_DELTA_PER_RAD;
      if (turn_output > (float)NAV_MAX_TURN_DELTA) turn_output = (float)NAV_MAX_TURN_DELTA;
      if (turn_output < -(float)NAV_MAX_TURN_DELTA) turn_output = -(float)NAV_MAX_TURN_DELTA;

      int32_t forward_delta = 0;
      if (abs_error < NAV_HEADING_HARD_TURN_RAD)
      {
        float scale = 1.0f - (abs_error / NAV_HEADING_HARD_TURN_RAD);
        forward_delta = NAV_MIN_FORWARD_DELTA +
                        (int32_t)((float)(NAV_FORWARD_DELTA - NAV_MIN_FORWARD_DELTA) * scale);
      }

      int32_t left_delta = forward_delta - (int32_t)turn_output;
      int32_t right_delta = forward_delta + (int32_t)turn_output;
      App_SetMotorTargets(left_delta, right_delta);
      break;
    }

    case ASTAR_STATE_ARRIVED:
      // 到达目标
      App_SetMotorTargets(0, 0);
      if (g_robot_status.nav_state != NAV_STATE_REACHED_GOAL)
      {
        g_robot_status.mode = ROBOT_MODE_IDLE;
        g_robot_status.nav_state = NAV_STATE_REACHED_GOAL;
        s_task_phase = TASK_PHASE_NONE;
        OLED_UI_ShowKeyFeedback(&g_oled_ui, "ARRIVED!");
        Bluetooth_SendLine("NAV: ARRIVED\r\n");
      }
      break;

    case ASTAR_STATE_NO_PATH:
      // 无法到达目标
      App_SafeStop(FAULT_PLANNING_FAILED, "NAV: NO PATH\r\n");
      break;

    case ASTAR_STATE_BLOCKED:
      // 路径被阻塞
      App_SafeStop(FAULT_PLANNING_FAILED, "NAV: BLOCKED\r\n");
      break;
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  Bluetooth_OnRxCplt(huart);
  Lidar_OnRxCplt(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  Bluetooth_OnError(huart);
  Lidar_OnError(huart);
}

// 鎸夐敭澶勭悊鍑芥暟
// ============================================================
// 鎸夐敭鍔熻兘瀹氫箟:
//   KEY1(PC1)=妯″紡/鍚姩  KEY2(PC2)=鍥炲師鐐? KEY3(PC3)=椤甸潰鍒囨崲
//   KEY4(PC13)=鎬ュ仠, 閫氳繃 EXTI 涓柇鍗曠嫭澶勭悊
void App_EStopCallback(void)
{
  Motor_Stop();

  g_robot_status.mode = ROBOT_MODE_ESTOP;
  g_robot_status.nav_state = NAV_STATE_IDLE;
  g_robot_status.active_fault = FAULT_ESTOP;
  s_estop_notice_pending = true;
}

uint16_t ADC_Read(void)
{
  HAL_ADC_Start(&hadc1);
  HAL_ADC_PollForConversion(&hadc1, 10);
  return HAL_ADC_GetValue(&hadc1);
}

void vApplicationMallocFailedHook(void)
{
  Motor_Stop();
  RobotStatus_SetFault(&g_robot_status, FAULT_RTOS_ERROR);
  Bluetooth_SendLine("RTOS: MALLOC FAILED\r\n");
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  Motor_Stop();
  RobotStatus_SetFault(&g_robot_status, FAULT_RTOS_ERROR);
  if (pcTaskName != NULL)
  {
    char buf[64];
    snprintf(buf, sizeof(buf), "RTOS: STACK OVERFLOW %s\r\n", pcTaskName);
    Bluetooth_SendLine(buf);
  }
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */







