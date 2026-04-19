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
#include "can.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define QD4310_CMD_ENABLE ((uint8_t)0x01U)
#define QD4310_CMD_SPEED ((uint8_t)0x04U)
#define QD4310_CMD_LOW_SPEED ((uint8_t)0x06U)
#define QD4310_MIN_SPEED (-1000.0f)
#define QD4310_MAX_SPEED (1000.0f)
#define MOTOR_HOLD_SPEED_RPM (10.0f)
#define MOTOR_SCAN_SPEED_RPM (60.0f)
#define MOTOR_FIXED_ID ((uint8_t)1U)
#define APP_CAN1_PINMAP CAN1_PINMAP_PD0_PD1
#define MOTOR_COMMAND_PERIOD_MS (50U)
#define MOTOR_RESCAN_PERIOD_MS (2000U)
#define MOTOR_RESCAN_PROBE_TIMEOUT_MS (120U)
#define MOTOR_PROFILE_FALLBACK_PRESCALER (3U)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/*
 * 运行时诊断变量说明：
 * 1) g_canTxOkCount: 仅表示报文成功加入发送邮箱，不代表对端 ACK。
 * 2) g_canTxDoneCount: 发送完成回调计数，更接近“总线上成功发出”。
 * 3) g_canTxAbortCount: 发送中止计数，常用于定位仲裁丢失/发送错误。
 * 4) g_canLastError: HAL 错误位集合，可与 TEC/REC/LEC 联合判断总线状态。
 * 5) g_canTec/g_canRec/g_canLec: 来自 ESR 的发送错误计数、接收错误计数和最后错误码。
 */

volatile uint8_t g_motorFeedbackId = 0xFFU;
volatile uint32_t g_motorFeedbackCount = 0U;
volatile uint32_t g_canLastError = HAL_CAN_ERROR_NONE;
volatile uint32_t g_canBitrateKbps = 1000U;
volatile uint8_t g_canPinMap = (uint8_t)CAN1_PINMAP_PD0_PD1;
volatile uint32_t g_canPrescaler = 3U;
volatile uint32_t g_canTxOkCount = 0U;
volatile uint32_t g_canTxFailCount = 0U;
volatile uint32_t g_canTxDoneCount = 0U;
volatile uint32_t g_canTxAbortCount = 0U;
volatile uint8_t g_canTec = 0U;
volatile uint8_t g_canRec = 0U;
volatile uint8_t g_canLec = 0U;
volatile uint32_t g_canEsrRaw = 0U;
volatile uint8_t g_targetMotorId = MOTOR_FIXED_ID;
volatile uint32_t g_motorLastFeedbackTick = 0U;
volatile uint32_t g_canRescanCount = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static float ClampSpeed(float speed)
{
  if (speed < QD4310_MIN_SPEED)
  {
    return QD4310_MIN_SPEED;
  }
  if (speed > QD4310_MAX_SPEED)
  {
    return QD4310_MAX_SPEED;
  }
  return speed;
}

static void CAN1_UpdateEsrSnapshot(void)
{
  uint32_t esr = hcan1.Instance->ESR;

  g_canEsrRaw = esr;
  g_canRec = (uint8_t)((esr >> 24U) & 0xFFU);
  g_canTec = (uint8_t)((esr >> 16U) & 0xFFU);
  g_canLec = (uint8_t)((esr >> 4U) & 0x07U);
}

static void CAN1_ConfigFilter(void)
{
  CAN_FilterTypeDef filter = {0};

  filter.FilterBank = 0;
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterIdHigh = 0x0000;
  filter.FilterIdLow = 0x0000;
  filter.FilterMaskIdHigh = 0x0000;
  filter.FilterMaskIdLow = 0x0000;
  filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  filter.FilterActivation = ENABLE;
  filter.SlaveStartFilterBank = 14;

  if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
  {
    Error_Handler();
  }
}

/*
 * 按 QD4310 协议发送 3 字节命令帧：
 * Byte0=命令字，Byte1/Byte2=16 位参数（低字节在前）。
 * 报文 ID 规则：0x400 + 电机 ID。
 */
static HAL_StatusTypeDef CAN1_SendMotorCommand(uint8_t motorId, uint8_t cmd, int16_t value)
{
  CAN_TxHeaderTypeDef txHeader = {0};
  uint8_t txData[3] = {0};
  uint32_t txMailbox = CAN_TX_MAILBOX0;

  txData[0] = cmd;
  txData[1] = (uint8_t)(value & 0xFF);
  txData[2] = (uint8_t)(((uint16_t)value >> 8) & 0xFF);

  txHeader.IDE = CAN_ID_STD;
  txHeader.RTR = CAN_RTR_DATA;
  txHeader.StdId = 0x400U + motorId;
  txHeader.ExtId = 0x400U + motorId;
  txHeader.TransmitGlobalTime = DISABLE;
  txHeader.DLC = 3;

  if (HAL_CAN_AddTxMessage(&hcan1, &txHeader, txData, &txMailbox) != HAL_OK)
  {
    g_canTxFailCount++;
    g_canLastError = HAL_CAN_GetError(&hcan1);
    return HAL_ERROR;
  }

  g_canTxOkCount++;
  return HAL_OK;
}

static void CAN1_SendMotorSpeedCommand(uint8_t motorId, float speedRpm)
{
  int16_t speedRaw;

  speedRpm = ClampSpeed(speedRpm);
  speedRaw = (int16_t)((speedRpm / 500.0f) * 32767.0f);
  CAN1_SendMotorCommand(motorId, QD4310_CMD_SPEED, speedRaw);
}

static void CAN1_SendMotorLowSpeedCommand(uint8_t motorId, float speedRpm)
{
  int16_t speedRaw;

  speedRpm = ClampSpeed(speedRpm);
  speedRaw = (int16_t)((speedRpm / 1000.0f) * 32767.0f);
  CAN1_SendMotorCommand(motorId, QD4310_CMD_LOW_SPEED, speedRaw);
}

static uint8_t CAN1_ProbeMotorId(uint32_t timeoutMs)
{
  uint32_t startTick = HAL_GetTick();

  g_motorFeedbackId = 0xFFU;
  while ((HAL_GetTick() - startTick) < timeoutMs)
  {
    CAN1_SendMotorCommand(MOTOR_FIXED_ID, QD4310_CMD_ENABLE, 0);
    CAN1_SendMotorSpeedCommand(MOTOR_FIXED_ID, MOTOR_SCAN_SPEED_RPM);
    CAN1_SendMotorLowSpeedCommand(MOTOR_FIXED_ID, MOTOR_SCAN_SPEED_RPM);
    HAL_Delay(20);
    if (g_motorFeedbackId == MOTOR_FIXED_ID)
    {
      return MOTOR_FIXED_ID;
    }
  }

  return 0xFFU;
}

static HAL_StatusTypeDef CAN1_StartWithRxInterrupt(void)
{
  CAN1_ConfigFilter();

  if (HAL_CAN_Start(&hcan1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_CAN_ActivateNotification(&hcan1,
                                   CAN_IT_RX_FIFO0_MSG_PENDING |
                                   CAN_IT_TX_MAILBOX_EMPTY |
                                   CAN_IT_ERROR |
                                   CAN_IT_BUSOFF |
                                   CAN_IT_LAST_ERROR_CODE |
                                   CAN_IT_ERROR_WARNING |
                                   CAN_IT_ERROR_PASSIVE) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return HAL_OK;
}

static HAL_StatusTypeDef CAN1_ReinitWithPrescaler(uint32_t prescaler)
{
  (void)HAL_CAN_Stop(&hcan1);

  if (HAL_CAN_DeInit(&hcan1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  hcan1.Init.Prescaler = prescaler;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return CAN1_StartWithRxInterrupt();
}

static void Motor_StartSequence(uint32_t probeTimeoutMs)
{
  g_targetMotorId = MOTOR_FIXED_ID;
  g_motorFeedbackId = 0xFFU;
  g_motorFeedbackCount = 0U;
  g_motorLastFeedbackTick = HAL_GetTick();

  HAL_Delay(100);
  CAN1_SendMotorCommand(g_targetMotorId, QD4310_CMD_ENABLE, 0);
  HAL_Delay(20);
  CAN1_SendMotorSpeedCommand(g_targetMotorId, MOTOR_HOLD_SPEED_RPM);
  CAN1_SendMotorLowSpeedCommand(g_targetMotorId, MOTOR_HOLD_SPEED_RPM);
  HAL_Delay(200);

  if (g_motorFeedbackCount == 0U)
  {
    (void)CAN1_ProbeMotorId(probeTimeoutMs);
  }
}

static uint32_t CAN1_GetNominalKbps(uint32_t prescaler)
{
  return 42000U / (14U * prescaler);
}

/*
 * 依次尝试多组 prescaler 配置，寻找可用 CAN 配置。
 * 每次重配后会执行电机启动序列并观察是否收到反馈。
 * 若全部失败，回退到默认 prescaler=3，保证系统有稳定保底配置。
 */
static uint8_t CAN1_FindWorkingProfile(uint32_t probeTimeoutMs)
{
  static const uint32_t prescalerList[] = {3U, 6U, 2U, 4U, 8U, 12U};
  uint32_t i;

  for (i = 0U; i < (sizeof(prescalerList) / sizeof(prescalerList[0])); i++)
  {
    if (CAN1_ReinitWithPrescaler(prescalerList[i]) != HAL_OK)
    {
      g_canLastError = HAL_CAN_GetError(&hcan1);
      continue;
    }

    g_canPrescaler = prescalerList[i];
    g_canBitrateKbps = CAN1_GetNominalKbps(prescalerList[i]);
    Motor_StartSequence(probeTimeoutMs);
    if (g_motorFeedbackCount > 0U)
    {
      return 1U;
    }
  }

  if (CAN1_ReinitWithPrescaler(MOTOR_PROFILE_FALLBACK_PRESCALER) == HAL_OK)
  {
    g_canPrescaler = MOTOR_PROFILE_FALLBACK_PRESCALER;
    g_canBitrateKbps = CAN1_GetNominalKbps(MOTOR_PROFILE_FALLBACK_PRESCALER);
  }

  return 0U;
}

/*
 * 接收回调：
 * 1) 读取 FIFO0 报文并累计接收计数；
 * 2) 仅当 ID 命中 0x500 + 固定电机 ID 时，更新目标电机在线状态。
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef rxHeader;
  uint8_t rxData[8];
  uint32_t rxId;

  if (hcan != &hcan1)
  {
    return;
  }

  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, rxData) != HAL_OK)
  {
    g_canLastError = HAL_CAN_GetError(hcan);
    return;
  }

  rxId = (rxHeader.IDE == CAN_ID_STD) ? rxHeader.StdId : rxHeader.ExtId;
  g_motorFeedbackCount++;
  g_motorLastFeedbackTick = HAL_GetTick();
  if (rxId == (0x500U + MOTOR_FIXED_ID))
  {
    g_motorFeedbackId = MOTOR_FIXED_ID;
    g_targetMotorId = MOTOR_FIXED_ID;
  }
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan != &hcan1)
  {
    return;
  }

  g_canTxDoneCount++;
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan != &hcan1)
  {
    return;
  }

  g_canTxDoneCount++;
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan != &hcan1)
  {
    return;
  }

  g_canTxDoneCount++;
}

void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan != &hcan1)
  {
    return;
  }

  g_canTxAbortCount++;
  g_canLastError = HAL_CAN_GetError(hcan);
  CAN1_UpdateEsrSnapshot();
}

void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan != &hcan1)
  {
    return;
  }

  g_canTxAbortCount++;
  g_canLastError = HAL_CAN_GetError(hcan);
  CAN1_UpdateEsrSnapshot();
}

void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan != &hcan1)
  {
    return;
  }

  g_canTxAbortCount++;
  g_canLastError = HAL_CAN_GetError(hcan);
  CAN1_UpdateEsrSnapshot();
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan != &hcan1)
  {
    return;
  }

  g_canLastError = HAL_CAN_GetError(hcan);
  CAN1_UpdateEsrSnapshot();
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
/*
 * 主流程：
 * 1) 初始化 GPIO/CAN 并尝试找到可用配置；
 * 2) 周期下发控制命令；
 * 3) 如果反馈超时，进入重连/重配流程；
 * 4) 持续刷新错误快照用于在线诊断。
 */
int main(void)
{
  uint32_t lastCommandTick = 0U;
  uint32_t lastRescanTick = 0U;
  uint32_t nowTick;
  uint8_t feedbackStale;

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
  CAN1_SetPinMap(APP_CAN1_PINMAP);
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */

  g_canPinMap = (uint8_t)CAN1_GetPinMap();
  g_canPrescaler = hcan1.Init.Prescaler;
  g_canBitrateKbps = CAN1_GetNominalKbps(g_canPrescaler);

  if (CAN1_FindWorkingProfile(400U) == 0U)
  {
    g_canLastError = HAL_CAN_GetError(&hcan1);
  }
  lastRescanTick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    nowTick = HAL_GetTick();
    feedbackStale = (uint8_t)((nowTick - g_motorLastFeedbackTick) > MOTOR_RESCAN_PERIOD_MS);

    /* 到达控制周期后下发命令：在线则维持转速，离线则发送扫描速度尝试唤醒。 */
    if ((nowTick - lastCommandTick) >= MOTOR_COMMAND_PERIOD_MS)
    {
      if ((g_motorFeedbackCount > 0U) && (feedbackStale == 0U))
      {
        CAN1_SendMotorCommand(MOTOR_FIXED_ID, QD4310_CMD_ENABLE, 0);
        CAN1_SendMotorSpeedCommand(MOTOR_FIXED_ID, MOTOR_HOLD_SPEED_RPM);
        CAN1_SendMotorLowSpeedCommand(MOTOR_FIXED_ID, MOTOR_HOLD_SPEED_RPM);
      }
      else
      {
        CAN1_SendMotorCommand(MOTOR_FIXED_ID, QD4310_CMD_ENABLE, 0);
        CAN1_SendMotorSpeedCommand(MOTOR_FIXED_ID, MOTOR_SCAN_SPEED_RPM);
        CAN1_SendMotorLowSpeedCommand(MOTOR_FIXED_ID, MOTOR_SCAN_SPEED_RPM);
      }

      lastCommandTick = nowTick;
    }

    /* 持续无反馈时，按重扫周期重新尝试 CAN 配置与启动序列。 */
    if ((feedbackStale != 0U) && ((nowTick - lastRescanTick) >= MOTOR_RESCAN_PERIOD_MS))
    {
      g_canRescanCount++;
      (void)CAN1_FindWorkingProfile(MOTOR_RESCAN_PROBE_TIMEOUT_MS);
      lastRescanTick = HAL_GetTick();
    }

    g_canLastError = HAL_CAN_GetError(&hcan1);
    CAN1_UpdateEsrSnapshot();
    HAL_Delay(10);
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
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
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

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

