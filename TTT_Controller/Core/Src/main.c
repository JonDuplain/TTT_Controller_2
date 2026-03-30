/* USER CODE BEGIN Header */

/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "vesc_can.h"
#include "pidf.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;

UART_HandleTypeDef huart3;


/* USER CODE BEGIN PV */

/* I2C handles (future use — AS5600 encoders on joints 1, 4, 5) */
I2C_HandleTypeDef hi2c1, hi2c2, hi2c3;

/* ---- Position PIDF controller ---- */
static PIDF_t g_pidf;

/* ---- Motor state ---- */
static float   g_target_deg   = 0.0f;  /* commanded setpoint (degrees)       */
static float   g_current_deg  = 0.0f;  /* last measured position (degrees)   */
static int32_t g_tach_home    = 0;     /* tach value captured at home        */
static uint8_t g_estop        = 0;     /* 1 = motors off, hold setpoint      */

/* ---- UART line receive ---- */
#define UART_RX_BUF_LEN  64
static uint8_t          g_uart_rx_byte;
static uint8_t          g_uart_rx_buf[UART_RX_BUF_LEN];
static uint16_t         g_uart_rx_len  = 0;
static volatile uint8_t g_cmd_ready    = 0;
static uint8_t          g_cmd_buf[UART_RX_BUF_LEN];

/* CubeMX peripheral init prototypes (PFP section missing from generated file) */
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_USART3_UART_Init(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Forward declarations */
static void parse_command(const char *cmd);
static void send_uart(const char *s);
static void send_status(void);

/* fmt_f2 — format a float to 2 d.p. without printf float support (newlib-nano).
 * buf must be at least 16 bytes. Returns buf. */
static char *fmt_f2(char *buf, float v)
{
    int neg = (v < 0.0f);
    if (neg) v = -v;
    uint32_t w = (uint32_t)v;
    uint32_t f = (uint32_t)((v - (float)w) * 100.0f + 0.5f);
    if (f >= 100u) { w++; f = 0u; }
    if (neg) snprintf(buf, 16, "-%lu.%02lu", (unsigned long)w, (unsigned long)f);
    else     snprintf(buf, 16,  "%lu.%02lu", (unsigned long)w, (unsigned long)f);
    return buf;
}

/* Send a null-terminated string over USART3 (blocking — short strings only) */
static void send_uart(const char *s)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)s, (uint16_t)strlen(s), 200);
}

/* Parse and execute one null-terminated command string */
static void parse_command(const char *cmd)
{
    char reply[128];

    switch (cmd[0])
    {
    /* P <degrees>  — move to absolute position */
    case 'P': case 'p':
    {
        char *end;
        float deg = strtof(cmd + 1, &end);
        if (end != cmd + 1) {
            if      (deg < JOINT_MIN_DEG) deg = JOINT_MIN_DEG;
            else if (deg > JOINT_MAX_DEG) deg = JOINT_MAX_DEG;
            g_target_deg = deg;
            g_estop      = 0;
            char _t[16]; snprintf(reply, sizeof(reply), "OK target=%s\r\n", fmt_f2(_t, g_target_deg));
        } else {
            snprintf(reply, sizeof(reply), "ERR bad P arg\r\n");
        }
        break;
    }

    /* H  — zero position at current location */
    case 'H': case 'h':
        g_tach_home  = VESC_CAN_GetTach();
        g_target_deg = 0.0f;
        PIDF_Reset(&g_pidf);
        g_estop      = 0;
        snprintf(reply, sizeof(reply), "OK homed offset=%ld\r\n", (long)g_tach_home);
        break;

    /* E  — emergency stop (zero current, hold last setpoint) */
    case 'E': case 'e':
        g_estop = 1;
        VESC_CAN_SetCurrentBrake(&hcan1, 0);
        snprintf(reply, sizeof(reply), "OK estop\r\n");
        break;

    /* R  — resume from estop */
    case 'R': case 'r':
        PIDF_Reset(&g_pidf);
        g_pidf.prev_position = g_current_deg; /* seed derivative history to avoid kick */
        g_estop = 0;
        snprintf(reply, sizeof(reply), "OK resume\r\n");
        break;

    /* G <kp> <ki> <kd> <kf>  — update PIDF gains live */
    case 'G': case 'g':
    {
        float kp, ki, kd, kf;
        char *e1, *e2, *e3, *e4;
        kp = strtof(cmd + 1, &e1);
        ki = strtof(e1,       &e2);
        kd = strtof(e2,       &e3);
        kf = strtof(e3,       &e4);
        if (e1 != cmd + 1 && e2 != e1 && e3 != e2 && e4 != e3) {
            g_pidf.kp = kp;
            g_pidf.ki = ki;
            g_pidf.kd = kd;
            g_pidf.kf = kf;
            PIDF_Reset(&g_pidf);
            g_pidf.prev_position = g_current_deg; /* seed to avoid derivative kick */
            char _a[16],_b[16],_c[16],_d[16];
            snprintf(reply, sizeof(reply), "OK kp=%s ki=%s kd=%s kf=%s\r\n",
                     fmt_f2(_a,kp), fmt_f2(_b,ki), fmt_f2(_c,kd), fmt_f2(_d,kf));
        } else {
            snprintf(reply, sizeof(reply), "ERR bad G args\r\n");
        }
        break;
    }

    /* S  — request immediate status line */
    case 'S': case 's':
        send_status();
        return; /* send_status already transmits */

    /* ?  — help */
    case '?':
        snprintf(reply, sizeof(reply),
                 "Cmds: P<deg>  H  E  R  G<kp ki kd kf>  S  ?\r\n");
        break;

    default:
        snprintf(reply, sizeof(reply), "ERR unknown '%c'\r\n", cmd[0]);
        break;
    }

    send_uart(reply);
}

/* Send a status line: pos / target / error / raw tach */
static void send_status(void)
{
    char buf[96];
    float err = g_target_deg - g_current_deg;
    char _p[16], _t[16], _e[16];
    snprintf(buf, sizeof(buf), "S pos=%s tgt=%s err=%s tach=%ld\r\n",
             fmt_f2(_p, g_current_deg), fmt_f2(_t, g_target_deg),
             fmt_f2(_e, err), (long)VESC_CAN_GetTach());
    send_uart(buf);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_CAN1_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  /* Initialise the PIDF controller.
   * Start with conservative gains — tune kp first, then kd.
   *   kp = 50   → 50 mA per degree of error
   *   ki = 0    → no integral yet; add once kp/kd are settled
   *   kd = 5    → derivative damping
   *   kf = 0    → no gravity compensation for initial testing
   *   output_max   = MAX_CURRENT_MA
   *   integral_max = 3000 mA        (anti-windup guard)
   *   dt           = 0.001 s        (1 kHz loop)
   */
  PIDF_Init(&g_pidf,
             PIDF_DEFAULT_KP, PIDF_DEFAULT_KI, PIDF_DEFAULT_KD, PIDF_DEFAULT_KF,
             PIDF_DEFAULT_OUTPUT_MAX, PIDF_DEFAULT_INTEGRAL_MAX, PIDF_DEFAULT_INTEGRAL_ZONE,
             PIDF_DEFAULT_GRAVITY_OFFSET_DEG,
             PIDF_DEFAULT_DT);

  /* Start CAN reception and filter for VESC STATUS_5 */
  VESC_CAN_Init(&hcan1);

  /* Start UART interrupt reception — one byte at a time */
  HAL_UART_Receive_IT(&huart3, &g_uart_rx_byte, 1);

  send_uart("\r\nTTT Controller ready.  Type ? for help.\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t last_ctrl_ms   = 0;  /* tracks 1 kHz PIDF timing    */
  uint32_t last_status_ms = 0;  /* tracks 10 Hz status output   */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    uint32_t now = HAL_GetTick();

    /* ---- 1 kHz position control loop ---- */
    if (now != last_ctrl_ms)
    {
      last_ctrl_ms = now;

      /* Convert tachometer to position in degrees relative to home, with direction */
      float raw_deg   = VESC_CAN_GetPositionDeg();
      float home_deg  = (float)g_tach_home * TACH_TO_DEG;
      g_current_deg   = (raw_deg - home_deg) * (float)MOTOR_DIRECTION;

      if (!g_estop)
      {
        float error = g_target_deg - g_current_deg;
        if (error > PIDF_ERROR_LIMIT_DEG || error < -PIDF_ERROR_LIMIT_DEG)
        {
          g_estop = 1;
          VESC_CAN_SetCurrentBrake(&hcan1, 0);
          send_uart("ESTOP: error limit exceeded\r\n");
        }
        else
        {
          float output_ma = PIDF_Update(&g_pidf, g_target_deg, g_current_deg);
          VESC_CAN_SetCurrent(&hcan1, (int32_t)(output_ma * (float)MOTOR_DIRECTION));
        }
      }
    }

    /* ---- Process pending UART command ---- */
    if (g_cmd_ready)
    {
      g_cmd_ready = 0;
      parse_command((const char *)g_cmd_buf);
    }

    /* ---- 10 Hz status output ---- */
    if (now - last_status_ms >= 100U)
    {
      last_status_ms = now;
      send_status();
    }

  /* USER CODE END 3 */
  }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 216;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 6;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_15TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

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
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* Enable clocks for all GPIO ports used by I2C and CAN */
  __HAL_RCC_GPIOA_CLK_ENABLE();   /* PA8  = I2C3 SCL                       */
  __HAL_RCC_GPIOB_CLK_ENABLE();   /* PB8/9 = I2C1, PB10/11 = I2C2         */
  __HAL_RCC_GPIOC_CLK_ENABLE();   /* PC9  = I2C3 SDA                       */

  /* ---- I2C1: PB8 (SCL), PB9 (SDA)  — J3 Elbow AS5600 ---- */
  {
      GPIO_InitTypeDef g = {0};
      g.Pin       = GPIO_PIN_8 | GPIO_PIN_9;
      g.Mode      = GPIO_MODE_AF_OD;
      g.Pull      = GPIO_PULLUP;
      g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
      g.Alternate = GPIO_AF4_I2C1;
      HAL_GPIO_Init(GPIOB, &g);
  }

  /* ---- I2C2: PB10 (SCL), PB11 (SDA) — J4 Wrist-pitch AS5600 ---- */
  {
      GPIO_InitTypeDef g = {0};
      g.Pin       = GPIO_PIN_10 | GPIO_PIN_11;
      g.Mode      = GPIO_MODE_AF_OD;
      g.Pull      = GPIO_PULLUP;
      g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
      g.Alternate = GPIO_AF4_I2C2;
      HAL_GPIO_Init(GPIOB, &g);
  }

  /* ---- I2C3: PA8 (SCL), PC9 (SDA)  — J5 Wrist-roll AS5600 ---- */
  {
      GPIO_InitTypeDef g = {0};
      g.Pin       = GPIO_PIN_8;
      g.Mode      = GPIO_MODE_AF_OD;
      g.Pull      = GPIO_PULLUP;
      g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
      g.Alternate = GPIO_AF4_I2C3;
      HAL_GPIO_Init(GPIOA, &g);
  }
  {
      GPIO_InitTypeDef g = {0};
      g.Pin       = GPIO_PIN_9;
      g.Mode      = GPIO_MODE_AF_OD;
      g.Pull      = GPIO_PULLUP;
      g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
      g.Alternate = GPIO_AF4_I2C3;
      HAL_GPIO_Init(GPIOC, &g);
  }

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/*
 * I2C peripheral initialisation for the three AS5600 encoders.
 *
 * All three buses run at 100 kHz (standard mode), which is more than
 * sufficient for 200 Hz encoder reads and maximises noise immunity.
 *
 * Timing register 0x40912732 is valid for PCLK1 = 54 MHz (216 MHz sysclk
 * with APB1 prescaler = 4):
 *   PRESC=4, SCLDEL=9, SDADEL=1, SCLH=0x27, SCLL=0x32  → ~119 kHz
 * Re-generate this value in STM32CubeMX if PCLK1 ever changes.
 */
#define I2C_TIMING_100KHZ  0x40912732u

static void MX_I2C1_Init(void)
{
    __HAL_RCC_I2C1_CLK_ENABLE();
    hi2c1.Instance              = I2C1;
    hi2c1.Init.Timing           = I2C_TIMING_100KHZ;
    hi2c1.Init.OwnAddress1      = 0;
    hi2c1.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2      = 0;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
        Error_Handler();
}

static void MX_I2C2_Init(void)
{
    __HAL_RCC_I2C2_CLK_ENABLE();
    hi2c2.Instance              = I2C2;
    hi2c2.Init.Timing           = I2C_TIMING_100KHZ;
    hi2c2.Init.OwnAddress1      = 0;
    hi2c2.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2      = 0;
    hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c2.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c2) != HAL_OK)
        Error_Handler();
}

static void MX_I2C3_Init(void)
{
    __HAL_RCC_I2C3_CLK_ENABLE();
    hi2c3.Instance              = I2C3;
    hi2c3.Init.Timing           = I2C_TIMING_100KHZ;
    hi2c3.Init.OwnAddress1      = 0;
    hi2c3.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
    hi2c3.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
    hi2c3.Init.OwnAddress2      = 0;
    hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c3.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
    hi2c3.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c3) != HAL_OK)
        Error_Handler();
}

/* -------------------------------------------------------------------------
 * HAL CAN receive callback
 * ------------------------------------------------------------------------- */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    VESC_CAN_RxCallback(hcan);
}

/* -------------------------------------------------------------------------
 * HAL UART receive callback — builds a line buffer, fires g_cmd_ready
 * ------------------------------------------------------------------------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3) return;

    uint8_t b = g_uart_rx_byte;

    if (b == '\n' || b == '\r')
    {
        if (g_uart_rx_len > 0 && !g_cmd_ready)
        {
            g_uart_rx_buf[g_uart_rx_len] = '\0';
            memcpy(g_cmd_buf, g_uart_rx_buf, g_uart_rx_len + 1u);
            g_cmd_ready    = 1;
            g_uart_rx_len  = 0;
        }
    }
    else
    {
        if (g_uart_rx_len < UART_RX_BUF_LEN - 1u)
            g_uart_rx_buf[g_uart_rx_len++] = b;
    }

    /* Re-arm for the next byte */
    HAL_UART_Receive_IT(&huart3, &g_uart_rx_byte, 1);
}

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
