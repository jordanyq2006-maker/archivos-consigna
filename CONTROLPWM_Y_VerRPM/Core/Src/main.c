/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Control PID de velocidad DC con USB-CDC y OLED I2C
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "usbd_cdc_if.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ENCODER_PPR      11.0f
#define GEAR_RATIO       90.0f
#define COUNTS_PER_REV   (ENCODER_PPR * 4.0f * GEAR_RATIO) // 3960 cuentas/rev en X4
#define SAMPLE_TIME_SEC  0.05f                             // 50 ms (20 Hz)
#define OLED_I2C_ADDR    (0x3C << 1)                       // Dirección 0x78 para HAL
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
 I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
volatile float current_rpm = 0.0f;
volatile float setpoint_rpm = 0.0f;

// Ganancias del controlador (ajustables desde Python)
volatile float Kp = 10.0f;
volatile float Ki = 5.0f;
volatile float Kd = 0.0f;

// Variables internas del lazo cerrado
float integral_term = 0.0f;
float prev_error = 0.0f;
int16_t pwm_duty = 0;

// Buffer de recepción USB-CDC
static char usb_rx_line[64];
static uint8_t usb_rx_idx = 0;

// Variables para refresco de pantalla OLED
volatile uint8_t update_oled_flag = 0;
uint8_t oled_tick_counter = 0;
static uint8_t oled_buffer[1024]; // 128 x 64 / 8 = 1024 bytes
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
void Set_Motor_Speed(int16_t duty);
void Format_Float_1Dec(char *out, float val);
void OLED_Init(void);
void OLED_Clear(void);
void OLED_Update(void);
void OLED_DrawString2x(uint8_t x, uint8_t page, const char *str);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


static const uint8_t font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // ' ' (0)
    {0x00,0x00,0x5F,0x00,0x00}, // '!' (1)
    {0x08,0x08,0x08,0x08,0x08}, // '-' (2)
    {0x00,0x60,0x60,0x00,0x00}, // '.' (3)
    {0x3E,0x51,0x49,0x45,0x3E}, // '0' (4)
    {0x00,0x42,0x7F,0x40,0x00}, // '1' (5)
    {0x42,0x61,0x51,0x49,0x46}, // '2' (6)
    {0x21,0x41,0x45,0x4B,0x31}, // '3' (7)
    {0x18,0x14,0x12,0x7F,0x10}, // '4' (8)
    {0x27,0x45,0x45,0x45,0x39}, // '5' (9)
    {0x3C,0x4A,0x49,0x49,0x30}, // '6' (10)
    {0x01,0x71,0x09,0x05,0x03}, // '7' (11)
    {0x36,0x49,0x49,0x49,0x36}, // '8' (12)
    {0x06,0x49,0x49,0x29,0x1E}, // '9' (13)
    {0x00,0x36,0x36,0x00,0x00}, // ':' (14)
    {0x7F,0x02,0x0C,0x02,0x7F}, // 'M' (15)
    {0x7F,0x09,0x09,0x09,0x06}, // 'P' (16)
    {0x7F,0x09,0x19,0x29,0x46}, // 'R' (17)
    {0x46,0x49,0x49,0x49,0x31}, // 'S' (18)
};

static uint8_t get_glyph_index(char c) {
    if (c == '-') return 2;
    if (c == '.') return 3;
    if (c >= '0' && c <= '9') return (uint8_t)(4 + (c - '0'));
    if (c == ':') return 14;
    if (c == 'M') return 15;
    if (c == 'P') return 16;
    if (c == 'R') return 17;
    if (c == 'S') return 18;
    return 0;
}

static void OLED_WriteCmd(uint8_t cmd) {
    HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, 0x00, 1, &cmd, 1, 20);
}

void OLED_Init(void) {
    HAL_Delay(50);
    uint8_t init_cmds[] = {
        0xAE, 0x20, 0x02, 0xB0, 0xC8, 0x00, 0x10, 0x40,
        0x81, 0xFF, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3,
        0x00, 0xD5, 0x80, 0xD9, 0xF1, 0xDA, 0x12, 0xDB,
        0x40, 0x8D, 0x14, 0xAF
    };
    for (uint8_t i = 0; i < sizeof(init_cmds); i++) {
        OLED_WriteCmd(init_cmds[i]);
    }
    OLED_Clear();
    OLED_Update();
}

void OLED_Clear(void) {
    memset(oled_buffer, 0x00, sizeof(oled_buffer));
}

void OLED_Update(void) {
	for (uint8_t page = 0; page < 8; page++) {
	        OLED_WriteCmd(0xB0 + page); // Página 0 a 7
	        OLED_WriteCmd(0x02);        // Columna baja
	        OLED_WriteCmd(0x10);        // Columna alta
	        HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, 0x40, 1, &oled_buffer[page * 128], 128, 100);
	    }
}

// Dibuja texto escalado x2 (10x14 px por carácter) en 2 páginas consecutivas
void OLED_DrawString2x(uint8_t x, uint8_t page, const char *str) {
    if (page > 6) return;
    while (*str && (x + 10) <= 128) {
        uint8_t idx = get_glyph_index(*str++);
        for (uint8_t col = 0; col < 5; col++) {
            uint8_t bits = font5x7[idx][col];
            uint8_t top = 0, bot = 0;
            for (uint8_t bit = 0; bit < 4; bit++) {
                if (bits & (1 << bit)) top |= (0x03 << (bit * 2));
            }
            for (uint8_t bit = 4; bit < 8; bit++) {
                if (bits & (1 << bit)) bot |= (0x03 << ((bit - 4) * 2));
            }
            uint16_t pos_top = page * 128 + x + col * 2;
            uint16_t pos_bot = (page + 1) * 128 + x + col * 2;
            oled_buffer[pos_top]     = top;
            oled_buffer[pos_top + 1] = top;
            oled_buffer[pos_bot]     = bot;
            oled_buffer[pos_bot + 1] = bot;
        }
        x += 12; // 10 px ancho + 2 px espacio
    }
}

void Format_Float_1Dec(char *out, float val) {
    int32_t scaled = (int32_t)roundf(val * 10.0f);
    char sign = (scaled < 0) ? '-' : ' ';
    if (scaled < 0) scaled = -scaled;
    int32_t whole = scaled / 10;
    int32_t frac  = scaled % 10;
    sprintf(out, "%c%ld.%ld", sign, (long)whole, (long)frac);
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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_I2C1_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  pwm_duty = 0;
  setpoint_rpm = 0.0f;
  Set_Motor_Speed(0);

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  __HAL_TIM_MOE_ENABLE(&htim1);

  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Base_Start_IT(&htim3);

  OLED_Init();
  OLED_DrawString2x(4, 1, "SP:   0.0");
  OLED_DrawString2x(4, 5, "RPM:  0.0");
  OLED_Update();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  char num_str[12];
  char line_sp[16];
  char line_rpm[16];

  while (1)
  {
    if (update_oled_flag)
    {
      update_oled_flag = 0;

      Format_Float_1Dec(num_str, setpoint_rpm);
      sprintf(line_sp, "SP:%s", num_str);

      Format_Float_1Dec(num_str, current_rpm);
      sprintf(line_rpm, "RPM:%s", num_str);

      OLED_Clear();
      OLED_DrawString2x(2, 1, line_sp);
      OLED_DrawString2x(2, 5, line_rpm);
      OLED_Update();
    }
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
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
  hi2c1.Init.ClockSpeed = 100000;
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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 7199;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 499;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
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
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1, GPIO_PIN_SET);

  /*Configure GPIO pins : PB0 PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

}

/* USER CODE BEGIN 4 */
static void Parse_Command_Line(char *line) {
    // Formato esperado desde Python: "S:45.0,P:10.0,I:5.0"
    char *token = strtok(line, ",");
    while (token != NULL) {
        if (strncmp(token, "S:", 2) == 0) {
            setpoint_rpm = strtof(token + 2, NULL);
        } else if (strncmp(token, "P:", 2) == 0) {
            Kp = strtof(token + 2, NULL);
        } else if (strncmp(token, "I:", 2) == 0) {
            Ki = strtof(token + 2, NULL);
            if (Ki == 0.0f) integral_term = 0.0f;
        }
        token = strtok(NULL, ",");
    }
}

void Process_USB_Command(uint8_t* Buf, uint32_t Len) {
    for (uint32_t i = 0; i < Len; i++) {
        char c = (char)Buf[i];
        if (c == '\n' || c == '\r') {
            if (usb_rx_idx > 0) {
                usb_rx_line[usb_rx_idx] = '\0';
                Parse_Command_Line(usb_rx_line);
                usb_rx_idx = 0;
            }
        } else if (usb_rx_idx < (sizeof(usb_rx_line) - 1)) {
            usb_rx_line[usb_rx_idx++] = c;
        }
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM3) {
        // 1. Medir velocidad real con encoder en cuadratura
        int16_t raw_counter = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
        __HAL_TIM_SET_COUNTER(&htim2, 0);
        current_rpm = ((float)raw_counter / COUNTS_PER_REV) * (60.0f / SAMPLE_TIME_SEC);

        // 2. Controlador PID en lazo cerrado
        if (fabsf(setpoint_rpm) < 0.1f) {
            integral_term = 0.0f;
            prev_error = 0.0f;
            pwm_duty = 0;
        } else {
            float error = setpoint_rpm - current_rpm;

            // Proporcional
            float P = Kp * error;

            // Integral con Anti-Windup
            integral_term += Ki * error * SAMPLE_TIME_SEC;
            if (integral_term > 1000.0f) integral_term = 1000.0f;
            if (integral_term < -1000.0f) integral_term = -1000.0f;

            // Derivativo (0 si Kd = 0)
            float D = Kd * ((error - prev_error) / SAMPLE_TIME_SEC);
            prev_error = error;

            float control_out = P + integral_term + D;
            if (control_out > 1000.0f) control_out = 1000.0f;
            if (control_out < -1000.0f) control_out = -1000.0f;

            pwm_duty = (int16_t)control_out;
        }

        // 3. Accionar motor
        Set_Motor_Speed(pwm_duty);

        // 4. Transmitir telemetría por USB-CDC a Python: "SETPOINT,RPM_REAL\r\n"
        char sp_str[12], rpm_str[12], tx_buf[36];
        Format_Float_1Dec(sp_str, setpoint_rpm);
        Format_Float_1Dec(rpm_str, current_rpm);
        int len = sprintf(tx_buf, "%s,%s\r\n", sp_str, rpm_str);
        CDC_Transmit_FS((uint8_t*)tx_buf, (uint16_t)len);

        // 5. Refrescar OLED cada 150 ms (3 ciclos de 50 ms) para no saturar I2C
        if (++oled_tick_counter >= 3) {
            oled_tick_counter = 0;
            update_oled_flag = 1;
        }
    }
}

void Set_Motor_Speed(int16_t duty) {
    if (duty > 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty);
    } else if (duty < 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, -duty);
    } else {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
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

#ifdef  USE_FULL_ASSERT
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
