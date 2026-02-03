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

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// tham số lọc
#define GATE_ON_MS        1     // ms bật 38kHz
#define GATE_OFF_MS       1     // ms tắt 38kHz
#define ABSENT_WINDOWS    1     // số "cửa" liên tiếp mất tia để tính 1 giọt
#define PRESENT_WINDOWS   1     // số "cửa" liên tiếp có tia để nhả khóa
#define DROP_LOCK_MS      20    // chống đếm đôi
#define FAILSAFE_MS       8000  // quá lâu thì auto đóng van

// CCR value khi bật PWM (đúng với cấu hình của bà)
#define PWM_ON_CCR        947
#define PWM_OFF_CCR       0
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
volatile uint8_t start_req = 0;
volatile uint8_t running = 0;
volatile uint8_t drops = 0;

volatile uint32_t last_drop_ms = 0;
volatile uint32_t last_btn_ms  = 0;
volatile uint8_t in_block = 0;   // 0: tia ok, 1: đang bị che
volatile uint32_t ignore_ir_until = 0;   // bỏ qua IR lúc mới mở van

GPIO_PinState beam_ok_level;   // baseline lúc tia "đang tới"
/* USER CODE END PV */
GPIO_PinState baseline;
/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static inline void Valve_On(void){
  HAL_GPIO_WritePin(VALVE_GPIO_Port, VALVE_Pin, GPIO_PIN_SET);
}

static inline void Valve_Off(void){
  HAL_GPIO_WritePin(VALVE_GPIO_Port, VALVE_Pin, GPIO_PIN_RESET);
}

static inline void LED_Toggle(void){
  HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}

static void StartDose(void){
  drops = 0;
  running = 1;
  last_drop_ms = 0;
  in_block = 0;

  // Mở van trước để bà “cảm nhận chắc chắn”
  Valve_On();

  // Chờ cơ khí van ổn định + tránh nhiễu IR lúc vừa bật PWM/van
  ignore_ir_until = HAL_GetTick() + 800;   // 0.8s (bà có thể chỉnh 300–1000ms)

  // Lấy baseline sau một chút cho chắc
  // (lấy ngay cũng được, nhưng lấy sau cho sạch nhiễu)
  beam_ok_level = HAL_GPIO_ReadPin(IR_RX_GPIO_Port, IR_RX_Pin);
}


static void StopDose(void){
  Valve_Off();
  running = 0;
}
// PC13 active-low trên Blue Pill
static inline void LED_ON(void){  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET); }
static inline void LED_OFF(void){ HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET); }
static inline void LED_TOG(void){ HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin); }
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
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  // Bật PWM 38kHz cho IR transmitter (PA6 - TIM3_CH1)
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

  // đảm bảo van tắt lúc đầu
  Valve_Off();

  // tắt LED lúc đầu (PC13 active-low => set HIGH thường là tắt)
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
//	  if(start_req && !running){
//	      start_req = 0;
//	      StartDose();
//	    }
//	    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET) {
//	        // Bấm nút (PA0 = 0)
//	        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);     // VAN ON
//	        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);  // LED ON (PC13 active-low)
//	      } else {
//	        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);   // VAN OFF
//	        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);    // LED OFF
//	      }
	  static uint8_t dosing = 0;
	    static uint8_t drops = 0;

	    static uint32_t t_start = 0;

	    // ---- gating 38kHz để TSOP1838 chịu ----
	    static uint8_t gate_on = 0;
	    static uint32_t gate_t0 = 0;
	    static uint8_t seen_low_in_on = 0;   // trong pha ON có thấy RX kéo LOW không?
	    static uint8_t beam_present = 0;     // kết luận mỗi cửa: có tia hay không

	    static uint8_t absent_cnt = 0;
	    static uint8_t present_cnt = 0;
	    static uint8_t blocked = 0;
	    static uint32_t last_drop_ms = 0;

	    uint32_t now = HAL_GetTick();

	    // ===== START: bấm nút -> mở van =====
	    if(!dosing && HAL_GPIO_ReadPin(BTN_GPIO_Port, BTN_Pin) == GPIO_PIN_RESET)
	    {
	      HAL_Delay(30);
	      if(HAL_GPIO_ReadPin(BTN_GPIO_Port, BTN_Pin) == GPIO_PIN_RESET)
	      {
	        dosing = 1;
	        drops = 0;
	        t_start = now;

	        absent_cnt = present_cnt = 0;
	        blocked = 0;
	        last_drop_ms = 0;

	        // mở van
	        HAL_GPIO_WritePin(VALVE_GPIO_Port, VALVE_Pin, GPIO_PIN_SET);

	        // reset gating state
	        gate_on = 0;
	        gate_t0 = now;
	        seen_low_in_on = 0;
	        beam_present = 0;

	        // đợi nhả nút
	        while(HAL_GPIO_ReadPin(BTN_GPIO_Port, BTN_Pin) == GPIO_PIN_RESET) { }
	        HAL_Delay(30);
	      }
	    }

	    // ====== 38kHz BURST GATING ======
	    // gate_on=1: bật PWM; gate_on=0: tắt PWM bằng cách set CCR=0
	    if(gate_on)
	    {
	      // trong pha ON, nếu RX xuống LOW lần nào thì coi như có tia
	      if(HAL_GPIO_ReadPin(IR_RX_GPIO_Port, IR_RX_Pin) == GPIO_PIN_RESET)
	        seen_low_in_on = 1;

	      if(now - gate_t0 >= GATE_ON_MS)
	      {
	        // kết thúc pha ON: chốt kết quả beam_present
	        beam_present = (seen_low_in_on ? 1 : 0);
	        seen_low_in_on = 0;

	        // chuyển sang OFF
	        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, PWM_OFF_CCR);
	        gate_on = 0;
	        gate_t0 = now;
	      }
	    }
	    else
	    {
	      if(now - gate_t0 >= GATE_OFF_MS)
	      {
	        // chuyển sang ON
	        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, PWM_ON_CCR);
	        gate_on = 1;
	        gate_t0 = now;
	      }
	    }

	    // ====== ĐẾM GIỌT (theo cửa beam_present) ======
	    if(dosing)
	    {
	      // failsafe: quá lâu thì đóng van
	      if(now - t_start > FAILSAFE_MS)
	      {
	        HAL_GPIO_WritePin(VALVE_GPIO_Port, VALVE_Pin, GPIO_PIN_RESET);
	        dosing = 0;
	      }
	      else
	      {
	        if(beam_present == 0)
	        {
	          absent_cnt++;
	          present_cnt = 0;

	          if(!blocked && absent_cnt >= ABSENT_WINDOWS && (now - last_drop_ms > DROP_LOCK_MS))
	          {
	            blocked = 1;
	            drops++;
	            last_drop_ms = now;

	            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin); // báo đã đếm 1 giọt

	            if(drops >= 3)
	            {
	              HAL_GPIO_WritePin(VALVE_GPIO_Port, VALVE_Pin, GPIO_PIN_RESET); // đóng van
	              dosing = 0;
	            }
	          }
	        }
	        else // beam_present == 1
	        {
	          present_cnt++;
	          absent_cnt = 0;

	          if(blocked && present_cnt >= PRESENT_WINDOWS)
	            blocked = 0; // nhả khóa để đếm giọt tiếp theo
	        }
	      }
	    }

	    HAL_Delay(1);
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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 1894;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 947;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(VALVE_GPIO_Port, VALVE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BTN_Pin */
  GPIO_InitStruct.Pin = BTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BTN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : IR_RX_Pin */
  GPIO_InitStruct.Pin = IR_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(IR_RX_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : VALVE_Pin */
  GPIO_InitStruct.Pin = VALVE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(VALVE_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	  (void)GPIO_Pin;
	  return;
//  uint32_t now = HAL_GetTick();
//
//  // ===== NÚT BẤM =====
//  if(GPIO_Pin == BTN_Pin){
//    if(now - last_btn_ms > 200){
//      last_btn_ms = now;
//
//      if(!running){
//        StartDose();
//        LED_Toggle();          // debug
//      }
//    }
//    return;
//  }
//
//  // ===== IR_RX =====
//  if(GPIO_Pin == IR_RX_Pin){
//    if(!running) return;
//
//    // bỏ qua IR lúc mới mở van để tránh “đếm ảo”
//    if(now < ignore_ir_until) return;
//
//    GPIO_PinState cur = HAL_GPIO_ReadPin(IR_RX_GPIO_Port, IR_RX_Pin);
//
//    // cur != baseline => tia bị che
//    if(cur != beam_ok_level){
//      if(!in_block && (now - last_drop_ms > 100)){
//        in_block = 1;
//        drops++;
//        last_drop_ms = now;
//        LED_Toggle();
//
//        if(drops >= 3){
//          StopDose();
//        }
//      }
//    }else{
//      in_block = 0; // tia trở lại bình thường
//    }
//  }
}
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
