/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "fonts.h"
#include "ssd1306.h"
#include "bme280.h"
#include "stdio.h"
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
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

RTC_HandleTypeDef hrtc;

TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
struct bme280_dev dev;
int8_t rslt;
volatile uint8_t showBME280 = 0;  // flaga sterująca wyświetlaniem BME280
uint32_t bmeTimeout = 0;          // czas, kiedy kończymy pokazywać pomiary
uint8_t display_mode = 0; // 0 - zegar, 1 - chwilowe BME280, 2 - średnie BME280

#define DATA_POINTS 144
float temp_data[DATA_POINTS];
float press_data[DATA_POINTS];
float hum_data[DATA_POINTS];
uint8_t data_index = 0;

uint32_t last_sample_time = 0;

#define SHOW_MEASURE_DURATION 5000
uint32_t measure_start_time = 0;
uint8_t show_measure = 0;
char buf[20];

struct bme280_data comp_data;

#define DEBOUNCE_DELAY 50 // ms
uint32_t last_button_tick = 0;
#define LONG_PRESS_TIME 1000 // ms
uint32_t press_start = 0;
uint8_t button_pressed = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_RTC_Init(void);
static void MX_TIM4_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// Funkcje HAL do obsługi I2C
/* USER CODE BEGIN 0 */
// HAL I2C read/write dla BME280
int8_t user_i2c_read(uint8_t id, uint8_t reg, uint8_t *data, uint16_t len) {
    if(HAL_I2C_Mem_Read(&hi2c2, id<<1, reg, I2C_MEMADD_SIZE_8BIT, data, len, HAL_MAX_DELAY) != HAL_OK)
        return -1;
    return 0;
}

int8_t user_i2c_write(uint8_t id, uint8_t reg, uint8_t *data, uint16_t len) {
    if(HAL_I2C_Mem_Write(&hi2c2, id<<1, reg, I2C_MEMADD_SIZE_8BIT, data, len, HAL_MAX_DELAY) != HAL_OK)
        return -1;
    return 0;
}

// Inicjalizacja BME280
void BME280_Init(void) {
    dev.dev_id = BME280_I2C_ADDR_PRIM;
    dev.intf = BME280_I2C_INTF;
    dev.read = user_i2c_read;
    dev.write = user_i2c_write;
    dev.delay_ms = HAL_Delay;

    rslt = bme280_init(&dev);
    if (rslt != BME280_OK) Error_Handler();

    dev.settings.osr_h = BME280_OVERSAMPLING_1X;
    dev.settings.osr_p = BME280_OVERSAMPLING_16X;
    dev.settings.osr_t = BME280_OVERSAMPLING_2X;
    dev.settings.filter = BME280_FILTER_COEFF_16;
    dev.settings.standby_time = BME280_STANDBY_TIME_250_MS;

    rslt = bme280_set_sensor_settings(BME280_ALL_SETTINGS_SEL, &dev);
    if(rslt != BME280_OK) Error_Handler();

    rslt = bme280_set_sensor_mode(BME280_NORMAL_MODE, &dev);
    if(rslt != BME280_OK) Error_Handler();
}

// Odczyt BME280
void Read_BME280(void) {
    rslt = bme280_get_sensor_data(BME280_ALL, &comp_data, &dev);
    if(rslt != BME280_OK) {
        // obsługa błędu
    }
}

// Dodanie próbki do tablicy średnich
void Add_BME280_Sample(void) {
    Read_BME280();
    temp_data[data_index]  = comp_data.temperature / 100.0;
    press_data[data_index] = comp_data.pressure / 10000.0;
    hum_data[data_index]   = comp_data.humidity / 1024.0;

    data_index++;
    if(data_index >= DATA_POINTS) data_index = 0;
}

// Obliczenie średnich
void Get_BME280_Daily_Avg(float* temp_avg, float* press_avg, float* hum_avg) {
    float t=0, p=0, h=0;
    for(int i=0;i<DATA_POINTS;i++){
        t += temp_data[i];
        p += press_data[i];
        h += hum_data[i];
    }
    *temp_avg = t / DATA_POINTS;
    *press_avg = p / DATA_POINTS;
    *hum_avg = h / DATA_POINTS;
}

// Wyświetlanie czasu
void Display_RTC_Time(void) {
    RTC_TimeTypeDef sTime;
    RTC_DateTypeDef sDate;

    HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

    sprintf(buf, "%02d:%02d:%02d", sTime.Hours, sTime.Minutes, sTime.Seconds);
    SSD1306_GotoXY(20,30); SSD1306_Puts(buf, &Font_11x18, 1); // większa czcionka
}

// Wyświetlanie chwilowych pomiarów
void Display_BME280(void) {
    sprintf(buf,"T: %.2fC", comp_data.temperature / 100.0);
    SSD1306_GotoXY(0,0); SSD1306_Puts(buf, &Font_11x18, 1);
    sprintf(buf,"P: %.1fhPa", comp_data.pressure / 10000.0);
    SSD1306_GotoXY(0,20); SSD1306_Puts(buf, &Font_11x18, 1);
    sprintf(buf,"H: %.1f%%", comp_data.humidity / 1024.0);
    SSD1306_GotoXY(0,40); SSD1306_Puts(buf, &Font_11x18, 1);
}

// Wyświetlanie średnich
void Display_BME280_Avg(void) {
    float t_avg, p_avg, h_avg;
    Get_BME280_Daily_Avg(&t_avg,&p_avg,&h_avg);
    sprintf(buf,"Tavg: %.2fC", t_avg);
    SSD1306_GotoXY(0,0); SSD1306_Puts(buf, &Font_11x18, 1);
    sprintf(buf,"Pavg: %.1fhPa", p_avg);
    SSD1306_GotoXY(0,20); SSD1306_Puts(buf, &Font_11x18, 1);
    sprintf(buf,"Havg: %.1f%%", h_avg);
    SSD1306_GotoXY(0,40); SSD1306_Puts(buf, &Font_11x18, 1);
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
  MX_I2C1_Init();
  MX_RTC_Init();
  MX_TIM4_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start_IT(&htim4);
  BME280_Init();


  //tutaj test ekranu

	SSD1306_Init (); // initialise the display
	SSD1306_GotoXY (10,10); // goto 10, 10
	SSD1306_Puts ("WSPANIALY", &Font_11x18, 1); // print Hello
	SSD1306_GotoXY (10, 30);
	SSD1306_Puts ("ZEGAR", &Font_11x18, 1);
	SSD1306_UpdateScreen(); // update screen


  char buf[20];
  SSD1306_Clear(); // wyczyść ekran

  Read_BME280();

  sprintf(buf, "T: %.2fC", comp_data.temperature / 100.0);
  SSD1306_GotoXY(0,0);
  SSD1306_Puts(buf, &Font_11x18, 1);

  sprintf(buf, "P: %.1fhPa", comp_data.pressure / 10000.0);
  SSD1306_GotoXY(0,20);
  SSD1306_Puts(buf, &Font_11x18, 1);

  sprintf(buf, "H: %.1f%%", comp_data.humidity / 1024.0); // zależnie od biblioteki
  SSD1306_GotoXY(0,40);
  SSD1306_Puts(buf, &Font_11x18, 1);

  //SSD1306_UpdateScreen();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  last_sample_time = HAL_GetTick();
  Add_BME280_Sample(); // pierwszy pomiar




while (1)
    {
        uint32_t now = HAL_GetTick();

        // co 10 minut dodaj próbkę
        if(now - last_sample_time >= 10*60*1000){
            Add_BME280_Sample();
            last_sample_time = now;
        }

        SSD1306_Clear();

        // tryb chwilowego pomiaru po przyciśnięciu
        if(show_measure && (now - measure_start_time < SHOW_MEASURE_DURATION)){
            Display_BME280();
        } else {
            show_measure = 0;
            if(display_mode == 0) Display_RTC_Time();
            else if(display_mode == 1) { Read_BME280(); Display_BME280(); }
            else if(display_mode == 2) Display_BME280_Avg();
        }

        SSD1306_UpdateScreen();
        HAL_Delay(1000);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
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
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 16000-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 24;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PD12 */
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
	if(htim->Instance == TIM4){
	        uint8_t current_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);

	        // wykrycie zbocza narastającego
	        if(current_state && !button_pressed){
	            button_pressed = 1;
	            press_start = HAL_GetTick();
	        }

	        // przycisk zwolniony
	        if(!current_state && button_pressed){
	            uint32_t press_duration = HAL_GetTick() - press_start;

	            if(press_duration < LONG_PRESS_TIME && (HAL_GetTick() - last_button_tick > DEBOUNCE_DELAY)){
	                // krótkie naciśnięcie → zmiana ekranu
	                display_mode++;
	                if(display_mode > 2) display_mode = 0;
	            } else if(press_duration >= LONG_PRESS_TIME){
	                // długie naciśnięcie → chwilowe pomiary
	                show_measure = 1;
	                measure_start_time = HAL_GetTick();
	            }

	            last_button_tick = HAL_GetTick();
	            button_pressed = 0;
	        }
	    }
    /*
	if(htim->Instance == TIM4)
    {
        static uint8_t last_button_state = 0;
        uint8_t current_state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);

        if(current_state && !last_button_state) {
            // wykryto zbocze narastające - zmień tryb
            display_mode++;
            if(display_mode > 2) display_mode = 0;
        }
        last_button_state = current_state;
    }
    */

	/*
	if(htim->Instance == TIM4)
	  {
	    //HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_12);

		if(HAL_GPIO_ReadPin (GPIOA, GPIO_PIN_0))
		      {
		          HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET);
		          showBME280 = 1;                  // włącz tryb BME280
		          bmeTimeout = HAL_GetTick() + 5000; // pokaż przez 5 sekund
		      }
		else {
			 HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
			}
	  }
	  */


	/*
	if(htim->Instance == TIM5)
	  {
		HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_14);
		HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_15);
	  }
	*/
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
