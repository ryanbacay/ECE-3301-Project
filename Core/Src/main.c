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
#include "bno055.h"
#include "display.h"
#include <string.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LEVEL_MODE 0
#define COMPASS_MODE 1

#define REFRESH_RATE 33 // 1/33ms ~ 30 FPS target

/* BEGIN TELEMETRY: remove this block and its use in the main loop to disable. */
#define TELEMETRY_PERIOD_MS 500U
/* END TELEMETRY */

#define CALIBRATION_HOLD_MS 5000U
#define BUTTON_DEBOUNCE_MS 25U
/* Profiles saved with the previous axis signs must not be restored. */
#define CALIBRATION_FLASH_MAGIC 0x43414C32U

#define SCREEN_WIDTH  240
#define SCREEN_HEIGHT 240

/* Assumes remapped sensor +Y points toward the top of the unflipped display.
 * Change this expression to +/- gravity_x_mps2 or +/- gravity_y_mps2 to
 * match the sensor's physical mounting. Positive means the display top is up.
 */
#define DISPLAY_UP_GRAVITY(data) ((data).gravity_y_mps2)
#define DISPLAY_FLIP_THRESHOLD_MPS2 4.0f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;

CORDIC_HandleTypeDef hcordic;

I2C_HandleTypeDef hi2c3;

IWDG_HandleTypeDef hiwdg;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
extern const uint8_t __calibration_flash_start[FLASH_PAGE_SIZE];
#define CALIBRATION_FLASH_ADDRESS ((uint32_t)(uintptr_t)__calibration_flash_start)

volatile uint8_t Display_State = LEVEL_MODE;
volatile uint8_t User_Button_Down = 0;
volatile uint8_t Calibration_Request = 0;
volatile uint8_t Calibration_Hold_Handled = 0;
volatile uint32_t User_Button_Tick = 0;
volatile uint32_t User_Button_Edge_Tick = 0;

volatile uint32_t DisplayRefresh_tick = 0;


volatile uint16_t AccelVector[2] = { 0 };
volatile uint16_t gyroVector[2] = { 0 };
volatile uint16_t gravityVector[3] = { 0 }; //dunno if we need this

volatile uint16_t headingVector[2] = { 0 }; //compass vectors
volatile uint16_t levelVector[2] = { 0 };  //level vectors

volatile uint8_t Data_Ready = 0;

volatile float compassHeading = 0.0f;
volatile uint8_t compassDirection = 0;
volatile float tiltX = 0.0f;
volatile float tiltY = 0.0f;

const char *compassString;


uint8_t frame_buffer[SCREEN_WIDTH * SCREEN_HEIGHT / 2];

BNO055_Data orientation;
static uint8_t level_display_flipped;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CORDIC_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_IWDG_Init(void);
static void MX_I2C3_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */

static void read_level(); 			 //Terry
static void read_heading(); 		 //Terry
static void calculate_level(); 	 	 //Ryan
static void calculate_compass(); 	 //Brady
static void generate_levelframe(); 	 //Ethan
static void generate_headingframe(); //Ethan
static void update_display();  		 //Alexander
static HAL_StatusTypeDef read_orientation(void);
static void update_button(void);
static uint32_t calibration_checksum(const uint8_t *profile);
static uint8_t load_calibration_profile(uint8_t *profile);
static HAL_StatusTypeDef save_calibration_profile(const uint8_t *profile);
static HAL_StatusTypeDef calibrate_and_save(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	if (GPIO_Pin == User_Button_Pin) {
		User_Button_Edge_Tick = HAL_GetTick();
	} else if (GPIO_Pin == Data_Ready_Pin) {
		Data_Ready = 1;
	}
}

static void update_button(void) {
	/* Take a consistent snapshot of the edge timestamp and pin state. */
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	uint32_t now = HAL_GetTick();
	uint8_t down = HAL_GPIO_ReadPin(User_Button_GPIO_Port, User_Button_Pin) == GPIO_PIN_SET;
	if ((now - User_Button_Edge_Tick) >= BUTTON_DEBOUNCE_MS && down != User_Button_Down) {
		User_Button_Down = down;
		if (down) {
			Display_State = !Display_State;
			User_Button_Tick = now;
		} else {
			Calibration_Hold_Handled = 0;
		}
	}
	if (!primask) __enable_irq();
}


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	// 1 ms timer
	if (htim->Instance == TIM2) {
		DisplayRefresh_tick++;
		//fill as needed

	}

	// 100 us timer
	else if (htim->Instance == TIM3) {
		//fill as needed

	}
}

static HAL_StatusTypeDef read_orientation(void) {
	HAL_StatusTypeDef result = BNO055_Read(&hi2c3, &orientation);
	if (result == HAL_OK) {
		float up = DISPLAY_UP_GRAVITY(orientation);
		if (up > DISPLAY_FLIP_THRESHOLD_MPS2) level_display_flipped = 0;
		else if (up < -DISPLAY_FLIP_THRESHOLD_MPS2) level_display_flipped = 1;
	}
	return result;
}

static void read_level() {
	if (read_orientation() == HAL_OK)
	    {
		        // Store roll angle
		        levelVector[0] =
		            (int16_t)(orientation.roll_deg * 100.0f);

		        // Store pitch angle
		        levelVector[1] =
		            (int16_t)(orientation.pitch_deg * 100.0f);
	    }
	//run the sensor in 9DOF fusion mode
	//pwetty pwease enable ACC_BSX_DRDY interrupt, and clear at end of data read

	//format vector info as Vector[]= {x,y,z};

}

static void read_heading() {
	if (read_orientation() == HAL_OK)
	    {
	        headingVector[0] =
	            (uint16_t)(orientation.heading_deg);
	    }
}

static void calculate_level() {

		tiltX = levelVector[0] / 100.0f;
	    tiltY = levelVector[1] / 100.0f;
}

static void calculate_compass() {




	uint16_t Heading = headingVector[0];  //read heading

	compassHeading = Heading;



	if (compassHeading >= 337.5f ||
	        compassHeading < 22.5f)
	    {
	        compassString = "North";  // North
	    }
	    else if (compassHeading < 67.5f)
	    {
	        compassString = "North-East";  // North-east
	    }
	    else if (compassHeading < 112.5f)
	    {
	        compassString = "East";  // East
	    }
	    else if (compassHeading < 157.5f)
	    {
	        compassString = "South-East";  // South-east
	    }
	    else if (compassHeading < 202.5f)
	    {
	        compassString = "South";  // South
	    }
	    else if (compassHeading < 247.5f)
	    {
	        compassString = "South-West";  // South-west
	    }
	    else if (compassHeading < 292.5f)
	    {
	        compassString = "West";  // West
	    }
	    else
	    {
	        compassString = "North-West";  // Northwest
	    }



}

static void generate_levelframe() {
	/* Use signed roll directly; levelVector currently stores unsigned values. */
	Display_SetFlipped(level_display_flipped);
	float display_angle = -orientation.roll_deg;
	if (level_display_flipped) {
		/* Correct the repeatable 1-degree offset on the upside-down side. */
		display_angle += 1.0f;
	}
	Display_DrawLevel(frame_buffer, display_angle);
}

static void generate_headingframe() {
    Display_SetFlipped(0);
    Display_DrawCompass(frame_buffer, orientation.heading_deg);
}

static void update_display() {
	if (Display_Update(frame_buffer) != HAL_OK) {
		Error_Handler();
	}
}

static uint32_t calibration_checksum(const uint8_t *profile)
{
    uint32_t checksum = CALIBRATION_FLASH_MAGIC;
    for (uint8_t i = 0; i < 22; i++)
        checksum = (checksum << 5) - checksum + profile[i];
    return checksum;
}

static uint8_t load_calibration_profile(uint8_t *profile)
{
    const uint8_t *stored = (const uint8_t *)CALIBRATION_FLASH_ADDRESS;
    uint32_t magic;
    uint32_t checksum;

    memcpy(&magic, stored, sizeof(magic));
    memcpy(profile, stored + 4, 22);
    memcpy(&checksum, stored + 28, sizeof(checksum));
    return magic == CALIBRATION_FLASH_MAGIC &&
           checksum == calibration_checksum(profile);
}

static HAL_StatusTypeDef save_calibration_profile(const uint8_t *profile)
{
    uint8_t record[32] = {0};
    uint32_t magic = CALIBRATION_FLASH_MAGIC;
    uint32_t checksum = calibration_checksum(profile);
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t error = 0;

    memcpy(record, &magic, sizeof(magic));
    memcpy(record + 4, profile, 22);
    memcpy(record + 28, &checksum, sizeof(checksum));

    if (HAL_FLASH_Unlock() != HAL_OK) return HAL_ERROR;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = (CALIBRATION_FLASH_ADDRESS - FLASH_BASE) / FLASH_PAGE_SIZE;
    erase.NbPages = 1U;
    if (HAL_FLASHEx_Erase(&erase, &error) != HAL_OK) {
        HAL_FLASH_Lock();
        return HAL_ERROR;
    }
    for (uint32_t offset = 0; offset < sizeof(record); offset += 8U) {
        uint64_t word;
        memcpy(&word, record + offset, sizeof(word));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                              CALIBRATION_FLASH_ADDRESS + offset, word) != HAL_OK) {
            HAL_FLASH_Lock();
            return HAL_ERROR;
        }
    }
    HAL_FLASH_Lock();
    return HAL_OK;
}

static HAL_StatusTypeDef calibrate_and_save(void)
{
    uint8_t status = 0;
    uint8_t profile[22];
    uint32_t report = HAL_GetTick();

    printf("Calibration started: hold sensor still, then move through six faces and a figure-eight.\r\n");
    while (status != 0xFFU) {
        if (BNO055_GetCalibrationStatus(&hi2c3, &status) != HAL_OK)
            return HAL_ERROR;
        if ((HAL_GetTick() - report) >= 1000U) {
            report = HAL_GetTick();
            printf("Calibration status: 0x%02X\r\n", status);
        }
        HAL_Delay(100);
    }
    if (BNO055_ReadCalibrationProfile(&hi2c3, profile) != HAL_OK)
        return HAL_ERROR;
    return save_calibration_profile(profile);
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
  MX_CORDIC_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  //MX_IWDG_Init();
  MX_I2C3_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
	
  /* Initialize the TFT after GPIO and SPI1, then show an initial level frame. */
  if (Display_Init() != HAL_OK)
  {
    Error_Handler();
  }
  Display_DrawLevel(frame_buffer, NAN); /* No sensor reading available yet. */
  update_display();
	
  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* BEGIN TELEMETRY: remove this line with the other telemetry blocks. */
  printf("VCOM online\r\n");
  /* END TELEMETRY */

  /* BEGIN I2C TEST: remove this block after the sensor bus is verified. */
  uint8_t test_chip_id = 0;
  HAL_StatusTypeDef test_status = BNO055_I2C_Test(&hi2c3, &test_chip_id);
  printf("I2C test: %s, chip ID=0x%02X, error=0x%08lX\r\n",
         test_status == HAL_OK ? "OK" : "FAIL", test_chip_id,
         (unsigned long)HAL_I2C_GetError(&hi2c3));
  /* END I2C TEST */

  if (BNO055_Init(&hi2c3) != HAL_OK)
  {
      printf("BNO055 init failed, I2C error=0x%08lX\r\n",
             (unsigned long)HAL_I2C_GetError(&hi2c3));
      Error_Handler();
  }
  printf("BNO055 init OK\r\n");
  uint8_t saved_calibration[22];
  if (load_calibration_profile(saved_calibration)) {
      if (BNO055_ApplyCalibrationProfile(&hi2c3, saved_calibration) != HAL_OK)
          Error_Handler();
      printf("Saved BNO055 calibration restored\r\n");
  }

 // MX_IWDG_Init(); // Moved in front of BNOO055_Init to prevent watchdog reset

	HAL_TIM_Base_Start_IT(&htim2);
	HAL_TIM_Base_Start_IT(&htim3);

  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {
		/* BEGIN TELEMETRY: periodic angle output over the USB VCOM port. */
		static uint32_t telemetry_last_tick = 0;
		/* END TELEMETRY */

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		update_button();
		if (User_Button_Down && !Calibration_Hold_Handled &&
		    (HAL_GetTick() - User_Button_Tick) >= CALIBRATION_HOLD_MS) {
			Calibration_Hold_Handled = 1;
			Calibration_Request = 1;
		}
		if (!User_Button_Down) Calibration_Hold_Handled = 0;
		if (Calibration_Request) {
			Calibration_Request = 0;
			HAL_StatusTypeDef calibration_result = calibrate_and_save();
			printf("Calibration %s\r\n",
			       calibration_result == HAL_OK ? "saved" : "failed");
		}

		/* Poll at the refresh interval as a fallback when INT is disconnected. */
		if (Data_Ready || DisplayRefresh_tick >= REFRESH_RATE) {
			Data_Ready=0;
			if (Display_State == LEVEL_MODE) {
				read_level();
				calculate_level();
				if (DisplayRefresh_tick >= REFRESH_RATE) {
					DisplayRefresh_tick = 0;
					generate_levelframe();
					update_display();
				}
			} else if (Display_State == COMPASS_MODE) {
				read_heading();
				calculate_compass();
				if (DisplayRefresh_tick >= REFRESH_RATE) {
					DisplayRefresh_tick = 0;
					generate_headingframe();
					update_display();
				}
			} else {
				Display_State = LEVEL_MODE;
			}
			if (BNO055_ClearInterrupt(&hi2c3) != HAL_OK)
			{
			    Error_Handler();
			}
		}
		/* BEGIN TELEMETRY: remove this block to disable angle output. */
		if ((HAL_GetTick() - telemetry_last_tick) >= TELEMETRY_PERIOD_MS) {
			telemetry_last_tick = HAL_GetTick();
			/* Poll directly so telemetry also works without the INT connection. */
			if (read_orientation() != HAL_OK) {
				printf("ANGLE read failed, I2C error=0x%08lX\r\n",
				       (unsigned long)HAL_I2C_GetError(&hi2c3));
				continue;
			}
			int32_t heading_cdeg = (int32_t)lroundf(orientation.heading_deg * 100.0f);
			int32_t roll_cdeg = (int32_t)lroundf(orientation.roll_deg * 100.0f);
			int32_t pitch_cdeg = (int32_t)lroundf(orientation.pitch_deg * 100.0f);
			uint32_t heading_abs = (uint32_t)(heading_cdeg < 0 ? -heading_cdeg : heading_cdeg);
			uint32_t roll_abs = (uint32_t)(roll_cdeg < 0 ? -roll_cdeg : roll_cdeg);
			uint32_t pitch_abs = (uint32_t)(pitch_cdeg < 0 ? -pitch_cdeg : pitch_cdeg);

			printf("ANGLES H=%s%lu.%02lu R=%s%lu.%02lu P=%s%lu.%02lu deg CAL=0x%02X SYS=%u GYR=%u ACC=%u MAG=%u\r\n",
			       heading_cdeg < 0 ? "-" : "", (unsigned long)(heading_abs / 100U), (unsigned long)(heading_abs % 100U),
			       roll_cdeg < 0 ? "-" : "", (unsigned long)(roll_abs / 100U), (unsigned long)(roll_abs % 100U),
			       pitch_cdeg < 0 ? "-" : "", (unsigned long)(pitch_abs / 100U), (unsigned long)(pitch_abs % 100U),
			       (unsigned int)orientation.calibration,
			       (unsigned int)((orientation.calibration >> 6) & 3U),
			       (unsigned int)((orientation.calibration >> 4) & 3U),
			       (unsigned int)((orientation.calibration >> 2) & 3U),
			       (unsigned int)(orientation.calibration & 3U));
			telemetry_last_tick = HAL_GetTick();
		}
		/* END TELEMETRY */
		//HAL_IWDG_Refresh(&hiwdg); //needs to be kicked every 250ms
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CORDIC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CORDIC_Init(void)
{

  /* USER CODE BEGIN CORDIC_Init 0 */

  /* USER CODE END CORDIC_Init 0 */

  /* USER CODE BEGIN CORDIC_Init 1 */

  /* USER CODE END CORDIC_Init 1 */
  hcordic.Instance = CORDIC;
  if (HAL_CORDIC_Init(&hcordic) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CORDIC_Init 2 */

  /* USER CODE END CORDIC_Init 2 */

}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.Timing = 0x40B285C2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  hiwdg.Init.Window = 249;
  hiwdg.Init.Reload = 249;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_1LINE;
  hspi1.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 169999;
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
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 16999;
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
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, OLED_RST_Pin|DC_Pin_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Display_CS_GPIO_Port, Display_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : OLED_RST_Pin DC_Pin_Pin */
  GPIO_InitStruct.Pin = OLED_RST_Pin|DC_Pin_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : Display_CS_Pin */
  GPIO_InitStruct.Pin = Display_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Display_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : User_Button_Pin */
  GPIO_InitStruct.Pin = User_Button_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(User_Button_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : Data_Ready_Pin */
  GPIO_InitStruct.Pin = Data_Ready_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(Data_Ready_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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

/**
  * @}
  */

/**
  * @}
  */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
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
