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
#include "tim.h"
#include "gpio.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "MotorDriver.hpp"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
struct PercentRamp
{
    uint8_t  from         = 0;
    uint8_t  value        = 0;
    uint8_t  target       = 100;
    uint32_t start_ms     = 0;
    uint32_t duration_ms  = 5000;
    uint8_t  active       = 0;
};

PercentRamp ramp;

enum rideStatus {stop=0, rideForward = 1, rideBackward=2, rideForwardRamp, rideBackwardRamp};

typedef struct
{
    rideStatus stableState;
    rideStatus lastRawState;
    uint32_t   lastChangeTick;
} DebounceThrottle_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
DebounceThrottle_t throttleDebounce;
static const uint32_t debounceThrottle_time = 100; // ms

rideStatus statusRider = stop;
rideStatus statusRider_last = stop;
rideStatus statusMotor = stop;
rideStatus last_statusMotor = stop;
bool motorAlreadyStopped = true;

uint16_t percent = 0;
IMotor* motors = nullptr;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

void RampStart(PercentRamp& r, uint8_t from, uint8_t to, uint32_t duration_ms);
uint8_t RampUpdate(PercentRamp& r);

rideStatus DebounceThrottle_Update();
rideStatus GetRiderThrottleInfo();
rideStatus SetMotorBaseOnUserThrottle(rideStatus& throttle, PercentRamp& r);

void RideForward();
void RideBackward();
void EnginesStop();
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
  //MX_TIM1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  MotorPwm motorSoftStart(&htim3,TIM_CHANNEL_1, 2, 38,100,60,2000u);
  motors = &motorSoftStart;
  EnginesStop();


  throttleDebounce.stableState   = stop;
  throttleDebounce.lastRawState  = stop;
  throttleDebounce.lastChangeTick = HAL_GetTick();

  uint16_t percentForwardMax 	= 90;
  uint16_t percentBackwardMax 	= 90;
  bool ReachedFullPower 		= false;

  uint32_t TimeNOW = HAL_GetTick();
  uint32_t break_FromTime = TimeNOW;
  uint32_t break_Time = 500; // 500 ms
  uint32_t break_Time_Short = 500; // 500 ms
  uint32_t break_TimeLong =800;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  TimeNOW = HAL_GetTick();
	  statusRider = GetRiderThrottleInfo();

	  if(statusRider_last != statusRider)
	  {
		  statusRider_last = statusRider;

	  }

	  switch(statusMotor)
	  {
		  case rideForwardRamp:
		  {
			  motorAlreadyStopped = false;
			  ReachedFullPower = false;
			  RampStart(ramp, 5, percentForwardMax, 6000);
			  RideForward();
			  statusMotor = rideForward;
			  last_statusMotor = rideForwardRamp;
			  break_Time = break_Time_Short;

			  break;
		  }

		  case rideForward:
		  {
			  if(ReachedFullPower == false)
			  {
				  percent = RampUpdate(ramp);
				  motors->MotorSpeed(percent);
			  }

			  if(percent >= percentForwardMax)
			  {
				  break_Time = break_TimeLong;
				  ReachedFullPower = true;
			  }


			  if(statusRider != rideForward)
			  {
				  statusMotor = stop;
				  break_FromTime = TimeNOW;
			  }

			  last_statusMotor = rideForward;
			  break;
		  }

		  case rideBackwardRamp:
		  {
			  motorAlreadyStopped = false;
			  ReachedFullPower = false;
			  RampStart(ramp, 5, percentBackwardMax, 6000);
			  RideBackward();
			  statusMotor = rideBackward;
			  last_statusMotor = rideBackwardRamp;
			  break_Time = break_Time_Short;
			  break;
		  }

		  case rideBackward:
		  {
			  if(ReachedFullPower == false)
				  percent = RampUpdate(ramp);

			  if(percent >= percentBackwardMax)
			  {
				  break_Time = break_TimeLong;
				  ReachedFullPower = true;
			  }

			  motors->MotorSpeed(percent);

			  if(statusRider != rideBackward)
			  {
				  statusMotor = stop;
				  break_FromTime = TimeNOW;
			  }


			  last_statusMotor = rideBackward;
			  break;
		  }

		  case stop:
		  {

			if (!motorAlreadyStopped)
			{
				if ((TimeNOW - break_FromTime) >= break_Time)
				{
					break_FromTime = TimeNOW;
					break_Time = break_Time_Short;


					if ((last_statusMotor == rideBackward || last_statusMotor == rideForward))
					{
	//					  if(percent>=90){
	//						  motors->MotorSpeed(80);
	//						  percent = 80;
	//					  }
	//
	//					  else if(percent>=80){
	//						  motors->MotorSpeed(70);
	//						  percent = 70;
	//					  }
	//
	//					  else if(percent>=70){
	//						  motors->MotorSpeed(60);
	//						  percent = 60;
	//					  }
	//					  else

						if (percent >= 60) {
							percent = 50;
							motors->MotorSpeed(percent);
						    ramp.value    = percent;
						    ramp.from    = percent;
						    ramp.start_ms    = HAL_GetTick();
						    ramp.duration_ms      = 2000;
						    ramp.active      = 1;
						} else if (percent >= 50) {
							percent = 40;
							motors->MotorSpeed(percent);
						    ramp.value    = percent;
						    ramp.from    = percent;
						    ramp.start_ms    = HAL_GetTick();
						    ramp.duration_ms      = 3000;
						    ramp.active      = 1;
						} else {
							EnginesStop();
							motorAlreadyStopped = true;
						}
						ReachedFullPower = false;
					}
				}
			}
			statusMotor = SetMotorBaseOnUserThrottle(statusRider, ramp);

			break;
		}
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void RampStart(PercentRamp& r, uint8_t from, uint8_t to, uint32_t duration_ms)
{
    r.from        = from;
    r.value       = from;
    r.target      = to;
    r.start_ms    = HAL_GetTick();
    r.duration_ms = duration_ms;
    r.active      = 1;
}

uint8_t RampUpdate(PercentRamp& r)
{
    if (!r.active) return r.value;

    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - r.start_ms;

    if (elapsed >= r.duration_ms)
    {
        r.value  = r.target;
        r.active = 0;
        return r.value;
    }

    // interpolacja: from -> target
    uint32_t range = (uint32_t)(r.target - r.from);
    uint32_t val = (uint32_t)r.from + (elapsed * range) / r.duration_ms;
    r.value = (uint8_t)val;

    return r.value;
}

rideStatus DebounceThrottle_Update()
{
    rideStatus raw = GetRiderThrottleInfo();
    uint32_t now = HAL_GetTick();

    if (raw != throttleDebounce.lastRawState)
    {
        throttleDebounce.lastRawState = raw;
        throttleDebounce.lastChangeTick = now;
    }
    else
    {
        if ((now - throttleDebounce.lastChangeTick) >= debounceThrottle_time)
        {
            throttleDebounce.stableState = raw;
        }
    }

    return throttleDebounce.stableState;
}


rideStatus GetRiderThrottleInfo()
{
	rideStatus retVal = stop;

	if(GPIO_PIN_SET != HAL_GPIO_ReadPin(Input_PA7_rideForward_GPIO_Port, Input_PA7_rideForward_Pin))
	{
		retVal=rideForward;
	}
	else if(GPIO_PIN_SET != HAL_GPIO_ReadPin(Input_PA6_RideBackward_GPIO_Port, Input_PA6_RideBackward_Pin))
	{
		retVal = rideBackward;
	}

	return retVal;
}

rideStatus SetMotorBaseOnUserThrottle(rideStatus& throttle, PercentRamp& r)
{
	  if(throttle == rideForward && motorAlreadyStopped == true)
		  return rideForwardRamp;
	  if(throttle == rideForward && motorAlreadyStopped == false)
	  {
		  //r.active = true;
		  //r.start_ms = HAL_GetTick();
		  //r.from = percent;
		  return rideForward;
	  }
	  else if (throttle == rideBackward && motorAlreadyStopped == true)
		  return rideBackwardRamp;
	  if(throttle == rideBackward && motorAlreadyStopped == false)
	  {
		  //r.active = true;
		  //r.start_ms = HAL_GetTick();
		  //r.from = percent;
		  return rideBackward;
	  }
	  else
		  return stop;
}

void RideForward() {
	if (GPIO_PIN_SET == HAL_GPIO_ReadPin(Output_PA1_RideBackward_GPIO_Port, Output_PA1_RideBackward_Pin)) {
		HAL_GPIO_WritePin(Output_PA1_RideBackward_GPIO_Port,Output_PA1_RideBackward_Pin, GPIO_PIN_RESET);
		HAL_Delay(500);
	}

	HAL_GPIO_WritePin(Output_PA0_RideForward_GPIO_Port,
	Output_PA0_RideForward_Pin, GPIO_PIN_SET);
}

void RideBackward() {
	if (GPIO_PIN_SET == HAL_GPIO_ReadPin(Output_PA0_RideForward_GPIO_Port, Output_PA0_RideForward_Pin)) {
		HAL_GPIO_WritePin(Output_PA0_RideForward_GPIO_Port, Output_PA0_RideForward_Pin, GPIO_PIN_RESET);
		HAL_Delay(500);
	}

	HAL_GPIO_WritePin(Output_PA1_RideBackward_GPIO_Port,
	Output_PA1_RideBackward_Pin, GPIO_PIN_SET);
}

void EnginesStop() {
	percent = 0;
	motors->MotorSpeed(percent);
	HAL_Delay(200);

	HAL_GPIO_WritePin(Output_PA0_RideForward_GPIO_Port,
	Output_PA0_RideForward_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Output_PA1_RideBackward_GPIO_Port,
	Output_PA1_RideBackward_Pin, GPIO_PIN_RESET);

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
