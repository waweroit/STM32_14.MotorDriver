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
enum class RideState : uint8_t
{
    Stop = 0u,
    RideForward,
    RideBackward,
    RideForwardRamp,
    RideBackwardRamp
};

struct PercentRamp
{
    uint8_t  from = 0u;
    uint8_t  value = 0u;
    uint8_t  target = 100u;
    uint32_t start_ms = 0u;
    uint32_t duration_ms = 5000u;
    bool     active = false;
};

struct DebounceThrottle
{
    RideState stable_state = RideState::Stop;
    RideState last_raw_state = RideState::Stop;
    uint32_t  last_change_tick = 0u;
};

struct MotorControlState
{
    RideState rider = RideState::Stop;
    RideState previous_rider = RideState::Stop;
    RideState motor = RideState::Stop;
    RideState previous_motor = RideState::Stop;
    bool motor_already_stopped = true;
    bool reached_full_power = false;
    uint8_t percent = 0u;
    uint32_t brake_from_time_ms = 0u;
    uint32_t brake_interval_ms = 0u;
};
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
namespace
{
constexpr uint8_t kPercentMin = 0u;
constexpr uint8_t kPercentMax = 100u;
constexpr uint8_t kRampStartPercent = 5u;
constexpr uint8_t kForwardMaxPercent = 90u;
constexpr uint8_t kBackwardMaxPercent = 90u;
constexpr uint8_t kBrakeHighThresholdPercent = 60u;
constexpr uint8_t kBrakeMidThresholdPercent = 50u;
constexpr uint8_t kBrakeHighTargetPercent = 50u;
constexpr uint8_t kBrakeMidTargetPercent = 40u;

constexpr uint32_t kThrottleDebounceTimeMs = 100u;
constexpr uint32_t kSoftStartRampTimeMs = 6000u;
constexpr uint32_t kBrakeIntervalShortMs = 500u;
constexpr uint32_t kBrakeIntervalLongMs = 800u;

PercentRamp ramp;
DebounceThrottle throttle_debounce;
MotorControlState motor_state;
IMotor* motor = nullptr;
}
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

void RampStart(PercentRamp& ramp, uint8_t from, uint8_t to, uint32_t duration_ms);
uint8_t RampUpdate(PercentRamp& ramp);
void CancelActiveRamp();

void InitThrottleDebounce();
RideState DebounceThrottle_Update();
RideState GetRiderThrottleInfo();
RideState GetRequestedMotorState(RideState throttle);

void StartForwardRamp(uint32_t now_ms);
void StartBackwardRamp(uint32_t now_ms);
void HandleForwardState(uint32_t now_ms);
void HandleBackwardState(uint32_t now_ms);
void HandleStopState(uint32_t now_ms);

void ApplyMotorSpeed(uint8_t percent);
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
  MotorPwm motor_soft_start(&htim3, TIM_CHANNEL_1, 2u, 38u, 100u, 60u, 2000u);
  motor = &motor_soft_start;
  EnginesStop();

  InitThrottleDebounce();

  const uint32_t now_ms = HAL_GetTick();
  motor_state.brake_from_time_ms = now_ms;
  motor_state.brake_interval_ms = kBrakeIntervalShortMs;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      const uint32_t now_ms = HAL_GetTick();
      motor_state.rider = DebounceThrottle_Update();

      if (motor_state.previous_rider != motor_state.rider)
      {
          motor_state.previous_rider = motor_state.rider;
      }

      switch (motor_state.motor)
      {
          case RideState::RideForwardRamp:
              StartForwardRamp(now_ms);
              break;

          case RideState::RideForward:
              HandleForwardState(now_ms);
              break;

          case RideState::RideBackwardRamp:
              StartBackwardRamp(now_ms);
              break;

          case RideState::RideBackward:
              HandleBackwardState(now_ms);
              break;

          case RideState::Stop:
          default:
              HandleStopState(now_ms);
              break;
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

void RampStart(PercentRamp& ramp, uint8_t from, uint8_t to, uint32_t duration_ms)
{
    ramp.from = from;
    ramp.value = from;
    ramp.target = to;
    ramp.start_ms = HAL_GetTick();
    ramp.duration_ms = duration_ms;
    ramp.active = (duration_ms > 0u) && (from != to);

    if (!ramp.active)
    {
        ramp.value = to;
    }
}

uint8_t RampUpdate(PercentRamp& ramp)
{
    if (!ramp.active)
    {
        return ramp.value;
    }

    const uint32_t now_ms = HAL_GetTick();
    const uint32_t elapsed_ms = now_ms - ramp.start_ms;

    if (elapsed_ms >= ramp.duration_ms)
    {
        ramp.value = ramp.target;
        ramp.active = false;
        return ramp.value;
    }

    const int32_t from = static_cast<int32_t>(ramp.from);
    const int32_t target = static_cast<int32_t>(ramp.target);
    const int32_t range = target - from;
    const int32_t value = from + static_cast<int32_t>((static_cast<int64_t>(elapsed_ms) * range) / ramp.duration_ms);

    if (value <= static_cast<int32_t>(kPercentMin))
    {
        ramp.value = kPercentMin;
    }
    else if (value >= static_cast<int32_t>(kPercentMax))
    {
        ramp.value = kPercentMax;
    }
    else
    {
        ramp.value = static_cast<uint8_t>(value);
    }

    return ramp.value;
}

void CancelActiveRamp()
{
    ramp.active = false;
    ramp.from = motor_state.percent;
    ramp.value = motor_state.percent;
    ramp.target = motor_state.percent;
    ramp.duration_ms = 0u;
    ramp.start_ms = HAL_GetTick();
    motor_state.reached_full_power = false;
}

void InitThrottleDebounce()
{
    throttle_debounce.stable_state = RideState::Stop;
    throttle_debounce.last_raw_state = RideState::Stop;
    throttle_debounce.last_change_tick = HAL_GetTick();
}

RideState DebounceThrottle_Update()
{
    const RideState raw_state = GetRiderThrottleInfo();
    const uint32_t now_ms = HAL_GetTick();

    if (raw_state != throttle_debounce.last_raw_state)
    {
        throttle_debounce.last_raw_state = raw_state;
        throttle_debounce.last_change_tick = now_ms;
    }
    else if ((now_ms - throttle_debounce.last_change_tick) >= kThrottleDebounceTimeMs)
    {
        throttle_debounce.stable_state = raw_state;
    }

    return throttle_debounce.stable_state;
}

RideState GetRiderThrottleInfo()
{
    if (GPIO_PIN_SET != HAL_GPIO_ReadPin(Input_PA7_rideForward_GPIO_Port, Input_PA7_rideForward_Pin))
    {
        return RideState::RideForward;
    }

    if (GPIO_PIN_SET != HAL_GPIO_ReadPin(Input_PA6_RideBackward_GPIO_Port, Input_PA6_RideBackward_Pin))
    {
        return RideState::RideBackward;
    }

    return RideState::Stop;
}

RideState GetRequestedMotorState(RideState throttle)
{
    if (throttle == RideState::RideForward)
    {
        return motor_state.motor_already_stopped ? RideState::RideForwardRamp : RideState::RideForward;
    }

    if (throttle == RideState::RideBackward)
    {
        return motor_state.motor_already_stopped ? RideState::RideBackwardRamp : RideState::RideBackward;
    }

    return RideState::Stop;
}

void StartForwardRamp(uint32_t now_ms)
{
    if (motor_state.rider != RideState::RideForward)
    {
        CancelActiveRamp();
        motor_state.motor = RideState::Stop;
        motor_state.brake_from_time_ms = now_ms;
        return;
    }

    motor_state.motor_already_stopped = false;
    motor_state.reached_full_power = false;
    RampStart(ramp, kRampStartPercent, kForwardMaxPercent, kSoftStartRampTimeMs);
    RideForward();
    motor_state.motor = RideState::RideForward;
    motor_state.previous_motor = RideState::RideForwardRamp;
    motor_state.brake_interval_ms = kBrakeIntervalShortMs;
}

void StartBackwardRamp(uint32_t now_ms)
{
    if (motor_state.rider != RideState::RideBackward)
    {
        CancelActiveRamp();
        motor_state.motor = RideState::Stop;
        motor_state.brake_from_time_ms = now_ms;
        return;
    }

    motor_state.motor_already_stopped = false;
    motor_state.reached_full_power = false;
    RampStart(ramp, kRampStartPercent, kBackwardMaxPercent, kSoftStartRampTimeMs);
    RideBackward();
    motor_state.motor = RideState::RideBackward;
    motor_state.previous_motor = RideState::RideBackwardRamp;
    motor_state.brake_interval_ms = kBrakeIntervalShortMs;
}

void HandleForwardState(uint32_t now_ms)
{
    if (motor_state.rider != RideState::RideForward)
    {
        CancelActiveRamp();
        motor_state.motor = RideState::Stop;
        motor_state.brake_from_time_ms = now_ms;
        motor_state.previous_motor = RideState::RideForward;
        return;
    }

    if (!motor_state.reached_full_power)
    {
        motor_state.percent = RampUpdate(ramp);
        ApplyMotorSpeed(motor_state.percent);
    }

    if (motor_state.percent >= kForwardMaxPercent)
    {
        motor_state.brake_interval_ms = kBrakeIntervalLongMs;
        motor_state.reached_full_power = true;
    }

    motor_state.previous_motor = RideState::RideForward;
}

void HandleBackwardState(uint32_t now_ms)
{
    if (motor_state.rider != RideState::RideBackward)
    {
        CancelActiveRamp();
        motor_state.motor = RideState::Stop;
        motor_state.brake_from_time_ms = now_ms;
        motor_state.previous_motor = RideState::RideBackward;
        return;
    }

    if (!motor_state.reached_full_power)
    {
        motor_state.percent = RampUpdate(ramp);
    }

    if (motor_state.percent >= kBackwardMaxPercent)
    {
        motor_state.brake_interval_ms = kBrakeIntervalLongMs;
        motor_state.reached_full_power = true;
    }

    ApplyMotorSpeed(motor_state.percent);
    motor_state.previous_motor = RideState::RideBackward;
}

void HandleStopState(uint32_t now_ms)
{
    if (!motor_state.motor_already_stopped &&
        ((now_ms - motor_state.brake_from_time_ms) >= motor_state.brake_interval_ms))
    {
        motor_state.brake_from_time_ms = now_ms;
        motor_state.brake_interval_ms = kBrakeIntervalShortMs;

        if ((motor_state.previous_motor == RideState::RideBackward) ||
            (motor_state.previous_motor == RideState::RideForward))
        {
//          if(percent>=90){
//            motors->MotorSpeed(80);
//            percent = 80;
//          }
//
//          else if(percent>=80){
//            motors->MotorSpeed(70);
//            percent = 70;
//          }
//
//          else if(percent>=70){
//            motors->MotorSpeed(60);
//            percent = 60;
//          }
//          else

            if (motor_state.percent >= kBrakeHighThresholdPercent)
            {
                motor_state.percent = kBrakeHighTargetPercent;
                ApplyMotorSpeed(motor_state.percent);
                RampStart(ramp, motor_state.percent, motor_state.percent, 0u);
            }
            else if (motor_state.percent >= kBrakeMidThresholdPercent)
            {
                motor_state.percent = kBrakeMidTargetPercent;
                ApplyMotorSpeed(motor_state.percent);
                RampStart(ramp, motor_state.percent, motor_state.percent, 0u);
            }
            else
            {
                EnginesStop();
                motor_state.motor_already_stopped = true;
            }

            motor_state.reached_full_power = false;
        }
    }

    motor_state.motor = GetRequestedMotorState(motor_state.rider);
}

void ApplyMotorSpeed(uint8_t percent)
{
    if (motor != nullptr)
    {
        motor->MotorSpeed(percent);
    }
}

void RideForward()
{
    if (GPIO_PIN_SET == HAL_GPIO_ReadPin(Output_PA1_RideBackward_GPIO_Port, Output_PA1_RideBackward_Pin))
    {
        HAL_GPIO_WritePin(Output_PA1_RideBackward_GPIO_Port, Output_PA1_RideBackward_Pin, GPIO_PIN_RESET);
    }

    HAL_GPIO_WritePin(Output_PA0_RideForward_GPIO_Port, Output_PA0_RideForward_Pin, GPIO_PIN_SET);
}

void RideBackward()
{
    if (GPIO_PIN_SET == HAL_GPIO_ReadPin(Output_PA0_RideForward_GPIO_Port, Output_PA0_RideForward_Pin))
    {
        HAL_GPIO_WritePin(Output_PA0_RideForward_GPIO_Port, Output_PA0_RideForward_Pin, GPIO_PIN_RESET);
    }

    HAL_GPIO_WritePin(Output_PA1_RideBackward_GPIO_Port, Output_PA1_RideBackward_Pin, GPIO_PIN_SET);
}

void EnginesStop()
{
    motor_state.percent = 0u;
    ApplyMotorSpeed(motor_state.percent);

    HAL_GPIO_WritePin(Output_PA0_RideForward_GPIO_Port, Output_PA0_RideForward_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Output_PA1_RideBackward_GPIO_Port, Output_PA1_RideBackward_Pin, GPIO_PIN_RESET);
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
  * @brief  Reports the name of the source file name and the source line number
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
