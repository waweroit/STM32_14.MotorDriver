/*
 * MotorDriver.hpp
 *
 *  Created on: Dec 12, 2025
 *      Author: waweroIT
 */

#ifndef INC_MOTORDRIVER_HPP_
#define INC_MOTORDRIVER_HPP_

extern "C" {
#include "tim.h"
}

class IMotor
{
public:
    virtual ~IMotor() = default;
    virtual void MotorSpeed(uint8_t percent) = 0;
};

class MotorPwm : public IMotor
{
public:
    MotorPwm(TIM_HandleTypeDef* timer,
             uint32_t channel,
             uint16_t input_min,
             uint16_t duty_min,
             uint16_t duty_max,
             uint16_t blast_duty,
             uint16_t blast_time);

    void MotorSpeed(uint8_t percent) override;

private:
    static uint16_t ClampPercent(uint16_t value);

    TIM_HandleTypeDef* timer_ = nullptr;
    uint32_t channel_ = 0u;
    uint16_t input_min_ = 2u;   // przy jakiej predkosci procentowej powinien sie silnik zalaczyc np 2%
    uint16_t duty_min_ = 10u;   // czyli jak mocno procentowo ma sie krecic przy input_min
    uint16_t duty_max_ = 100u;  // default 100
    uint16_t blast_duty_ = 70u; // czyli jak duzo energii jest potrzebne aby rozpoczac krecenie
    uint16_t blast_time_ = 300u;// czas blast_duty przez ile utrzymac kopniaka

    uint8_t  blast_active = 0u;
    uint32_t blast_end_ms = 0u;
    uint8_t  prev_speed_percent = 0u;
};

#endif /* INC_MOTORDRIVER_HPP_ */
