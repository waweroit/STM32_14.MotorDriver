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

class IMotor{
public:
	virtual ~IMotor() = default;
	virtual void MotorRotationTurn(uint8_t rotation) =0; // rotation 0 - right
	virtual void MotorSpeed(uint8_t percent) =0;
};

class MotorPwm: public IMotor{
public:
	MotorPwm(TIM_HandleTypeDef* timer, uint32_t channel, uint16_t input_min, uint16_t duty_min, uint16_t duty_max, uint16_t blast_duty, uint16_t blast_time);
	void MotorRotationTurn(uint8_t rotation) override;
	void MotorSpeed(uint8_t percent) override;

private:
    TIM_HandleTypeDef* timer_;
    uint32_t channel_;
    uint16_t input_min_ = 2; // przy jakiej predkosci procentowej powinien sie silnik zalaczyc np 2%
    uint16_t duty_min_ = 10; // czyli jak mocno procentowo ma sie krecic przy input_min, np 10. wynika to z tego ze moze nie miec wystarczajaco mocy na utrzymanie np 2% obrotow wiec 2% bedzie odpowiednikiem 10%
    uint16_t duty_max_ = 100; // default 100
    uint16_t blast_duty_ = 70; // czyli jak duzo energii jest potrzebne aby rozpoczac krecenie np 70 % aby ruszyc walem
    uint16_t blast_time_ = 300u;// czas blast_duty przez ile utrzymac kopniaka

	uint8_t  blast_active      = 0;
    uint32_t blast_end_ms      = 0;
    uint8_t  prev_speed_percent = 0;
};


#endif /* INC_MOTORDRIVER_HPP_ */
