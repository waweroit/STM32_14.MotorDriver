/*
 * MotorDriver.cpp
 *
 *  Created on: Dec 12, 2025
 *      Author: waweroIT
 */

#include "MotorDriver.hpp"

namespace
{
constexpr uint16_t kPercentMax = 100u;
}

uint16_t MotorPwm::ClampPercent(uint16_t value)
{
    return (value > kPercentMax) ? kPercentMax : value;
}

MotorPwm::MotorPwm(TIM_HandleTypeDef* timer, uint32_t channel,
                   uint16_t input_min, uint16_t duty_min,
                   uint16_t duty_max, uint16_t blast_duty,
                   uint16_t blast_time)
    : timer_(timer),
      channel_(channel),
      input_min_(ClampPercent(input_min)),
      duty_min_(ClampPercent(duty_min)),
      duty_max_(ClampPercent(duty_max)),
      blast_duty_(ClampPercent(blast_duty)),
      blast_time_(blast_time)
{
    if (duty_min_ > duty_max_)
    {
        const uint16_t tmp = duty_min_;
        duty_min_ = duty_max_;
        duty_max_ = tmp;
    }

    if (input_min_ >= kPercentMax)
    {
        input_min_ = kPercentMax - 1u;
    }

    if (timer_ != nullptr)
    {
        HAL_TIM_PWM_Start(timer_, channel_);
    }
}


//void MotorPwm::MotorSpeed(uint8_t percent)
//{
////	static uint8_t  blast_active      = 0;
////	static uint32_t blast_end_ms      = 0;
////	static uint8_t  prev_speed_percent = 0;
//
//	    uint32_t now_ms          = HAL_GetTick();
//	    uint32_t period_plus_one = __HAL_TIM_GET_AUTORELOAD(timer_) + 1u;
//	    uint32_t duty            = 0;
//
//	    // Wykrywanie podejrzanego skoku (wrap 0 <-> 100)
//	    uint8_t delta = (percent > prev_speed_percent)
//	                    ? (percent - prev_speed_percent)
//	                    : (prev_speed_percent - percent);
//
//	    // 1. Martwa strefa
//	    if (percent < input_min_)
//	    {
//	        duty         = 0;
//	        blast_active = 0;
//	    }
//	    else
//	    {
//	        // warunek startu blasta:
//	        // - wcześniej poniżej progu
//	        // - teraz powyżej progu
//	        // - zmiana była W GÓRĘ
//	        // - i nie był to duży skok (wrap)
//	        if (!blast_active &&
//	            prev_speed_percent < input_min_ &&
//				percent     >= input_min_ &&
//				percent     >  prev_speed_percent &&
//	            delta             <  50)   // filtr na "wrap"
//	        {
//	            blast_active = 1;
//	            blast_end_ms = now_ms + blast_time_;
//	            duty         = blast_duty_;
//	        }
//	        else if (blast_active && (int32_t)(now_ms - blast_end_ms) < 0)
//	        {
//	            duty = blast_duty_;
//	        }
//	        else
//	        {
//	            blast_active = 0;
//
//	            float norm = (float)(percent - input_min_) /
//	                         (100.0f - input_min_);
//	            if (norm < 0.0f) norm = 0.0f;
//	            if (norm > 1.0f) norm = 1.0f;
//
//	            float shaped = norm * norm;
//
//	            float duty_f = (float)duty_min_ +shaped * (float)(duty_max_ - duty_min_);
//
//	            duty = (uint32_t)(duty_f + 0.5f);
//	        }
//	    }
//
//	    uint32_t ccr = duty * period_plus_one / 100u;
//	    __HAL_TIM_SET_COMPARE(timer_, channel_, ccr);
//
//	    // zapamiętaj aktualną wartość na następną iterację
//	    prev_speed_percent = percent;
//}



void MotorPwm::MotorSpeed(uint8_t percent)
{
    if (timer_ == nullptr)
    {
        return;
    }

    if (percent > kPercentMax)
    {
        percent = kPercentMax;
    }

    const uint32_t now_ms = HAL_GetTick();
    const uint32_t period_plus_one = __HAL_TIM_GET_AUTORELOAD(timer_) + 1u;

    // 1) Martwa strefa: STOP i reset
    if (percent < input_min_)
    {
        blast_active = 0u;
        prev_speed_percent = percent;
        __HAL_TIM_SET_COMPARE(timer_, channel_, 0u);
        return;
    }

    // 2) Kierunek zmiany (żeby anulować blast przy schodzeniu)
    const bool increasing = (percent > prev_speed_percent);

    // 3) Start blasta TYLKO na krawędzi startu (<input_min_ -> >=input_min_)
    const bool start_edge = (prev_speed_percent < input_min_) && (percent >= input_min_);

    if (start_edge)
    {
        blast_active = 1u;
        blast_end_ms = now_ms + blast_time_;
    }

    // 4) Jeśli użytkownik schodzi w dół – nie trzymaj kopa
    if (blast_active && !increasing)
    {
        blast_active = 0u;
    }

    // 5) Jeśli czas blasta minął – wyłącz
    if (blast_active && (int32_t)(now_ms - blast_end_ms) >= 0)
    {
        blast_active = 0u;
    }

    // 6) Mapowanie percent -> duty (tu liniowo dla lepszego dołu)
    float norm = (float)(percent - input_min_) / (100.0f - (float)input_min_);
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;

    float shaped = norm;          // lepsza kontrola 0..niski zakres
    // float shaped = norm * norm; // jeśli chcesz spłaszczyć dół

    float duty_f = (float)duty_min_ + shaped * (float)(duty_max_ - duty_min_);
    if (duty_f < 0.0f) duty_f = 0.0f;
    if (duty_f > 100.0f) duty_f = 100.0f;

    // 7) Blast jako MINIMUM przez blast_time_ (nie blokuje sterowania na stałe)
    if (blast_active)
    {
        if (duty_f < (float)blast_duty_)
            duty_f = (float)blast_duty_;
    }

    // 8) Ustaw CCR z rozdzielczością (bez schodków 1%)
    uint32_t ccr = (uint32_t)(duty_f * (float)period_plus_one / 100.0f + 0.5f);
    if (ccr > period_plus_one) ccr = period_plus_one;

    __HAL_TIM_SET_COMPARE(timer_, channel_, ccr);
    prev_speed_percent = percent;
}

