/*
 * Servo.cpp
 *
 *  Created on: Nov 12, 2026
 *      Author: poker
 */
#include "Servo.h"

namespace {
constexpr uint32_t MIN_US = 500;   // measured 0 deg
constexpr uint32_t MAX_US = 2500;  // measured 180 deg
}

Servo::Servo(TIM_HandleTypeDef* htim, uint32_t channel, uint16_t minAngle, uint16_t maxAngle) : htim_ (htim), channel_(channel), minAngle_(minAngle), maxAngle_(maxAngle) {}


void Servo::start(){
	HAL_TIM_PWM_Start(htim_, channel_);
}


void Servo::write(uint16_t angle){
	if (angle < minAngle_){
		angle = minAngle_;
	}
	else if (angle > maxAngle_){
		angle = maxAngle_;
	}
	currentAngle_ = angle;

	pulseUs_ = MIN_US + ((uint32_t)angle * (MAX_US - MIN_US)) / 180; // calibrated and calculated the pulse width between 0 and 180
	__HAL_TIM_SET_COMPARE(htim_, channel_, pulseUs_);
}

uint16_t Servo::getAngle() const{
	return currentAngle_;
}
