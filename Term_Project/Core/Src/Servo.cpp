/*
 * Servo.cpp
 *
 *  Created on: Nov 12, 2026
 *      Author: poker
 */
#include "Servo.h"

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

	pulseUs_ = 1000 + ((uint32_t)angle * 1000) / 180; // TIM1 ticks are 1 us
	__HAL_TIM_SET_COMPARE(htim_, channel_, pulseUs_);
}

uint16_t Servo::getAngle() const{
	return currentAngle_;
}
