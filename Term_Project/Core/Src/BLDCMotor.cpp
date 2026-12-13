/*
 * BLDCMotor.cpp
 *
 *  Created on: Nov 12, 2026
 *      Author: poker
 */

#include "BLDCMotor.h"

BLDCMotor::BLDCMotor(TIM_HandleTypeDef* htim, uint32_t channel, uint16_t minPulse, uint16_t maxPulse)
	: _htim(htim), _channel(channel), _minPulse(minPulse), _maxPulse(maxPulse) {}

void BLDCMotor::start(){
	stop(); // cease movement of motors
	HAL_TIM_PWM_Start(_htim, _channel);

}


void BLDCMotor::arm(){
	setPulseWidth(_minPulse); // required to arm the motors. Here a do-re-mi sound
	HAL_Delay(2000); // 2 second delay to arm the ESC (blocking, Launch arms without this)
}


void BLDCMotor::setPulseWidth(uint16_t pulseUs){
	if (pulseUs < _minPulse) {pulseUs = _minPulse;} // clipping speed
	else if (pulseUs > _maxPulse) {pulseUs = _maxPulse;}

	__HAL_TIM_SET_COMPARE(_htim, _channel, pulseUs); // TIM3 ticks are 1 us
}


void BLDCMotor::setThrottle(uint8_t percent){

	if (percent > 100) {percent = 100;} // clipping percentage

	uint16_t pulse = _minPulse + ((uint32_t)percent * (_maxPulse -_minPulse))/100;
	setPulseWidth(pulse);
}

void BLDCMotor::stop(){
	setPulseWidth(_minPulse);
}
