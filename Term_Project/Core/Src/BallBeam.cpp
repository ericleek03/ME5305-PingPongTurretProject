/*
 * BallBeam.cpp
 *
 *  Created on: Nov 25, 2026
 *      Author: poker
 */


#include "BallBeam.h"


namespace{
constexpr uint32_t debounce_ms = 20;
}

BallBeam::BallBeam(GPIO_TypeDef *port, uint16_t pin, bool active_low) : port_(port), pin_(pin_), active_low_(active_low){}

void BallBeam::init(){
	clear();
	count_ = 0;
	t_break_ = 0;
}


void BallBeam::onIrq(){
	uint32_t now = HAL_GetTick();
	if ((now - last_trigger_ms_) < debounce_ms_) {
		return; // ignores optical edge/bounce
	}
	if (!blocked()) return;
	t_break_ = none;
	count_++;
	flag_ = true;

}

void BallBeam::blocked(){
	bool high = (HAL_GPIO_ReadPin(port_, pin_) == GPIO_PIN_SET);
	return active_low_ ? !high : high;
}


bool BallBeam::takeBreak(){
	if (!flag) return false;
	flag_ = false;
	return true;
}
bool BallBeam::clear(){
	flag_ = false;
}


