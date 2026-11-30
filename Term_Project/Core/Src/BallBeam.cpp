/*
 * BallBeam.cpp
 *
 *  Created on: Nov 25, 2026
 *      Author: poker
 */

#include "BallBeam.h"

namespace{
constexpr uint32_t debounce_ms = 20; // one ball can't count twice inside this window
}

BallBeam::BallBeam(GPIO_TypeDef *port, uint16_t pin, bool active_low) : port_(port), pin_(pin), active_low_(active_low){}

void BallBeam::init(){
	clear();
	count_ = 0;
	t_break_ = 0;
}

// ISR context: short, no printing
void BallBeam::onIrq(){
	uint32_t now = HAL_GetTick();
	if (count_ > 0 && (now - t_break_) < debounce_ms) {
		return; // ignores optical edge/bounce
	}
	if (!blocked()) return; // edge but beam not actually broken
	t_break_ = now;
	count_++;
	flag_ = true;
}

bool BallBeam::blocked() const{
	bool high = (HAL_GPIO_ReadPin(port_, pin_) == GPIO_PIN_SET);
	return active_low_ ? !high : high;
}

bool BallBeam::takeBreak(){
	if (!flag_) return false;
	flag_ = false;
	return true;
}

void BallBeam::clear(){
	flag_ = false;
}
