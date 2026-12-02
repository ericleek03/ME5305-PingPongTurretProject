/*
 * limit_switch.cpp
 *
 *  Created on: Nov 18, 2026
 *      Author: poker
 */

#include "limit_switch.h"


LimitSwitch::LimitSwitch(GPIO_TypeDef* port, uint16_t pin, bool active_low) : port_(port), pin_(pin), active_low_(active_low){}

// pin mode/pull/EXTI is set up by CubeMX in MX_GPIO_Init().
// Re-running HAL_GPIO_Init here as a plain input would turn the interrupt off.
void LimitSwitch::init(){
	clean();
	read();
}

void LimitSwitch::read(){
	bool high = (HAL_GPIO_ReadPin(port_,pin_) == GPIO_PIN_SET);
	state_ = active_low_ ? !high : high;

	if (state_) {
		latched_ = true;
	}
}

void LimitSwitch::clean(){
	latched_ = false;
}
