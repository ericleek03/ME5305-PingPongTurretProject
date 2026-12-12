/*
 * MagEncoder.h
 *
 *  Created on: Dec 7, 2026
 *      Author: poker
 */

#ifndef INC_MAGENCODER_H_
#define INC_MAGENCODER_H_

#include "stm32f4xx_hal.h"
class FlywheelEncoder{
public:
	FlywheelEncoder(SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin);
	void init();     // chip select high, SPI on
	void sample();   // call once per millisecond (SysTick)

	float rpm() const { return rpm_; }
	bool ok() const { return ok_; }          // false = no good readings (wiring / magnet problem)
	int16_t angle() const { return last_; }  // raw 0..16383, -1 = none yet

private:
	int16_t readAngle(); // 0..16383, or -1 if the reading was bad

	SPI_HandleTypeDef *hspi_;
	GPIO_TypeDef *cs_port_;
	uint16_t cs_pin_;

	volatile int16_t last_ = -1;  // previous good angle
	int32_t counts_ = 0;          // how far the wheel turned in this 50 ms window
	uint16_t steps_ = 0;          // how many angle changes were added to counts_
	uint16_t samples_ = 0;        // samples taken in this window
	volatile float rpm_ = 0.0f;
	volatile bool ok_ = false;
};


#endif /* INC_MAGENCODER_H_ */
