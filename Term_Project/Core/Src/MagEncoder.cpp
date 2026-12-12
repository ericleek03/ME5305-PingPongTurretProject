/*
 * MagEncoder.cpp
 *
 *  Created on: Dec 7, 2026
 *      Author: poker
 */

#include "MagEncoder.h"
namespace {
constexpr int32_t  COUNTS_REV = 16384;   // AS5047P: 14-bit angle per turn
constexpr uint16_t SAMPLE_HZ  = 1000;    // sample() is called from the 1 ms SysTick
constexpr uint16_t WINDOW     = 50;      // samples per speed update (50 ms)
constexpr uint16_t READ_ANGLE = 0xFFFF;  // command "read ANGLECOM 0x3FFF": read bit + parity bit both happen to be 1
}

FlywheelEncoder::FlywheelEncoder(SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin)
	: hspi_(hspi), cs_port_(cs_port), cs_pin_(cs_pin)
{}

void FlywheelEncoder::init(){
	HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_SET); // high = not selected
	__HAL_SPI_ENABLE(hspi_);
}

// true if the number of 1 bits is even (the AS5047P sends even parity)
static bool even_parity(uint16_t v){
	int ones = 0;
	for (int b = 0; b < 16; b++) {
		if (v & (1u << b)) ones++;
	}
	return (ones % 2) == 0;
}

// one 16-bit SPI transfer using the registers directly.
// HAL_SPI_TransmitReceive can hang inside an interrupt if something is wrong,
// this gives up after a short wait instead.
static uint16_t spi_transfer(SPI_TypeDef *spi, uint16_t out){
	for (int i = 0; !(spi->SR & SPI_SR_TXE); i++) {
		if (i > 500) return 0xFFFF;
	}
	spi->DR = out;
	for (int i = 0; !(spi->SR & SPI_SR_RXNE); i++) {
		if (i > 500) return 0xFFFF;
	}
	return (uint16_t)spi->DR;
}

int16_t FlywheelEncoder::readAngle(){
	HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_RESET);  // select this chip
	for (volatile int d = 0; d < 10; d++) {}               // chip needs 350 ns before the clock starts
	uint16_t r = spi_transfer(hspi_->Instance, READ_ANGLE);
	HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_SET);    // deselect

	// the reply is the angle from the previous read (1 ms old), same delay every time so speed is fine
	if (!even_parity(r)) return -1;   // a bit got flipped on the wire
	if (r & 0x4000) return -1;        // bit 14: chip reports an error (also what a missing chip reads as)
	return (int16_t)(r & 0x3FFF);     // bits 0-13: angle
}

void FlywheelEncoder::sample(){
	int16_t a = readAngle();
	samples_++;

	if (a >= 0) {
		if (last_ >= 0) {
			int32_t d = a - last_;                        // how far it turned since the last read
			if (d >  COUNTS_REV / 2) d -= COUNTS_REV;     // passed 0 going backwards
			if (d < -COUNTS_REV / 2) d += COUNTS_REV;     // passed 0 going forwards
			counts_ += d;
			steps_++;
		}
		last_ = a;
	} else {
		last_ = -1; // bad read: don't measure across the gap
	}

	if (samples_ >= WINDOW) {
		if (steps_ > WINDOW / 2) {                        // enough good readings this window
			float revs = (float)counts_ / COUNTS_REV;
			float seconds = (float)steps_ / SAMPLE_HZ;
			float r = revs / seconds * 60.0f;
			rpm_ = (r < 0) ? -r : r;                      // direction doesn't matter
			ok_ = true;
		} else {
			rpm_ = 0.0f;
			ok_ = false;
		}
		counts_ = 0;
		steps_ = 0;
		samples_ = 0;
	}
}
