/*
 * yaw_homing.h
 *
 *  Created on: Nov 23, 2026
 *      Author: poker
 */

#ifndef INC_YAW_HOMING_H_
#define INC_YAW_HOMING_H_

#include "stm32f4xx_hal.h"
#include "yawmotor.h"
#include "encoder.h"
#include "limit_switch.h"

class YawHoming{

public:
	enum class State { Idle, SeekFast, Backoff, Settle, SeekSlow, MoveToZero, Done, Fault };

	YawHoming(yawmotor &yaw, Encoder &enc, LimitSwitch &lim);
	void start();       // kick off calibration
	void update();      // call every main loop pass, never blocks
	void onLimitIrq();  // call from HAL_GPIO_EXTI_Callback

	State state() const { return state_; }
	const char* stateName() const;
	bool done() const { return state_ == State::Done; }
	uint8_t hits() const { return hit_num_; }
	float hitDeg(uint8_t i) const { return hit_deg_[i]; } // raw angle at each press

private:
	void enter(State s);
	bool takeHit(float &deg); // true once per real press

	yawmotor &yaw_;
	Encoder &enc_;
	LimitSwitch &lim_;

	volatile State state_ = State::Idle; // read in ISR
	uint32_t t_enter_ = 0;
	uint8_t hit_num_ = 0;
	float hit_deg_[2] = {0.0f, 0.0f};

	volatile bool irq_flag_ = false; // set by ISR, cleared by update()
	volatile float irq_deg_ = 0.0f;  // encoder angle at the switch edge
};

#endif /* INC_YAW_HOMING_H_ */
