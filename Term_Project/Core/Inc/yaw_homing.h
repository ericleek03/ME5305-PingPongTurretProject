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
	enum class State {IDLE, FAST, HIT_PAUSE, BACK_OFF, PAUSE, SLOW, CENTER, DONE, FAULT};

	YawHoming(yawmotor &yaw, Encoder &enc, LimitSwitch &lim);
	void start();       // kick off calibration
	void update();      // call every main loop pass, never blocks
	void onLimitIrq();  // call from HAL_GPIO_EXTI_Callback

	State state() const { return state_; }
	const char* stateName() const;
	bool done() const { return state_ == State::DONE; }
	float firstHit() const { return first_hit_; } //raw angle at hit 1
	float secondHit() const {return second_hit_; } // raw angle at hit 2
	bool hitFromIrq() const { return hit_; }
private:
	void go(State s); // changing state s
	yawmotor &yaw_;
	Encoder &enc_;
	LimitSwitch &lim_;

	volatile State state_ = State::IDLE;
	volatile bool hit_ = false; // set by interrupt
	volatile float hit_angle_ = 0.0f; // encoder angle the moment the switch closed
	uint32_t t_start_ = 0;
	float first_hit_ = 0.0f;
	float second_hit_ = 0.0f;

};

#endif /* INC_YAW_HOMING_H_ */
