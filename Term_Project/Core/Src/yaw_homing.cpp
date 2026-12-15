/*
 * yaw_homing.cpp
 *
 *  Created on: Nov 23, 2026
 *      Author: poker
 */

#include "yaw_homing.h"
#include <cmath>
#include "main.h"

// FAST: drive toward LIM_A
// BACK_OFF back away a little
// PAUSE wait so the turret stops shaking
// SLOW come back slowly; the 2nd hit is the accurate one
// DONE: encoder now says home angle deg at the switch.
// FAULT: timed out, or the two hits didn't agree
//
namespace {
constexpr int8_t TOWARD = 1; // +1 if positve duty moves toward LIM_a
constexpr int8_t BACKWARD = -1;
constexpr int8_t FAST_DUTY = HOME_DUTY; // %
constexpr int8_t SLOW_DUTY = 72;
constexpr float BACKOFF_DEG = 45.0f ;
constexpr uint32_t BACKOFF_MS = 1500;
constexpr uint32_t PAUSE_MS = 250;
constexpr float REPEAT_TOL = 1.85f;
}

YawHoming::YawHoming(yawmotor &yaw, Encoder &enc, LimitSwitch &lim) : yaw_(yaw), enc_(enc), lim_(lim)
{}

void YawHoming::start(){
	yaw_.init();
	yaw_.Motor_Enable();
	enc_.enable();
	lim_.clean();
	go(State::FAST);
}

void YawHoming::onLimitIrq(){
	if (state_ == State::FAST || state_== State::SLOW){
		yaw_.Motor_SetDutyCycle(0);
		hit_angle_ = enc_.getAngle();
		hit_ = true;
	}
}

void YawHoming::go(State s){
	state_ = s;
	t_start_ = HAL_GetTick();
	hit_ = false;
	switch(s) {
	case State::FAST: yaw_.Motor_SetDutyCycle(TOWARD * FAST_DUTY); break;
<<<<<<< Updated upstream
	case State::BACK_OFF: yaw_.Motor_SetDutyCycle(-FAST_DUTY); break;
=======
	case State::BACK_OFF: yaw_.Motor_SetDutyCycle(BACKWARD * TOWARD * SLOW_DUTY); break; // away from LIM_A for either TOWARD sign
>>>>>>> Stashed changes
	case State::SLOW: yaw_.Motor_SetDutyCycle(TOWARD * SLOW_DUTY); break;
	default: yaw_.Motor_SetDutyCycle(0); break; //IDLE, PAUSE, 0
	}
}

void YawHoming::update(){
	uint32_t time_in_state = HAL_GetTick() - t_start_;
	lim_.read();
	bool pressed = lim_.get();

	switch(state_){
	case State::IDLE:
	case State::DONE:
	case State::FAULT: break;
	case State::FAST:
		if (pressed) {
			yaw_.Motor_SetDutyCycle(0);
			first_hit_ = hit_ ? hit_angle_ : enc_.getAngle();
			go(State::BACK_OFF);

		}
		else if (hit_){
			go(State::FAST);

		}
		else if (time_in_state > HOME_TIMEOUT_MS){
			go(State::FAULT);
		}
	break;

	case State::BACK_OFF:
		if(!pressed && fabsf(enc_.getAngle() - first_hit_) >= BACKOFF_DEG){
			go(State::PAUSE);

		}
		else if (time_in_state > BACKOFF_MS) {
			go(State::FAULT);
		}
		break;

	case State::PAUSE:
		if(time_in_state >= PAUSE_MS) go(State::SLOW);
		break;
	case State::SLOW:
		if(pressed){
			yaw_.Motor_SetDutyCycle(0); //stop motor
			second_hit_ = hit_ ? hit_angle_ : enc_.getAngle(); //check if the second hit aligns with the first hit
			if(fabsf(second_hit_ - first_hit_) > REPEAT_TOL) { // within tolerance
				go(State::FAULT); // switch didn't trigger the same for both hits
			}
			else{
				float coast = enc_.getAngle() - second_hit_;
				enc_.setAngle(HOME_ANGLE_DEG + coast);
				go(State::DONE);
			}
		} else if(hit_){ // if the system got a hit then the state goes to slow
			go(State::SLOW);

		} else if(time_in_state > HOME_TIMEOUT_MS){ // exceed timeout time
			go(State::FAULT);
		}
		break;
	}
}


const char* YawHoming::stateName() const{
	switch(state_){
	case State::IDLE: return "IDLE";
	case State::FAST: return "FAST";
	case State::BACK_OFF: return "BACK_OFF";
	case State::PAUSE: return "PAUSE";
	case State::SLOW: return "SLOW";
	case State::DONE: return "DONE";
	case State::FAULT: return "FAULT";

	}
	return "?";
}
