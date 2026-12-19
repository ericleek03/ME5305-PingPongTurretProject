/*
 * yaw_homing.cpp
 *
 *  Created on: Nov 23, 2026
 *      Author: poker
 */

#include "yaw_homing.h"
#include <cmath>
#include "main.h"

// FAST:      drive toward LIM_A
// HIT_PAUSE: stop at the switch
// BACK_OFF:  back away from it
// PAUSE:     wait so the turret stops shaking
// SLOW:      come back slowly, the 2nd hit is the accurate one
// CENTER:    drive left to CENTER_DEG
// FAULT:     timed out, or the two hits didn't agree
namespace {
constexpr int8_t   FAST_DUTY = HOME_DUTY;       // %, + = toward LIM_A
constexpr int8_t   SLOW_DUTY = 75;
constexpr float    BACKOFF_DEG = 40.0f;
constexpr uint32_t BACKOFF_MS = 4000;
constexpr uint32_t HIT_PAUSE_MS = 500;
constexpr uint32_t PAUSE_MS = 500;
constexpr float    REPEAT_TOL = 10.0f;          // max difference between the two hits
constexpr float    CENTER_DEG = -45.0f;         // where the turret parks after homing
constexpr float    CENTER_STOP_EARLY = 1.0f;    // stop this early, it coasts the rest
constexpr uint32_t CENTER_PAUSE_MS = 1000;      // wait at the switch before moving to center
constexpr uint32_t CENTER_TIMEOUT_MS = 5000;
constexpr int8_t   CENTER_DUTY_START = 75;      // duty leaving the switch
constexpr int8_t   CENTER_DUTY_END = 88;        // duty near center (left needs more)
}

YawHoming::YawHoming(yawmotor &yaw, Encoder &enc, LimitSwitch &lim) : yaw_(yaw), enc_(enc), lim_(lim)
{}

void YawHoming::start(){ // initialization
	yaw_.init();
	yaw_.Motor_Enable();
	enc_.enable();
	go(State::FAST);
}

void YawHoming::onLimitIrq(){
	if (state_ == State::FAST || state_== State::SLOW){
		yaw_.Motor_SetDutyCycle(0);
		hit_angle_ = enc_.getAngle();
		hit_ = true;
	}
}

void YawHoming::go(State s){ // go to state
	state_ = s;
	t_start_ = HAL_GetTick();
	hit_ = false;
	switch(s) {
	case State::FAST:     yaw_.Motor_SetDutyCycle(FAST_DUTY); break;
	case State::BACK_OFF: yaw_.Motor_SetDutyCycle(-FAST_DUTY); break;
	case State::SLOW:     yaw_.Motor_SetDutyCycle(SLOW_DUTY); break;
	default:              yaw_.Motor_SetDutyCycle(0); break;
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
		if (pressed || hit_) {                  // the IRQ already stopped the motor at the switch
			yaw_.Motor_SetDutyCycle(0);
			first_hit_ = hit_ ? hit_angle_ : enc_.getAngle();
			go(State::HIT_PAUSE);
		}
		else if (time_in_state > HOME_TIMEOUT_MS){ // if the time to hit the limit switch is too long go to fault
			go(State::FAULT);
		}
	break;

	case State::HIT_PAUSE:                     // motor off at the switch
		if (time_in_state >= HIT_PAUSE_MS) go(State::BACK_OFF);
		break;

	case State::BACK_OFF:
		if(!pressed && fabsf(enc_.getAngle() - first_hit_) >= BACKOFF_DEG){ // nove motors back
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
		if (pressed || hit_){                   // the IRQ already stopped the motor at the switch
			yaw_.Motor_SetDutyCycle(0);
			second_hit_ = hit_ ? hit_angle_ : enc_.getAngle();
			if (fabsf(second_hit_ - first_hit_) > REPEAT_TOL){ // compare with first hit if the diff is small enough
				go(State::FAULT);
			} else {
				float coast = enc_.getAngle() - second_hit_;
				enc_.setAngle(HOME_ANGLE_DEG + coast);
				go(State::CENTER);
			}
		} else if (time_in_state > HOME_TIMEOUT_MS){
			go(State::FAULT);
		}
		break;
	case State::CENTER:
		if (time_in_state < CENTER_PAUSE_MS){
			yaw_.Motor_SetDutyCycle(0);                       // wait at the switch first
		} else if (enc_.getAngle() <= CENTER_DEG + CENTER_STOP_EARLY){
			yaw_.Motor_SetDutyCycle(0);                       // reached center
			go(State::DONE);
		} else if (time_in_state > CENTER_PAUSE_MS + CENTER_TIMEOUT_MS){
			go(State::FAULT);                                 // didn't reach center
		} else {
			// more duty the further left it gets
			float frac = (HOME_ANGLE_DEG - enc_.getAngle()) / (HOME_ANGLE_DEG - CENTER_DEG); // this is because of mechanical issues
			if (frac < 0.0f) frac = 0.0f;
			if (frac > 1.0f) frac = 1.0f;
			int8_t duty = (int8_t)(CENTER_DUTY_START + frac * (CENTER_DUTY_END - CENTER_DUTY_START));
			yaw_.Motor_SetDutyCycle(-duty);                    // left, away from LIM_A
		}
		break;
	}
}


const char* YawHoming::stateName() const{
	switch(state_){
	case State::IDLE: return "IDLE";
	case State::FAST: return "FAST";
	case State::HIT_PAUSE: return "HIT_PAUSE";
	case State::BACK_OFF: return "BACK_OFF";
	case State::PAUSE: return "PAUSE";
	case State::SLOW: return "SLOW";
	case State::CENTER: return "CENTER";
	case State::DONE: return "DONE";
	case State::FAULT: return "FAULT";
	}
	return "?";
}
