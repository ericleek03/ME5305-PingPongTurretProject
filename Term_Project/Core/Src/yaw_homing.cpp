/*
 * yaw_homing.cpp
 *
 *  Created on: Nov 23, 2026
 *      Author: poker
 */

#include "yaw_homing.h"
#include <cmath>

namespace {
constexpr int8_t TOWARD = 1;
constexpr int8_t ENC_SIGN = 1;
constexpr int8_t SEEK_FAST_DUTY = 30;
constexpr int8_t SEEK_SLOW_DUTY = 12;
constexpr int8_t BACKOFF_DUTY = 15;
constexpr float BACKOFF_DEG = 10.0f;
constexpr uint32_t SETTLE_MS = 200;
constexpr float REPEAT_TOL_DEG = 2.0f;
constexpr float HOME_DEG = 45.0f;
constexpr float ZERO_TOL_DEG = 1.0f;
constexpr float KP  = 1.5f;
constexpr int8_t MIN_DUTY = 8;
constexpr int8_t MAX_DUTY = 30;
constexpr uint32_t SEEK_TIMEOUT_MS = 8000;
constexpr uint32_t MOVE_TIMEOUT_MS = 4000;
}

YawHoming::YawHoming(yawmotor &yaw, Encoder &enc, LimitSwitch &lim) : yaw_(yaw), enc_(enc), lim_(lim)
{}

void YawHoming::start(){
	yaw_.init();
	yaw_.Motor_Enable();
	enc_.enable();
	lim_.clean();
	hit_num_ = 0;
	enter(State::SeekFast);
}

void YawHoming::onLimitIrq(){
	if (state_ != State::SeekFast && state_ != State::SeekSlow) return;
	if (irq_flag_) return;
	yaw_.Motor_SetDutyCycle(0);
	irq_deg_ = enc_.getAngle();
	irq_flag_ = true;
}

bool YawHoming::takeHit(float &deg){
	if (!irq_flag_) return false;
	irq_flag_ = false;
	lim_.read();
	if(!lim_.get()){
		enter(state_);
		return false;
	}
	deg = irq_deg_;
	return true;
}

void YawHoming::enter(State s){
	state_ = s;
	t_enter_ = HAL_GetTick();

	switch(s){
	case State::SeekFast:
		irq_flag_ = false;
		yaw_.Motor_SetDutyCycle(TOWARD*SEEK_FAST_DUTY);
		break;
	case State::Backoff:
		yaw_.Motor_SetDutyCycle(-TOWARD*BACKOFF_DUTY);
		break;
	case State::SeekSlow:
		irq_flag_ = false;
		yaw_.Motor_SetDutyCycle(TOWARD*SEEK_SLOW_DUTY);
		break;
	case State::MoveToZero:
		break; //update()
	default:
		yaw_.Motor_SetDutyCycle(0);
		break;
	}
}
void YawHoming::update(){
		uint32_t dt = HAL_GetTick() - t_enter_;
		float deg;

		switch (state_){
		case State::Idle:
		case State::Done:
		case State::Fault:
			break;

		case State::SeekFast:
			if (takeHit(deg)) {
				hit_deg_[0] = deg;
				hit_num_ = 1;
				enter(State::Backoff);
			} else if (dt > SEEK_TIMEOUT_MS) {
				enter(State::Fault);
			}
			break;

		case State::Backoff:
			if (fabsf(enc_.getAngle() - hit_deg_[0]) >= BACKOFF_DEG) {
				enter(State::Settle);
			} else if (dt > MOVE_TIMEOUT_MS) {
				enter(State::Fault);
			}
			break;

		case State::Settle:
			if (dt >= SETTLE_MS) enter(State::SeekSlow);
			break;

		case State::SeekSlow:
			if (takeHit(deg)) {
				hit_deg_[1] = deg;
				hit_num_ = 2;
				if (fabsf(hit_deg_[1] - hit_deg_[0]) > REPEAT_TOL_DEG) {
					enter(State::Fault); // switch not repeatable
					break;
				}
				// motor coasted a bit past the edge, so account for it
				float coast = enc_.getAngle() - deg;
				enc_.setAngle(HOME_DEG + coast);
				lim_.clean();
				enter(State::MoveToZero);
			} else if (dt > SEEK_TIMEOUT_MS) {
				enter(State::Fault);
			}
			break;

		case State::MoveToZero: {
			float err = 0.0f - enc_.getAngle();
			if (fabsf(err) <= ZERO_TOL_DEG) {
				enter(State::Done);
				break;
			}
			if (dt > MOVE_TIMEOUT_MS) {
				enter(State::Fault);
				break;
			}
			float cmd = ENC_SIGN * KP * err;
			float mag = fabsf(cmd);
			if (mag < MIN_DUTY) mag = MIN_DUTY;
			if (mag > MAX_DUTY) mag = MAX_DUTY;
			yaw_.Motor_SetDutyCycle((int8_t)(cmd < 0 ? -mag : mag));
			break;
		}
		}
}

const char* YawHoming::stateName() const{
		switch (state_){
		case State::Idle:       return "IDLE";
		case State::SeekFast:   return "SEEK_FAST";
		case State::Backoff:    return "BACKOFF";
		case State::Settle:     return "SETTLE";
		case State::SeekSlow:   return "SEEK_SLOW";
		case State::MoveToZero: return "MOVE_TO_ZERO";
		case State::Done:       return "DONE";
		case State::Fault:      return "FAULT";
		}
		return "?";
	}

