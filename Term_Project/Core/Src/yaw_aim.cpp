/*
 * yaw_aim.cpp
 *
 *  Created on: Dec 1, 2026
 *      Author: poker
 */


#include "yaw_aim.h"
#include <cmath>


namespace {
constexpr int8_t ENC_SIGN = 1; // switch if reversed
constexpr float KP = 1.5f; // adjust based on physical tests
constexpr float TOL_DEG  = 1.5f;
constexpr int8_t MIN_DUTY  = 65;
constexpr int8_t MAX_DUTY = 80;
}

YawAim::YawAim(yawmotor &yaw, Encoder &enc, float min_deg, float max_deg) : yaw_(yaw), enc_(enc), min_deg_(min_deg), max_deg_(max_deg){}

void YawAim::enable(float target_deg){
	setTarget(target_deg);
	enabled_ = true;
}

void YawAim::disable(){
	yaw_.Motor_SetDutyCycle(0);

	enabled_ = false;
}

void YawAim::setTarget(float deg){
	if (deg < min_deg_) deg = min_deg_; // clip the speed
	else if (deg > max_deg_) deg = max_deg_;
	target_ = deg;
}

void YawAim::update(){
	if(!enabled_) return;

	float error = target_ - enc_.getAngle();
	if (fabsf(error) <= TOL_DEG){
		yaw_.Motor_SetDutyCycle(0);
		return;
	}
	float duty = ENC_SIGN  * KP * error;
	float size = fabsf(duty);
	if(size < MIN_DUTY) size = MIN_DUTY;
	if (size > MAX_DUTY) size = MAX_DUTY;
	yaw_.Motor_SetDutyCycle((int8_t)(duty < 0 ? -size : size));
}
