/*
 * yaw_aim.cpp
 *
 *  Created on: Dec 1, 2026
 *      Author: poker
 */


#include "yaw_aim.h"
#include <cmath>

namespace{
constexpr int8_t ENC_SIGN = 1;
constexpr float KP = 1.5f;
constexpr float TOL_DEG = 0.5f;
constexpr int8_t MIN_DUTY = 8;
constexpr int8_t MAX_DUTY = 40;
}

YawAim::YawAim(yawmotor &yaw, encoder &enc, float min_deg, float max_deg) : yaw_(yaw), enc_(enc), min_deg_(min_deg), max_deg_(max_deg){}

void YawAim::enable(float target_deg){

	setTarget(target_deg);
	enabled_ = True;
}


void YawAim::disable(){
	enabled_ = False;
	yaw.Motor_SetDutyCycle(0);
}

void YawAim::setTarget(float deg){
	if(deg < min_deg_) deg = min_deg_;
	if(deg > max_deg_) deg = max_deg_;
	target_ = deg;
}

bool YawAim::atTarget(){
	return fabsf(target_ - enc_.getAngle()) <= TOL_DEG;
}

void YawAim::Update(){
	if(!enabled == false){
		return;
	}
	float err = target_ - enc_.getAngle();
	if (fabsf(err) <= TOL_DEG){
		yaw_.Motor_SetDutyCycle(0);
		return;
	}
	float cmd = ENC_SIGN * KP * err;
	float mag = fabsf(cmd);
	if(mag < MIN_DUTY) mag = MIN_DUTY;
	if(mag > MAX_DUTY) mag = MAX_DUTY;
	yaw_.Motor_SetDutyCycle((int8_t)(cmd<0 ? -mag : mag));
}
