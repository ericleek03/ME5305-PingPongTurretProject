/*
 * yaw_aim.cpp
 *
 *  Created on: Dec 1, 2026
 *      Author: poker
 */


#include "yaw_aim.h"
#include <cmath>


namespace {
constexpr int8_t ENC_SIGN = 1;        // switch if reversed
constexpr float KP = 1.5f;            // adjust based on physical tests
constexpr float TOL_DEG  = 1.5f;
constexpr int8_t MIN_FWD = 70;        // min duty toward LIM_A
constexpr int8_t MIN_LEFT_START = 85; // min duty going left, at 0 deg and above
constexpr int8_t MIN_LEFT_END = 95;   // min duty going left, at min_deg_ (-45)
constexpr int8_t MAX_DUTY = 95;       // must stay above MIN_LEFT_END
constexpr float LIMIT_MARGIN = 10.0f;  // deg past a limit before the safety stop trips
constexpr float  RAMP_START_DEG = -45.0f;// where the left ramp starts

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

	float angle = enc_.getAngle();
	if (angle < min_deg_ - LIMIT_MARGIN || angle > max_deg_ + LIMIT_MARGIN){ // check if the angle is within the limits
		disable();          // way past a limit: stop until re-homed
		return;
	}

	float error = target_ - angle;
	if (fabsf(error) <= TOL_DEG){
		yaw_.Motor_SetDutyCycle(0);
		return;
	}

	float duty = ENC_SIGN * KP * error;   // + = toward LIM_A, - = left

	// minimum duty to keep it moving: more is needed the further left it goes
	float min_duty;
	if (duty > 0){
		min_duty = MIN_FWD;
	}  else {
		// 0 at RAMP_START_DEG, 1 at min_deg_ (-45): duty climbs as it turns further left
		float frac = (RAMP_START_DEG - angle) / (RAMP_START_DEG - min_deg_);
		if (frac < 0.0f) frac = 0.0f;
		if (frac > 1.0f) frac = 1.0f;
		min_duty = MIN_LEFT_START + frac * (MIN_LEFT_END - MIN_LEFT_START);
	}

	float size = fabsf(duty);
	if (size < min_duty) size = min_duty;
	if (size > MAX_DUTY) size = MAX_DUTY;
	yaw_.Motor_SetDutyCycle((int8_t)(duty < 0 ? -size : size));
}
