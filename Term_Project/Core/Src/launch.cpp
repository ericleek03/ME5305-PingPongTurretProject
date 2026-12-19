/*
 * launch.cpp
 *
 *  Created on: Nov 25, 2026
 *      Author: poker
 */

#include "launch.h"
#include "main.h"
#include <cmath>

namespace{
constexpr uint32_t ARM_MS = 2000;          // hold 0 % so the ESCs arm
constexpr uint8_t  RAMP_STEP = 1;          // % per ramp step
constexpr uint32_t RAMP_MS = 100;          // time between ramp steps
constexpr uint32_t WHEEL_GAP_MS = 1000;    // pause after each wheel reaches its goal
constexpr int      MIN_RUN = 12;           // lowest throttle all wheels run reliably at
constexpr int      MAX_WHEEL = 60;         // cap for any one wheel
constexpr uint8_t  MIN_SHOT = 8;           // lowest base throttle allowed
constexpr uint32_t PUSH_HOLD_MS = 800;     // servo time at push for one shot
constexpr uint32_t RETURN_MIN_MS = 300;    // min time back at rest before the next shot
constexpr uint32_t SETTLE_MS = 1500;
constexpr uint32_t RETURN_MS = 600;
}

Launch::Launch(BLDCMotor &m1, BLDCMotor &m2, BLDCMotor &m3, Servo &servo, FlywheelEncoder &e1, FlywheelEncoder &e2, FlywheelEncoder &e3)
	: motor_{&m1, &m2, &m3}, enc_{&e1, &e2, &e3}, servo_(servo) {}

void Launch::init(){
	for (int i = 0; i < 3; i++) motor_[i]->start();
	servo_.start();
	go(State::IDLE);
}

void Launch::setWheels(uint8_t pct){ // set each wheel to a throttle indv
	for (int i = 0; i < 3; i++){
		wcmd_[i] = pct;
		motor_[i]->setThrottle(pct);
	}
}

// base throttle + spin offset, kept between MIN_RUN and MAX_WHEEL
uint8_t Launch::wheelGoal(int i) const{
	int goal = (int)target_ + spin_[i];
	if (goal < MIN_RUN) goal = MIN_RUN;
	if (goal > MAX_WHEEL) goal = MAX_WHEEL;
	return (uint8_t)goal;
}

// spin is reached through the normal SPIN_UP ramp, never written straight to the ESCs
void Launch::setSpin(int s1, int s2, int s3){
	spin_[0] = (int8_t)s1;
	spin_[1] = (int8_t)s2;
	spin_[2] = (int8_t)s3;
	if (state_ == State::READY || state_ == State::RETURN) go(State::SPIN_UP);
}

void Launch::setThrottle(int pct){
	if (pct < MIN_SHOT) pct = MIN_SHOT; // clip
	if (pct > 100) pct = 100;
	target_ = (uint8_t)pct;
	if (state_ == State::READY || state_ == State::RETURN) go(State::SPIN_UP);
}

void Launch::go(State s){ // launching sequence
	state_ = s;
	t_start_ = HAL_GetTick();

	switch (s){
	case State::IDLE:
	case State::ARMING:
	case State::ARMED:
	case State::WHEEL_FAULT:
		setWheels(0);
		servo_.write(REST_ANGLE);
		break;
	case State::SPIN_UP:
		t_check_ = t_start_;
		next_wheel_t_ = 0;
		steady_count_ = 0;
		for (int i = 0; i < 3; i++) prev_rpm_[i] = 0;
		break;
	case State::READY: break;
	case State::FEED:   servo_.write(PUSH_ANGLE); break;  // push the ball into the wheels
	case State::RETURN: servo_.write(REST_ANGLE); break;
	}
}

bool Launch::arm(){
	if (state_ != State::IDLE) return false;
	go(State::ARMING);
	return true;
}

bool Launch::spinUp(){
	if (state_ != State::ARMED && state_ != State::WHEEL_FAULT) return false;
	go(State::SPIN_UP);
	return true;
}

bool Launch::fire(){
	if (state_ != State::READY) return false;
	go(State::FEED);
	return true;
}

bool Launch::stopWheels(){
	if (state_ == State::IDLE || state_ == State::ARMING) return false;
	go(State::ARMED);
	return true;
}

bool Launch::wheelsSteady(){
	if (!FW_SPEED_CHECK) return HAL_GetTick() - t_start_ >= SETTLE_MS;

	uint32_t now = HAL_GetTick();
	if (now - t_check_ < CHECK_MS) return false;
	t_check_ = now;

	bool steady = true;
	for (int i = 0; i < 3; i++){
		float r = enc_[i]->rpm();
		if (r < MIN_RPM || fabsf(r - prev_rpm_[i]) > r * STEADY_CHANGE) steady = false;
		prev_rpm_[i] = r;
	}
	steady_count_ = steady ? steady_count_ + 1 : 0;
	return steady_count_ >= STEADY_CHECKS;
}

bool Launch::wheelsRecovered(){
	if (!FW_SPEED_CHECK) return HAL_GetTick() - t_start_ >= RETURN_MS;

	for (int i = 0; i < 3; i++){
		if (enc_[i]->rpm() < ready_rpm_[i] * RECOVER_FRAC) return false;
	}
	return true;
}

void Launch::update(){
	uint32_t now = HAL_GetTick();
	uint32_t time_in_state = now - t_start_;

	switch (state_){
	case State::IDLE:
	case State::ARMED:
	case State::WHEEL_FAULT:
		break;

	case State::ARMING:
		if (time_in_state >= ARM_MS) go(State::ARMED);
		break;

	case State::SPIN_UP: {
		int w = 0;
		while (w < 3 && wcmd_[w] == wheelGoal(w)) w++;   // first wheel not at its goal
		if (w < 3){                                       // ramp one wheel at a time
			if (now >= next_wheel_t_ && now - t_check_ >= RAMP_MS){
				t_check_ = now;
				int next = wcmd_[w];
				int goal = wheelGoal(w);
				if (next < goal) next = (next + RAMP_STEP > goal) ? goal : next + RAMP_STEP;
				else             next = (next - RAMP_STEP < goal) ? goal : next - RAMP_STEP;
				wcmd_[w] = (uint8_t)next;
				motor_[w]->setThrottle(wcmd_[w]);
				if (next == goal) next_wheel_t_ = now + WHEEL_GAP_MS;
				t_start_ = now;                           // settle time counts from the last step
			}
		} else if (wheelsSteady()){
			for (int i = 0; i < 3; i++) ready_rpm_[i] = enc_[i]->rpm();
			go(State::READY);
		} else if (time_in_state > SPINUP_TIMEOUT){
			go(State::WHEEL_FAULT);
		}
		break;
	}

	case State::READY:                                    // wait for fire()
		if (FW_SPEED_CHECK){
			for (int i = 0; i < 3; i++){
				if (enc_[i]->rpm() < ready_rpm_[i] * DROP_FRAC){ go(State::SPIN_UP); break; }
			}
		}
		break;

	case State::FEED:
		if (time_in_state >= PUSH_HOLD_MS) go(State::RETURN);
		break;

	case State::RETURN:
		if (time_in_state >= RETURN_MIN_MS && wheelsRecovered()) go(State::READY);
		else if (time_in_state > RECOVER_TIMEOUT) go(State::SPIN_UP);
		break;
	}
}

const char* Launch::stateName() const{
	switch (state_){
	case State::IDLE:        return "IDLE";
	case State::ARMING:      return "ARMING";
	case State::ARMED:       return "ARMED";
	case State::SPIN_UP:     return "SPIN_UP";
	case State::READY:       return "READY";
	case State::FEED:        return "FEED";
	case State::RETURN:      return "RETURN";
	case State::WHEEL_FAULT: return "WHEEL_FAULT";
	}
	return "?";
}
