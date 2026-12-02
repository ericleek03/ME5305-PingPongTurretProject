/*
 * launch.cpp
 *
 *  Created on: Nov 25, 2026
 *      Author: poker
 */

#include "launch.h"

namespace {
constexpr uint32_t ARM_MS     = 2000; // ESCs need min pulse this long to arm
constexpr uint8_t  RAMP_STEP  = 2;    // % per step
constexpr uint32_t RAMP_MS    = 20;   // ms between ramp steps
constexpr uint32_t SETTLE_MS  = 1500; // wheels reach speed after ramp (no RPM sensor)
constexpr uint8_t  MIN_SHOT   = 15;   // % below this the ball won't make it out
constexpr uint16_t REST_ANGLE = 0;    // crank down, next ball can drop in
constexpr uint16_t PUSH_ANGLE = 180;  // crank up, ball pushed into the wheels
constexpr uint32_t FEED_MS    = 800;  // servo travel time; no beam break by then = jam / empty tube
constexpr uint32_t RETURN_MS  = 600;  // crank back down + wheels recover speed
}

Launch::Launch(BLDCMotor &m1, BLDCMotor &m2, BLDCMotor &m3, Servo &servo, BallBeam &beam)
	: motor1_(m1), motor2_(m2), motor3_(m3), servo_(servo), beam_(beam)
{}

void Launch::init(){
	motor1_.start(); // starts PWM at min pulse
	motor2_.start();
	motor3_.start();
	servo_.start();
	servo_.write(REST_ANGLE);
	beam_.init();
	cmd_ = 0;
	enter(State::IDLE);
}

void Launch::applyThrottle(uint8_t pct){
	cmd_ = pct;
	motor1_.setThrottle(pct);
	motor2_.setThrottle(pct);
	motor3_.setThrottle(pct);
}

void Launch::enter(State s){
	state_ = s;
	t_enter_ = HAL_GetTick();

	switch(s){
	case State::IDLE:
	case State::ARMING:
	case State::ARMED:
		applyThrottle(0);
		servo_.write(REST_ANGLE);
		break;
	case State::SPIN_UP:
		t_step_ = t_enter_;
		break;
	case State::READY:
		break;
	case State::FEED:
		beam_.clear();             // forget any old break, only count this push
		servo_.write(PUSH_ANGLE);
		break;
	case State::RETURN:
	case State::JAM:
		servo_.write(REST_ANGLE);  // crank back down either way
		break;
	}
}

bool Launch::arm(){
	if (state_ != State::IDLE) return false;
	enter(State::ARMING);
	return true;
}

bool Launch::spinUp(){
	if (state_ != State::ARMED) return false;
	enter(State::SPIN_UP);
	return true;
}

bool Launch::fire(){
	if (state_ != State::READY) return false; // only shoot with wheels at speed
	enter(State::FEED);
	return true;
}

bool Launch::stopWheels(){
	if (state_ == State::IDLE || state_ == State::ARMING) return false;
	enter(State::ARMED); // wheels to min, servo to rest, still armed
	return true;
}

bool Launch::clearJam(){
	if (state_ != State::JAM) return false;
	enter(State::SPIN_UP); // re-settle before the next shot
	return true;
}

void Launch::setThrottle(int pct){
	if (pct < MIN_SHOT) pct = MIN_SHOT;
	if (pct > 100) pct = 100;
	target_ = (uint8_t)pct;
	if (state_ == State::READY) enter(State::SPIN_UP);
}

void Launch::update(){
	uint32_t now = HAL_GetTick();
	uint32_t dt = now - t_enter_;

	switch(state_){
	case State::IDLE:
	case State::ARMED:
	case State::READY:
	case State::JAM:
		break;

	case State::ARMING:
		if (dt >= ARM_MS) enter(State::ARMED);
		break;

	case State::SPIN_UP:
		if (cmd_ != target_) {
			if (now - t_step_ >= RAMP_MS) {
				t_step_ = now;
				int next = cmd_;
				if (next < target_) {
					next += RAMP_STEP;
					if (next > target_) next = target_;
				} else {
					next -= RAMP_STEP;
					if (next < target_) next = target_;
				}
				applyThrottle((uint8_t)next);
				t_enter_ = now; // settle timer starts once the ramp is done
			}
		} else if (dt >= SETTLE_MS) {
			enter(State::READY);
		}
		break;

	case State::FEED:
		// interrupt catches a quick pass, blocked() catches a slow one
		if (beam_.takeBreak() || beam_.blocked()) {
			shots_++;
			enter(State::RETURN);
		} else if (dt >= FEED_MS) {
			enter(State::JAM); // crank went up but no ball crossed the beam
		}
		break;

	case State::RETURN:
		if (dt >= RETURN_MS) {
			if (cmd_ != target_) enter(State::SPIN_UP); // throttle changed mid-shot
			else enter(State::READY);
		}
		break;
	}
}

const char* Launch::stateName() const{
	switch(state_){
	case State::IDLE:    return "IDLE";
	case State::ARMING:  return "ARMING";
	case State::ARMED:   return "ARMED";
	case State::SPIN_UP: return "SPIN_UP";
	case State::READY:   return "READY";
	case State::FEED:    return "FEED";
	case State::RETURN:  return "RETURN";
	case State::JAM:     return "JAM";
	}
	return "?";
}
