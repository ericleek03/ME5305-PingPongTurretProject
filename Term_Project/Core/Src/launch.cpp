/*
 * launch.cpp
 *
 *  Created on: Nov 25, 2026
 *      Author: poker
 */



#include "launch.h"


namespace {
constexpr uint32_t ARM_MS = 2000;
constexpr uint8_t RAMP_STEP = 2;
constexpr uint32_t RAMP_MS = 20;
constexpr uint32_t SETTLE_MS = 1500;
constexpr uint8_t MIN_SHOT = 15;
constexpr uint16_t REST_ANGLE = 0;
constexpr uint16_t PUSH_ANGLE = 180;
constexpr uint32_t PUSH_MS = 350;
constexpr uint32_t RETRACT_MS = 600;
}

Launch::Launch(BLDCMotor &m1, BLDCMotor &m2, BLDCMotor &m3, Servo &servo, BallBeam &beam){}

void Launch::init(){
	motor1.start();
	motor2.start();
	motor3.start();
	servo_.start();
	servo_.write(REST_ANGLE);
	cmd_ = 0;
	enter(State::Idle);
}

void Launch::applyThrottle(uint8_t pct){
	cmd_ = pct;
	motor1.setThrottle(pct);
	motor2.setThrottle(pct);
	motor3.setThrottle(pct);
}

void Launch::enter(State s){

	state_ = s;
	t_enter_ = HAL_GetTick();

	switch(s){

	case State::Idle:
	case State::Arming:
	case State::Armed:
		applyThrottle(0);
		servo_.write(REST_ANGLE);
		break;
	case State::SpinUp:
		t_step_ = t_enter_;
		break;
	case State::Ready:
		break;
	case State::Feed:
		servo_.write(PUSH_ANGLE);
		shots_++;
		break;
	case State::Return:
		servo_.write(REST_ANGLE);
		break;
	}
}


bool Launch::arm(){
	if (state_ != State::Disarmed) return false;
	enter(State::Arming);
	return true;
}

bool Launch::SpinUp(){
	if(state != State::Armed) return false;
	enter(State::SpinUp);
	return true;
}
bool Launch::fire(){
	if(state != State::SpinUp) return false;
	enter(State::ReadY);
	return true;
}

void Launch::stopWheels(){
	if (state_ == State::Disarmed || state_ == State::Arming) return false;
	enter(State::Armed);
	return true;
}

void Launch::setThrottle(int pct){
	if (pct < MIN_SHOT) pct = MIN_SHOT;
	if (pct > 100) pct = 100;
	target_ = (uint8_t) pct;
	if (state_ == State::Ready) enter(State::SpinUp);

}


void Launch::update(){
	uint32_t now = HAL_GetTick();
	uint32_t dt = now - t_enter_;

	switch(state_){
	case State::Disarmed:
	case State::Armed:
	case State::Ready:
		break;
	case State::Arming:
		if (dt >= ARM_MS) enter(State::Armed);
		break;
	case State::SpinUp:
		if(cmd_ != target_){
			if (now - t_step_ >= RAMP_MS){
				t_step_ = now;
				int next = cmd_;
				if (next < target_) {next += RAMP_STEP; if (next > target_) next=target_;
			}
				else {
					next -= RAMP_STEP;
					if (next < target_) next = target_;
				}
				applyThrottle((uint8_t)next);
				t_enter_ = now;
		}
			else if (dt >= SETTLE_MS){
				enter(State::Ready);
			}
			break;
	}
	case State::Push:
		if(dt >= PUSH_MS) enter(State::Retract);
		break;
	case State::Retract:
		if(dt >=RETRACT_MS){
			if(cmd_ != target_) enter(State::SpinUp);
			else enter(State::Ready);
		}
		break;
	}
}
const char* Launch::stateName() const{

	switch(state_) {
	case State::Idle: return "IDLE";
	case State::Arming: return "ARMING";
	case State::Armed: return "ARMED";
	case State::Loaded: return "LOADED";
	case State::Feed: return "FEED";
	case State::Return: return "RETURN";
	case State::Jam: return "JAM";
	}
	return "?";
}
