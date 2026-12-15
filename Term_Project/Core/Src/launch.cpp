/*
 * launch.cpp
 *
 *  Created on: Nov 25, 2026
 *      Author: poker
 */

#include "launch.h"

#include "main.h"
#include <cmath>
#include "MagEncoder.h"



namespace{
constexpr uint32_t CHECK_MS = 257;
constexpr float STEADY_CHANGE = 0.02f;
constexpr uint8_t STEADY_CHECKS = 2;
constexpr float MIN_RPM = 1000;
constexpr float DROP_FRAC = 0.85f;
constexpr float RECOVER_FRAC = 0.95f;
constexpr uint32_t SPINUP_TIMEOUT = 6000;
constexpr uint32_t RECOVER_TIMEOUT = 3000;

constexpr uint32_t SETTLE_MS = 1500;
constexpr uint32_t RETURN_MS = 600;
constexpr uint32_t ARM_MS = 2000;
constexpr uint8_t  RAMP_STEP = 2;
constexpr uint32_t RAMP_MS = 30;
constexpr uint8_t  MIN_SHOT = 15;
constexpr uint32_t FEED_MS = 800;
constexpr uint32_t RETURN_MIN_MS = 300;
}

Launch::Launch(BLDCMotor &m1, BLDCMotor &m2, BLDCMotor &m3, Servo &servo, BallBeam &beam, FlywheelEncoder &e1, FlywheelEncoder &e2, FlywheelEncoder &e3) : motor_{&m1, &m2, &m3}, enc_{&e1, &e2, &e3}, servo_(servo), beam_(beam){}

void Launch::init(){
	for (int i = 0; i < 3; i++) motor_[i]->start();
	servo_.start();
	servo_.write(REST_ANGLE);
	beam_.init();
	cmd_ = 0;
	go(State::IDLE);

}




void Launch::setWheels(uint8_t pct){
	cmd_ = pct;
<<<<<<< Updated upstream
	for (int i = 0; i < 3; i++) motor_[i]->setThrottle(pct);
=======
	for (int i = 0; i < 3; i++){
		wcmd_[i] = pct;
		motor_[i]->setThrottle(pct);
	}
>>>>>>> Stashed changes
}

void Launch::setSpin(uint8_t s1, uint8_t s2, uint8_t s3){ // to change the spin of the ball

	if (state_ == State::SPIN_UP || state_ == State::READY || state_ == State::RETURN){
		motor_[0]->setThrottle(s1);
		motor_[1]->setThrottle(s2);
		motor_[2]->setThrottle(s3);
		go(State::SPIN_UP);
	}

}

void Launch::go(State s){ // state machine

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
		steady_count_ = 0;
		for (int i = 0; i<3; i++) prev_rpm_[i] = 0;
		break;
	case State::READY: break;
	case State::FEED:
		beam_.clear();
		beam_was_blocked_ = beam_.blocked(); //stuck ball
		servo_.write(PUSH_ANGLE);
		break;
	case State::RETURN:
	case State::JAM:
		servo_.write(REST_ANGLE);
		break;
	}
}


bool Launch::arm(){
	if (state_ != State::IDLE) return false;
	go(State::ARMING);
	return true;
}

bool Launch::spinUp(){
	if (state_ != State::ARMED && state_ != State::WHEEL_FAULT) return false;
	slow_wheel_ = -1;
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

bool Launch::clearJam(){
	if (state_ != State::JAM) return false;
	go(State::SPIN_UP);
	return true;
}

void Launch::estopHalt(){
	setWheels(0);
	if (state_ != State::IDLE && state_ != State::ARMING){
		state_ = State::ARMED;
		t_start_ = HAL_GetTick();
	}
}

void Launch::setThrottle(int pct){
	if (pct < MIN_SHOT) pct = MIN_SHOT;
	if (pct > 100) pct = 100;
	target_ = (uint8_t) pct;
	if (state_ == State::READY) go (State::SPIN_UP);
}

bool Launch::wheelsSteady(){
	if (FW_SPEED_CHECK){
		uint32_t now = HAL_GetTick();
		if (now - t_check_ < CHECK_MS) return false; //determine if the flywheel is good to shoot
		t_check_ = now;

		bool steady = true;
		for (int i = 0; i < 3; i++){
			float r = enc_[i]->rpm();
			float change = fabsf(r-prev_rpm_[i]);
			if (r<MIN_RPM || change > r * STEADY_CHANGE) steady = false;
			prev_rpm_[i] = r;
		}
		steady_count_  = steady ? steady_count_ + 1 :0;
		return steady_count_ >= STEADY_CHECKS;
	}
	else{
		return HAL_GetTick() - t_start_ >= SETTLE_MS;
	}
}

bool Launch::wheelsRecovered(){
	if(FW_SPEED_CHECK){
		for (int i = 0; i< 3; i++){
			if (enc_[i] -> rpm() < ready_rpm_[i] * RECOVER_FRAC) return false;
		}
		return true;
	}
	else{
		return HAL_GetTick() - t_start_ >= RETURN_MS;
	}
}

int Launch::slowestWheel() const{
	int slowest = 0;
	for (int i = 0; i < 3; i++){
		if (enc_[i]-> rpm() < enc_[slowest]->rpm()) slowest = i;
	}
	return slowest;
}

void Launch::update(){
	uint32_t now = HAL_GetTick();
	uint32_t time_in_state = now-t_start_;

	switch (state_){
	case State::IDLE:
	case State::ARMED:
	case State::JAM:
	case State::WHEEL_FAULT:
		break;

	case State::ARMING:
		if (time_in_state >= ARM_MS) go(State::ARMED);
		break;

<<<<<<< Updated upstream
	case State::SPIN_UP:
		if (cmd_ != target_){
			if (now - t_check_ >= RAMP_MS){
				t_check_ = now;
				int next = cmd_;
				if (next < target_) next = (next + RAMP_STEP > target_) ? target_ : next + RAMP_STEP;
				if (next > target_) next = (next - RAMP_STEP < target_) ? target_ : next - RAMP_STEP;
				setWheels((uint8_t)next);
=======
	case State::SPIN_UP: {
		int w = 0;
		while (w < 3 && wcmd_[w] == target_) w++;     // first wheel not at target yet
		if (w < 3){
			if (now - t_check_ >= RAMP_MS){            // ramp only that wheel
				t_check_ = now;
				int next = wcmd_[w];
				if (next < target_) next = (next + RAMP_STEP > target_) ? target_ : next + RAMP_STEP;
				else                next = (next - RAMP_STEP < target_) ? target_ : next - RAMP_STEP;
				wcmd_[w] = (uint8_t)next;
				motor_[w]->setThrottle((uint8_t)next);
>>>>>>> Stashed changes
				t_start_ = now;
			}
		} else {                                       // all three at target
			cmd_ = target_;
			if (wheelsSteady()){
				for (int i = 0; i < 3; i++) ready_rpm_[i] = enc_[i]->rpm();
				go(State::READY);
			} else if (time_in_state > SPINUP_TIMEOUT){
				slow_wheel_ = slowestWheel();
				go(State::WHEEL_FAULT);
			}
		}
		break;
<<<<<<< Updated upstream
=======
	}

>>>>>>> Stashed changes
	case State::READY:
		if (FW_SPEED_CHECK){
			for (int i = 0; i< 3; i++){
				if (enc_[i] ->rpm() < ready_rpm_[i] * DROP_FRAC) {
					go(State::SPIN_UP);
					break;
				}
			}
			break;
		}
	case State::FEED:
		if (beam_.takeBreak() || (beam_.blocked() && !beam_was_blocked_)){
			shots_++;
			go(State::RETURN);
		} else if (time_in_state >= FEED_MS){
			go(State::JAM);
		}
		break;
	case State::RETURN:
		if (time_in_state >= RETURN_MIN_MS && wheelsRecovered()){
			if (cmd_ != target_) go(State::SPIN_UP);
			else go(State::READY);
		}
		else if(time_in_state > RECOVER_TIMEOUT){
			go(State::SPIN_UP);
		}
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
		case State::JAM:         return "JAM";
		case State::WHEEL_FAULT: return "WHEEL_FAULT";
		}
		return "?";
}
