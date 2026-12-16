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
constexpr uint32_t PUSH_HOLD_MS = 800;   // how long the servo holds at push for one shot
constexpr float MIN_RPM = 1000;
constexpr float DROP_FRAC = 0.85f;
constexpr float RECOVER_FRAC = 0.95f;
constexpr uint32_t SPINUP_TIMEOUT = 8000;
constexpr uint32_t RECOVER_TIMEOUT = 3000;
constexpr uint32_t SETTLE_MS = 1500;
constexpr uint32_t RETURN_MS = 600;
constexpr uint32_t ARM_MS = 2000;
<<<<<<< Updated upstream
constexpr uint8_t  RAMP_STEP = 2;
constexpr uint32_t RAMP_MS = 30;
constexpr uint8_t  MIN_SHOT = 15;
=======
constexpr uint8_t  MIN_SHOT = 8;
>>>>>>> Stashed changes
constexpr uint32_t FEED_MS = 800;
constexpr uint32_t RETURN_MIN_MS = 300;
constexpr int MIN_RUN = 12;     // lowest throttle all three wheels start and run reliably at
constexpr int MAX_WHEEL = 60;   // cap for any single wheel, so spin can't over-drive a motor
constexpr uint8_t  RAMP_STEP = 1;      // 1 % per step (was 2)
constexpr uint32_t RAMP_MS = 100;      // one step every 100 ms (was 30)
constexpr uint32_t WHEEL_GAP_MS = 1000;// pause after each wheel reaches speed
constexpr uint16_t PRE_ANGLE = 170;       // small first push (try 80-100)
constexpr uint32_t PRE_UP_MS = 10;      // time at the small push
constexpr uint32_t PRE_DOWN_MS = 10;    // time back at rest before the full push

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

<<<<<<< Updated upstream
void Launch::setSpin(uint8_t s1, uint8_t s2, uint8_t s3){ // to change the spin of the ball

=======
// Each wheel's goal is the base throttle plus its spin offset.
// Done in int so a negative offset can't wrap around in a uint8_t.
// Each wheel's goal is the base throttle plus its spin offset,
// kept between MIN_RUN (so it never stalls) and MAX_WHEEL (so it's never over-driven).
uint8_t Launch::wheelGoal(int i) const{
	int goal = (int)target_ + spin_[i];
	if (goal < MIN_RUN) goal = MIN_RUN;
	if (goal > MAX_WHEEL) goal = MAX_WHEEL;
	return (uint8_t)goal;
}

bool Launch::wheelsAtGoal() const{
	for (int i = 0; i < 3; i++){
		if (out_[i] != wheelGoal(i)) return false;
	}
	return true;
}

// One ramp step: each wheel moves at most RAMP_STEP % toward its own goal,
// so a spin change is ramped the same way as a normal spin-up (limits supply current).
// One ramp step, one wheel at a time: wheel 1 ramps to its goal, then wheel 2, then wheel 3.
// Each step moves at most RAMP_STEP %, so supply current stays low.
// One wheel at a time, slowly: wheel 1 ramps to its goal, pause, wheel 2, pause, wheel 3.
void Launch::rampStep(){
	uint32_t now = HAL_GetTick();
	if (now < next_wheel_t_) return;                // pausing between wheels

	int i = 0;
	while (i < 3 && out_[i] == wheelGoal(i)) i++;   // first wheel not at its goal yet
	if (i < 3){
		int next = out_[i];
		int goal = wheelGoal(i);
		if (next < goal) next = (next + RAMP_STEP > goal) ? goal : next + RAMP_STEP;
		else             next = (next - RAMP_STEP < goal) ? goal : next - RAMP_STEP;
		out_[i] = (uint8_t)next;
		motor_[i]->setThrottle(out_[i]);
		if (out_[i] == goal) next_wheel_t_ = now + WHEEL_GAP_MS;   // this wheel is done: pause
	}
	int c = cmd_;                                   // base throttle for throttleNow()
	if (c < target_) c = (c + RAMP_STEP > target_) ? target_ : c + RAMP_STEP;
	else if (c > target_) c = (c - RAMP_STEP < target_) ? target_ : c - RAMP_STEP;
	cmd_ = (uint8_t)c;
}

// Spin offsets are stored and reached through the normal SPIN_UP ramp,
// never written straight to the ESCs (a big throttle step can draw 20-35 A per motor).
void Launch::setSpin(int s1, int s2, int s3){ // to change the spin of the ball
	int s[3] = {s1, s2, s3};
	for (int i = 0; i < 3; i++){
		if (s[i] < -100) s[i] = -100;
		if (s[i] > 100) s[i] = 100;
		spin_[i] = (int8_t)s[i];
	}
>>>>>>> Stashed changes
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
		servo_.write(PRE_ANGLE);    // push the ball into the wheels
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
<<<<<<< Updated upstream
	case State::FEED:
		if (beam_.takeBreak() || (beam_.blocked() && !beam_was_blocked_)){
=======
		break; // READY waits for fire(); without this it fell into FEED and went to JAM after FEED_MS


	case State::FEED:            // small push -> down -> full push -> back to rest
		if (time_in_state < PRE_UP_MS){
			servo_.write(PRE_ANGLE);                              // 1: up a little
		} else if (time_in_state < PRE_UP_MS + PRE_DOWN_MS){
			servo_.write(REST_ANGLE);                             // 2: back down
		} else if (time_in_state < PRE_UP_MS + PRE_DOWN_MS + PUSH_HOLD_MS){
			servo_.write(PUSH_ANGLE);                             // 3: all the way up (175)
		} else {
>>>>>>> Stashed changes
			shots_++;
			go(State::RETURN);                                    // 4: back to rest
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
