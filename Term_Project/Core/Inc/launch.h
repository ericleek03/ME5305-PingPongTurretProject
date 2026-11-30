/*
 * launch.h
 *
 *  Created on: Nov 25, 2026
 *      Author: poker
 */

#ifndef INC_LAUNCH_H_
#define INC_LAUNCH_H_

#include "stm32f4xx_hal.h"
#include "BLDCMotor.h"
#include "Servo.h"
#include "BallBeam.h"

class Launch{
public:
	enum class State { IDLE, ARMING, ARMED, SPIN_UP, READY, LOADED, FEED, RETURN, JAM };

	Launch(BLDCMotor &m1, BLDCMotor &m2, BLDCMotor &m3, Servo &servo, BallBeam &beam);
	void init();    // start PWM, wheels at min pulse, servo at rest
	void update();  // call every main loop pass, never blocks

	// key commands, return false if not allowed in the current state
	bool arm();
	bool spinUp();
	bool fire();
	bool stopWheels();
	bool clearJam();
	void setThrottle(int pct); // target flywheel speed

	State state() const { return state_; }
	const char* stateName() const;
	bool loaded() const { return state_ == State::LOADED; }
	uint8_t throttle() const { return target_; }    // target flywheel speed
	uint8_t throttleNow() const { return cmd_; }    // what the ESCs are getting now
	uint32_t shots() const { return shots_; }

private:
	void enter(State s);
	void applyThrottle(uint8_t pct);

	BLDCMotor &motor1_;
	BLDCMotor &motor2_;
	BLDCMotor &motor3_;
	Servo &servo_;
	BallBeam &beam_;

	State state_ = State::IDLE;
	uint32_t t_enter_ = 0;
	uint32_t t_step_ = 0;  // last ramp step
	uint8_t target_ = 60;  // % throttle we want
	uint8_t cmd_ = 0;      // % throttle actually sent
	uint32_t shots_ = 0;
};

#endif /* INC_LAUNCH_H_ */
