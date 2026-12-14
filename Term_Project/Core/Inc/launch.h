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
#include "MagEncoder.h"
//
class Launch{
public:
	enum class State {IDLE, ARMING, ARMED, SPIN_UP, READY, FEED, RETURN, JAM, WHEEL_FAULT };

	Launch(BLDCMotor &m1, BLDCMotor &m2, BLDCMotor &m3, Servo &servo, BallBeam &beam, FlywheelEncoder &e1, FlywheelEncoder &e2, FlywheelEncoder &e3);
	void init();    // start PWM, wheels at min pulse, servo at rest
	void update();  // call every main loop pass, never blocks

	// key commands, return false if not allowed in the current state
	bool arm();
	bool spinUp();
	bool fire();
	bool stopWheels();
	bool clearJam();
	void estopHalt(); // if pressed, goes back to ARMED
	void setThrottle(int pct); // target flywheel speed
	void setSpin(int s1, int s2, int s3); // per-wheel offsets (%) from the base throttle, ramped

	State state() const { return state_; }
	const char* stateName() const;
	uint8_t throttle() const {return target_;}
	uint8_t throttleNow() const {return cmd_;}
	uint32_t shots() const {return shots_; }
	float rpm(int wheel) const {return enc_[wheel]->rpm(); }
	int slowWheel() const {return slow_wheel_;}


private:
	void go(State s);            // change state and set motors/servo for it
		void setWheels(uint8_t pct);     // all wheels to pct right now (only used to stop them)
		uint8_t wheelGoal(int i) const;  // target_ + spin_[i], clamped to 0..100
		bool wheelsAtGoal() const;       // every wheel is at its goal (ramp finished)
		void rampStep();                 // move each wheel one RAMP_STEP toward its goal
		bool wheelsSteady();         // every wheel has stopped speeding up
		bool wheelsRecovered();      // every wheel is back near its READY speed after a shot

		int slowestWheel() const;

		BLDCMotor *motor_[3];
		FlywheelEncoder *enc_[3];
		Servo &servo_;
		BallBeam &beam_;

		State state_ = State::IDLE;
		uint32_t t_start_ = 0;       // when this state started
		uint32_t t_check_ = 0;       // last ramp step / steady check
		uint8_t target_ = 60;        // throttle we want (%)
		uint8_t cmd_ = 0;            // base throttle right now, ramps toward target_ (%)
		int8_t spin_[3] = {0, 0, 0}; // spin offset for each wheel (%), set by setSpin()
		uint8_t out_[3] = {0, 0, 0}; // throttle each ESC gets right now (%)
		uint32_t shots_ = 0;
		float ready_rpm_[3] = {0, 0, 0}; // each wheel's speed when it became READY
		float prev_rpm_[3] = {0, 0, 0};  // for the steady check
		uint8_t steady_count_ = 0;
		int slow_wheel_ = -1;
		bool beam_was_blocked_ = false;  // something already in the beam when FEED started
};

#endif /* INC_LAUNCH_H_ */
