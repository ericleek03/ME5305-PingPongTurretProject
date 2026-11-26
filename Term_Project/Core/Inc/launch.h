/*
 * firing.h
 *
 *  Created on: Nov 25, 2026
 *      Author: poker
 */

#ifndef INC_LAUNCH_H_
#define INC_LAUNCH_H_

class Launch{
public:
	enum class State { IDLE, ARMING, ARMED,LOADED, FEED, RETURN, JAM};
	Launch(BLDCMotor &m1, BLDCMotor &m2, BLDCMotor &m3,  Servo &servo, BallBeam &beam);
	void init();
	void update();

	bool arm();
	bool spinUp();
	bool fire();
	bool stopWheels();
	void setThrottle(int pct);

	State state() const { return state_; }
	const char* stateName() const;
	bool ready() const { return state_ == State::Ready;}
	uint8_t throttle(int pct); // target flywheel speed
	uint8_t throttleNow() const {return cmd_;}
	uint32_t shots() const { return shots_;}

private:
	void enter(State s);
	void applyThrottle(uint8_t pct);
	Servo &servo_;
	BLDCMotor &motor1_;
	BLDCMotor &motor2_;
	BLDCMotor &motor3_;
	BallBeam &beam_;
	State state_ = State::Disarmed;
	uint32_t t_enter_ = 0;
	uint32_t t_step_ = 0;
	uint8_t target_ = 60;
	uint8_t cmd_ = 0;
	uint32_t shots_ = 0;

};



#endif /* INC_LAUNCH_H_ */
