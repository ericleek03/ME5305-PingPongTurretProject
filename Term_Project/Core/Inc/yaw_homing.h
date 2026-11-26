/*
 * yaw_homing.h
 *
 *  Created on: Nov 23, 2026
 *      Author: poker
 */

#ifndef INC_YAW_HOMING_H_
#define INC_YAW_HOMING_H_

class YawHoming{

public:
	enum class State {Idle, Seekfast, Backup, Settle, SeekSlow, Zeroed,Done, Fault};

	YawHoming(yawmotor &yaw, Encoder &enc, LimitSwitch &lim);
	void start();
	void update();
	void onLimitIrq();

	State state() const { return state_; }
	const char* stateName() const;
	bool done() const { return state_ == State::Done; }
	uint8_t hits() const { return hit_num_; }
	float hitDeg(uint8_t i) const { return hit_deg_[i]; }


private:
	void enter(State s);
	bool takeHit(float &deg);

	yawmotor &yaw_;
	Encoder &enc_;
	LimitSwitch &lim_;

	volatile State state_ = State::Idle;
	uint32_t t_enter = 0;
	uint8_t hit_num_ = 0;
	float hit_deg_[2] = {0.0f, 0.0f};

	volatile bool irq_flag_ = false; // set by ISR, cleared by update()
	volatile float irq_deg_ = 0.0f;  // encoder angle at the switch edge

};



#endif /* INC_YAW_HOMING_H_ */
