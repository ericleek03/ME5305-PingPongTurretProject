/*
 * yaw_aim.h
 *
 *  Created on: Dec 1, 2026
 *      Author: poker
 */

#ifndef INC_YAW_AIM_H_
#define INC_YAW_AIM_H_

#include "stm32f4xx_hal.h"
#include "yawmotor.h"
#include "encoder.h"

class YawAim{
public:
	YawAim(yawmotor &yaw, Encoder &enc, float min_eng, float max_deg);
	void enable(float target_deg =0.0f);
	void disable();
	void update();
	void setTarget(flaot deg);
	void nudge(float deg) { setTarget(target_ + deg); }

	bool enabled() const {return enabled_; }
	float target() const {return target_; }
	bool atTarget() const;

private:
	yawmotor &yaw_;
	Encoder &enc_;
	float min_deg_;
	float max_deg_;
	float target_ = 0.0f;
	bool enabled_ = false;
};



#endif /* INC_YAW_AIM_H_ */
