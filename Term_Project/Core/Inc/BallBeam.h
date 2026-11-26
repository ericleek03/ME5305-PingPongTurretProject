/*
 * BallBeam.h
 *
 *  Created on: Nov 25, 2026
 *      Author: poker
 */

#ifndef INC_BALLBEAM_H_
#define INC_BALLBEAM_H_

class BallBeam{
public:
	BallBeam(GPIO_TypeDef *port, uint16_t pin, bool active_low = true);
	void init();
	void onIrq();
	bool blocked() const; // checks if something is blocking the beam right now
	bool takeBreak();
	void clear();
	uint32_t lastBreakMs() const {return t_break_;}
	uint32_t count() const {return const_;}

private:
	GPIO_TypeDef *port_;
	uint16_t pin_;
	bool active_low_;
	volatile bool flag_ = false;
	volatile uint32_t t_break_ = 0;
	volatile uint32_t count_ = 0;
};




#endif /* INC_BALLBEAM_H_ */
