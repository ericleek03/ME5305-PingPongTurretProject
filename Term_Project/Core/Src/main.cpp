/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <cstring>
#include <cstdio>
#include "BLDCMotor.h"
#include "Servo.h"
#include "encoder.h"
#include "yawmotor.h"
#include "limit_switch.h"
#include "yaw_homing.h"
#include "BallBeam.h"
#include "launch.h"
#include "yaw_aim.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
<<<<<<< Updated upstream
<<<<<<< Updated upstream
#define AUTO_MODE true
=======
#define AUTO_MODE false
#define ESC_TEST 0   // 1 = ESC bench test at boot instead of the turret, 0 = normal
#define SERVO_TEST 0
#define ENCODER_TEST 0
>>>>>>> Stashed changes
#define SPIN_PCT 20
#define LOAD_MS 1000          // sequence: time at push / at rest per load try
#define LOAD_TRIES 5          // sequence: give up loading after this many pushes
#define AIM_TOL_DEG 2.0f      // sequence: close enough to SHOT_DEG to shoot
#define AIM_TIMEOUT_MS 4000
#define AFTER_SHOT_MS 1000    // keep wheels spinning this long after the shot
#define SHOT_DEG 45.0f       // left, away from LIM_A
=======
#define AUTO_MODE true
#define ESC_TEST 0   // 1 = ESC bench test at boot instead of the turret, 0 = normal
#define NO_YAW	0    // 1 = yaw not used: skip homing, allow firing without it
#define SPIN_PCT 12
#define SWEEP_LEFT_DEG  50.0f    // how far left of center the sweep goes
#define SWEEP_RIGHT_DEG 40.0f    // how far right of center the sweep goes
#define SWEEP_TOL_DEG  2.0f      // close enough to an end to turn around
#define SWEEP_FLIP_MS  2000      // turn around anyway if an end isn't reached in time
#define SWEEP_DWELL_MS 2000      // how long to stay at each end
#define SWEEP_LEFT_DWELL_MS  2000     // hold at the left end
#define SWEEP_RIGHT_DWELL_MS 2000    // hold at the right end
#define SWEEP_START_MS 5000      // hold at center this long after homing before sweeping
#define SWEEP_MID_DWELL_MS 2000  // how long to stay at the middle (ends use SWEEP_DWELL_MS)

>>>>>>> Stashed changes
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_SPI2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
yawmotor yaw(&htim4, YAW_FWD_CHANNEL, YAW_REV_CHANNEL);
<<<<<<< Updated upstream
BLDCMotor Motor1(&htim3, BLDC_CHANNEL_1, 1000, 2000);
BLDCMotor Motor2(&htim3, BLDC_CHANNEL_2, 1000,2000);
BLDCMotor Motor3(&htim3, BLDC_CHANNEL_3, 1000, 2000);
Servo servo(&htim1, SERVO_CHANNEL, 0, 300);
=======
BLDCMotor Motor1(&htim3, BLDC_CHANNEL_1, 1100, 2000);
BLDCMotor Motor2(&htim3, BLDC_CHANNEL_2, 1100,2000);
BLDCMotor Motor3(&htim3, BLDC_CHANNEL_3, 1100, 2000);
Servo servo(&htim1, SERVO_CHANNEL, 0, 180);
>>>>>>> Stashed changes
Encoder encoder(&htim2, ENC_CPR); // for now
LimitSwitch limit(LIM_A_GPIO_Port, LIM_A_Pin,LIM_ACTIVE_LOW);
YawHoming homing(yaw, encoder, limit);
YawAim aim(yaw, encoder, YAW_MIN_DEG, YAW_MAX_DEG);
BallBeam beam(BEAM_FEED_GPIO_Port, BEAM_FEED_Pin, BEAM_ACTIVE_LOW);
FlywheelEncoder mag1(&hspi2, ENC_CS1_GPIO_Port, ENC_CS1_Pin);
FlywheelEncoder mag2(&hspi2, GPIOB, GPIO_PIN_10);   // CS2 = PB10
FlywheelEncoder mag3(&hspi2, ENC_CS3_GPIO_Port, ENC_CS3_Pin);
Launch launch(Motor1, Motor2, Motor3, servo, beam, mag1, mag2, mag3);


volatile bool estop_flag = false;
volatile bool fire_flag = false;
bool auto_mode = AUTO_MODE;

void print(const char *s){
	HAL_UART_Transmit(&huart1, (uint8_t*)s, strlen(s), 100);
}

<<<<<<< Updated upstream
=======

// auto mode: hold at center, then sweep between center - left and center + right, holding at each end
// auto mode: hold at center, then visit right end -> middle -> left end -> middle -> ..., holding at each
float sweep_center = -45.0f;
int sweep_step = 0;              // which stop in SWEEP_STOPS we're heading to
uint32_t sweep_t = 0;
uint32_t sweep_start_t = 0;      // when the sweep was turned on
bool sweep_dwell = false;        // true while holding at a stop

const float SWEEP_STOPS[4] = { SWEEP_RIGHT_DEG, 0.0f, -SWEEP_LEFT_DEG, 0.0f };   // offsets from center
const uint32_t SWEEP_HOLDS[4] = { SWEEP_RIGHT_DWELL_MS, SWEEP_MID_DWELL_MS,
                                  SWEEP_LEFT_DWELL_MS,  SWEEP_MID_DWELL_MS };

void sweep_update(){
	if (!auto_mode || !aim.enabled()) return;
	uint32_t now = HAL_GetTick();

	if (now - sweep_start_t < SWEEP_START_MS){           // hold at center first
		aim.setTarget(sweep_center);
		sweep_t = now;
		return;
	}

	float offset = SWEEP_STOPS[sweep_step];
	float target = sweep_center + offset;
	aim.setTarget(target);

	if (sweep_dwell){                                   // holding at this stop
		uint32_t hold = SWEEP_HOLDS[sweep_step];
		if (now - sweep_t >= hold){
			sweep_dwell = false;
			sweep_step = (sweep_step + 1) % 4;          // next stop
			sweep_t = now;
		}
		return;
	}

	float err = encoder.getAngle() - target;
	if (err < 0) err = -err;
	if (err <= SWEEP_TOL_DEG){                          // reached it: start holding
		sweep_dwell = true;
		sweep_t = now;
	} else if (now - sweep_t >= SWEEP_FLIP_MS){         // can't reach it: move on anyway
		sweep_step = (sweep_step + 1) % 4;
		sweep_t = now;
	}
}

// Key list, printed at startup and by '?'. Only one copy, so the two can't drift apart.
static const char KEYS_HELP[] =
	"\r\n"
	"KEYS:\r\n"
	"	a=arm\r\n"
	"	f=spin up\r\n"
	"	space=shoot (wheels stopped: just pops a ball out)\r\n"
	"	x=stop\r\n"
	"	c=clear jam\r\n"
	"	l/r=aim\r\n"
	"	h=home\r\n"
	"	n=no spin\r\n"
	"	t=topspin\r\n"
	"	b=backspin\r\n"
	"	j=rightspin\r\n"
	"	k=leftspin\r\n"
	"	m=auto/keyboard\r\n"
	"	e=clear E-stop\r\n"
	"	?=reprint key list\r\n";

// Wheels-off "pop": push one ball out without spinning the flywheels.
// Piston goes up for POP_MS, then back down. Only while Launch isn't using
// the servo (IDLE or ARMED); with the wheels at speed, space does a normal fire().
constexpr uint32_t POP_MS = 2000;   // how long the piston stays up
uint32_t pop_start = 0;
bool popping = false;

void pop_ball(){
	Launch::State st = launch.state();
	if (popping || (st != Launch::State::IDLE && st != Launch::State::ARMED)) return;
	servo.write(PUSH_ANGLE);
	pop_start = HAL_GetTick();
	popping = true;
	print("pop (wheels stopped)\r\n");
}

void pop_update(){   // call every loop pass: brings the piston back down after POP_MS
	if (popping && HAL_GetTick() - pop_start >= POP_MS){
		servo.write(REST_ANGLE);
		popping = false;
	}
}

>>>>>>> Stashed changes
uint8_t read_key(){
	uint8_t c;
	if (HAL_UART_Receive(&huart1, &c, 1, 0) == HAL_OK) return c;
	return 0;
}

bool estop_pressed(){

	bool high = HAL_GPIO_ReadPin(E_STOP_SENSE_GPIO_Port, E_STOP_SENSE_Pin) == GPIO_PIN_SET;
	return ESTOP_ACTIVE_HIGH ? high : !high; // return true if high return false if not high
}


// keep all motors off for now
void safe_outputs(){
	__HAL_TIM_SET_COMPARE(&htim3, BLDC_CHANNEL_1, 1000);
	__HAL_TIM_SET_COMPARE(&htim3, BLDC_CHANNEL_2, 1000);
	__HAL_TIM_SET_COMPARE(&htim3, BLDC_CHANNEL_3, 1000);
	__HAL_TIM_SET_COMPARE(&htim4, YAW_FWD_CHANNEL, 0);
	__HAL_TIM_SET_COMPARE(&htim4, YAW_REV_CHANNEL, 0);
}
<<<<<<< Updated upstream
=======

// move 1 deg every 5 ms instead of jumping
// move step_deg every 5 ms instead of jumping
void slow_move(int from, int to, int step_deg){
	int step = (to > from) ? step_deg : -step_deg;
	for (int a = from; (step > 0) ? (a < to) : (a > to); a += step){
		servo.write(a);
		HAL_Delay(5);
	}
	servo.write(to);
}



#if SERVO_TEST
// servo push test: rest -> push -> rest every second, flywheels stay off
void servo_test(){
	servo.start();
	slow_move(REST_ANGLE, PUSH_ANGLE,3);
	print("\r\nSERVO TEST\r\n");
	HAL_Delay(1000);

	char s[48];
	while (1){
		if (estop_pressed()){             // hold at rest while e-stop is on
			servo.write(REST_ANGLE);
			continue;
		}
		slow_move(REST_ANGLE, PUSH_ANGLE,1);
		HAL_Delay(3000);
		snprintf(s, sizeof(s), "push %d  beam %s\r\n", servo.getAngle(), beam.blocked() ? "blocked" : "clear");
		print(s);

		slow_move(PUSH_ANGLE, REST_ANGLE,1);
		HAL_Delay(3000);
		snprintf(s, sizeof(s), "rest %d  beam %s\r\n", servo.getAngle(), beam.blocked() ? "blocked" : "clear");
		print(s);
	}
}
#endif

#if ESC_TEST
// ---------------- ESC bench test (ESC_TEST 1 in main.cpp) ----------------
// Spins ONE flywheel at a time, slowly, from the PuTTY console.
// No homing, no yaw, no Launch state machine. Throttle capped at ESC_TEST_MAX.
// Keys: 1/2/3 = select motor (stops all first), + = up 1 %, - = down 1 %,
//       0 or space = stop all. Prints throttle, pulse width and supply voltage.
constexpr int ESC_TEST_MAX = 25;          // % cap for this test

// VIN_SENSE (PA4, ADC1 IN4): divider gives VIN / 6 at the pin. Returns mV (0 = read failed).
uint32_t read_vin_mv(){
	HAL_ADC_Start(&hadc1);
	if (HAL_ADC_PollForConversion(&hadc1, 2) != HAL_OK) return 0;
	uint32_t counts = HAL_ADC_GetValue(&hadc1);    // 0..4095 for 0..3.3 V
	return counts * 3300UL * 6UL / 4095UL;
}


void esc_test(){
	BLDCMotor* m[3] = {&Motor1, &Motor2, &Motor3};
	int sel = 0;                  // selected motor (0,1,2 = motor 1,2,3)
	int pct = 0;                  // its throttle in %
	uint32_t vin_min = 99999;     // lowest VIN since the last print (shows sag)
	char buf[100];

	auto all_stop = [&](){ for (int i = 0; i < 3; i++) m[i]->setThrottle(0); pct = 0; };
	all_stop();                   // 1000 us on all three = ESCs can arm

	print("\r\nESC TEST: hold 0 % for 3 s so the ESCs arm (listen for beeps)\r\n");
	uint32_t t0 = HAL_GetTick();
	while (HAL_GetTick() - t0 < 3000){ if (estop_pressed()) all_stop(); }
	print("Keys: 1/2/3 select motor, + up 1%, - down 1%, 0 stop all\r\n");

	uint32_t t_print = 0, t_adc = 0;
	while (1){
		uint32_t now = HAL_GetTick();

		if (estop_pressed() && pct != 0){          // E-stop: drop to 0 % right away
			all_stop();
			print("E-STOP: all stopped\r\n");
		}
		if (now - t_adc >= 20){                    // sample VIN every 20 ms, keep the lowest
			t_adc = now;
			uint32_t v = read_vin_mv();
			if (v != 0 && v < vin_min) vin_min = v;
		}

		uint8_t c = read_key();
		bool changed = true;
		switch (c){
		case '1': case '2': case '3': all_stop(); sel = c - '1'; break;
		case '+': case '=':
			if (!estop_pressed() && pct < ESC_TEST_MAX) pct++;
			m[sel]->setThrottle((uint8_t)pct);
			break;
		case '-': case '_':
			if (pct > 0) pct--;
			m[sel]->setThrottle((uint8_t)pct);
			break;
		case '0': case ' ': all_stop(); break;
		default: changed = false; break;
		}

		if (changed || now - t_print >= 1000){     // print on every key, else once a second
			t_print = now;
			snprintf(buf, sizeof buf, "motor %d  %2d %%  %4d us  VIN %5lu mV  (min %5lu mV)%s\r\n",
			         sel + 1, pct, pct ? 1100 + pct * 9 : 1000,
			         (unsigned long)read_vin_mv(), (unsigned long)vin_min,
			         estop_pressed() ? "  E-STOP" : "");
			print(buf);
			vin_min = 99999;
		}
	}
}
#endif


#if ENCODER_TEST
// yaw encoder test: jog the yaw motor and print the angle
// keys: f = jog forward, b = jog backward, space = stop, z = zero the angle
// motor is off between jogs, so you can also turn the turret by hand
constexpr uint32_t JOG_MS = 300;      // how long one jog runs

void encoder_test(){
	yaw.init();
	yaw.Motor_Enable();
	encoder.enable();
	encoder.setAngle(0.0f);
	limit.init();
	print("\r\nENCODER TEST: f=fwd b=back space=stop z=zero\r\n");

	char s[64];
	int dir = 0;                      // +1 fwd, -1 back, 0 stopped
	uint32_t t_jog = 0, t_print = 0;
	while (1){
		uint32_t now = HAL_GetTick();
		limit.read();

		uint8_t c = read_key();
		if (c == 'f'){ dir = 1;  t_jog = now; }
		if (c == 'b'){ dir = -1; t_jog = now; }
		if (c == ' '){ dir = 0; }
		if (c == 'z'){ encoder.setAngle(0.0f); print("zeroed\r\n"); }

		if (estop_pressed()) dir = 0;
		if (dir == 1 && limit.get()) dir = 0;      // + is toward LIM_A, stop at the switch
		if (now - t_jog >= JOG_MS) dir = 0;        // jog is over
		yaw.Motor_SetDutyCycle((int8_t)(dir * YAW_PCT));

		if (c || now - t_print >= 250){            // print on every key, else 4x a second
			t_print = now;
			int a = (int)(encoder.getAngle() * 100.0f);   // hundredths, printf has no %f here
			int u = (a < 0) ? -a : a;
			snprintf(s, sizeof(s), "count %7ld  angle %s%d.%02d deg  %s%s\r\n",
			         (long)encoder.getCount(), a < 0 ? "-" : "", u / 100, u % 100,
			         dir > 0 ? "FWD" : dir < 0 ? "BACK" : "stop",
			         limit.get() ? "  LIM_A" : "");
			print(s);
		}
	}
}
#endif

enum class Seq {IDLE, HOME, LOAD, SPIN, AIM, SHOOT, DONE};
Seq seq = Seq::IDLE;
uint32_t seq_t = 0;          // when the current step (or load try) started
int load_tries = 0;
uint32_t shots_before = 0;

void seq_start(){
	if (seq != Seq::IDLE) return;
	seq = Seq::HOME;
	print("seq: start\r\n");
}

void seq_stop(){             // abort: servo to rest, wheels off, yaw back to center
	if (seq == Seq::IDLE) return;
	servo.write(REST_ANGLE);
	launch.stopWheels();
	aim.setTarget(0.0f);
	seq = Seq::IDLE;
	print("seq: stopped\r\n");
}

void seq_update(){           // call every loop pass
	uint32_t now = HAL_GetTick();
	switch (seq){
	case Seq::IDLE: break;

	case Seq::HOME:          // wait for homing to finish
		if (homing.done()){
			beam.clear();
			slow_move(servo.getAngle(), PUSH_ANGLE, 3);
			load_tries = 1;
			seq_t = HAL_GetTick();
			seq = Seq::LOAD;
			print("seq: loading\r\n");
		}
		break;

	case Seq::LOAD:          // push until the beam sees a ball, retry a few times
		if (beam.takeBreak() || beam.blocked()){
			servo.write(REST_ANGLE);
			if (launch.state() == Launch::State::IDLE) launch.arm();
			seq = Seq::SPIN;
			print("seq: ball loaded, spinning up\r\n");
		} else if (now - seq_t >= LOAD_MS){
			if (servo.getAngle() == PUSH_ANGLE){
				servo.write(REST_ANGLE);             // no ball yet, go back down
			} else if (load_tries >= LOAD_TRIES){
				print("seq: no ball\r\n");
				seq_stop();
			} else {
				slow_move(REST_ANGLE, PUSH_ANGLE, 3); // try again
				load_tries++;
			}
			seq_t = HAL_GetTick();
		}
		break;

	case Seq::SPIN:          // arm, then ramp the flywheels up
		if (launch.state() == Launch::State::ARMED) launch.spinUp();
		if (launch.state() == Launch::State::READY){
			aim.setTarget(SHOT_DEG);
			seq_t = now;
			seq = Seq::AIM;
			print("seq: aiming\r\n");
		} else if (launch.state() == Launch::State::WHEEL_FAULT){
			print("seq: wheel fault\r\n");
			seq_stop();
		}
		break;

	case Seq::AIM: {         // wait until yaw reaches the shot angle
		float err = encoder.getAngle() - aim.target();
		if (err < 0) err = -err;                  // absolute value
		if (err <= AIM_TOL_DEG){
			shots_before = launch.shots();
			launch.fire();
			seq_t = now;
			seq = Seq::SHOOT;
			print("seq: shoot\r\n");
		} else if (now - seq_t >= AIM_TIMEOUT_MS){
			print("seq: aim timeout\r\n");
			seq_stop();
		}
		break;
	}

	case Seq::SHOOT:         // wait for the beam to count the shot
		if (launch.state() == Launch::State::READY) launch.fire();   // fire didn't take, try again
		if (launch.shots() != shots_before){
			seq_t = now;
			seq = Seq::DONE;
		} else if (launch.state() == Launch::State::JAM){
			print("seq: jam\r\n");
			seq_stop();
		}
		break;

	case Seq::DONE:          // let the ball clear the wheels, then stop and recenter
		if (now - seq_t >= AFTER_SHOT_MS){
			launch.stopWheels();
			aim.setTarget(0.0f);
			seq = Seq::IDLE;
			print("seq: done\r\n");
		}
		break;
	}
}


>>>>>>> Stashed changes
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */
  // initialization
   launch.init();
<<<<<<< Updated upstream
=======
#if SERVO_TEST
   servo_test();   // never returns, flywheels and yaw stay off
#endif
#if ESC_TEST
   esc_test();   // never returns, so homing and the normal loop don't run (yaw won't move)
#endif
#if ENCODER_TEST
   encoder_test();  // never returns
#endif
>>>>>>> Stashed changes
   launch.setThrottle(FLYWHEEL_PCT);
   limit.init();
   //homing.start();
   print(auto_mode ? "\r\nAUTO: press the fire button to shoot\r\n"
                     : "\r\nKEYS: a=arm f=spin up space=shoot x=stop l/r=aim h=home n=no spin t=topspin b=backspin j=rightspin k=leftspin\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  if (estop_pressed()) estop_flag = true; //set eflag
<<<<<<< Updated upstream
	  	 	  if (estop_flag){
	  	 		  safe_outputs();
	  	 		  seq_stop();                       // cancel the sequence
	  	 		 static uint32_t t = 0;
	  	 		 		  if (HAL_GetTick() - t > 1000) {   // once a second
	  	 		 			  t = HAL_GetTick();
	  	 		 			  print("E-STOP active, press e to reset\r\n");
	  	 		 		  }
	  	 		  if (read_key() == 'e' && !estop_pressed()){ // keep flag as false
	  	 			  estop_flag = false;
	  	 			  launch.stopWheels();
	  	 			  aim.disable();
	  	 			  homing.start();
	  	 			  print("E-stop reset, homing\r\n");
	  	 		  }
	  	 		  continue;
	  	 	  }
=======
	  if (estop_flag){
		  safe_outputs();
		  if (estop_pressed()) fire_flag = false;        // ignore fire presses while the e-stop is still pressed

		  static uint32_t t = 0;
		  if (HAL_GetTick() - t > 1000){                 // once a second
			  t = HAL_GetTick();
			  print(estop_pressed() ? "E-STOP active: release it, then press fire to home\r\n"
			                        : "E-STOP released: press fire to home\r\n");
		  }

		  // reset: e-stop released AND fire button pressed (or 'e' in PuTTY)
		  if (!estop_pressed() && (fire_flag || read_key() == 'e')){
			  fire_flag = false;                         // this press only resets, it doesn't fire
			  estop_flag = false;
			  launch.stopWheels();
			  aim.disable();
#if !NO_YAW
			  homing.start();
#endif
			  print("E-stop reset, homing\r\n");
		  }
		  continue;

	  	 	 }
>>>>>>> Stashed changes

	  	 	  uint8_t c = read_key();
	  		  if (c) {                       // echo the key back to PuTTY
	  			  char s[4] = {(char)c, '\r', '\n', 0};
	  			  print(s);
	  		  }
	  	 	  if (c=='m'){ // read key from putty
	  	 		  auto_mode = !auto_mode;
	  	 		  print(auto_mode ? "AUTO mode \r\n" : "KEYBOARD mode \r\n");

	  	 	  }
	  	 	 if (c == 'g') seq_start();          // run the whole sequence (both modes)
	  	     if (c == 'x') seq_stop();

	  	 	  if(!auto_mode) {
	  	 		 switch(c){
	  	 		 case 'a': launch.arm(); break;
	  	 		 case 'f': launch.spinUp(); break;
	  	 		 case ' ': if (homing.done()) launch.fire(); break;
	  	 		 case 'x': launch.stopWheels(); break;
	  	 		 case 'c': launch.clearJam(); break;
	  	 		 case 'l': aim.nudge(-AIM_STEP_DEG); break;
	  	 		 case 'r': aim.nudge(AIM_STEP_DEG); break;
	  	 		 case 'h': aim.disable(); homing.start(); break;
	  	 		 case 'n': launch.setSpin(0,0,0);  print("no spin\r\n"); break; //neutral
<<<<<<< Updated upstream
	  	 		 case 't': launch.setSpin(SPIN_PCT, -SPIN_PCT/2, -SPIN_PCT/2); print("topspin\r\n"); break;
	  	 		 case 'b': launch.setSpin(-SPIN_PCT, -SPIN_PCT/2, -SPIN_PCT/2); print("backspin\r\n"); break;
	  	 		 case 'j': launch.setSpin(0, SPIN_PCT, -SPIN_PCT); print("side spin right\r\n");break;
	  	 		 case 'k': launch.setSpin(0, -SPIN_PCT, SPIN_PCT); print("side spin left\r\n");break;
=======
	  	 		 case 't': launch.setSpin(SPIN_PCT, 0, 0); print("topspin\r\n"); break;
	  	 		 case 'b': launch.setSpin(0, SPIN_PCT, SPIN_PCT); print("backspin\r\n"); break;
	  	 		 case 'j': launch.setSpin(0, SPIN_PCT, 0); print("side spin right\r\n");break;
	  	 		 case 'k': launch.setSpin(0, 0, SPIN_PCT); print("side spin left\r\n");break;
	  	 		 case '?': print(KEYS_HELP); break;
>>>>>>> Stashed changes
	  	 		 }
	  	 	  } else if (fire_flag){             // auto: fire button runs the whole sequence
	  	 		  fire_flag = false;
	  	 		  seq_start();
	  	 	  }
	  	 	  //auto sequence
<<<<<<< Updated upstream
	  	 	//auto sequence
	  	    homing.update();
	  	 	if (homing.done() && !aim.enabled()) aim.enable(0.0f);
	  	 	aim.update();
	  	 	launch.update();
	  	 	seq_update();

	  	 	static Launch::State last = Launch::State::IDLE;
	  	 	if (launch.state() != last){
	  	 	last = launch.state();
	  	 	print(launch.stateName());
	  	 	print("\r\n");
	  	 		  	 	  }
	  	 	static YawHoming::State hlast = YawHoming::State::IDLE;
	  	    if (homing.state() != hlast){
	  	 	hlast = homing.state();
	  	 	print("homing: ");
	  	 	print(homing.stateName());
	  	 	print("\r\n");}

	  		  // homing sequence
	  		  //start feeding balls up. make sure number of ball is counted to a certain number of balls, probably 7 balls until it shoots
	  		  //beam is broken start arming and spinning up flywheel one at a time
	  		  //yaw turns left 45 deg and shoots ball
=======
	  	 	  homing.update();
	  		  if (homing.done() && !aim.enabled()){
	  			  sweep_center = encoder.getAngle();          // sweep around where homing parked it
	  			  sweep_step = 0;                             // first stop after the delay: right end                              // first move after the delay: right (-1 = left)
	  			  sweep_dwell = false;
	  			  sweep_start_t = HAL_GetTick();              // start the hold-at-center delay
	  			  sweep_t = HAL_GetTick();
	  			  aim.enable(sweep_center);
	  		  }
	  		  sweep_update();

	  	 	  aim.update();
	  	 	  launch.update();

	  	 	  static Launch::State last = Launch::State::IDLE;
	  	 	  if (launch.state() != last){
	  	 		  last = launch.state();
	  	 		  print(launch.stateName());
	  	 		  print("\r\n");
	  	 	  }
			  static YawHoming::State hlast = YawHoming::State::IDLE;
			  if (homing.state() != hlast){
				  hlast = homing.state();
				  char s[64];
				  int a = (int)(encoder.getAngle() * 10.0f);
				  int u = (a < 0) ? -a : a;
				  snprintf(s, sizeof(s), "homing: %s  angle %s%d.%d\r\n",
				           homing.stateName(), a < 0 ? "-" : "", u / 10, u % 10);
				  print(s);
				  if (homing.state() == YawHoming::State::FAULT){     // show why it faulted
				  					  int f = (int)(homing.firstHit() * 10.0f);
				  					  int s2 = (int)(homing.secondHit() * 10.0f);
				  					  snprintf(s, sizeof(s), "  first %d.%d  second %d.%d  irq %d\r\n",
				  					           f / 10, f % 10, s2 / 10, s2 % 10, homing.hitFromIrq() ? 1 : 0);
				  					  print(s);
				  				  }

			  }
>>>>>>> Stashed changes


	    }

  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 95;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 19999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_FALLING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 95;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 4799;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 4;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ENC_CS3_GPIO_Port, ENC_CS3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10|ENC_CS1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : BTN_START_GPIO_EXTI0_Pin E_STOP_SENSE_Pin */
  GPIO_InitStruct.Pin = BTN_START_GPIO_EXTI0_Pin|E_STOP_SENSE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : LIM_A_Pin BEAM_FEED_Pin */
  GPIO_InitStruct.Pin = LIM_A_Pin|BEAM_FEED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : LIM_B_Pin */
  GPIO_InitStruct.Pin = LIM_B_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(LIM_B_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ENC_CS3_Pin */
  GPIO_InitStruct.Pin = ENC_CS3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ENC_CS3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PB10 ENC_CS1_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_10|ENC_CS1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	if (GPIO_Pin == E_STOP_SENSE_Pin && estop_pressed()){
		estop_flag = true;
		safe_outputs();
	}
	if (GPIO_Pin == BTN_START_GPIO_EXTI0_Pin) fire_flag = true;
	if (GPIO_Pin == LIM_A_Pin) homing.onLimitIrq();
	if (GPIO_Pin == BEAM_FEED_Pin) beam.onIrq();
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
