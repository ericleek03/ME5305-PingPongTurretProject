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
#define AUTO_MODE false
#define ESC_TEST 0   // 1 = ESC bench test at boot instead of the turret, 0 = normal
#define NO_YAW	1    // 1 = yaw not used: skip homing, allow firing without it
#define SPIN_PCT 20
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
BLDCMotor Motor1(&htim3, BLDC_CHANNEL_1, 1100, 2000);
BLDCMotor Motor2(&htim3, BLDC_CHANNEL_2, 1100,2000);
BLDCMotor Motor3(&htim3, BLDC_CHANNEL_3, 1100, 2000);
Servo servo(&htim1, SERVO_CHANNEL, 0, 300);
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
#if ESC_TEST
   esc_test();   // never returns, so homing and the normal loop don't run (yaw won't move)
#endif
   launch.setThrottle(FLYWHEEL_PCT);
   limit.init();
#if !NO_YAW
   homing.start();
#endif
   print(auto_mode ? "\r\nAUTO: press the fire button to shoot\r\n" : KEYS_HELP);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  pop_update();   // finish a wheels-off pop (runs even during E-stop)
	  if (estop_pressed()) estop_flag = true; //set eflag
	  	 	  if (estop_flag){
	  	 		  safe_outputs();
	  	 		 static uint32_t t = 0;
	  	 		 		  if (HAL_GetTick() - t > 1000) {   // once a second
	  	 		 			  t = HAL_GetTick();
	  	 		 			  print("E-STOP active, press e to reset\r\n");
	  	 		 		  }
	  	 		  if (read_key() == 'e' && !estop_pressed()){ // keep flag as false
	  	 			  estop_flag = false;
	  	 			  launch.stopWheels();
	  	 			  aim.disable();
					# if !NO_YAW
	  	 			  homing.start();
					#endif
	  	 			  print("E-stop reset, homing\r\n");
	  	 		  }
	  	 		  continue;
	  	 	  }

	  	 	  uint8_t c = read_key();
	  		  if (c) {                       // echo the key back to PuTTY
	  			  char s[4] = {(char)c, '\r', '\n', 0};
	  			  print(s);
	  		  }
	  	 	  if (c=='m'){ // read key from putty
	  	 		  auto_mode = !auto_mode;
	  	 		  print(auto_mode ? "AUTO mode \r\n" : "KEYBOARD mode \r\n");

	  	 	  }

	  	 	  if(!auto_mode) {
	  	 		 switch(c){
	  	 		 case 'a': launch.arm(); break;
	  	 		 case 'f': launch.spinUp(); break;
	  	 		 case ' ':
	  	 			 if (launch.state() == Launch::State::READY){
	  	 				 if (homing.done() || NO_YAW) launch.fire();   // wheels at speed: normal shot
	  	 			 } else {
	  	 				 pop_ball();                                   // wheels stopped: just push a ball out
	  	 			 }
	  	 			 break;
	  	 		 case 'x': launch.stopWheels(); break;
	  	 		 case 'c': launch.clearJam(); break;
	  	 		 case 'l': aim.nudge(-AIM_STEP_DEG); break;
	  	 		 case 'r': aim.nudge(AIM_STEP_DEG); break;
	  	 		 case 'h': aim.disable(); homing.start(); break;
	  	 		 case 'n': launch.setSpin(0,0,0);  print("no spin\r\n"); break; //neutral
	  	 		 case 't': launch.setSpin(SPIN_PCT, -SPIN_PCT/2, -SPIN_PCT/2); print("topspin\r\n"); break;
	  	 		 case 'b': launch.setSpin(-SPIN_PCT, -SPIN_PCT/2, -SPIN_PCT/2); print("backspin\r\n"); break;
	  	 		 case 'j': launch.setSpin(0, SPIN_PCT, -SPIN_PCT); print("side spin right\r\n");break;
	  	 		 case 'k': launch.setSpin(0, -SPIN_PCT, SPIN_PCT); print("side spin left\r\n");break;
	  	 		 case '?': print(KEYS_HELP); break;
	  	 		 }
	  	 	  } else if (homing.done() || NO_YAW){
	  	 		  if (launch.state() == Launch::State::IDLE) launch.arm();
	  	 		  if (launch.state() == Launch::State::ARMED) launch.spinUp();
	  	 		  if (fire_flag){
	  	 			  fire_flag = false;
	  	 			  if (launch.state() == Launch::State::READY) launch.fire();
	  	 			  if (launch.state() == Launch::State::JAM) launch.clearJam();
	  	 		  }
	  	 	  }
	  	 	  //auto sequence
	  	 	  homing.update();
	  	 	  if (homing.done() && !aim.enabled()) aim.enable(0.0f);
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
	  		  	  print("homing: ");
	  		  	  print(homing.stateName());
	  		  	  print("\r\n");}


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
