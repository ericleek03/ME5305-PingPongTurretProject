# ME5305 Ping Pong Turret Project

**📄 Portfolio project page: [ericleek03.github.io/ME5305-PingPongTurretProject/me5305/](https://ericleek03.github.io/ME5305-PingPongTurretProject/me5305/)**

Group project for ME5305, Mechatronics 3. A custom-designed turret that aims and launches ping-pong balls at different angles and speeds. A yaw motor with an encoder aims the turret; three BLDC flywheel motors launch the ball; and a servo feeds balls into the flywheels. The firmware runs on a custom-designed PCB with an STM32F411CEU6 MCU. 

A turret that aims and launches ping-pong balls at different angles, speeds, and spins. A Pittman gearmotor with an encoder controls yaw, three BLDC flywheels launch the ball, and an SG90 servo crank feeds one ball per shot. The firmware is C++ on a custom PCB with an STM32F411CEU6.

### Contributors: Michael Duperly, Eric Lee

## Repository Layout
```text
Term_Project/
├── Term_Project.ioc/       # CubeMX configuration
├── Core/                   # Main source code
│   ├── Inc/                # Headers for driver classes
│   └── Src/                # Driver implementation & main file
├── Drivers/                # STM32 HAL / CMSIS
├── .gitignore              # Ignored files and build artifacts
├── STM32F411CEUX_FLASH.ld  # Scripts
└── STM32F411CEUX_RAM.ld    # Scripts
```
## Hardware
| Task | Item | 
| :--: | :--: | 
|  MCU | STM32F411CEU6 | 
| Yaw Axis | Pittman PG6712A077-R3 Motor |
| Launcher |  RS2205 2300KV BLDC Motor |
| Feeder | SG90 Servo |
| Calibration | Limit Switch |
| Sensor | SEN05003 IR Break Beam | 

Timers
| Timer | Task | Pins | 
| :---: | :--: | :--: |
| TIM1 | Servo PWM (50 Hz) | PA8|
| TIM2 | Yaw Encoder (encoder mode) | PA15, PB3 |
| TIM3 | ESC PWM | PB4, PB5, PB0, PB1 | 
| TIM4 | Yaw PWM | PB8, PB9 |

## Firmware Class
| Class | File | Function |
| :---: | :--: | :------: | 
| yawmotor | yawmotor.h/cpp | PWM driver for yaw motor: enable, disable, set duty cycle |
| Encoder | encoder.h/cpp | Read encoder count and convert it to an angle using CPR |
| BLDCMotor | BLDCMotor.h/cpp | Arm ESC and set throttle as a percentage or raw pulse width |
| Servo | Servo.h/cpp | Command an angle into a 50 Hz pulse |
| LimitSwitch | limit_switch.h | Read activation, reset | 

## Flashing 
1. Clone the repo
2. File -> Import -> Existing projects into workspace -> select Term_Project folder
3. Project -> Build Project

Download CubeIDE and CubeMX to modify the code and pins.

## Configuration
| Setting | Demo value | Meaning |
| --- | --- | --- |
| `AUTO_MODE` | `true` | Start in auto mode (fire button runs the sequence) |
| `ESC_TEST` / `SERVO_TEST` / `ENCODER_TEST` | `0` | `1` runs that single-subsystem bench test at boot instead of the turret |
| `NO_YAW` | `0` | `1` skips homing and allows firing with the yaw disconnected |
| `CALIBRATE_ESC` | `0` | `1` runs ESC throttle-range calibration at startup |
| `FW_SPEED_CHECK` | `0` | `1` gates READY on measured flywheel speed (AS5047P); `0` uses a timed settle |
| `ENC_CPR` | `8192` | Yaw encoder counts per output revolution |
| `REST_ANGLE` / `PUSH_ANGLE` | `170` / `5` | Servo angles for the feed crank |
| `SPIN_PCT` | `12` | Throttle offset used by the spin presets |

## Running
1. Calibrate the ESCs once.
2. 2. Make sure the E-stop is released.
3. Power the board with a barrel jack adapter power supply. The ESCs arm and the turret begins its homing sequence.
4. **AUTO MODE** the flywheels spin up one at a time and the turret starts sweeping at different angles. Each press of the fire button loads a ball to shoot.
5. **MANUAL MODE** `a` arm, `f` spin up, space fire, `l`/`r` aim, `h` home, `n`/`t`/`b`/`j`/`k` spin presets, `x` stop, `?` key list.
6. **E-stop:** press it to cut all motors. To recover, release it and press the fire button (or `e`). The turret re-homes.





