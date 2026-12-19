

# ME 5305 · Ping Pong Turret

**Source code and hardware files:** [github.com/ericleek03/ME5305-PingPongTurretProject](https://github.com/ericleek03/ME5305-PingPongTurretProject)
&nbsp;·&nbsp; [← Portfolio home]({{ '/' | relative_url }})

Group project for ME 5305 (Mechatronics 3), Cal Poly, Fall 2026 · Michael Duperly and Eric Lee

<!-- TODO: replace with your main demo clip (see "Demonstration videos" below for the embed options) -->
<video controls width="100%" poster="{{ '/assets/img/turret-photo.jpg' | relative_url }}">
  <source src="{{ '/assets/video/demo-auto-mode.mp4' | relative_url }}" type="video/mp4">
</video>
*Auto mode at the final demonstration: home, spin up, then one ball per press of the fire button while the turret sweeps.*

---

## Contents

1. [Problem and system design](#1-problem-and-system-design)
2. [Theory and implementation](#2-theory-and-implementation)
3. [Bring-up and test evidence](#3-bring-up-and-test-evidence)
4. [Demonstration videos](#4-demonstration-videos)
5. [Results, limitations, and hindsight](#5-results-limitations-and-hindsight)

---

## 1. Problem and system design

### The problem

A ping-pong ball launcher has to aim in different directions, bring the ball up to a controlled speed and spin, and feed exactly one ball at a time without stalling the launcher. Our turret does this on a custom STM32F411 board with no blocking code, so the operator can stop everything at any moment with an E-stop.


'''CAD IMAGE OF ASSEMBLY'''



### Overall design

![System block diagram]({{ '/assets/img/block-diagram.svg' | relative_url }})
*Figure 1. System block diagram as demonstrated. Pin names match `main.h`.*

| Subsystem | Hardware | Driven by | Firmware class |
| --- | --- | --- | --- |
| Launcher | 3 × RS2205 2300 KV BLDC + ESCs | TIM3 CH1–3, 50 Hz, 1100–2000 µs | `BLDCMotor`, `Launch` |
| Wheel speed | 3 × AS5047P magnetic encoders | SPI2, one chip-select each | `FlywheelEncoder` |
| Yaw axis | Pittman PG6712A077-R3 16:1 gearmotor, H-bridge | TIM4, 20 kHz PWM | `yawmotor`, `YawAim` |
| Yaw position | Motor quadrature encoder (8192 counts/output rev) | TIM2 encoder mode | `Encoder` |
| Homing | Limit switch A at +45° (active low, EXTI) | PA2 | `LimitSwitch`, `YawHoming` |
| Feed | SG90 servo driving a crank up a vertical tube | TIM1 CH1, 50 Hz, 500–2500 µs | `Servo`, `Launch` |
| Ball sensor | SEN05003 IR break beam (active low, 10 kΩ pull-up) | PA5 | `BallBeam` |
| Operator | Fire button (PA0), E-stop (PA1), UART terminal | EXTI, USART1 | `main.cpp` |

### System Design

The mechanical turret puts the three flywheels around the end of the barrel, on top of a platform. The servo crank sits at the bottom of a vertical feed tube and pushes one ball up into the spinning wheels.

The electronics split into a high-current side and a logic side. The main supply feeds the three ESCs and the yaw H-bridge directly. A 3.3 V rail on the PCB powers the MCU, encoders, and sensors. A divider brings VIN down by 6× into ADC1 so the firmware can log supply sag while the motors spin up.

The firmware is a single cooperative main loop. Each subsystem is a C++ class with an `update()` method that checks the time with `HAL_GetTick()`, does at most one small step, and returns. Interrupts only set flags or latch a value. The fire button sets `fire_flag`, the E-stop forces the outputs safe, and limit switch A captures the encoder angle at the instant it closes.


### PCB Design 

<embed src="images/Schematic Rev 1F.pdf" width="100%" height="600px" type="application/pdf">

**Auto-mode operating sequence (what the demo runs):**

1. Power on. The ESCs arm at the 1100 µs floor.
2. Yaw homes against limit switch A with two touches, then drives to the center position.
3. The flywheels ramp up one wheel at a time to the target throttle.
4. After 5 s at center, the turret starts sweeping between fixed stops around center (right end → middle → left end → middle), holding 2 s at each.
5. Each press of the fire button commands one servo push, which launches one ball.
6. The balls are manually fed into the tube.
7. E-stop at any time cuts all motors. To recover, release the E-stop and press fire, which re-homes.

A keyboard mode (toggle with `m` over UART at 115200 baud) exposes each step individually for testing: `a` arm, `f` spin up, space fire, `l`/`r` aim, `h` home, `t`/`b`/`j`/`k` spin presets, `x` stop.

---

## 2. Theory and implementation

### Clock and timer plan

The board runs from an 8 MHz crystal (confirmed on the PCB at bring-up). The PLL multiplies it to a 96 MHz system clock (M = 8, N = 192, P = 2), and every timer below runs at 96 MHz.

| Timer | Prescaler | Period | Result | Why |
| --- | --- | --- | --- | --- |
| TIM3 (ESCs) | 95 | 19 999 | 1 µs tick, 50 Hz | Compare value is the pulse width in µs, so no conversion math |
| TIM1 (servo) | 95 | 19 999 | 1 µs tick, 50 Hz | Same standard RC-servo frame |
| TIM4 (yaw) | 0 | 4 799 | 20 kHz | Above hearing, fine duty steps (4800 counts) |
| TIM2 (yaw enc.) | 0 | 2³²−1 | 32-bit counter | Never wraps during a session |

Choosing a 1 MHz tick for the RC outputs is what keeps the drivers short. `BLDCMotor::setThrottle()` maps percent straight to microseconds:

```cpp
uint16_t pulse = _minPulse + ((uint32_t)percent * (_maxPulse - _minPulse)) / 100;
__HAL_TIM_SET_COMPARE(_htim, _channel, pulse);   // TIM3 ticks are 1 us
```

### Launcher: ramping to protect the supply

Each RS2205 can pull a large current if its throttle jumps (a big step can draw 20–35 A per motor), and starting all three at once multiplies that load on the supply. The final `Launch` state machine ramps **one wheel at a time**, 1 % every 100 ms, with a 1 s gap before starting the next wheel:

```cpp
int i = 0;
while (i < 3 && out_[i] == wheelGoal(i)) i++;   // first wheel not at its goal yet
if (i < 3){
    // step out_[i] by at most RAMP_STEP toward its goal ...
    motor_[i]->setThrottle(out_[i]);
    if (out_[i] == goal) next_wheel_t_ = now + WHEEL_GAP_MS;   // pause before the next wheel
}
```

Spin comes from running the wheels at different speeds. A spin preset adds an offset to one or two wheels, and every wheel goal is clamped between `MIN_RUN` (12 %, the lowest throttle all three motors start reliably at) and `MAX_WHEEL` (60 %). The offsets go through the same ramp, so changing spin never steps a motor's throttle abruptly.

The ESC pulse range is 1100–2000 µs. 1100 µs is the "stopped" floor the ESCs arm at, and the minimum firing throttle keeps the wheels well above stall.

### Flywheel speed sensing (AS5047P)

To gate firing on real wheel speed, each flywheel shaft has a magnet over an AS5047P 14-bit magnetic encoder (16 384 counts per turn). Speed is the change in angle over a 50-sample window:

```cpp
int32_t d = a - last_;                        // how far it turned since the last read
if (d >  COUNTS_REV / 2) d -= COUNTS_REV;     // passed 0 going backwards
if (d < -COUNTS_REV / 2) d += COUNTS_REV;     // passed 0 going forwards
counts_ += d;
```

Two design constraints come out of this method:

* **Sample rate sets the top speed.** The unwrap step can only tell direction if the wheel turns less than half a revolution between samples. At 1 kHz, it is 30 000 rpm. The motor at 2300 KV can exceed that at full throttle on a high-voltage pack, which is the reason the wheel throttle is capped at 60 %.
* **Robust reads.** Each 16-bit reply is checked for even parity and for the chip's error bit, and a bad read breaks the measurement instead of adding a false jump. The SPI transfer is written at register level with a bounded wait, because `HAL_SPI_TransmitReceive` can hang if it's called from an interrupt.

### Yaw aiming: proportional control with a friction floor

`YawAim` is a proportional controller (Kp = 1.5 %/°, ±1.5° deadband) on the encoder angle. A proportional controller was used because of the simplicity of the system and for quick calibration. The yaw motor required more duty when turning the turret to the left compared to the right. This is due to a mechanical issue in the linkage that controlled the aiming of the turret. 

```cpp
float duty = ENC_SIGN * KP * error;          // + = toward LIM_A, - = left
float min_duty = (duty > 0) ? MIN_FWD         // 70 % toward the switch
               : MIN_LEFT_START + frac * (MIN_LEFT_END - MIN_LEFT_START);  // 85 → 95 % going left
```

### Homing: two touches and coast correction

![Yaw homing state machine]({{ '/assets/img/homing-states.svg' | relative_url }})
*Figure 2. `YawHoming` states. Every state has an exit on timeout, so a stuck axis faults instead of driving forever.*

A single fast touch on a limit switch gives a position that varies with approach speed. `YawHoming` touches the switch twice. The limit-switch interrupt stops the motor and latches the encoder angle at the moment of contact. If the two touches disagree by more than 10°, the routine faults instead of trusting the result. If successful, it sets the encoder to +45° plus however far the stage coasted after the interrupt, so the reference is at the switch and not wherever the stage stopped:

```cpp
float coast = enc_.getAngle() - second_hit_;
enc_.setAngle(HOME_ANGLE_DEG + coast);
```

### Launch state machine

![Launch state machine]({{ '/assets/img/launch-states.svg' | relative_url }})
*Figure 3. `Launch` states. `fire()` is only accepted in READY, so a ball cannot be fed into stopped or still-accelerating wheels.*

Every command (`arm()`, `spinUp()`, `fire()`, …) returns `false` if the current state does not allow it. Both auto mode and keyboard mode go through the same checks. The servo push in FEED is a timed sequence (push for 0.8 s, then return to rest), followed by RETURN, which waits for the wheels to recover before allowing the next shot.

### Safety

* **E-stop** is on an EXTI line. The interrupt immediately writes minimum pulses to every ESC channel and zero duty to the yaw bridge, then sets a flag the main loop holds until the E-stop is released and the fire button is pressed. If the auto sequence is restarted, the homing sequence begins because the yaw could have been pushed by hand while it was stopped.
* **Every motion has a timeout** (homing, spin-up, recovery, centering).
* **Bench-test builds** (`ESC_TEST`, `SERVO_TEST`, `ENCODER_TEST` in `main.cpp`) run one subsystem at boot with a throttle cap, and print VIN and the lowest VIN seen, so the supply sag could be measured before the full system ran.

---

## 3. Bring-up and test evidence

<!-- TODO: fill this section from Lab 10. For each item: photo or plot, test conditions, expected vs. observed. -->

| Test | Conditions | Expected | Observed | What it establishes |
| --- | --- | --- | --- | --- |
| Crystal and clock | Custom PCB, USB/bench power | 8 MHz HSE, 96 MHz SYSCLK | 8 MHz crystal confirmed; UART at 115200 baud correct | Timer math above is valid on the real board |
| 3.3 V rail | TODO | 3.3 V ± 5 % | TODO | Logic supply is in spec |
| ESC PWM | TODO scope on PB4 | 50 Hz, 1100–2000 µs | TODO | ESC signal matches the calibrated range |
| Supply sag | `ESC_TEST`, one motor at a time, up to 25 % | TODO | TODO (VIN and min VIN from log) | Why the wheels ramp one at a time |
| Limit switch, break beam | GPIO read in terminal | Active low | Both read 0 when pressed/blocked | Polarity constants (`LIM_ACTIVE_LOW`, `BEAM_ACTIVE_LOW`) are correct |
| Yaw encoder scale | `ENCODER_TEST`, one full output revolution | 8192 counts | 8192 counts | Angle readings are in true degrees |
| Homing repeatability | TODO: N runs | first/second touch within 10° | TODO (log of `first`/`second` angles) | Homing is repeatable |

<!-- Add photos like this:
![Assembled PCB]({{ '/assets/img/pcb-assembled.jpg' | relative_url }})
*Figure 4. Assembled board, Rev X. Note ... *
-->

---

## 4. Demonstration videos

<!-- TODO: put .mp4 files (under ~25 MB each) in assets/video/, or use unlisted YouTube links:
<iframe width="100%" height="400" src="https://www.youtube.com/embed/VIDEO_ID" title="Turret demo" frameborder="0" allowfullscreen></iframe>
-->

**Video 1: Full auto sequence.** *(the clip at the top of this page)*
Watch for: two touches on the limit switch, the move to center, the three wheels starting one after another, then one ball per fire-button press while the yaw sweeps.

**Video 2: Yaw homing close-up.**
<video controls width="100%"><source src="{{ '/assets/video/homing.mp4' | relative_url }}" type="video/mp4"></video>
Watch for: the fast first touch, the back-off, and the slower second touch. The terminal overlay shows both latched angles.

**Video 3: Spin presets.**
<video controls width="100%"><source src="{{ '/assets/video/spin.mp4' | relative_url }}" type="video/mp4"></video>
Watch for: the ball's path curving with topspin, backspin, and side spin compared with no spin.

**Video 4: E-stop and recovery.**
<video controls width="100%"><source src="{{ '/assets/video/estop.mp4' | relative_url }}" type="video/mp4"></video>
Watch for: all motors stopping the moment the E-stop is pressed, then the re-home after it is released and fire is pressed.

---

## 5. Results, limitations, and hindsight

### What worked

* End-to-end auto sequence on the custom PCB: home → center → staggered spin-up → sweep → fire on button press.
* Two-touch homing with timeout and repeatability checks.
* Staggered flywheel ramp that keeps the supply stable during spin-up.
* E-stop that cuts every motor from the interrupt and recovers by re-homing.

### Limitations that remained

* **Magnetic encoder use.** The encoders intended for closed-loop control of the BLDC motors were not used due to time constraints. If more time had been allotted, we would have implemented them to get accurate measurements of the flywheel motors.  
* **The break beam cannot count shots.** It sits where a waiting ball rests in the tube, so it reads blocked nearly all the time. We changed the feed to a timed servo push rather than waiting for beam edges. The `JAM` state from the original design is no longer entered.
* **The SG90 is marginal for the crank.** The servo that was used did not produce enough torque to lift the ping pong balls without some assistance. The crank shaft mechanism also made it difficult for the servo to properly push the ping pong balls upward. 
* **Yaw needs high duty cycles.** The stage needs 70–95 % duty to move at all, so the effective control range is narrow, and the turret settles to the ±1.5° deadband rather than tracking smoothly. The yaw motor calibration could be more accurate, and a PI controller would better suit the application.
*  **BLDC Motors do not push past 50% throttle.** During speed tests of the BLDC motors, the motors shut down at around 50% throttle. The reason was unknown, but it is most likely due to the motors pulling more current than the PCB can handle. This could also be a reason for one of our ESCs breaking during the testing phase. 

### Future Plans

* Put the break beam just before the flywheels so the sensor can determine if the ball has exited the system and when the next ball is ready. 
* Select a stronger servo that has more torque. An MG90S or a stronger servo would be better. If we decide to keep the crankshaft mechanism continuously running, a DC motor could be a better option. 
* Measure stage friction before choosing the yaw gearmotor. A lower-friction bearing or a higher-ratio drive would let a simple PI controller work at moderate duty.
* Improve the turret feed system to allow the balls to smoothly enter the flywheels.


### Bill of Materials

### Manufacturing Plan


### PCB Dimensions
<embed src="images/PCB Dimensions.pdf" width="100%" height="600px" type="application/pdf">

