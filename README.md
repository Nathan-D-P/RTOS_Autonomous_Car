# ES2_exercice2_V1.1 — Arduino FreeRTOS Autonomous Robot

**Professor:** Daniel Dixneuf  
**Date:** 8 December 2021  
**Platform:** Arduino Mega 2560 | **RTOS:** Arduino FreeRTOS

---

## 1. Project Overview

This firmware drives a two-wheeled differential-drive robot using Arduino FreeRTOS on an Arduino Mega 2560. It manages motor control, odometry, steering, ultrasonic obstacle detection, compass heading, current sensing, and an LCD display — all running as concurrent FreeRTOS tasks.

The three primary goals of this exercise are:

1. Test motor supply via the driver board and validate odometric (pulse) sensors on both drive axes.
2. Test the direction servo motor controlling the two front wheels.
3. Test the ultrasonic servo motor that orients the HC-SR04 distance sensor.

---

## 2. Hardware Requirements

| Component | Model / Type | Notes |
|---|---|---|
| Microcontroller | Arduino Mega 2560 | Required — 4 hardware timers, PWM pins |
| Motor Driver Board | L298N-compatible | Controls 2 DC rear drive motors |
| Drive Motors (x2) | DC motors with encoders | M1 (Left), M2 (Right) |
| Odometric Sensors | Quadrature encoder (A/B) | 360 pulses per motor revolution |
| Direction Servo | Standard servo | Pin A8 — front wheel steering |
| Ultrasonic Servo | Standard servo | Pin A9 — rotates sensor 45°–135° |
| Ultrasonic Sensor | HC-SR04 | Trigger: A13, Echo: A12 |
| Compass | QMC5883L (I2C) | Heading, azimuth, bearing |
| Current Sensor | Adafruit INA219 (I2C) | Voltage, current, watt-hours |
| LCD Display | 16x2 character LCD | Pins 22–28 |

---

## 3. Pin Mapping

### 3.1 Motor Driver

| Signal | Pin | Description |
|---|---|---|
| `Right_PinMotor1` | 13 | Right motor — forward PWM |
| `Right_PinMotor2` | 9 | Right motor — reverse PWM |
| `Right_MotorEn` | 8 | Right motor enable |
| `Left_PinMotor3` | 4 | Left motor — forward PWM |
| `Left_PinMotor4` | 5 | Left motor — reverse PWM |
| `Left_MotorEn` | 6 | Left motor enable |

### 3.2 Odometric Sensors

| Signal | Pin | Description |
|---|---|---|
| `RightMotor_SensorAM1` | 18 | Right encoder channel A (interrupt-capable) |
| `RightMotor_SensorBM1` | 14 | Right encoder channel B (ICP4 — Timer 4) |
| `LeftMotor_SensorAM2` | 19 | Left encoder channel A (interrupt-capable) |
| `LeftMotor_SensorBM2` | 15 | Left encoder channel B (ICP5 — Timer 5) |

### 3.3 Servos & Ultrasonic

| Signal | Pin | Description |
|---|---|---|
| `DirPin` | A8 | Steering servo (front wheels) |
| `UlSonsPin` | A9 | Ultrasonic sensor servo |
| `TRIGGER_PIN` | A13 | HC-SR04 trigger |
| `ECHO_PIN` | A12 | HC-SR04 echo |

---

## 4. Software Architecture

### 4.1 RTOS Task Summary

All concurrent behaviour is implemented as FreeRTOS tasks. Most are created at startup in a suspended state and resumed by the `TestMvt` coordinator task.

| Task Name | Priority | Stack | Responsibility |
|---|---|---|---|
| `TestMvt` | 5 | 100 | Main state machine — coordinates all other tasks |
| `Affiche_LCD` | 3 | 100 | Updates 16x2 LCD with ultrasonic distance |
| `Affiche` | 3 | 100 | Serial debug output (suspended at startup) |
| `Compas` | 2 | 100 | Reads QMC5883L: heading, azimuth, bearing |
| `US` | 2 | 100 | HC-SR04 scan sweep and distance calculation |
| `RightDriveMotor` | 1 | 100 | Applies PWM to right motor (self-suspends after each update) |
| `LeftDriveMotor` | 1 | 100 | Applies PWM to left motor (self-suspends after each update) |
| `Steering_Wheels_Task` | 1 | 100 | Sweeps steering servo left–right continuously |
| `Init_StWheels_Task` | 1 | 100 | Centers steering servo, then self-suspends |
| `Direction_Ultrasonic_Task` | 1 | 100 | Sweeps ultrasonic servo 45°–135° continuously |
| `Init_DirUltrasonic_Task` | 1 | 100 | Centers ultrasonic servo, then self-suspends |
| `Idle_Task` | 0 | 100 | FreeRTOS idle placeholder |

### 4.2 State Machine (`TestMvt`)

The `TestMvt` task drives the robot through a 4-state behaviour loop controlled by the `XBtest` variable:

| State | Name | Behaviour |
|---|---|---|
| 0 | Drive forward | Both motors forward at 20% speed for 1 second, then advance to state 1. |
| 1 | Ultrasonic scan | Stop motors. Resume `US` task to sweep 45°–135°. Wait for `flag=1` (scan complete), then advance to state 2. |
| 2 | Turn right | Write 140° to steering servo (hard right). Drive forward 1 second, then advance to state 3. |
| 3 | Straighten & stop | Write 95° to steering servo (center). Stop motors 1 second, then return to state 0. |

### 4.3 Motor Control

Motor speed is a signed percentage (`-100` to `+100`). The motor tasks translate this to PWM via `map()`, then self-suspend with `vTaskSuspend(NULL)` after each application.

| Condition | Motor2/4 Pin | Motor1/3 Pin | Enable |
|---|---|---|---|
| `speed > 0` (forward) | `255` | `map(speed, 0, 100, 255, 0)` | HIGH |
| `speed < 0` (reverse) | `0` | `map(speed, -100, 0, 255, 0)` | HIGH |
| `speed == 0` (stop) | — | — | LOW |

> **Note:** a 1.1× correction factor is applied to the right motor to compensate for mechanical asymmetry.

### 4.4 Odometry

Timer 4 and Timer 5 are configured in **Input Capture mode** to count encoder pulses from both motors via ICP4 (pin 14) and ICP5 (pin 15). Direction is determined by reading the companion channel B inside each ISR:

- Channel B **HIGH** during capture → increment counter (forward)
- Channel B **LOW** during capture → decrement counter (reverse)

Distance is computed in `distance_roue()`:

```
distance_mm = (pulse_count × 2π × 32.5) / 360
```

Where `32.5 mm` is the wheel radius and `360` pulses equals one full revolution. Overflow counters (`CmptOVL`) extend range beyond ±32,767 pulses.

### 4.5 Ultrasonic Sensing

The `US` task steps the ultrasonic servo in **3° increments** from 45° to 135°, taking a distance reading at each position with a 150 ms delay. When the servo reaches 135°, `flag` is set, the LCD is updated, and the servo resets to 45°.

```
distance_mm = pulseIn(ECHO_PIN) / 2.0 × 0.340
```

Timeout is 25 ms (~8 m maximum range).

### 4.6 Compass

The `Compas` task reads the QMC5883L every 500 ms and updates:

| Variable | Content |
|---|---|
| `x`, `y`, `z` | Raw magnetic field values |
| `a` | Azimuth angle (degrees) |
| `b` | Cardinal bearing index |
| `myArray[3]` | Direction string (e.g. `"NNE"`) |

---

## 5. Key Configuration Constants

| Constant | Value | Purpose |
|---|---|---|
| `Dir_CentralAngle` | 95° | Steering servo center (straight ahead) |
| `Dir_InitialAngle` | 60° | Steering servo full left |
| `Dir_FinalAngle` | 140° | Steering servo full right |
| `DirUltSonic_CentralAngle` | 90° | Ultrasonic servo center |
| `DirUlSon_InitialAngle` | 45° | Ultrasonic servo sweep start |
| `DirUlSon_FinalAngle` | 135° | Ultrasonic servo sweep end |
| `MEASURE_TIMEOUT` | 25,000 µs | Max HC-SR04 echo wait (~8 m) |
| `SOUND_SPEED` | 0.34 mm/µs | Speed of sound in air |
| `radius` | 32.5 mm | Wheel radius for odometry |
| Encoder resolution | 360 pulses/rev | Hard-coded in distance formula |

---

## 6. Library Dependencies

| Library | Purpose |
|---|---|
| `Arduino_FreeRTOS` | Real-time OS kernel for Arduino AVR |
| `Servo` | Servo motor PWM control |
| `LiquidCrystal` | 16x2 LCD display driver |
| `Wire` | I2C bus communication |
| `QMC5883LCompass` | QMC5883L magnetometer driver |
| `Adafruit_INA219` | INA219 current/voltage sensor driver |
| `TimerOne` | Timer1 management (included but not actively used) |

Install all via the **Arduino Library Manager** or `lib_deps` in PlatformIO.

---

## 7. Known Issues & Development Notes

### 7.1 Odometry Not Active by Default

`initTimer()` is defined but its call is **commented out** in `setup()`. Timer 4 and 5 input capture will not function until this is uncommented:

```cpp
// In setup(), uncomment:
initTimer();
```

### 7.2 Affiche Task is Suspended

The serial debug task (`Affiche`) is created but immediately suspended. To see odometry and compass data on the Serial Monitor, remove the suspend call in `setup()`:

```cpp
// Remove or comment out this line:
vTaskSuspend(Affiche_handle);
```

### 7.3 Floating-Point in ISR

`distance_roue()` performs floating-point arithmetic and is called directly from `TIMER4_CAPT_vect` and `TIMER5_CAPT_vect`. Floating-point inside ISRs is unsafe on AVR. Consider moving the distance calculation to a low-priority task triggered via a FreeRTOS task notification.

### 7.4 Compass Offset (`derive`)

A `derive` constant (value `26`) is declared for bearing correction, but the correction block is **commented out** in the `Compas` task. Uncomment and calibrate for your physical installation.

### 7.5 Custom Idle Task

A user-created `Idle_Task` at priority 0 is used as a placeholder. The FreeRTOS kernel creates its own idle task; a second priority-0 task competing with it may cause unexpected scheduling behaviour. Consider using `vApplicationIdleHook()` instead.

---

## 8. Serial Monitor

**Baud rate:** `115,200`

Expected output when `Affiche` task is active:

```
distance gauche : <mm>
<compteur_gauche>
distance droite : <mm>
<compteur_droite>
compass   : <azimuth>   <bearing>
tache MVT
tache compass
tache US
```

---

## 9. Quick Start

1. Install all libraries listed in Section 6.
2. Open `ES2_exercice2_V1.1.ino` in the Arduino IDE.
3. Select board: **Arduino Mega or Mega 2560**.
4. Select the correct COM port.
5. To enable odometry: uncomment `initTimer();` in `setup()`.
6. To enable serial debug: remove `vTaskSuspend(Affiche_handle);` in `setup()`.
7. Upload and open the Serial Monitor at **115,200 baud**.
