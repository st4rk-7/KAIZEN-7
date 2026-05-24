<div align="center">

# ⚖️ KAIZEN-07

### Real-Time Self-Balancing Robot — An Inverted Pendulum Control System

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Platform: Arduino](https://img.shields.io/badge/Platform-Arduino%20Uno-00979D?logo=arduino&logoColor=white)](https://www.arduino.cc/)
[![IMU: MPU6050](https://img.shields.io/badge/IMU-MPU6050%20DMP-orange)](https://invensense.tdk.com/products/motion-tracking/6-axis/mpu-6050/)
[![Language: C++](https://img.shields.io/badge/Language-C%2B%2B-00599C?logo=cplusplus&logoColor=white)](#software-architecture)
[![Control: Dual PID](https://img.shields.io/badge/Control-Dual%20PID-green)](#-pid-control-theory)

<br>

<img src="media/robot_hero.jpg" width="480" alt="Kaizen-07 Self-Balancing Robot">

<br>

*A two-wheeled robot that maintains upright stability using real-time sensor fusion and closed-loop PID control — built from scratch as an exploration of embedded control systems, physics, and mechanical engineering.*

---

**[The Physics](#-the-physics) · [How It Works](#-how-it-works) · [Hardware](#-hardware) · [Software](#-software-architecture) · [Build It](#-getting-started) · [Challenges](#-engineering-challenges--solutions)**

</div>

---

## 📖 Overview

**Kaizen-07** is a self-balancing robot based on the **inverted pendulum** model — the same control problem seen in rockets, Segways, and humanoid robots. The robot continuously measures its tilt angle using an MPU6050 IMU, computes corrective motor commands through a dual PID control loop, and drives two DC gear motors to stay upright.

> *"Take a pendulum and rotate it upright. Now you have an inverted pendulum — a system that's inherently unstable. The moment it tilts even slightly, gravity creates a torque that pulls it down. You need an active control system to keep it balanced."*

### Project Status

| Aspect | Status |
|--------|--------|
| **Firmware** | ✅ Functional — deterministic control loop with stable PID output |
| **Sensor Fusion** | ✅ Hardware DMP — quaternion-based yaw/pitch/roll from MPU6050 |
| **Balance** | ⚠️ Short-duration autonomous balancing (5–10 sec on smooth surface) |
| **Mechanical** | 🔧 Identified as primary bottleneck — chassis flex and gearbox backlash |

---

## 🔬 The Physics

The self-balancing robot is fundamentally an **inverted pendulum on wheels**. Here's the control theory behind it:

### The Inverted Pendulum Problem

Imagine a bar attached to a pivot that can move horizontally:

```
         ┌───┐
         │   │  ← Bar (robot body)
         │   │
         │ ● │  ← Center of mass
         │   │
    ─────┴───┴─────
         ▲
     Pivot (wheels)
         
    ← Gravity always pulls down →
```

- When the bar is perfectly vertical, gravity acts straight down through the pivot — **stable**.
- The moment it tilts even slightly, gravity creates a **torque** at a distance from the pivot, and the bar falls.
- An active control system must detect tilt and move the pivot (wheels) under the center of mass to restore balance.

### The Control Loop

The system follows a classic **closed-loop feedback** architecture:

```
  ┌──────────────┐     ┌──────────────┐     ┌──────────────┐
  │   Reference  │     │     PID      │     │    Motors    │
  │  (0° angle)  │──+──│  Controller  │────▶│  (L298N +   │
  │              │  │  │              │     │  DC Motors)  │
  └──────────────┘  │  └──────────────┘     └──────┬───────┘
                    │                              │
                    │  error = ref - measured       │
                    │                              ▼
                    │  ┌──────────────┐     ┌──────────────┐
                    └──│   Sensor     │◀────│   Robot      │
                       │  (MPU6050   │     │  (Physical   │
                       │   DMP)      │     │   System)    │
                       └──────────────┘     └──────────────┘
```

1. **Measure** the tilt angle using the IMU
2. **Compare** to the desired angle (≈ 0°) to get the **error**
3. **Compute** the corrective motor command via PID
4. **Actuate** the motors to drive the wheels and restore balance
5. **Repeat** at 100 Hz (every 10ms)

---

## 🧠 PID Control Theory

The PID controller is the brain of this robot. Think of it as a **virtual spring-damper system**:

### The Spring-Damper Analogy

| PID Term | Physical Analogy | What It Does |
|----------|-----------------|--------------|
| **P** (Proportional) | **Spring** — stiffer spring = stronger restoring force | Reacts to **current error**. Higher Kp = more aggressive correction. Too high → oscillation |
| **I** (Integral) | **Accumulated push** — persistent nudge to eliminate drift | Reacts to **accumulated error** over time. Corrects steady-state offset (e.g., uneven weight) |
| **D** (Derivative) | **Damper (water)** — resists rapid motion | Reacts to **rate of change** of error. Predicts how fast the robot is falling and dampens oscillation |

> *"What's cool is we're basically making a virtual spring in a robot without using any actual spring components. The beauty of robotics."*

### Dual PID Architecture

Kaizen-07 uses **two independent PID controllers** running simultaneously:

```
                    ┌─────────────────┐
  Pitch Angle ────▶ │  Pitch PID      │──── pitchOutput ──┐
  (balance)         │  Kp=9.5 Ki=85   │                   │
                    │  Kd=1           │                   ├──▶ Motor1 = pitch + yaw
                    └─────────────────┘                   │
                    ┌─────────────────┐                   │
  Yaw Rate ───────▶ │  Yaw PID        │──── yawOutput ────┘
  (straight-line)   │  Kp=0.5 Ki=0.5  │                   │
                    │  Kd=0           │                   ├──▶ Motor2 = pitch - yaw
                    └─────────────────┘                   │
```

- **Pitch PID**: The primary balance controller. Keeps the robot upright.
- **Yaw PID**: Keeps the robot driving straight. Prevents it from spinning in circles.
- **Differential output**: Motor speeds are `pitch ± yaw`, giving independent left/right control.

### PID Tuning Procedure

```
Step 1:  Set Ki=0, Kd=0. Increase Kp until robot oscillates around upright.
Step 2:  Reduce Kp to ~70-80% of the oscillatory value.
Step 3:  Increase Kd to dampen the oscillations (the "water" for our spring).
Step 4:  Add small Ki to eliminate any steady-state drift.
Step 5:  Iterate. Hold the robot and adjust gains while watching behavior.
```

**Final tuned values:**

| Parameter | Pitch PID | Yaw PID |
|-----------|-----------|---------|
| Kp | 9.5 | 0.5 |
| Ki | 85 | 0.5 |
| Kd | 1 | 0 |
| Sample Time | 10ms | 10ms |
| Output Range | -255 to +255 | -255 to +255 |

---

## 🔩 Hardware

### Bill of Materials

| Component | Model / Spec | Purpose |
|-----------|-------------|---------|
| **Microcontroller** | Arduino Uno R3 | Primary controller — PWM motor control, I2C sensor read, PID computation |
| **IMU** | MPU-6050 (6-axis gyro + accel) | Measures tilt angle and angular velocity via onboard DMP |
| **Motor Driver** | L298N Dual H-Bridge | Drives two DC motors with PWM speed and direction control |
| **Motors** | DC geared motors (~100-200 RPM) | Wheel propulsion with gear reduction for torque |
| **Chassis** | 3D-printed (Ender 3) / Acrylic | Rectangular tower frame with circuit board mounts |
| **Battery** | 7.4V Li-ion 2S (or NiMH pack) | Main power source |
| **Voltage Regulator** | LM2596 Buck Converter (5V out) | Stable 5V supply to Arduino and MPU6050 |
| **Wheels** | Rubber wheels (included with motors) | Traction |


### Wiring Diagram

#### Power Distribution

```
7.4V Battery (+) ─────┬─────▶ L298N (12V Input)
                      │
                      └─────▶ Buck Converter (Vin)

7.4V Battery (-) ─────┬─────▶ L298N (GND)
                      └─────▶ Buck Converter (GND)

Buck Converter (5V) ──┬─────▶ Arduino Uno (5V)
                      └─────▶ MPU6050 (VCC)

All GNDs ─────────────────────▶ Common Ground
```

#### Arduino Pin Mapping

| Arduino Pin | Connected To | Function |
|-------------|-------------|----------|
| **D2** | MPU6050 INT | DMP data-ready interrupt |
| **D5** | L298N IN1 | Motor 1 direction A |
| **D6** | L298N IN2 | Motor 1 direction B |
| **D7** | L298N IN3 | Motor 2 direction A |
| **D8** | L298N IN4 | Motor 2 direction B |
| **D9** | L298N ENA | Motor 1 PWM speed |
| **D10** | L298N ENB | Motor 2 PWM speed |
| **A4 (SDA)** | MPU6050 SDA | I2C data |
| **A5 (SCL)** | MPU6050 SCL | I2C clock |

<!-- Add your wiring schematic/diagram to media/wiring_schematic.png -->
> 📸 **`media/wiring_schematic.png`** — *Full wiring schematic diagram*


---

## 💻 Software Architecture

The firmware is written in **C++ (Arduino framework)** with a modular, object-oriented architecture. Each subsystem is encapsulated in its own controller class.

### Repository Structure

```
Kaizen-07/
├── 📄 README.md                          ← You are here
├── 📄 LICENSE                            ← MIT License
├── 📄 Calibration_self_balance.ino       ← MPU6050 calibration utility
├── 📄 Self_balancing_robot.ino           ← Original monolithic sketch (reference)
│
├── 📁 src/                               ← Modular firmware (production code)
│   ├── config.h                          ← Pin definitions, PID gains, MPU offsets
│   ├── main.cpp                          ← Entry point: setup() and loop()
│   ├── IMUController.h / .cpp            ← MPU6050 DMP sensor fusion
│   ├── PIDController.h  / .cpp           ← Dual PID (pitch + yaw) via PID_v1
│   └── MotorController.h / .cpp          ← L298N differential motor drive
│
├── 📁 hardware/                          ← Schematics, CAD files (placeholder)
├── 📁 media/                             ← Photos, videos, diagrams
└── 📁 docs/                              ← Additional documentation
```

### Module Breakdown

#### `IMUController` — DMP-Based Sensor Fusion

The MPU6050's onboard **Digital Motion Processor (DMP)** handles all sensor fusion internally, producing clean quaternion data that we convert to yaw/pitch/roll angles. This eliminates the need for manual complementary or Kalman filters.

```cpp
// The DMP does the heavy lifting — no manual filtering required
mpu.dmpGetQuaternion(&q, fifoBuffer);
mpu.dmpGetGravity(&gravity, &q);
mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

pitchAngle = ypr[1] * 180.0 / M_PI;   // Pitch in degrees
yawRate    = gy.z;                     // Yaw rotation rate
```

#### `PIDController` — Dual Closed-Loop Control

Uses Brett Beauregard's [PID_v1](https://github.com/br3ttb/Arduino-PID-Library) library with two independent controllers:

```cpp
// Pitch PID keeps the robot balanced
pitchPID.Compute(true);

// Yaw PID keeps the robot driving straight
yawPID.Compute(true);

// Differential drive output
motor1Speed = pitchOutput + yawOutput;
motor2Speed = pitchOutput - yawOutput;
```

#### `MotorController` — Differential Drive

Per-motor direction and speed control via the L298N H-Bridge:

```cpp
// Each motor gets independent direction + PWM speed
void rotateMotor(int speed1, int speed2);
```

### Program Flow

```
setup()
  │
  ├── motors.begin()          ← Configure pins, stop motors
  ├── imu.begin()             ← Init I2C @ 400kHz, load DMP, set offsets
  └── pid.begin()             ← Set output limits, sample time, AUTOMATIC mode

loop()  [runs at ~100Hz]
  │
  ├── imu.update()            ← Read latest DMP FIFO packet
  │     ├── Quaternion → Yaw/Pitch/Roll
  │     └── Extract pitchAngle + yawRate
  │
  ├── pid.compute(pitch, yaw) ← Run both PID controllers
  │     ├── pitchPID.Compute()
  │     └── yawPID.Compute()
  │
  └── motors.rotateMotor(     ← Differential drive command
        pitch + yaw,             Motor 1 speed
        pitch - yaw              Motor 2 speed
      )
```

---

## 🚀 Getting Started

### Prerequisites

- **Hardware**: Arduino Uno, MPU6050, L298N, DC gear motors, 7.4V battery, buck converter
- **Software**: [Arduino IDE](https://www.arduino.cc/en/software) (1.8+) or [PlatformIO](https://platformio.org/)

### Required Libraries

Install these via Arduino Library Manager (`Sketch → Include Library → Manage Libraries`):

| Library | Author | Purpose |
|---------|--------|---------|
| **I2Cdev** | Jeff Rowberg | I2C device communication |
| **MPU6050** | Jeff Rowberg | MPU6050 with DMP support |
| **PID_v1** | Brett Beauregard | PID control library |

> **Note:** The `I2Cdev` and `MPU6050` libraries may need to be installed manually from [jrowberg/i2cdevlib](https://github.com/jrowberg/i2cdevlib).

### Step 1: Calibrate Your MPU6050

Every MPU6050 chip has unique manufacturing offsets. You **must** calibrate yours before running the main firmware.

```bash
# 1. Open Calibration_self_balance.ino in Arduino IDE
# 2. Upload to your Arduino Uno
# 3. Open Serial Monitor at 115200 baud
# 4. Send any character to start calibration
# 5. Record the printed offsets
```

Update the offsets in `src/config.h`:

```cpp
const int MPU_X_ACCEL_OFFSET = -6526;  // ← Replace with YOUR values
const int MPU_Y_ACCEL_OFFSET = 5058;
const int MPU_Z_ACCEL_OFFSET = 9574;
const int MPU_X_GYRO_OFFSET  = 13;
const int MPU_Y_GYRO_OFFSET  = 39;
const int MPU_Z_GYRO_OFFSET  = -2;
```

### Step 2: Upload the Main Firmware

```bash
# 1. Open src/main.cpp (or all src/ files) in your IDE
# 2. Verify it compiles without errors
# 3. Upload to Arduino Uno
# 4. Open Serial Monitor — you should see:
#    "System Initialized. Engaging balance protocol."
```

### Step 3: Tune PID (If Needed)

If the robot doesn't balance with the default gains, follow the [PID Tuning Procedure](#pid-tuning-procedure) above. Edit the gains in `src/config.h`:

```cpp
const double PID_PITCH_KP = 9.5;   // Adjust these
const double PID_PITCH_KI = 85;
const double PID_PITCH_KD = 1;
```

### Debug Mode

Uncomment the debug flag in `main.cpp` to stream pitch angle and PID output to Serial Monitor:

```cpp
#define PRINT_DEBUG_BUILD  // Uncomment this line
```

---

## ⚙️ Engineering Challenges & Solutions

Building a self-balancing robot is deceptively hard. Here are the real-world problems encountered and how they were addressed:

| Challenge | Root Cause | Solution |
|-----------|-----------|---------|
| **Noisy IMU data** | Raw gyro/accel readings contain environmental noise | Switched to DMP hardware sensor fusion (quaternion-based) — eliminates noise at the source |
| **Motor vibration corrupting IMU** | Physical vibrations coupled into the sensor | Added rubber dampers between IMU and chassis; increased control loop frequency to 100Hz |
| **Insufficient motor torque** | Small motors couldn't overcome inertia fast enough | Used gear motors with higher reduction ratio (~100:1) |
| **Wheel slippage** | Smooth wheels on smooth surfaces | Added rubber tires / O-rings on wheels |
| **Chassis flexibility** | Acrylic/plastic chassis flexes under dynamic loads | Reinforced with additional plates (partial fix — see [Lessons Learned](#lessons-learned)) |
| **Battery voltage sag** | High motor current causes voltage drops | Added 1000µF capacitor across L298N power input |
| **Robot spinning in circles** | Single PID only controls pitch, not yaw | Added secondary **Yaw PID** controller with differential motor output |

### The Mechanical Bottleneck — A Critical Insight

> *"Firmware can only control what physical tolerances allow."*

Despite achieving a functional, deterministic software pipeline, the robot's physical stability was fundamentally capped by **gearbox backlash** in the DC motors. When the PID commanded a micro-adjustment to reverse direction, the motor gears experienced a multi-millisecond dead zone while re-engaging. In an inherently unstable system operating at 100Hz, this physical latency outpaced the software's correction capabilities, inducing forced oscillation.

**This is the single most important engineering lesson from this project.** The software was provably correct — the bottleneck was entirely mechanical.

---

## 📊 Testing & Results

### What Worked

- ✅ Robot balances autonomously for **5–10 seconds** on smooth, level surface
- ✅ PID loop responds to external pushes, actively attempting recovery
- ✅ DMP sensor fusion provides clean, drift-free pitch angle at 100Hz
- ✅ Dual PID (pitch + yaw) prevents rotational drift during balancing
- ✅ Control loop timing is deterministic — 10ms sample period maintained



### Identified Limitations

- ⚠️ **Mechanical instability**: Acrylic chassis flexes under dynamic loads, introducing unpredictable dynamics
- ⚠️ **Weight distribution**: Battery placement too high, raising center of mass
- ⚠️ **Gearbox backlash**: Dead zone during direction reversal limits correction speed
- ⚠️ **Surface dependency**: Inconsistent behavior on carpet or uneven floors

---

## 🎓 Lessons Learned

1. **Mechanical design is as critical as software** — No amount of PID tuning can compensate for a flexible chassis or sloppy gearboxes.

2. **Sensor fusion quality matters enormously** — The switch from a manual complementary filter to the MPU6050's hardware DMP was transformative. Let dedicated hardware do what it does best.

3. **Dual-axis control is essential** — A single pitch PID makes the robot balance but spin randomly. Adding yaw control solved this completely.

4. **PID tuning is iterative, not formulaic** — Despite theoretical guidelines, real-world tuning required hands-on observation and incremental adjustment.

5. **Lower center of mass = easier balancing** — Physics wins. Battery placement at the bottom would have drastically improved stability.

---

## 🔮 Future Improvements

| Priority | Improvement | Impact |
|----------|------------|--------|
| 🔴 High | Redesign chassis — aluminum frame, lower battery mount | Eliminates flex, lowers center of mass |
| 🔴 High | Replace DC motors with **stepper motors** or **encoded motors** | Eliminates gearbox backlash dead zone |
| 🟡 Medium | Add wireless PID tuning via ESP32 web interface | Real-time gain adjustment without reflashing |
| 🟡 Medium | Port to RTOS for deterministic multitasking | Add WiFi, OLED, sensors without affecting control loop |
| 🟢 Low | Upgrade to ICM-20948 IMU | Better noise performance and magnetometer |
| 🟢 Low | Add wheel encoders for odometry | Position tracking and velocity feedback |

---

## 📸 Media Gallery

<!-- Add your media files to the media/ folder and update the paths below -->

### Build & Schematics

| | |
|---|---|
| ![Full wiring schematic diagram](media/wiring_schematic.png) | ![3D-printed chassis on Ender 3](media/chassis_3dprint.gif) |
| *Full wiring schematic diagram* | *3D-printed chassis on Ender 3* |

### In Action

| | |
|---|---|
| ![Robot balancing autonomously](media/balancing_demo.gif) | ![PID tuning process](media/pid_tuning.gif) |
| *Robot balancing autonomously* | *PID tuning process* |

### Debug Output

| |
|---|
| ![Serial monitor output during balancing](media/serial_output.png) |
| *Serial monitor output during balancing* |


---

## 🤝 Contributing

This is an archived personal project, but feel free to:

1. **Fork** the repository and build your own version
2. **Open an issue** if you find bugs or have suggestions
3. **Submit a PR** with improvements to the firmware or documentation

---

## 📜 License

This project is licensed under the **MIT License** — see the [LICENSE](LICENSE) file for details.

```
Copyright (c) 2025 Shewon S S
```

---

## 👤 Author

**Shewon S S**

- GitHub: [@st4rk](https://github.com/st4rk)

---

## 📚 References & Acknowledgments

- [Jeff Rowberg's I2Cdevlib](https://github.com/jrowberg/i2cdevlib) — MPU6050 DMP library
- [Brett Beauregard's PID Library](https://github.com/br3ttb/Arduino-PID-Library) — PID_v1
- [Inverted Pendulum — Wikipedia](https://en.wikipedia.org/wiki/Inverted_pendulum) — Theory
- [MPU6050 DMP Documentation](https://invensense.tdk.com/products/motion-tracking/6-axis/mpu-6050/) — Sensor datasheet

---

<div align="center">

*Built with frustration, physics, and an unreasonable amount of PID tuning.*

**⚖️ Kaizen-07** — *Continuous improvement, one degree at a time.*

</div>

