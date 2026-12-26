<div align="center">

# Two-Wheeled Self-Balancing Robot

### An inverted pendulum, from genetic-algorithm tuning in Simulink to a real robot

**Phan Van Hoang Anh**<br><sub>Ho Chi Minh City University of Technology and Education (HCMUTE)</sub>

<p>
<img src="https://img.shields.io/badge/Arduino-firmware-00878F?style=flat-square&logo=arduino&logoColor=white" alt="Arduino: firmware">
<img src="https://img.shields.io/badge/MATLAB-Simulink-0076A8?style=flat-square" alt="MATLAB: Simulink">
<img src="https://img.shields.io/badge/Tuning-genetic%20algorithm-4C9A2A?style=flat-square" alt="Tuning: genetic algorithm">
<img src="https://img.shields.io/badge/CAD-Inventor-F48024?style=flat-square" alt="CAD: Inventor">
</p>

</div>

---

<p align="center"><img src="assets/balancing_robot.jpg" width="78%" alt="The two-wheeled self-balancing robot"></p>

## TL;DR

A two-wheeled robot is an inverted pendulum that falls unless it is actively controlled. This project covers the full loop: modeling, automatic controller tuning in simulation, mechanical design and embedded control.

## Method

<p align="center"><img src="InvertPendulum.svg.png" width="34%" alt="Inverted pendulum model"></p>

### Angle estimation

Accelerometer angles are noisy and gyroscope angles drift. A complementary filter combines the strengths of both:

```math
\theta_k = 0.9934\,(\theta_{k-1} + \omega_k T) + 0.0066\,\theta_{acc}
```

### Balance control

A timer interrupt runs the controller every **T = 7 ms**:

```math
u = K_p e + K_i T \sum e + K_d\,\frac{\theta_k - \theta_{k-1}}{T}
```

The derivative acts on the measured angle, and the integral sum is clamped to limit wind-up.

| $K_p$ | $K_i$ | $K_d$ | Balance angle | Output limit |
|---|---|---|---|---|
| 60 | 180 | 0.9 | 3.8° | ± 255 PWM |

<sub>Hand-tuned values in the published firmware. They depend on the mass, motors and battery of this robot.</sub>

### Tuning in simulation

A genetic algorithm searches **nine gains**, for three PID loops, by simulating the Simulink model for each candidate. It uses a population of 30, linear-ranking selection, two-point crossover (0.8), uniform mutation (0.2) and elitism.

## Hardware

<p align="center"><img src="assets/balancing_robot_front.jpg" width="70%" alt="Front view: gear motors, battery pack, electronics and radio receiver"></p>

| Part | Model |
|---|---|
| Controller | Arduino Uno |
| IMU | MPU6050 |
| Motor driver | L298 |
| Motors | JGB37-520 with encoders, 12 V, 333 RPM |

## Quick start

1. Install the `TimerOne`, `PinChangeInterrupt` and `MPU6050` Arduino libraries.
2. Open `Code/SelfBlancingRobot/SelfBlancingRobot.ino` and upload it.
3. Find your balance angle and set `targetAngle`, then tune `Kp`, `Kd` and `Ki` in that order.

To run the tuning, open `BaoCaoMoPhong/GA` in MATLAB and run `GA_selfBalancingRobot.m`.

## Repository structure

| Path | Purpose |
|---|---|
| `Code/` | Arduino sketches |
| `BaoCaoMoPhong/` | Simulink models, genetic algorithm and report, in Vietnamese |
| `HardwareDesign/` | Inventor CAD |
| `ThamKhao/` | Reference material by third parties |

---

<div align="center"><sub>Maintained by <a href="https://github.com/hoanganhidi0822">Phan Van Hoang Anh</a> · Questions and bug reports are welcome in Issues.</sub></div>
