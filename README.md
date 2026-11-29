# 48 V IPMSM Traction Drive for EVs
### Field-Oriented Control, MTPA, Field Weakening and Pedal-Based Torque Control in MATLAB/Simulink

![MATLAB](https://img.shields.io/badge/MATLAB-R2026a-orange) ![Simulink](https://img.shields.io/badge/Simulink-Simscape%20Electrical-blue) ![Status](https://img.shields.io/badge/status-simulation%20only-lightgrey) ![License](https://img.shields.io/badge/license-MIT-green)

A complete simulation of an electric-vehicle traction drive, from accelerator pedal to motor shaft. The model turns pedal angle into a torque request, chooses optimal dq current references (MTPA or field weakening), regulates them with decoupled field-oriented PI control, and drives a 48 V interior permanent-magnet synchronous motor (IPMSM) through a 20 kHz SPWM MOSFET inverter.

> **Scope:** everything here is **simulation** in MATLAB/Simulink with Simscape Electrical. No hardware was built. The motor is a parameter set entered into the Simscape PMSM block, not a specific commercial motor.

<p align="center">
  <img src="docs/architecture.png" alt="System architecture: pedal → VCU → MCU → inverter → IPMSM" width="850">
</p>

---

## Contents
1. [Why this project](#1-why-this-project)
2. [System architecture](#2-system-architecture)
3. [What was built, and how far](#3-what-was-built-and-how-far)
4. [Key results](#4-key-results)
5. [Key engineering finding: the high-speed current collapse](#5-key-engineering-finding-the-high-speed-current-collapse)
6. [Control theory in brief](#6-control-theory-in-brief)
7. [Model parameters](#7-model-parameters)
8. [How to run](#8-how-to-run)
9. [Repository structure](#9-repository-structure)
10. [Limitations](#10-limitations)
11. [Future work](#11-future-work)
12. [Credits and acknowledgements](#12-credits-and-acknowledgements)

---

## 1. Why this project

An EV traction motor must deliver high torque at launch, sustained power at high speed, and use as little current as possible throughout, because copper loss rises with the square of current. A single fixed control strategy cannot meet all three. This project shows that through simulation:

- **Driven open-loop** at a fixed 50 Hz, the IPMSM hunts undamped around synchronous speed and draws 170–220 A peak at no load.
- **With FOC but fixed current references**, the current loops work until about 333 rad/s, where the voltage demand reaches the 24 V inverter limit, iq collapses and the speed overshoots.
- **The conventional id = 0 strategy** wastes the reluctance torque that an IPMSM's saliency (Lq > Ld) provides.

So the current references must be chosen as a function of torque demand **and** speed, within both the current and the voltage limits. That is the job of MTPA and field weakening, driven here by a pedal-based vehicle control unit.

## 2. System architecture

The drive has three layers. The only signals passed from the VCU to the MCU are the current references id\* and iq\*.

| Layer | Implementation | Function |
|---|---|---|
| **Driver input** | Pedal-angle profile (From Workspace); Vdc = 48 V | Driver torque intent |
| **VCU** (vehicle control unit) | MATLAB Function block, ~1 ms | Pedal map → speed- and Vdc-dependent torque limit → MTPA or field-weakening current references |
| **MCU** (motor control unit) | Discrete Simulink blocks, 50 µs | Clarke/Park transforms, decoupled dq PI current loops, inverse transforms |
| **Modulator** | SPWM, 20 kHz sawtooth carrier | dq voltage commands → six gate signals |
| **Power stage** | Simscape: 48 V source + DC-link capacitor, six MOSFETs, PMSM block, inertia + damper load | Torque and motion |
| **Feedback** | Ideal rotor angle/speed sensor, ideal current measurement | θe = 4θm, ωe = 4ωm |

<p align="center">
  <img src="docs/simulink_model.png" alt="Top level of the Simulink model" width="850">
</p>

## 3. What was built, and how far

The drive was built one layer at a time, each verified before the next was added.

| # | Stage | Status |
|---|---|---|
| 1 | Six-step (180°) inverter on an R-L load, with hand Fourier analysis | Simulated waveforms; THD calculated |
| 2 | 20 kHz SPWM inverter with FFT-based THD script | Simulated |
| 3 | Open-loop SPWM drive of the IPMSM at 50 Hz | Simulated |
| 4 | Clarke/Park transformation-chain check at imposed speed | Simulated |
| 5 | Closed-loop dq PI current control (pole–zero cancellation, anti-windup) | Simulated |
| 6 | Feed-forward dq decoupling | Simulated |
| 7 | Cascaded speed loop (25 km/h cruise control) | Simulated |
| 8 | VCU: pedal map, torque limit, online MTPA and field weakening | Stand-alone MATLAB program, then simulated in closed loop |
| 9 | Closed-loop VCU + MCU with a 24 s pedal drive cycle | Simulated |

**Designed or studied, not implemented:** SVPWM in the inverter, a circular voltage limiter with d-axis priority, voltage-feedback field weakening, regenerative braking, brake override, pedal-sensor plausibility checks, torque rate limiting, vehicle road-load dynamics, sensorless control.

## 4. Key results

### 4.1 Closed-loop drive cycle (VCU + MCU)

A 24 s pedal profile (0° → 6° → 12° → 20° → 25° → 30° → release, with short ramps) was applied from standstill. Before the Simulink run, an independent offline model of the same VCU equations, with ideal current tracking, predicted the timings and values. The Simulink results match:

| Quantity | Offline prediction | Simulink |
|---|---|---|
| Speed at 2.5 s (6° hold) | 94 rad/s | ≈ 95 rad/s |
| Torque limit starts falling (base speed) | 3.3 s at ≈ 199 rad/s | ≈ 3.3 s |
| Field-weakening flag switches to 1 | 4.03 s at 307 rad/s | ≈ 4.0 s |
| Peak demanded torque | 1.72 N·m at 4.5 s | 1.72 N·m |
| id\*, iq\* at 4.5 s | −18.7 A, 11.3 A | ≈ −19 A, 11.3 A |
| id\* at 6.5 / 7 / 9 s | −31.0 / −35.0 / −37.1 A | ≈ −31 / −35 / −37 A |
| Current magnitude, 9.5–17 s | 40 A (circle–ellipse point) | 40 A peak line current |
| Top speed (17 s) | 1219 rad/s | ≈ 1220 rad/s (≈ 11,650 rpm) |
| Torque limit at 17 s | 0.64 N·m | ≈ 0.63 N·m |
| End of coast (24 s) | 703 rad/s, id −28.3 A | ≈ 705 rad/s, id ≈ −28.5 A |

The drive passed through part-load MTPA, field weakening to about **6× base speed**, and zero-torque field weakening while coasting (id ≈ −38 → −28.5 A with iq = 0). Top speed was set by the shaft damper, not by the drive: no vehicle road load was modelled.

<p align="center">
  <img src="results/motor_speed.png" alt="Motor speed over the 24 s drive cycle" width="49%">
  <img src="results/reference_dq_currents.png" alt="id* and iq* references over the drive cycle" width="49%">
</p>
<p align="center">
  <img src="results/torque_available.png" alt="Speed-dependent torque limit" width="49%">
  <img src="results/field_weakening_flag.png" alt="Field-weakening flag" width="49%">
</p>

### 4.2 MTPA benefit (calculated for this machine)

| Torque (N·m) | id (A) | iq (A) | Current, MTPA (A) | Current, id = 0 (A) | Copper-loss reduction |
|---|---|---|---|---|---|
| 1.0 | −1.70 | 8.92 | 9.08 | 9.26 | 3.8 % |
| 2.8 | −8.76 | 21.70 | 23.40 | 25.93 | 18.5 % |
| 4.0 | −13.72 | 28.38 | 31.53 | 37.04 | 27.5 % |

At the 40 A current limit, MTPA gives **5.41 N·m vs 4.32 N·m** with id = 0 (25 % more torque).

<p align="center">
  <img src="results/dq_plane.png" alt="dq current plane: current circle, MTPA curve and voltage ellipses" width="600">
</p>

### 4.3 Inverter

| Technique | THD | How obtained |
|---|---|---|
| Six-step (180°), phase voltage | 31.1 % | Calculated (Fourier analysis) |
| SPWM, 20 kHz, R-L load current | **1.48 %** | Simulated, FFT over 20 cycles |

### 4.4 Current-loop design

PI gains by pole–zero cancellation for a 1 kHz bandwidth: Kp = 2.2 (d), 4.71 (q) V/A; Ki = 94.25 V/(A·s); 50 µs sample time. Including a 1.5-sample digital delay, the design gives a **63° phase margin** (calculated).

## 5. Key engineering finding: the high-speed current collapse

With fixed references (id\* = −5 A, iq\* = 10 A), the motor accelerated cleanly until about 333 rad/s. Then iq collapsed, undershot to about −1 A, and the speed overshot to 375 rad/s.

- **First hypothesis:** cross-coupling between the d and q axes.
- **Actual cause:** q-axis **voltage saturation**. The required vq rose with back-EMF until it hit the ±24 V PI clamp. Once clamped, the anti-windup froze the q-loop, so iq could no longer be held.
- **Adding decoupling feed-forward** appeared to fix it: smooth iq, no overshoot, and a higher final speed of 455 rad/s. But the feed-forward was added **after** the ±24 V clamp, so the total command reached about 53 V and pushed the inverter into deep over-modulation. The speed ratio 455/369 = 1.23 matches the voltage ratio 30.6/24 = 1.27 (six-step limit vs linear SPWM limit). The extra speed came from extra voltage, not from decoupling.

**Conclusion:** decoupling doesn't create voltage. The real remedies are field weakening (reduce the voltage needed), SVPWM (use more of the DC link), and a single voltage limit applied after the feed-forward. Field weakening was then implemented in the VCU.

## 6. Control theory in brief

**dq model (rotor frame):**

$$v_d = R_s i_d + L_d \frac{di_d}{dt} - \omega_e L_q i_q, \qquad v_q = R_s i_q + L_q \frac{di_q}{dt} + \omega_e (L_d i_d + \lambda)$$

$$T_e = \tfrac{3}{2} p \left[\lambda i_q + (L_d - L_q) i_d i_q\right]$$

**MTPA:** for a given torque, the minimum-current point satisfies

$$i_d = \frac{\lambda}{2(L_q - L_d)} - \sqrt{\frac{\lambda^2}{4(L_q - L_d)^2} + i_q^2}$$

The VCU finds the MTPA point for the requested torque by bisection on iq.

**Limits:**

$$i_d^2 + i_q^2 \le I_{max}^2 \quad \text{(current circle)}, \qquad (L_d i_d + \lambda)^2 + (L_q i_q)^2 \le \left(\frac{V_{max}}{\omega_e}\right)^2 \quad \text{(voltage ellipse)}$$

**Region selection:** if the MTPA point needs more than Vmax at the present speed, the VCU moves to field weakening. It bisects along the voltage ellipse to the point that delivers the requested torque, at more negative id. Because the boundary depends on torque as well as speed, it can't be chosen from speed alone.

**Pedal map:** u = θ/30°, then a 4 % dead band and progressive shaping f(u) = ((u − 0.04)/0.96)^1.6, then Te\* = f(u)·Tmax(ωm, Vdc). The request can never exceed what the drive can deliver at the present speed.

Full derivations are in the [project report](docs/Project_Report.pdf).

## 7. Model parameters

| Parameter | Value |
|---|---|
| DC link | 48 V |
| Pole pairs p | 4 |
| PM flux linkage λ | 0.018 Wb |
| Ld / Lq | 0.35 mH / 0.75 mH (saliency ratio 2.14) |
| Stator resistance Rs | 0.015 Ω |
| Shaft inertia (rotor + load) | 0.001 + 0.005 kg·m² |
| Load damping | 0.0005 N·m·s/rad |
| Current limit Imax (VCU) | 40 A (illustrative) |
| Voltage limit Vmax (VCU) | 0.95 × Vdc/2 = 22.8 V (SPWM, 5 % headroom) |
| Switching / control sample | 20 kHz / 50 µs |
| Base speed at Imax | ≈ 199 rad/s |

## 8. How to run

**Requirements:** MATLAB **R2026a**, Simulink, Simscape, Simscape Electrical.

1. Clone or download this repository.
2. In MATLAB, open the repository folder and run:
   ```matlab
   open_system('model/MCU_VCU.slx')
   init_params          % defines the pedal profile and sets the stop time
   ```
3. Choose a pedal profile at the top of `init_params.m` (`profile = 'quick'` or `'full'`):
   - `pedal_quick`: 5 s profile for a fast check (MTPA and the start of field weakening).
   - `pedal_full`: the 24 s drive cycle used for the results above.
4. Run the simulation. The model uses the `ode23t` solver in Accelerator mode.

To explore the VCU without running the full model, run `vcu/vcu.m`. It prints the torque request and current references for any pedal angle and speed, prints an operating-point table, and plots the torque–speed envelope and the dq-plane operating point. It uses the same equations and voltage limit (22.8 V) as the VCU block in the model.

> **Run time:** the inverter is a switched Simscape model at 20 kHz, so simulation is slow. The full 24 s cycle took about 1–1.5 hours on a standard laptop.

## 9. Repository structure

```
ipmsm-ev-traction-drive/
├── README.md
├── init_params.m            parameters and pedal profiles
├── model/
│   └── MCU_VCU.slx          closed-loop VCU + MCU + power stage
├── vcu/
│   └── vcu.m                stand-alone VCU: pedal map, torque limit, MTPA,
│                            field weakening, operating-point table and plots
├── analysis/
│   └── thd_fft.m            SPWM current THD (FFT)
├── results/                 drive-cycle plots, dq-plane plot
└── docs/
    ├── Project_Report.pdf
    ├── architecture.png
    └── simulink_model.png
```

## 10. Limitations

- **Simulation only.** No hardware or experimental validation.
- **Ideal machine model:** constant Ld and Lq, no magnetic saturation, no iron loss, constant resistance. MTPA and field weakening are computed online from these ideal equations. Production drives use dynamometer-measured lookup tables that capture saturation and temperature.
- **Ideal inverter:** no dead time, default MOSFET models, no switching-loss model.
- **Ideal sensing:** no sensor noise, ADC quantisation or encoder resolution.
- **SPWM only:** SVPWM was studied but not implemented, so the linear voltage limit is Vdc/2 rather than Vdc/√3.
- **No vehicle model:** no mass, rolling resistance, aerodynamic drag or gradient. Speeds are motor speeds, not vehicle speeds.
- **Illustrative limits:** Imax = 40 A and the pedal calibration are chosen values, not ratings.

## 11. Future work

1. Implement SVPWM (min–max zero-sequence injection) and compare base and top speed.
2. Replace the per-axis PI clamps with one circular voltage limiter (d-axis priority) applied after the feed-forward, and rerun the with/without-decoupling comparison fairly.
3. Add voltage-feedback field weakening and compare robustness to parameter error and DC-link sag.
4. Add regenerative braking, brake priority, torque rate limiting and pedal plausibility checks.
5. Add a vehicle road-load model and run standard drive cycles (MIDC, WLTP).
6. Build an average-value inverter model so long drive cycles run in minutes.
7. Port the controller to a motor-control microcontroller and validate on hardware.

## 12. Credits and acknowledgements

- **Author:** Azaan Malik. I built, ran and verified all the simulation models in this repository.
- **Final-year project:** B.Tech Electrical Engineering, Veermata Jijabai Technological Institute (VJTI), Mumbai, 2026. Team: Azaan Malik and Payoja Mitra. Guide: Dr. Sushma Wagh.
- **Thesis:** *Integrated Field-Oriented Control, MTPA, Field Weakening and Pedal-Based Torque Control for an IPMSM-Based Electric Vehicle Drive* (VJTI, November 2026). The closed-loop VCU + MCU results in Section 4.1 were produced after the thesis was submitted.
- **AI assistance:** an AI assistant (Claude) helped with drafting and reviewing code, analytical cross-checks and documentation.

**Contact:** [LinkedIn](https://www.linkedin.com/in/azaanmalik143)

## License

[MIT](LICENSE)
