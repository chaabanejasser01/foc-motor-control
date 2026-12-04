# Field-oriented control for brushless motors

[![CI](https://github.com/chaabanejasser01/foc-motor-control/actions/workflows/ci.yml/badge.svg)](https://github.com/chaabanejasser01/foc-motor-control/actions/workflows/ci.yml)

Motor-control firmware that makes a brushless (BLDC / PMSM) motor follow **torque, speed and
position** commands using field-oriented control (FOC). The control core is portable C for an
STM32F4 (Cortex-M4F). It calibrates itself on start-up, tunes its own gains, and is verified
against a simulated motor on every commit before it ever drives real hardware.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/gimbal_overview_dark.png">
  <img alt="Current, speed and position responses of the controller on the simulated gimbal motor" src="docs/img/gimbal_overview_light.png">
</picture>

## Highlights

- **Cascaded control:** current loops in the rotor (d/q) frame at 20 kHz, with speed and
  position loops at 2 kHz above them. Includes space-vector modulation, decoupling feed-forward,
  anti-windup, voltage-vector limiting and compensation of the 1.5-period PWM delay.
- **Self-commissioning:** at power-up the firmware measures the ADC offsets, phase resistance
  and inductance, encoder direction, pole-pair count and encoder-to-rotor offset. It then
  computes its controller gains from those measurements, so a new motor needs no hand tuning.
- **Smooth estimation:** a phase-locked loop (PLL) on the encoder gives speed and multi-turn
  position without differentiating a quantised angle. Position is stored as whole turns plus
  an angle, so precision doesn't degrade after thousands of turns (covered by a regression
  test).
- **Protection:** over-current, over/under-voltage and over-speed trips. Faults latch, disable
  the gate driver, and must be cleared explicitly.
- **Hardware-independent core:** no registers and no `malloc`. The simulator drives it through
  the same three-function interface ([`foc_hal.h`](firmware/hal/foc_hal.h)) that a
  microcontroller port implements.
- **Tested like production code:** unit tests, closed-loop performance tests, sanitizer builds,
  and a cross-compile for the Cortex-M4F in CI, built with `-Werror -Wdouble-promotion`. That
  flag catches accidental `double` maths, which the M4's single-precision FPU would run in
  software.

## Results

All numbers come from the simulator (see [model](#simulation-model)). The closed-loop tests in
[`tests/test_closed_loop.c`](tests/test_closed_loop.c) fail CI if any of them regress past
their limits.

| | Gimbal-class motor<br>5 Ω, 7 pole pairs, 12 V | Drone-class motor<br>0.12 Ω, 920 KV, 12 V |
|---|---|---|
| **Calibration:** resistance / inductance error | +0.01 % / +0.6 % | +0.01 % / +0.3 % |
| **Calibration:** encoder offset error | 0.07° electrical | 0.07° electrical |
| **Current step:** rise time (10→90 %) / overshoot | 150 µs / 4.6 % | 150 µs / 3.0 % |
| **Current step:** d-axis cross-coupling | 1.6 % of step | 1.3 % of step |
| **Speed:** step overshoot / steady-state error | 5.2 % / < 0.001 rad/s at 100 rad/s | 2.2 % / 0.016 rad/s at 600 rad/s |
| **Speed:** dip under a 0.02 N·m load step | 4.0 rad/s, fully recovered | 6.8 rad/s, fully recovered |
| **Position:** 90° move rise / overshoot | 38.5 ms / 2.6 % | 48 ms / 0.1 % |
| **Position:** final error (encoder: 0.022° per count) | 0.03° | 0.08° |
| **Position:** 900° move settling time | 223 ms | 162 ms |
| **Peak phase current** (limit) | 1.00 A (1.0 A) | 5.03 A (5.0 A) |

The control core compiles to **about 4.6 kB** of Cortex-M4F code.

<details>
<summary><b>Current loop: step response and zoom</b></summary>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/gimbal_current_dark.png">
  <img alt="q-axis current step response with zoom on the rising edge" src="docs/img/gimbal_current_light.png">
</picture>
</details>

<details>
<summary><b>Speed loop: steps, load-torque rejection, reversal</b></summary>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/gimbal_velocity_dark.png">
  <img alt="Speed steps with a load-torque step and a reversal, plus q-axis current" src="docs/img/gimbal_velocity_light.png">
</picture>
</details>

<details>
<summary><b>Position loop: moves and a load disturbance</b></summary>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/gimbal_position_dark.png">
  <img alt="Position moves of 90, -180 and 720 degrees, then a load-torque step" src="docs/img/gimbal_position_light.png">
</picture>
</details>

## How it works

```mermaid
flowchart LR
    POS[position setpoint] --> PL[position loop<br/>P + braking curve]
    PL -->|speed setpoint| AL[acceleration limit]
    AL --> VL[speed loop<br/>PI]
    VL -->|i_q setpoint| CL[current loops d/q<br/>PI + decoupling]
    CL -->|v_d, v_q| IP[inverse Park<br/>+ delay compensation]
    IP --> SV[space-vector PWM]
    SV --> M[inverter + motor]
    M -->|phase currents| CP[Clarke + Park]
    CP --> CL
    M -->|encoder angle| PLL[PLL: angle, speed,<br/>multi-turn position]
    PLL --> PL
    PLL --> VL
    PLL --> CP
```

The current loop works in the rotor frame. There the motor reduces to two simple R-L circuits,
so pole-zero cancellation gives `kp = L·ωc` and `ki = R·ωc` for a chosen bandwidth `ωc`, using
the R and L measured at start-up. The speed loop is tuned from the torque constant and
inertia. The position loop caps the speed command at `√(2·a·|error|)`, so moves brake in time
at the acceleration limit instead of overshooting. Derivations and design decisions are in
[`docs/design.md`](docs/design.md).

### Self-calibration

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/gimbal_calibration_dark.png">
  <img alt="Calibration sequence: current on the commanded axis and electrical angle of the field and rotor" src="docs/img/gimbal_calibration_light.png">
</picture>

1. **ADC offsets:** with the outputs off, average the zero-current readings.
2. **Align + resistance:** ramp a current vector at electrical angle 0. The rotor snaps to it,
   and an integral loop holds the current: `R = V / I`.
3. **Inductance:** add a ±V square wave each PWM period: `L = V·Ts / |Δi|`.
4. **Sweep forward:** rotate the field 4 electrical turns. Encoder travel gives the direction
   and the pole-pair count. A wrong user-entered pole count stops calibration with an error.
5. **Settle, then sweep back and settle:** the encoder readings at angle 0 give the electrical
   offset. Averaging the forward and backward readings cancels the friction lag.

## Run it

Requires CMake ≥ 3.16 and a C11 compiler (Linux, macOS or WSL). Python 3 is only needed for the
plots.

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure          # unit + closed-loop tests
./build/focsim --motor gimbal --outdir out          # calibrate, then current/speed/position tests
pip install matplotlib numpy
python tools/plot.py out out/img --motor gimbal     # figures (light and dark)
```

`focsim` prints a summary like this and writes one CSV per scenario:

```text
== gimbal / calibration ==
  resistance   5.0007 ohm   (true 5.0000, error +0.01 %)
  inductance   1006.27 uH    (true 1000.00, error +0.63 %)
  pole pairs   7          (true 7)
  encoder dir  +1
  enc. offset  2.3537 rad e (error -0.07 deg electrical)
  ...
== gimbal / current ==
  iq step 0 -> 0.50 A: rise 150 us, overshoot 4.6 %, settle 600 us
  ...
```

Cross-compile the core for the STM32F4:

```bash
cmake -S . -B build-arm -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake \
      -DFOC_BUILD_SIM=OFF -DFOC_BUILD_TESTS=OFF
cmake --build build-arm
```

## Repository layout

```text
firmware/core/      control core: transforms, PI, SVPWM, controller, calibration, tuning
firmware/hal/       interface a hardware port implements (STM32, simulator)
sim/                motor + inverter + sensor model, scenarios, metrics, focsim CLI
tests/              unit tests and closed-loop performance tests
tools/plot.py       figures from the simulation CSVs
docs/               design notes, hardware setup guide, figures
```

## Simulation model

- **Motor:** permanent-magnet synchronous machine in the d/q frame with back-EMF, viscous and
  Coulomb friction, and cogging torque. Integrated with RK4 at 10 sub-steps per PWM period.
- **Sensors:** 12-bit ADC quantisation, offsets and noise on all three phase currents; a
  14-bit absolute magnetic encoder with arbitrary mounting offset and direction; a noisy bus
  voltage.
- **Timing:** like the real interrupt, the controller samples, computes, and its output is
  applied during the *next* PWM period.
- **Not modelled:** switching ripple and dead time (the inverter is an averaged model),
  magnetic saturation, temperature drift of R, and shaft compliance, so results on real
  hardware will differ somewhat.

## Hardware

The firmware targets an **STM32F407 Discovery** board with a three-phase driver that has
current sensing (X-NUCLEO-IHM07M1 for small motors, a DRV8302 board for larger ones) and a
magnetic encoder such as the AS5047P. A port implements the three functions of
[`foc_hal.h`](firmware/hal/foc_hal.h) with TIM1 centre-aligned PWM, ADC conversions triggered by
the timer, and the encoder read. [`docs/hardware.md`](docs/hardware.md) lists the parts, the
signals to connect and a safe bring-up order.
