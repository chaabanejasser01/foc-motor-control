# Design notes

How the controller works, why each piece is there, and how the gains are derived.
Code references point into [`firmware/core`](../firmware/core).

## 1. Reference frames

The three phase currents of a balanced motor carry only two independent quantities. The
**Clarke** transform (amplitude-invariant) maps them onto a stationary 2-D frame:

$$
i_\alpha = \tfrac{1}{3}(2 i_a - i_b - i_c), \qquad i_\beta = \tfrac{1}{\sqrt 3}(i_b - i_c)
$$

The **Park** transform rotates that frame with the rotor by the electrical angle
$\theta_e = p\,\theta_m$ ($p$ = pole pairs):

$$
i_d = i_\alpha \cos\theta_e + i_\beta \sin\theta_e, \qquad i_q = -i_\alpha \sin\theta_e + i_\beta \cos\theta_e
$$

In this frame the sinusoidal phase currents become DC values. $i_d$ is aligned with the magnet
flux and $i_q$ produces torque, so a plain PI controller can regulate them with zero
steady-state error. Using all three measured currents (`foc_clarke3`) averages measurement
noise; it is exact when $i_a + i_b + i_c = 0$.

## 2. Motor model

For a permanent-magnet synchronous motor with $L_d = L_q = L$ (surface magnets):

$$
v_d = R i_d + L \frac{di_d}{dt} - \omega_e L i_q, \qquad
v_q = R i_q + L \frac{di_q}{dt} + \omega_e L i_d + \omega_e \psi
$$

$$
T_e = \tfrac{3}{2} p \psi\, i_q = K_t\, i_q, \qquad
J \frac{d\omega_m}{dt} = T_e - B\omega_m - T_c\,\mathrm{sign}(\omega_m) - T_\text{cog} - T_\text{load}
$$

The simulator ([`sim/src/plant.c`](../sim/src/plant.c)) integrates these equations with RK4,
in the general $L_d \ne L_q$ form and with a smoothed $\tanh$ in place of the sign function
for Coulomb friction.

## 3. Current loop

**Decoupling.** The terms $-\omega_e L i_q$ and $\omega_e (L i_d + \psi)$ couple the two axes and
grow with speed. They are added as feed-forward (`ff_d`, `ff_q` in `foc_step`), so each PI only
sees an R-L load $1/(R + sL)$.

**Tuning by pole-zero cancellation.** With $C(s) = k_p + k_i/s$ and

$$
k_p = L\,\omega_c, \qquad k_i = R\,\omega_c
$$

the PI zero $k_i/k_p = R/L$ cancels the motor's electrical pole. The open loop becomes
$\omega_c / s$ and the closed loop a first-order lag with bandwidth $\omega_c$. R and L come
from the start-up calibration, so the gains adapt to the motor that is actually connected.

**Bandwidth limit.** Sampling, computation and PWM update add about $1.5\,T_s$ of delay, which
costs $\omega_c \cdot 1.5 T_s$ radians of phase margin. At 20 kHz and $f_c$ = 1 kHz that is
27°, leaving about 63°. At 1.5 kHz the drone motor showed 21 % overshoot in simulation, so the
profile uses 1 kHz.

**Voltage limit.** Space-vector PWM can produce at most $V_\text{bus}/\sqrt3$ in any direction
(the circle inscribed in the hexagon). The d axis gets priority: $v_q$ is limited to
$\sqrt{V_\text{max}^2 - v_d^2}$, which keeps the flux axis under control when the voltage runs
out.

**Anti-windup.** The integrator freezes when the output is saturated *and* the error pushes
further into saturation, and it is clamped to the output limits. Without this, a long
saturation would leave a large integral that causes overshoot afterwards
(`test_anti_windup`).

**Delay compensation.** The voltage computed in period $k$ is applied during period $k+1$, on
average $1.5\,T_s$ later. By then the rotor has turned by $1.5\,\omega_e T_s$, so the inverse
Park transform uses $\theta_e + 1.5\,\omega_e T_s$. Without this, the applied voltage vector
lags at high speed and leaks into the d axis.

## 4. Space-vector modulation

`foc_svpwm` uses min/max zero-sequence injection: compute the three phase voltages, subtract
the midpoint of the largest and smallest, and convert to duty cycles. This produces the same
switching pattern as sector-based SVPWM without sector logic, and gives 15 % more linear
voltage range than sine PWM. `test_reconstruction` checks that the averaged inverter output
reproduces the commanded vector over the whole linear range.

## 5. Speed and position estimation (PLL)

Differentiating a 14-bit encoder angle at 20 kHz gives a very noisy speed. Instead, a
second-order phase-locked loop tracks the angle:

$$
\hat\theta \mathrel{+}= T_s\,\hat\omega, \quad
e = \mathrm{wrap}(\theta_\text{enc} - \hat\theta), \quad
\hat\theta \mathrel{+}= T_s k_p e, \quad
\hat\omega \mathrel{+}= T_s k_i e
$$

with $k_p = 2\omega_n$ and $k_i = \omega_n^2$ (critically damped). The natural frequency
$\omega_n$ is set to 5× the speed-loop bandwidth, so the estimator lag barely affects the speed
loop.

**Float precision.** The first version kept the multi-turn position in one `float`. A float
has a 24-bit mantissa, so the gap between neighbouring values grows with the number: after 950
turns (6000 rad) it is 5e-4 rad, while the PLL at 300 rad/s advances only 0.015 rad per period.
Every update was rounded by up to 1.6 %, which biased the speed estimate. In simulation, where
the motor model's angle had the same problem, it showed up as bursts of current ripple after
about 10 turns. The PLL now runs on the wrapped angle and counts whole turns in an `int32_t`,
so every float stays below 2π (the simulator's angle is now a `double`).
`test_pll_precision_after_many_turns` runs 950 turns at 300 rad/s. The old design fails it with
a 0.05 rad/s bias and the new one passes. The position error is computed as an exact integer
turn difference plus a small float difference (`foc_position_error`).

## 6. Speed and position loops

**Speed PI** (plant $K_t / (J s)$):

$$
k_{p,\omega} = \frac{J\,\omega_v}{K_t}, \qquad k_{i,\omega} = k_{p,\omega}\,\frac{\omega_v}{4}
$$

The first sets the crossover frequency to $\omega_v$. The PI zero sits a factor 4 below it, so
it adds integral action (zero steady-state error under load) at a small cost in phase margin.
The output is the $i_q$ setpoint, limited to the current limit with anti-windup.

**Acceleration limit.** The speed setpoint is slew-limited to `acc_max`, set below what the
current limit can deliver ($K_t I_\text{max} / J$), so the speed loop doesn't saturate during
normal moves.

**Position loop.** A proportional loop gives the speed setpoint, capped by a braking curve:

$$
\omega^* = \mathrm{sign}(e)\,\min\left(k_{p,\theta}|e|,\ \sqrt{2\,a_\text{max}|e|},\ \omega_\text{max}\right)
$$

$\sqrt{2a|e|}$ is the highest speed from which the motor can still stop within the remaining
distance at $a_\text{max}$. The result is a near time-optimal trapezoidal move with no profile
generator, and without the overshoot a plain P loop would have on long moves.

## 7. Calibration ([`foc_calib.c`](../firmware/core/src/foc_calib.c))

A non-blocking state machine runs in the same PWM interrupt as the controller.

| State | What happens | Result |
|---|---|---|
| ADC offset | outputs off, average 0.05 s of samples | per-phase zero-current offset |
| Align | ramp current at $\theta_e = 0$ over 0.3 s (ramping avoids a violent snap) | rotor d axis on phase a |
| Resistance | integral current loop holds $I_\text{cal}$ | $R = \bar V / \bar I$ |
| Inductance | add $\pm V$ each period on top of the holding voltage | $L = V T_s / \overline{\lvert\Delta i\rvert}$ |
| Sweep + / settle | rotate the field $N$ electrical turns, wait | direction, $p = 2\pi N / \Delta\theta_\text{enc}$, offset |
| Sweep − / settle | back to 0, wait | second offset reading |

**Why the inductance method works.** Over one period
$\Delta i = (v - R i)\,T_s / L$. The $R i$ term is the same in both half-cycles and cancels in
the average of $|\Delta i|$, leaving $V T_s / L$ whichever sample the alternation starts on.

**Why forward and backward.** Friction makes the rotor stop slightly behind the field in the
direction it came from. Averaging the two offset readings (as a circular mean of sin/cos, so
it works across 0/2π) cancels that error.

**Checks.** Calibration stops with an error, and leaves the outputs off, if the current can't
be reached (open phase), R or L is implausible, the encoder doesn't move, or the measured pole
pairs differ from the configured value. Each case has a test.

## 8. Timing

| Item | Value |
|---|---|
| PWM / current loop | 20 kHz ($T_s$ = 50 µs) |
| Speed and position loops | 2 kHz (every 10th interrupt) |
| Current-loop bandwidth | 1 kHz |
| Speed-loop bandwidth | 30 Hz |
| PLL natural frequency | 150 Hz |

Per interrupt the core computes four sin/cos, one square root (for the voltage limit) and a
few dozen multiply-adds, all in single precision. The position loop adds one more square root
on every 10th interrupt. On the STM32F407 at 168 MHz one 50 µs period is 8400 CPU cycles; the
DWT cycle counter shows how many of them the interrupt uses.
