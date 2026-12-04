# Hardware setup

Target: **STM32F407 Discovery** (STM32F407VG, Cortex-M4F at 168 MHz, on-board ST-LINK).
The control core is hardware-independent; a port implements the three functions in
[`firmware/hal/foc_hal.h`](../firmware/hal/foc_hal.h).

## Parts

| Part | Notes |
|---|---|
| STM32F407 Discovery | programmer and debugger on board (USB) |
| Brushless motor | any three-phase BLDC / PMSM within the driver's current rating |
| Three-phase driver board **with current sensing** | small motors (up to about 1.4 A): X-NUCLEO-IHM07M1 (L6230). Larger motors: a DRV8302 board. A drone ESC doesn't fit: its firmware can't be replaced |
| Magnetic encoder | AS5047P (14-bit, SPI) recommended, or AS5600 (12-bit, I²C), with a diametric magnet on the end of the shaft |
| 12 V supply with current limit | a lab bench supply; set the limit to 1–2 A for the first tests |

Check the motor's label (KV, voltage, current) or measure its phase-to-phase resistance with a
multimeter. The driver must handle the motor's current, and the calibration current (`i_cal`)
must stay well below both ratings.

## Signals

| Signal | STM32 side | Why |
|---|---|---|
| 3 × PWM (phases A, B, C) | TIM1 CH1–CH3, centre-aligned | TIM1 is the advanced motor-control timer |
| Driver enable(s) | GPIO outputs | `foc_outputs_t.enable`: off on fault |
| 2–3 × current-sense outputs | ADC inputs, **injected** conversions triggered by TIM1 | sampled at the PWM centre, where the current ripple is at its mean |
| Bus voltage divider | ADC input | under/over-voltage protection, SVPWM scaling |
| Encoder | SPI (AS5047P) or I²C (AS5600) | absolute rotor angle |
| Ground | common ground between all boards | |

Several Discovery pins are already used by its on-board audio chip, accelerometer, microphone
and USB. Choose free pins with the board's user manual (UM1472, pin-assignment tables) and
check them in STM32CubeMX before wiring.

## Bring-up order

Move to the next step only once the previous one works.

1. **PWM without motor:** check 20 kHz centre-aligned PWM on all three phases with a scope.
2. **Current sensing:** with the outputs off, print the three phase currents. They should read
   close to zero and stay steady; calibration removes the remaining offset.
3. **Encoder:** turn the shaft by hand and print the angle. It should be smooth over 0–2π with
   no jumps.
4. **Calibration at low current:** set `i_cal` to about 20 % of the motor's rating, keep the
   supply current-limited, and run `foc_calib`. Compare R with a multimeter measurement
   (phase-to-phase ÷ 2) and check the pole pairs (magnets ÷ 2).
5. **Current mode:** command a small `i_q`. The motor should produce a steady torque you can
   feel, with no growling. Reverse the sign and the torque reverses.
6. **Speed mode**, then **position mode**, with conservative limits first.

## Safety

- Use a current-limited supply until the protection has been tested on the real board.
- Test the over-current trip deliberately, with a low `i_trip`, before trusting it.
- Keep fingers and loose wires away from the shaft, and clamp the motor down.
- To stop the motor in an emergency, disconnect the supply, not just the USB.
