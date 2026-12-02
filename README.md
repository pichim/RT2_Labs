# Rotary Pendulum

Rotary Pendulum Mbed Project for the course Control Systems 2.

## Changes

- The provided `fast_realtime_thread` runs at 10 kHz. It samples the encoders and current, applies the encoder notches and velocity filters, and runs PI current control. Hardware PWM runs at 20 kHz.
- The student code in `realtime_thread.cpp` runs at 500 Hz. Each thread has its own ticker. On each tick the student code reads the latest complete filtered measurements and sends back motor enable and a current request. PlatformIO/Mbed targets NUCLEO-F446RE. The MATLAB app handles logging and references.
- B1 takes `INIT` to `ARMED` (LED blinks), then upright capture enters `BALANCE` (LED solid). B1 cancels arming or disarms back to `INIT`. Reaching the outer angle threshold while balancing enters `LOCKED_OUT` (LED off). Reset the microcontroller to arm again. Bring the pendulum upright by hand.
- Capture/disable bands: 0.174533 / 0.523599 rad from upright. Removed the double encoder negation; velocity filtering and wrapped upright feedback follow Simulink. The student balance law limits its current request to +/-0.5 A.
- Shared MATLAB app UART logging, project-specific telemetry, `m_` member names, `PID_Cntrl`, and only the used second-order additions to `IIR_Filter`. Removed the obsolete serial libraries and committed firmware binary.

- UART/GPA aligned with RCRC and mini_cuboid: validated packet lengths/checksums, fixed GPA storage for up to 100 points, and seven-float complex results. MATLAB computes `Gur`, `Gyr`, and `Gyu = Gyr/Gur`; unused motor/type controls and the startup image are removed.
- Live MATLAB telemetry still uses unaveraged current/theta1/theta2. GUI defaults are zero reference amplitude, logging downsampling 1 (approximately 2 sec at 500 Hz), and a GPA upper frequency of 245 Hz.

- The fast thread holds the current request, adds +/-0.0205 A friction compensation to nonzero requests, and applies the existing 500 Hz setpoint smoother. It limits the compensated setpoint and the resulting current reference to +/-1 A. It also applies the 2 V motor deadzone offset when calculating PWM.
- The current measurement uses the HS26 gain correction of 1.07. The current PI uses `Kp = 2.5 / 1.07` and `Tn = 1.31 mH / 4.12 Ω`.
- The fast thread applies a 125 Hz second-order low-pass before the 500 Hz loop reads the measurements. The modeled filter attenuates by about 13 dB at 250 Hz and adds about 1.8 ms of delay at low frequencies. The fast PI uses the current sample before this filter. Motor disable resets the PI and setpoint smoother. Encoder and measurement filters continue running.
- The 3 kHz current-controller roll-off is off by default. Uncomment `ENABLE_CURRENT_ROLLOFF` in `fast_realtime_thread.cpp` to enable it. MATLAB models both variants.

## Mechanical stop switch

With power off, connect the switch's normally closed contacts (COM and NC) between Arduino D7 (`PA_8`, CN9 pin 8) and GND (CN6 pin 6 or 7).

```text
CN9 pin 8                  normally closed switch       CN6 pin 6 or 7
D7 (PA_8)  o-------------------[ COM / NC ]------------o GND
```

- **Connected and released:** The contact holds D7 low. B1 can arm the controller after reset.
- **Pressed or unplugged:** The contact opens and the internal pull-up takes D7 high. After 20 ms debounce, the firmware disables the H-bridge and latches the stop. An open input at startup also locks out the bridge.
- **Recovery:** Reconnect or release the switch, press the Nucleo RESET button, then use B1 to arm. B1 alone cannot clear the stop.

Test the switch with the motor supply off before using it on the rig.

## Attention before and during hardware testing

- Reset with the pendulum downward and the arm at its intended zero. Rearming does not reset encoders. Start with GUI amplitude and offset both zero; references/angles are rad and velocities rad/s.
- Verify current response, ripple and disable behavior before balancing. The MATLAB R/L check omits back-EMF, PWM ripple, deadzone, limits and computation delay.
- Confirm encoder directions, current-sensor zero/polarity, drive direction and the configured 24 V supply. Arm travel limits and PB8 driver-fault handling are not implemented.
- Measure the 100 µs fast loop on PB5 and the 2 ms student loop on PB4 while logging/transmitting. Thread flags do not count missed ticks. Verify button/LED, capture/disarm and reset behaviour. UART disconnection does not disarm the controller. If the student thread stops updating while the fast loop still runs, the fast loop keeps the last enable flag and current request.
- The app fields `Current`, `Arm Enc.`, and `Pend. Enc.` show calibrated current [A] and continuous encoder angles [rad], with pendulum zero downward. Six logged signals include current request before fast-loop compensation and smoothing, filtered measured current, arm angle, wrapped upright pendulum error, arm velocity, and pendulum velocity.
- GUI references apply only during logging and return to zero afterward. Keep references within permitted arm travel. The retained SLDRT UART models are references only.
- [MATLAB initializer](matlab/inv_rot_pen_ini.m) requires Control System Toolbox. After controller changes, copy printed `K`/`V` into C++, keep sampling/filter settings consistent, then rebuild/upload; MATLAB does not configure firmware automatically.
- GPA excitation/update is commented out. Finalize its measurement path before use; future outer-loop GPA frequencies must stay below 250 Hz and within the useful measurement bandwidth. Hardware balancing and timing remain unverified by software checks.
