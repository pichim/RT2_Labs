# Rotary Pendulum

Rotary Pendulum Mbed project for Control Systems 2 with an RL controller for swing-up and balance.

## Firmware

- The provided `fast_realtime_thread` runs at 10 kHz. It samples the encoders and current, applies the encoder notches and velocity filters, and runs PI current control. Hardware PWM runs at 20 kHz.
- [`realtime_thread.cpp`](lib/realtime_thread/realtime_thread.cpp) runs the actor at 500 Hz using the latest filtered encoder measurements. The fast and outer loops have separate tickers. PlatformIO/Mbed targets NUCLEO-F446RE. The MATLAB app handles logging and references.
- The embedded weights come from the encoder-trained cubic seed-0 checkpoint selected at 200k decisions in `RL_Rotary_Pendulum`. Training used a simulated 1 kHz encoder with a 100 Hz velocity filter and 75 µrad RMS angle noise per joint. The [weights header](lib/realtime_thread/rl_actor_weights.h) records the exported actor's SHA-256.
- The symmetric `7 → 16 → 16 → 1` actor takes sine and cosine of the arm error and the upright pendulum error, both joint speeds scaled by 30 rad/s, and the previous normalized current request. The outer loop limits its request to ±1 A.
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

Test the switch with the motor supply off before using it on the rig. The debounce callback can miss a switch opening between its final pin read and re-enabling the rising-edge interrupt. Use an independent means of cutting motor power for powered tests.

## Run the RL controller

1. With the motor supply off, build and upload with PlatformIO. Reset with the pendulum hanging down and the arm at its intended zero. Rearming preserves the encoder zero.
2. Set MATLAB amplitude and offset to zero for a swing-up from rest. The first B1 press enters `ARMED` and blinks the LED with the bridge disabled.
3. The second B1 press enters `RUNNING` and makes the LED solid. The actor starts with a previous request of zero and a virtual arm-angle offset of 0.15 rad for one 2 ms cycle. The encoder and logged angle retain their measured values.
4. B1 disarms back to `INIT` during a run. The controller enters `LOCKED_OUT` when the mechanical stop latches or either filtered joint speed exceeds 30 rad/s when starting the actor or during a run. The LED turns off and an MCU reset is required.

## MATLAB logging and evaluation

Open `GPA_nucleo_UART_exported` from [`matlab/app`](matlab/app) and press **Start** in the time measurement panel to record. Start recording before the second B1 press to capture the swing-up. At 500 Hz, downsampling 1 records about 2 s and captures the single-cycle startup request. Downsampling 2 records about 4 s and downsampling 5 about 10 s.

The GUI reference `w` is the desired arm angle in radians. The actor uses `theta1 - w`, with the startup offset added on the first cycle. To test a constant target once balanced, set amplitude to zero, offset to the desired angle, and frequency to a positive value. The reference returns to zero when the recording ends.

The app fields `Current`, `Arm Enc.`, and `Pend. Enc.` show calibrated current [A] and continuous encoder angles [rad], with pendulum zero downward. The workspace variable `data` stores time [s] in `data.time` and the six channels below in `data.values`.

1. Current request before compensation and smoothing [A]
2. Filtered measured current [A]
3. Arm angle [rad]
4. Wrapped pendulum error relative to upright [rad]
5. Arm angular velocity [rad/s]
6. Pendulum angular velocity [rad/s]

With the project root as MATLAB’s current folder, run the plot script to open the [recorded swing-up](matlab/data_rl_swingup.mat) in three panels. The recording has 1,000 samples at 4 ms intervals. In this run, the peak measured current was 0.692 A and the pendulum stayed within 1.1° of upright over the last second.

```matlab
run('matlab/eval_rl_swingup.m')
```

The script loads `data_rl_swingup.mat` from the `matlab` folder. Save new recordings under a separate name to keep the bundled example.

## Hardware checks

- Confirm full joint clearance, encoder directions, current-sensor zero and polarity, drive direction, and the configured 24 V supply. The firmware allows continuous arm rotation. PB8 driver-fault handling remains open.
- Verify current response, ripple and disable behavior. [`inv_rot_pen_ini.m`](matlab/inv_rot_pen_ini.m) is the LQR and Simulink reference and requires Control System Toolbox. It contains the shared current-loop and filter models. Use the B1 sequence above for the RL firmware. The linear R/L check omits back-EMF, PWM ripple, deadzone, limits and computation delay.
- Measure the 100 µs fast loop on PB5 and the 2 ms outer loop on PB4 while logging/transmitting. Verify B1, the LED, and PB9 through start, disarm, mechanical stop, and reset. Thread flags do not count missed ticks. If the outer loop stalls while the fast loop runs, the fast loop retains the last motor command. UART disconnection leaves the controller running.
- GPA excitation and update remain commented out. A future outer-loop GPA measurement must stay below 250 Hz and within the useful measurement bandwidth. The retained SLDRT UART models are references.
