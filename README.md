# Rotary pendulum with Python control

Python runs the 200 Hz balance controller and records the experiment. The NUCLEO-F446RE runs the 10 kHz current controller using PlatformIO and Mbed OS. Start with the supplied recording. You can plot it without a board.

## Set up Python and plot the example

Install [Miniforge3](https://github.com/conda-forge/miniforge). Open a terminal on Linux or the **Miniforge Prompt** on Windows. Run the commands from the project root, where `platformio.ini` lives.

```sh
conda create -n rotpen-env python=3.12 pip
conda activate rotpen-env
python -m pip install -r python/requirements.txt
python python/plot.py
```

[plot.py](python/plot.py) opens [balance.csv](balance.csv). The three panels show angles, angular velocities and motor currents. The supplied 20 s run has 4,000 samples. In the CSV, the first `ARMED` command occurs at 2.105 s and the first `BALANCE` command at 4.035 s.

In each new terminal, run `conda activate rotpen-env`. In VS Code, install the Python extension and use **Python: Select Interpreter** to select the Python executable in `rotpen-env`. **Run Python File** runs the currently open script.

**[main.py](python/main.py) allows B1 to arm the controller by default.** It uses `/dev/ttyACM0`, 200 Hz, 20 s and a zero arm reference. When using **Run Python File**, set `PORT` for your board and `BALANCE_ENABLED = False` for measurement only.

**Keep the example recording.** By default, even a partial run with samples overwrites `balance.csv`. Use `--csv` as shown below or change `CSV` in `main.py`. The output folder must already exist.

## Check the board with the motor supply off

1. Check the [normally closed stop switch](#mechanical-stop-switch). Connect the ST-LINK USB port. Close any serial monitors or other programs using the same port.
2. Place the arm at its intended zero with the pendulum hanging down. Reset or upload in this position to establish both encoder zeros.
3. Open the project in VS Code with PlatformIO IDE. After switching branches or changing `mbed_app.json`, run **PlatformIO: Clean** once to rebuild Mbed with the correct settings. Use **PlatformIO: Build** and **PlatformIO: Upload**. The bridge starts disabled.
4. Find the ST-LINK serial port and use it in the commands below. On Windows, replace `/dev/ttyACM0` with the port name, for example `COM5`. Windows timing still needs testing.

```sh
python -m serial.tools.list_ports -v
python python/main.py /dev/ttyACM0 --no-balance --csv capture.csv
python python/plot.py capture.csv
```

- With `--no-balance`, every command disables the drive, even if you press B1. Move the joints by hand. The arm starts at zero. The pendulum error is zero upright and wraps between +π and −π when pointing down. The velocities use continuous angles.
- Check the terminal for skipped slots, round-trip times and the longest send interval. A skipped slot means the PC missed a scheduled update. A round trip over 5 ms need not cause a skipped slot. A send interval of **10 ms or more** would stop active control. Resolve timing errors and check USB and PC load before arming.
- With the motor supply **still off**, try the sequence below. Verify B1, LED, bridge enable (PB9), stop switch and timeout behaviour on your rig before applying motor power. Check free travel, current direction and the supply configuration. The firmware assumes 24 V and has no arm travel limit or PB8 driver-fault handling.

## Supervised balancing

```sh
python python/main.py /dev/ttyACM0 --balance --duration 20 --csv run_01.csv
python python/plot.py run_01.csv
```

1. The `--balance` option overrides `BALANCE_ENABLED = False` for this run. Start with the default zero arm reference. The optional `--reference` sets it in radians. The 20 s timer starts after the port opens and the startup wait ends. It includes the wait for B1.
2. After the terminal prompt, press the blue B1 button once. The LED blinks while armed. Bring the pendulum upright by hand. At an upright error of 10° or less, Python requests balancing and the LED lights continuously.
3. Press B1 again to disarm. You can rearm during the same run. The encoder zeros stay unchanged. At 30° or more from upright during balancing, the system locks out until reset. The Nucleo also checks the latest filtered angle when it receives a balance command.
4. Normal completion sends a disabled request. To end the program early, focus the terminal and press **Ctrl+C**. Python attempts to disable the drive and saves the samples collected so far. Use the mechanical stop to stop the drive independently of the PC.

After a latched stop, end the host program, correct the cause, return the arm and pendulum to the reset position, reset the Nucleo and start a new run.

## Working on the controller

- Start in [controller.py](python/controller.py). The state is `x = (theta1, shortangle(theta2 - pi), omega1, omega2)` in rad and rad/s. The LQR requests `i_des = V*w - K*x`, limited to ±0.5 A before friction compensation. With the other states and reference at zero, the request saturates at about 8.33° from upright, inside the capture band.
- `K` contains the four feedback gains in state order. `V` scales the arm reference `w`. The gains already account for the motor constant, so `i_des` is in amperes. To test new gains, edit [controller.py](python/controller.py) and restart [main.py](python/main.py). No firmware rebuild is needed.
- [main.py](python/main.py) sends one command, waits for the reply and uses that measurement to compute the **next** command. This adds roughly one sample of feedback delay. Keep plotting and terminal output outside this loop.
- In the CSV, `time_s` is the host request time. Each row pairs the **sent** current request, reference and mode with the latest filtered measurements, B1 event and stop flag from the reply. The measured current can reflect earlier commands. `roundtrip_ms` includes the UART exchange and host processing up to receipt of the decoded reply.

## Five-minute balance test

The [Linux recording](balance_5min_test.csv) shows soft real-time performance on one PC at 200 Hz and 230400 baud.

- **Balance** lasted 294.78 s without interruption. Excluding the first 2 s after capture, the upright error was 0.172° RMS (0.790° peak) and the arm error was 2.016° RMS at zero reference.
- **Host timing** covered all 60,000 slots. Of the send intervals, 99.5% were within 5 ms ± 50 µs. The longest was 6.788 ms.
- **Round trips** took 2.346 ms at the median, 3.186 ms at the 99th percentile and 4.975 ms at most. One reply finished 43 µs after the next scheduled start because the request started late. No update was skipped.

## Timing and control

- Python skips fully elapsed slots instead of sending old commands in a burst. While armed or balancing it rejects a command after a gap of two host periods. USB and host scheduling introduce jitter.
- [realtime_thread](lib/realtime_thread/realtime_thread.cpp) polls non-blocking UART at 5 kHz. It checks the command and returns one complete snapshot. A fresh local B1 event is required before the host can arm. An invalid active frame, out-of-sequence active command or armed communication timeout latches the stop.
- [IO_handler](lib/IO_handler/IO_handler.cpp) monitors command age and the time since the fast loop published a filtered sample. While the drive is enabled, the 5 kHz ticker interrupt latches a stop if either the command reaches 12 ms or the sample reaches 1 ms. This still depends on a working MCU clock and interrupts. The 10 kHz loop also checks command age. Confirm actual shutdown latency at PB9 on the rig. A latched stop forces PB9 and the LED low even if PWM is still running. PB4 marks processing of a complete request and PB5 marks the fast loop.
- [fast_realtime_thread](lib/fast_realtime_thread/fast_realtime_thread.cpp) retains the 10 kHz PI loop, 20 kHz PWM, 680 Hz notches, 100 Hz differentiators and 125 Hz measurement low-pass filters. The 125 Hz cutoff is above the 100 Hz Nyquist frequency of the 200 Hz host. Higher-frequency motion or noise can alias into the host measurements. Motor disable resets the PI and setpoint smoother while measurement filters continue running.
- The fast thread holds the current request, adds ±0.0205 A friction compensation to nonzero requests, and applies the existing 500 Hz setpoint smoother. It limits the compensated setpoint and the resulting current reference to ±1 A. It also applies the 2 V motor deadzone offset when calculating PWM.
- The current measurement uses the HS26 gain correction of 1.07. The current PI uses `Kp = 2.5 / 1.07` and `Tn = 1.31 mH / 4.12 Ω`.
- The optional 3 kHz roll-off in the current controller is disabled by default. To enable it, uncomment `#define ENABLE_CURRENT_ROLLOFF` in `fast_realtime_thread.cpp`, then rebuild and upload the firmware.

## Mechanical stop switch

With power off, connect the switch's normally closed contacts (COM and NC) between Arduino D7 (`PA_8`, CN9 pin 8) and GND (CN6 pin 6 or 7). See the [ST Nucleo-64 connector tables](https://www.st.com/resource/en/user_manual/dm00105823-stm32-nucleo64-boards-mb1136-stmicroelectronics.pdf#page=48).

```text
CN9 pin 8                  normally closed switch       CN6 pin 6 or 7
D7 (PA_8)  o-------------------[ COM / NC ]------------o GND
```

- **Connected and released** — The contact holds D7 low. B1 can arm during a balancing run.
- **Pressed or unplugged** — The contact opens and the internal pull-up takes D7 high. After 20 ms debounce, the firmware disables the H-bridge and latches the stop. An open input at startup also locks out the bridge.
- **Recovery** — Reconnect or release the switch, press the Nucleo RESET button, then use B1 to arm. B1 alone cannot clear the stop.

The switch is a firmware input. It does not physically disconnect the motor supply.

## UART format

The [Python UART code](python/uart.py) uses **230400 baud**, 8N1 and little-endian float32 values. Both frames end with CRC-16/CCITT-FALSE over all preceding bytes (polynomial `0x1021`, initial `0xffff`, no reflection or final XOR, low byte first).

| Direction    | Byte 0           | Byte 1          | Payload from byte 2                                                               | Total including CRC |
| ------------ | ---------------- | --------------- | --------------------------------------------------------------------------------- | ------------------- |
| Python → MCU | `0xA0` OR mode   | Sequence        | Current request [A]                                                               | 8 bytes             |
| MCU → Python | `0x50` OR status | Echoed sequence | Arm angle, pendulum angle [rad], current [A], arm and pendulum velocities [rad/s] | 24 bytes            |

Modes are 0 for INIT, 1 for ARMED, 2 for BALANCE and 3 for LOCKED_OUT. Only BALANCE permits nonzero current. Status bit 0 reports a debounced B1 press and bit 1 reports a latched stop. INIT starts a session with zero current. The sequence increments modulo 256. Python stops on a bad reply.

Keep `BAUD` in [uart.py](python/uart.py) identical to the baud rate set for `BufferedSerial` in [main.cpp](src/main.cpp). The 32 bytes take about 1.39 ms on the wire. The host sets `Ts = 1 / 200` in [main.py](python/main.py), allowing 5 ms per exchange including USB, MCU processing and host scheduling.

<details>
<summary>Earlier baud rate tests on the NUCLEO-F446RE</summary>

These tests compared 250 Hz and 500 Hz. The student version runs at 200 Hz.

On the Linux test laptop, 460800 baud at 500 Hz produced send gaps of at least 4 ms in both timed runs. Such a gap would stop active control at that rate. At 921600, 1000000 and 2000000 baud, requests repeatedly timed out. At 250 Hz, both 230400 and 460800 baud returned all 7500 scheduled samples in 30 seconds. We chose 230400 because the longest measured UART thread iteration was 120 µs versus 195 µs at 460800, within a 200 µs period.

A temporary firmware build timed the thread bodies and counted ticker interrupts and thread wake-ups separately. The PI calculations ran with PWM and bridge enable held low. The following measurements cover the 30 s run at 230400 baud.

| Thread                 | Ticker events | Iterations | Start-to-start interval | Longest measured execution time |
| ---------------------- | ------------: | ---------: | ----------------------: | ------------------------------: |
| `realtime_thread`      |        150022 |     150022 |              188–214 µs |                          120 µs |
| `fast_realtime_thread` |        300044 |     300044 |               90–110 µs |                           35 µs |

The normal build omits these counters. PB4 pulses on complete requests, so its frequency reflects host traffic. PB5 marks each fast loop iteration.

With the normal firmware and motor disabled, a 60 s run returned all 15000 samples at 250 Hz. Five round trips exceeded 4 ms. The longest send interval was 6.914 ms, below the 8 ms host stop threshold used at 250 Hz. Repeat the disabled measurement on the intended host. USB and OS timing can vary.

</details>
