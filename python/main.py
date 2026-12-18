"""Record a timed run. Press B1 to arm or use --no-balance for measurement only."""

import argparse
import csv
import math
import statistics
import time
from pathlib import Path

import serial

from controller import ARMED, BALANCE, INIT, LOCKED_OUT, controller, shortangle
from uart import BAUD, TIMEOUT, command, exchange

# Defaults for Run Python File in VS Code
PORT = "/dev/ttyACM0"
Ts = 1 / 200  # host control period [s]
DURATION = 20.0  # run time including the wait for B1 [s]
BALANCE_ENABLED = True  # B1 is still required to arm
REFERENCE = 0.0  # arm reference [rad]
CSV = Path(__file__).resolve().parents[1] / "balance.csv"

COLUMNS = ("time_s", "i_des_A", "current_A", "theta1_rad", "theta2_short_rad", "omega1_rad_s", "omega2_rad_s", "w_rad", "mode", "button", "stopped", "roundtrip_ms")


def run(port, duration, balance, w, rows):
    period = round(Ts * 1e9)  # All scheduling uses the monotonic clock in ns.
    state, i_des = INIT, 0.0
    sequence = 0
    missed = 0
    previous = start = release = time.perf_counter_ns()
    finish = start + round(duration * 1e9)
    try:
        while release < finish:
            remaining = release - time.perf_counter_ns()
            if remaining > 0:
                time.sleep(remaining * 1e-9)

            now = time.perf_counter_ns()
            if now >= finish:
                missed += math.ceil((finish - release) / period)  # include skipped slots at the end
                break
            # Skip elapsed slots. Never replay a queue of old commands.
            skipped = max(0, (now - release) // period)
            missed += skipped
            release += (skipped + 1) * period
            if state in (ARMED, BALANCE) and now - previous >= 2 * period:
                raise TimeoutError("Host command is stale")
            previous = now

            values, button, stopped = exchange(port, sequence, state, i_des)
            received = time.perf_counter_ns()
            sequence = (sequence + 1) & 0xFF
            theta1, theta2, current, omega1, omega2 = values
            x = (theta1, shortangle(theta2 - math.pi), omega1, omega2)

            # Log the command just sent. This measurement determines the NEXT command.
            t = (now - start) * 1e-9
            roundtrip_ms = (received - now) * 1e-6
            rows.append((t, i_des, current, *x, w, state, int(button), int(stopped), roundtrip_ms))
            if balance:
                state, i_des = controller(state, x, w, button, stopped)
                if state == LOCKED_OUT:
                    break
    except BaseException:
        # The previous reply may be incomplete. Do not wait for another one or
        # hide the original error. The MCU expires active commands independently.
        try:
            port.write(command(sequence, LOCKED_OUT if state == LOCKED_OUT else INIT, 0.0))
        except OSError:
            pass
        raise

    # The stop switch or a timeout can latch between the last sample and shutdown.
    shutdown = LOCKED_OUT if state == LOCKED_OUT else INIT
    _, _, stopped = exchange(port, sequence, shutdown, 0.0)
    return missed, LOCKED_OUT if stopped else state


def report(rows, missed):
    if len(rows) < 2:
        return
    rate = (len(rows) - 1) / (rows[-1][0] - rows[0][0])
    times = sorted(row[-1] for row in rows)
    intervals = [round((b[0] - a[0]) * 1000, 6) for a, b in zip(rows, rows[1:])]
    p99 = times[math.ceil(0.99 * len(times)) - 1]
    missed_deadlines = sum(t >= 2 * Ts * 1000 for t in intervals)
    print(f"{len(rows)} samples, {rate:.2f} Hz, {missed} skipped slots")
    print(f"Round trip [ms] median {statistics.median(times):.3f}, p99 {p99:.3f}, max {times[-1]:.3f}")
    print(f"Round trips over Ts {sum(t > Ts * 1000 for t in times)}, longest send interval {max(intervals):.3f} ms")
    if missed_deadlines:
        print(f"Send intervals at or above the active stop threshold ({2 * Ts * 1000:g} ms) = {missed_deadlines}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", default=PORT, help="e.g. /dev/ttyACM0 or COM5")
    parser.add_argument("--duration", type=float, default=DURATION, help="seconds")
    parser.add_argument("--balance", action=argparse.BooleanOptionalAction, default=BALANCE_ENABLED, help="allow B1 to arm balancing")
    parser.add_argument("--reference", type=float, default=REFERENCE, help="arm reference [rad]")
    parser.add_argument("--csv", default=CSV, help="save samples after shutdown")
    args = parser.parse_args()
    if not math.isfinite(Ts) or not 0 < Ts < TIMEOUT:
        parser.error("Ts must be positive and shorter than the MCU command timeout")
    if not math.isfinite(args.duration) or args.duration < Ts:
        parser.error("Duration must be finite and at least one sample")
    if not math.isfinite(args.reference):
        parser.error("Reference must be finite")

    if args.csv:
        path = Path(args.csv)
        try:
            if path.exists() and not path.is_file():
                parser.error(f"Expected a CSV file at {path}")
            # Check write access without clearing an existing recording.
            with open(args.csv, "a"):
                pass
        except OSError as error:
            parser.error(f"Cannot open CSV file: {error}")

    rows = []
    try:
        with serial.Serial(args.port, BAUD, timeout=TIMEOUT, write_timeout=TIMEOUT) as port:
            time.sleep(0.1)
            port.reset_input_buffer()
            print("Balance mode. Press B1 to arm." if args.balance else "Measurement only, motor disabled", flush=True)
            missed, state = run(port, args.duration, args.balance, args.reference, rows)
        report(rows, missed)
        if state == LOCKED_OUT:
            print("Stop latched. Check D7, angle and timing, then reset the Nucleo before rearming.")
    except KeyboardInterrupt:
        print("Stopped by user")
    except (OSError, ValueError) as error:
        raise SystemExit(f"Stopped after {len(rows)} samples: {error}") from error
    finally:
        if args.csv and rows:
            with open(args.csv, "w", newline="") as output:
                writer = csv.writer(output)
                writer.writerow(COLUMNS)
                writer.writerows(rows)
            print(f"Saved recording to {args.csv}")


if __name__ == "__main__":
    main()
