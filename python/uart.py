"""One request followed by one reply, little-endian, 8N1."""

import math
import struct
from binascii import crc_hqx
from time import perf_counter_ns

from controller import BALANCE, I_MAX, INIT, LOCKED_OUT

BAUD = 230400  # Match BufferedSerial in src/main.cpp.
COMMAND = struct.Struct("<BBf")  # Mode, sequence, current in A. Append CRC below.
REPLY = struct.Struct("<BB5fH")  # Status, sequence, theta1, theta2, current, omega1, omega2, CRC.
TIMEOUT = 0.012  # Seconds. Match the command timeout in IO_handler.cpp.


def command(sequence, state, i_des):
    if not INIT <= state <= LOCKED_OUT or not math.isfinite(i_des) or abs(i_des) > I_MAX:
        raise ValueError("Invalid motor command")
    if state != BALANCE and i_des != 0:
        raise ValueError("Current requested outside BALANCE")
    packet = COMMAND.pack(0xA0 | state, sequence, i_des)
    return packet + struct.pack("<H", crc_hqx(packet, 0xFFFF))


def exchange(port, sequence, state, i_des):
    packet = command(sequence, state, i_des)
    start = perf_counter_ns()
    if port.write(packet) != len(packet):
        raise OSError("Incomplete UART write")
    data = port.read(REPLY.size)
    if len(data) != REPLY.size or perf_counter_ns() - start >= TIMEOUT * 1e9:
        raise TimeoutError(f"UART deadline missed ({len(data)}/{REPLY.size} bytes)")
    status, echo, *values, crc = REPLY.unpack(data)
    if (status & 0xFC) != 0x50 or echo != sequence or crc_hqx(data[:-2], 0xFFFF) != crc:
        raise ValueError("Invalid UART reply (header, sequence or CRC)")
    if not all(map(math.isfinite, values)):
        raise ValueError("Invalid UART measurement")
    return values, bool(status & 1), bool(status & 2)
