#!/usr/bin/env python3
"""Minimal Modbus RTU master used to exercise the STM32 slave.

No third-party dependency is required except pyserial for the serial port
(`pip install pyserial`). The frame builder / CRC can be tested offline:

    python tools/modbus_master.py --self-test

Examples:

    python tools/modbus_master.py --port COM5 --read 0 8
    python tools/modbus_master.py --port COM5 --write 1 650      # setpoint = 65.0 C
    python tools/modbus_master.py --port COM5 --write 3 80       # Kp = 8.0
    python tools/modbus_master.py --port COM5 --monitor          # poll forever
"""
import argparse
import struct
import sys
import time

REG_NAMES = {
    0: "TEMP_x10",
    1: "SET_x10",
    2: "PWM_pct",
    3: "Kp_x10",
    4: "Ki_x10",
    5: "Kd_x10",
    6: "ENABLE",
    7: "VERSION",
}


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def build(addr: int, func: int, payload: bytes) -> bytes:
    frame = bytes([addr, func]) + payload
    return frame + struct.pack("<H", crc16(frame))


def check(frame: bytes) -> bool:
    return len(frame) >= 4 and crc16(frame[:-2]) == struct.unpack("<H", frame[-2:])[0]


def read_registers(ser, addr: int, start: int, count: int):
    ser.reset_input_buffer()
    ser.write(build(addr, 0x03, struct.pack(">HH", start, count)))
    time.sleep(0.05)
    resp = ser.read(5 + count * 2)
    if not resp:
        raise RuntimeError("no response (check wiring / slave address / baud rate)")
    if not check(resp):
        raise RuntimeError(f"bad CRC in response: {resp.hex(' ')}")
    if resp[1] & 0x80:
        raise RuntimeError(f"exception 0x{resp[2]:02X}")
    byte_count = resp[2]
    values = struct.unpack(">" + "H" * (byte_count // 2), resp[3:3 + byte_count])
    return values


def write_register(ser, addr: int, reg: int, value: int):
    ser.reset_input_buffer()
    ser.write(build(addr, 0x06, struct.pack(">HH", reg, value)))
    time.sleep(0.05)
    resp = ser.read(8)
    if not resp:
        raise RuntimeError("no response")
    if not check(resp):
        raise RuntimeError(f"bad CRC: {resp.hex(' ')}")
    if resp[1] & 0x80:
        raise RuntimeError(f"exception 0x{resp[2]:02X}")
    return resp


def self_test() -> int:
    checks = []
    checks.append(("crc16 known vector", crc16(b"123456789") == 0x4B37))
    frame = build(1, 0x03, struct.pack(">HH", 0, 2))
    checks.append(("frame length", len(frame) == 8))
    checks.append(("frame header", frame[:6] == bytes([0x01, 0x03, 0x00, 0x00, 0x00, 0x02])))
    checks.append(("frame crc accepted", check(frame)))
    broken = bytearray(frame)
    broken[-1] ^= 0xFF
    checks.append(("corrupted frame rejected", not check(bytes(broken))))

    failed = 0
    for name, ok in checks:
        print(("PASS " if ok else "FAIL ") + name)
        failed += 0 if ok else 1
    print("read frame:", frame.hex(" "))
    return 0 if failed == 0 else 1


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--slave", type=int, default=1)
    parser.add_argument("--read", nargs=2, type=int, metavar=("START", "COUNT"))
    parser.add_argument("--write", nargs=2, type=int, metavar=("REG", "VALUE"))
    parser.add_argument("--monitor", action="store_true")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()

    if args.self_test:
        return self_test()

    if not args.port:
        parser.error("--port is required (or use --self-test)")

    try:
        import serial  # noqa: WPS433 (optional dependency)
    except ImportError:
        print("pyserial is required: pip install pyserial", file=sys.stderr)
        return 2

    ser = serial.Serial(args.port, args.baud, timeout=0.5)
    print(f"open {args.port} @ {args.baud} 8N1")

    if args.read:
        start, count = args.read
        for i, value in enumerate(read_registers(ser, args.slave, start, count)):
            name = REG_NAMES.get(start + i, f"REG{start + i}")
            print(f"  {start + i:>2} {name:<10} = {value} (0x{value:04X})")

    if args.write:
        reg, value = args.write
        write_register(ser, args.slave, reg, value)
        print(f"  wrote REG{reg} = {value}")

    if args.monitor:
        try:
            while True:
                values = read_registers(ser, args.slave, 0, 3)
                print(f"T={values[0] / 10:5.1f}C  SET={values[1] / 10:5.1f}C  PWM={values[2]:3d}%")
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass

    ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
