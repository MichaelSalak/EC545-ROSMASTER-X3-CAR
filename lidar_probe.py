#!/usr/bin/env python3
"""
Lidar diagnostic: which port is the lidar, and what baud rate does it use?

For each serial port (the motor board is skipped unless --all), and each
common RPLIDAR baud rate, it:
  1. listens for 0.5 s (is something already streaming?)
  2. asks for device INFO and HEALTH
and prints what came back. Wheels never move.

    python3 lidar_probe.py
    python3 lidar_probe.py --all       # also probe the motor board port
"""

import argparse
import glob
import os
import time

import serial

BAUDS = [115200, 256000, 1000000]     # A1/A2M8, A2M12/A3/S1, S2
GET_INFO = b"\xA5\x50"
GET_HEALTH = b"\xA5\x52"
STOP = b"\xA5\x25"
RESET = b"\xA5\x40"
MODELS = {0x18: "A1", 0x28: "A2", 0x38: "A3", 0x61: "S1", 0x71: "S2"}


def hexs(b):
    return " ".join("{:02X}".format(x) for x in b[:32]) + (" ..." if len(b) > 32 else "")


def ask(ser, cmd, n):
    ser.reset_input_buffer()
    ser.write(cmd)
    got = bytearray()
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline and len(got) < n + 16:
        got.extend(ser.read(64))
    return bytes(got)


def probe(port, baud):
    print("  baud {:>7}: ".format(baud), end="")
    try:
        ser = serial.Serial(port, baud, timeout=0.1)
    except Exception as e:
        print("cannot open ({})".format(e))
        return False
    try:
        ser.setDTR(False)
        time.sleep(0.5)
        idle = bytearray()
        t = time.monotonic() + 0.5
        while time.monotonic() < t:
            idle.extend(ser.read(256))
        ser.write(STOP)
        time.sleep(0.2)
        info = ask(ser, GET_INFO, 27)
        i = info.find(b"\xA5\x5A")
        if i >= 0 and len(info) >= i + 7 + 20:
            body = info[i + 7:i + 27]
            model = MODELS.get(body[0], "model id 0x{:02X}".format(body[0]))
            print("LIDAR FOUND: RPLIDAR {}  firmware {}.{}  hardware {}".format(
                model, body[2], body[1], body[3]))
            h = ask(ser, GET_HEALTH, 10)
            j = h.find(b"\xA5\x5A")
            if j >= 0 and len(h) >= j + 10:
                status = {0: "OK", 1: "WARNING", 2: "ERROR"}.get(h[j + 7], "?")
                print("               health: {} (error code {})".format(
                    status, h[j + 8] | (h[j + 9] << 8)))
                if status == "ERROR":
                    print("               -> lidar is in protection stop; "
                          "unplug its USB for 5 s and replug")
            return True
        print("no info reply. idle bytes: {}  reply: {}".format(
            len(idle), hexs(info) or "(nothing)"))
        if idle:
            print("               idle data looked like: {}".format(hexs(bytes(idle))))
        return False
    finally:
        try:
            ser.write(STOP)
            ser.close()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--all", action="store_true", help="also probe the motor board port")
    a = ap.parse_args()

    motor = os.path.realpath("/dev/myserial") if os.path.exists("/dev/myserial") else None
    links = {}
    for name in ("/dev/myserial", "/dev/rplidar"):
        if os.path.exists(name):
            links.setdefault(os.path.realpath(name), []).append(name)

    ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyTHS*"))
    if not ports:
        print("No serial ports found. Is the lidar USB plugged in?")
        return
    found = []
    for port in ports:
        real = os.path.realpath(port)
        label = ", ".join(links.get(real, []))
        print("{} {}".format(port, "(= {})".format(label) if label else ""))
        if real == motor and not a.all:
            print("  skipped: motor board (use --all to probe it anyway)")
            continue
        if port.startswith("/dev/ttyTHS"):
            print("  skipped: Jetson built-in UART")
            continue
        for baud in BAUDS:
            if probe(port, baud):
                found.append((port, baud))
                break
    print()
    if found:
        for port, baud in found:
            print("Use: python3 lidar_obstacle.py --port {}   (baud {})".format(port, baud))
            if baud != 115200:
                print("     and set LIDAR_BAUD = {} in lidar_obstacle.py".format(baud))
    else:
        print("No lidar answered. Check: lidar spinning? USB reseated at BOTH ends "
              "(micro-USB on the adapter board)? Try another USB port, then run again.")


if __name__ == "__main__":
    main()
