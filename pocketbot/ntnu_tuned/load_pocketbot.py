"""Validate a plan and load it over the Pocket Bot's 3.3 V UART."""

import argparse
import binascii
import json
import time
from pathlib import Path

from sokoban import checked_tape


def encode_payload(plan, robot_id):
    ids, run_id, sequence = checked_tape(plan)
    slot = ids.index(robot_id)
    body = f"{run_id}{slot}{sequence}".encode("ascii")
    checksum = binascii.crc_hqx(body, 0xffff)
    acknowledgement = f"LOADED {run_id} {slot} {len(plan['steps'])}"
    return body + f"{checksum:04X}".encode("ascii"), acknowledgement


def load(port, plan, robot_id):
    wire, acknowledgement = encode_payload(plan, robot_id)
    import serial

    with serial.Serial(port, 9600, timeout=0.25, write_timeout=2) as uart:
        uart.reset_input_buffer()
        uart.write(b"?")
        wait_for(uart, "READY", 4)
        uart.write(b"P" + wire + b"\n")
        wait_for(uart, acknowledgement, 4)
    return acknowledgement


def wait_for(uart, expected, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line = uart.readline().decode("ascii", errors="replace").strip()
        if line == expected:
            return
        if line.startswith("ERR "):
            raise OSError(line)
    raise OSError(f"Pocket Bot did not return {expected!r}. Check firmware, calibration and UART.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--robot", type=int, required=True, help="robot marker ID")
    parser.add_argument("--port", help="serial port such as COM4")
    parser.add_argument("--inspect", action="store_true", help="validate and print frames without UART")
    args = parser.parse_args()
    if not args.inspect and not args.port:
        parser.error("--port is required for upload")
    try:
        plan = json.loads(args.plan.read_text(encoding="utf-8-sig"))
        if args.inspect:
            payload, acknowledgement = encode_payload(plan, args.robot)
            print(f"P{payload.decode('ascii')}\nExpected reply: {acknowledgement}")
        else:
            print(load(args.port, plan, args.robot))
    except (OSError, ValueError, KeyError, ImportError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
