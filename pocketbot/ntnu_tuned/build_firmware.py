"""Build firmware for a Midnight Make Pocket Bot V1.0 Rev A at 8 MHz."""

import argparse
import json
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

from load_pocketbot import encode_payload

HERE = Path(__file__).resolve().parent
DRIVERS = ("adc", "battery", "button", "clock", "led", "linesensor", "motor", "serial")
TUNING = {
    "FOLLOW_SPEED": (1, 70), "TURN_SPEED": (1, 40), "TURN_SLOW_SPEED": (1, 40),
    "CENTER_ADVANCE_MS": (0, 2200), "PUSH_FORWARD_PERCENT": (1, 100), "PUSH_REVERSE_PERCENT": (1, 100),
    "TURN_TIMEOUT_MS": (500, 4000),
    "UTURN_TIMEOUT_MS": (1000, 6500),
    "MAX_GAP_MS": (100, 1000),
    "TURN_SLOW_AFTER_MS": (0, 2900), "UTURN_SLOW_AFTER_MS": (0, 4900),
    "TURN_CAL_MS": (100, 3900), "TURN_LEFT_MS": (100, 3900), "TURN_RIGHT_MS": (100, 3900),
    "UTURN_CAL_MS": (100, 6400), "TURN_TRIM_PULSE_MS": (20, 100),
}
TEST_ACTIONS = ("F", "L", "R", "U", "CL", "CR", "CU", "T", "P")


def tool(name, folder):
    if folder is not None:
        program = (folder / (name + (".exe" if os.name == "nt" else ""))).resolve()
        executable = str(program) if program.is_file() else None
    else:
        executable = shutil.which(name)
    if executable is None:
        raise OSError(f"{name} missing. Add the AVR toolchain to PATH or supply --toolchain.")
    return executable


def avr_library_dir(compiler, filename):
    result = subprocess.check_output(
        [compiler, "-mmcu=atmega328p", f"-print-file-name={filename}"], text=True
    ).strip()
    path = Path(result)
    if not path.is_file():
        raise OSError(f"{filename} is missing from the ATmega328P toolchain")
    return path.resolve().parent


def build(args):
    vendor = args.vendor.resolve() / "firmware" / "src"
    sources = [vendor / "drivers" / f"{driver}.c" for driver in DRIVERS]
    sources += [vendor / "util" / "util.c", vendor / "irmini" / "irmini.c"]
    for source in sources:
        if not source.is_file():
            raise OSError(f"{source} missing. Pass the root of pocket-bot-downloads.")
    compiler, linker, objcopy = (
        tool(name, args.toolchain) for name in ("avr-gcc", "avr-ld", "avr-objcopy")
    )
    libc = avr_library_dir(compiler, "crtatmega328p.o")
    libgcc = avr_library_dir(compiler, "libgcc.a")
    output = args.out.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    defines = ["-DF_CPU=8000000UL"]
    test = getattr(args, "test", None)
    if test is not None:
        if test not in TEST_ACTIONS or args.plan is not None or args.robot is not None:
            raise ValueError("Motion test must be F/L/R/U/CL/CR/CU/T/P and cannot contain a plan or robot ID")
        action = {"CL": "l", "CR": "r", "CU": "u"}.get(test, test)
        defines.append(f"-DPOCKETBOT_TEST_ACTION={ord(action)}")
    if args.plan:
        data = json.loads(args.plan.read_text(encoding="utf-8-sig"))
        payload, _ = encode_payload(data, args.robot)
        defines.append(f'-DPOCKETBOT_STARTUP_PAYLOAD="{payload.decode("ascii")}"')
        # The production build binds geometry metadata to the same checked payload.
        from boundary_plan import boundary_flags
        defines.append(f'-DPOCKETBOT_BOUNDARY_FLAGS="{boundary_flags(data)}"')
    for value in args.define:
        key, separator, number = value.partition("=")
        if key not in TUNING or not separator or not number.isascii() or not number.isdecimal():
            raise ValueError(f"unknown or invalid firmware tuning {value!r}")
        lo, hi = TUNING[key]
        if not lo <= int(number) <= hi:
            raise ValueError(f"{key} must be between {lo} and {hi}")
        defines.append(f"-D{key}={int(number)}")
    with tempfile.TemporaryDirectory(dir=output.parent) as folder:
        elf, hex_file = Path(folder) / "pocketbot.elf", Path(folder) / "pocketbot.hex"
        objects = []
        for source in [HERE / "firmware" / "main.c", *sources]:
            target = Path(folder) / (source.stem + ".o")
            subprocess.run([
                compiler, "-mmcu=atmega328p", "-std=gnu99", "-Os", *defines,
                "-ffunction-sections", "-fdata-sections", "-I", str(vendor),
                "-c", str(source), "-o", str(target),
            ], check=True)
            objects.append(target)
        subprocess.run([
            linker, "-m", "avr5", "-Tdata", "0x800100", "--gc-sections",
            "--defsym=__TEXT_REGION_LENGTH__=32768",
            "--defsym=__DATA_REGION_ORIGIN__=0x800100", "--defsym=__DATA_REGION_LENGTH__=2048",
            "-o", str(elf), str(libc / "crtatmega328p.o"), *map(str, objects),
            "-L", str(libc), "-L", str(libgcc), "--start-group", "-lgcc", "-lm",
            "-lc", "-latmega328p", "--end-group",
        ], check=True)
        subprocess.run([objcopy, "-O", "ihex", "-R", ".eeprom", str(elf), str(hex_file)], check=True)
        if not hex_file.read_text(encoding="ascii").strip().endswith(":00000001FF"):
            raise ValueError("invalid Intel HEX output")
        hex_file.replace(output)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("vendor", type=Path, help="root of the vendor pocket-bot-downloads repository")
    parser.add_argument("--toolchain", type=Path, help="directory containing AVR-GCC and AVR binutils")
    parser.add_argument("--plan", type=Path, help="optionally embed a specific plan in flash")
    parser.add_argument("--robot", type=int, help="marker ID for an embedded plan")
    parser.add_argument("--test", choices=TEST_ACTIONS, help="T Teach + square / P Teach + push-return-right-forward / F one-edge / L R U timed turn / CL CR CU timed calibration, no Sokoban route")
    parser.add_argument("--define", action="append", default=[], metavar="NAME=VALUE")
    parser.add_argument("--out", type=Path, default=Path("build/pocketbot.hex"))
    args = parser.parse_args()
    if (args.plan is None) != (args.robot is None):
        parser.error("--plan and --robot must be supplied together")
    if args.test and args.plan is not None:
        parser.error("--test cannot be combined with --plan/--robot")
    try:
        print(build(args))
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"Build failed: {error}\n")


if __name__ == "__main__":
    main()
