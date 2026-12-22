"""Compile a confirmed Sokoban plan per robot and program AVRISP mkII safely.

This module never writes fuse or lock bytes. The operator must identify each
attached robot physically: ATmega328P signatures are not unique robot IDs.
"""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

from build_firmware import build
from sokoban import checked_tape, write_json

HERE = Path(__file__).resolve().parent
# CHANGED (not NTNU): the tools stay in the original folder; turn times per robot come from robot_tuning.json
TOOLS = HERE.parent / "Assignment3_Sokoban_Runtime" / "Assignment3_Sokoban_Runtime" / "tools"


def tuning(robot):
    table = json.loads((HERE / "robot_tuning.json").read_text(encoding="utf-8"))
    return [f"{key}={value}" for key, value in table.get(str(robot), {}).items() if key.isupper()]


SIGNATURE = bytes.fromhex("1e950f")
STOCK_LOW_FUSE = 0xce  # original Midnight Make program-win.bat
FLASH_SIZE = 32768
HEX_DIR = "hex_tuned"


def firmware_digest():
    """Reject cached exports from previous source/tuning revisions."""
    digest = hashlib.sha256()
    for name in ("firmware/main.c", "firmware/navigation.h", "firmware/adaptive_model.h",
                 "firmware/adaptive_control.h", "firmware/motion_control.h",
                 "firmware/boundary_control.h", "boundary_plan.py", "build_firmware.py",
                 "load_pocketbot.py", "sokoban.py", "robot_tuning.json"):
        digest.update(name.encode("ascii") + b"\0" + (HERE / name).read_bytes() + b"\0")
    return digest.hexdigest()


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def find_program(name, default_dir):
    executable = name + (".exe" if os.name == "nt" else "")
    candidate = Path(default_dir) / executable
    if candidate.is_file():
        return candidate.resolve()
    path = shutil.which(name)
    if path:
        return Path(path).resolve()
    return None


def default_toolchain():
    folder = TOOLS / "avr8-gnu-toolchain-win32_x86_64" / "bin"
    compiler = find_program("avr-gcc", folder)
    return compiler.parent if compiler else None


def default_vendor():
    for path in (TOOLS/"pocket-bot-downloads-main", HERE/"pocket-bot-downloads",
                 TOOLS/"pocket-bot-downloads"):
        if (path/"firmware"/"src"/"drivers"/"motor.c").is_file():
            return path
    return None


def default_programmer():
    return find_program("avrdude", TOOLS/"avrdude")


def read_plan(path):
    path = Path(path).resolve()
    if path.name != "plan.json":
        raise ValueError("Select the final confirmed plan.json, not a Petoi proposal.")
    if not path.is_file():
        raise ValueError("No confirmed plan.json exists yet.")
    raw = path.read_bytes()
    plan = json.loads(raw.decode("utf-8-sig"))
    ids, run_id, _ = checked_tape(plan)
    if not plan["steps"]:
        raise ValueError("The cups already occupy their goals; no robot motion or upload is required.")
    return path, plan, ids, run_id, hashlib.sha256(raw).hexdigest()


def validate_hex(path):
    """Check Intel HEX integrity, EOF and ATmega328P flash-only address range."""
    base, used, eof = 0, set(), False
    for line in Path(path).read_text(encoding="ascii").splitlines():
        if not line.startswith(":") or eof:
            raise ValueError("Malformed Intel HEX file.")
        record = bytes.fromhex(line[1:])
        if len(record)<5 or len(record)!=record[0]+5 or sum(record)%256:
            raise ValueError("Intel HEX length or checksum is invalid.")
        length, offset, kind = record[0], int.from_bytes(record[1:3],"big"), record[3]
        data = record[4:-1]
        if kind==0:
            addresses = set(range(base+offset,base+offset+length))
            if any(address>=FLASH_SIZE for address in addresses) or used.intersection(addresses):
                raise ValueError("Intel HEX data exceeds flash or overlaps.")
            used.update(addresses)
        elif kind==1 and length==0 and offset==0:
            eof=True
        elif kind in (2,4) and length==2 and offset==0:
            base=int.from_bytes(data,"big") << (4 if kind==2 else 16)
        elif kind in (3,5) and length==4 and offset==0:
            pass
        else:
            raise ValueError("Unsupported Intel HEX record.")
    if not eof or not used or 0 not in used:
        raise ValueError("Intel HEX has no complete executable flash image.")
    return len(used)


def export_hex(plan_path, vendor=None, toolchain=None):
    path, plan, ids, run_id, plan_hash = read_plan(plan_path)
    vendor = Path(vendor).resolve() if vendor else default_vendor()
    toolchain = Path(toolchain).resolve() if toolchain else default_toolchain()
    if vendor is None or toolchain is None:
        raise OSError("Windows tools not found. Extract PocketBot_Windows_Tools.zip into the project, or specify the AVR bin and vendor source folders.")
    parent = path.parent
    final = parent / HEX_DIR
    source_hash = firmware_digest()
    if final.exists():
        # Reuse only an intact export for this exact confirmed plan.
        verify_export(path)
        return final
    stage = Path(tempfile.mkdtemp(prefix=".hex_build_",dir=parent))
    try:
        # Use a frozen copy so a changed plan cannot silently produce mixed outputs.
        frozen = stage/"plan.json"
        frozen.write_bytes(path.read_bytes())
        if sha256(frozen)!=plan_hash:
            raise ValueError("Plan changed while starting export; run again.")
        entries = []
        for robot in ids:
            output = stage/f"PocketBot_{robot}.hex"
            build(SimpleNamespace(vendor=vendor,toolchain=toolchain,plan=frozen,
                                  robot=robot,out=output,define=tuning(robot)))
            count = validate_hex(output)
            entries.append(dict(robot_id=robot,file=output.name,sha256=sha256(output),
                                flash_bytes=count,steps=sum(s["robot_id"]==robot for s in plan["steps"])))
        frozen.unlink()
        write_json(stage/"hex_manifest.json",dict(format="pocketbot-isp-v2", run_id=run_id,
                                                 firmware_sha256=source_hash,
                                                 plan_sha256=plan_hash, robots=entries))
        if firmware_digest() != source_hash:
            raise ValueError("Firmware source changed during export; no HEX files released.")
        if sha256(path)!=plan_hash:
            raise ValueError("Plan changed during export; no HEX files released.")
        stage.rename(final)
        return final
    finally:
        if stage.exists():
            shutil.rmtree(stage)


def verify_export(plan_path):
    path, plan, ids, run_id, plan_hash = read_plan(plan_path)
    folder = path.parent/HEX_DIR
    if not (folder/"hex_manifest.json").is_file():
        raise ValueError("Export HEX for this confirmed plan first.")
    manifest = json.loads((folder/"hex_manifest.json").read_text(encoding="utf-8"))
    if (manifest.get("format")!="pocketbot-isp-v2" or manifest.get("plan_sha256")!=plan_hash
            or manifest.get("run_id")!=run_id):
        raise ValueError("HEX export does not match the current plan.")
    if manifest.get("firmware_sha256") != firmware_digest():
        raise ValueError(f"Firmware source changed. Rename the existing {HEX_DIR} folder to keep its backup, then Export HEX again.")
    entries = manifest.get("robots",[])
    if [entry.get("robot_id") for entry in entries]!=list(ids):
        raise ValueError("HEX export has missing or incorrect robot IDs.")
    for entry in entries:
        filename = f"PocketBot_{entry['robot_id']}.hex"
        image = folder/filename
        if entry.get("file")!=filename or not image.is_file() or sha256(image)!=entry.get("sha256"):
            raise ValueError("HEX file is missing or changed: "+filename)
        validate_hex(image)
    return manifest


def _command(program, slow=False):
    program = Path(program).resolve() if program else default_programmer()
    if program is None or not program.is_file():
        raise OSError("AVRDUDE not found. Extract the Windows tools package into the project.")
    command = [str(program)]
    # Keep the downloaded config next to avrdude.exe and use it explicitly.
    config = program.parent/"avrdude.conf"
    if config.is_file():
        command += ["-C",str(config)]
    return command + ["-c","avrispmkII","-P","usb","-p","m328p","-B","250" if slow else "10"]


def _run(command, timeout=180, cwd=None):
    try:
        result = subprocess.run(command,capture_output=True,text=True,encoding="utf-8",
                                errors="replace",timeout=timeout,check=False,cwd=cwd,
                                **({"creationflags":subprocess.CREATE_NO_WINDOW} if os.name=="nt" else {}))
    except subprocess.TimeoutExpired as error:
        raise OSError("AVRDUDE timed out. Keep the robot still; check connection and power before retrying.") from error
    log = result.stdout+"\n"+result.stderr
    if result.returncode!=0:
        raise OSError("AVRDUDE failed:\n"+log.strip()[-3500:])
    return log


def check_connection(program=None):
    """Read-only: verify chip signature, low fuse and EEPROM protection, without changing settings."""
    with tempfile.TemporaryDirectory(prefix="pocketbot_probe_") as temp:
        sig, fuse, high = Path(temp)/"signature.bin",Path(temp)/"lfuse.bin",Path(temp)/"hfuse.bin"
        # Relative filenames avoid an extra drive-letter colon in Windows -U syntax.
        log = _run(_command(program,slow=True)+["-n",
                   "-U",f"signature:r:{sig.name}:r","-U",f"lfuse:r:{fuse.name}:r","-U",f"hfuse:r:{high.name}:r"],timeout=45,cwd=temp)
        if sig.read_bytes()!=SIGNATURE:
            raise ValueError("The connected chip is not ATmega328P (expected signature 1E950F).")
        if fuse.read_bytes()!=bytes((STOCK_LOW_FUSE,)):
            raise ValueError("Low fuse differs from the manufacturer's 0xCE setting. Stop and ask the teacher to confirm the 8 MHz clock; no fuse was changed.")
        if len(high.read_bytes())!=1 or high.read_bytes()[0] & 0x08:
            raise ValueError("EEPROM is not protected from chip erase (EESAVE). Stop: ask the teacher about retaining calibration, or use an approved EEPROM-preserving programming workflow. No fuse was changed.")
    return log


def flash_robot(plan_path, robot_id, program=None):
    """Call ONLY after the operator has confirmed the correct physical robot.

    Probe again, back up flash/EEPROM, and program/verify just the flash.
    """
    path, _, ids, run_id, _ = read_plan(plan_path)
    if robot_id not in ids:
        raise ValueError("Robot ID not in the current plan.")
    manifest = verify_export(path)
    entry = next(e for e in manifest["robots"] if e["robot_id"]==robot_id)
    image = path.parent/HEX_DIR/entry["file"]
    check_connection(program)
    backups = path.parent/"backups"
    backups.mkdir(exist_ok=True)
    backup = Path(tempfile.mkdtemp(prefix=f"PocketBot_{robot_id}_",dir=backups))
    # Read-only backup. A failed backup prevents a flash write.
    flash_backup,eeprom_backup=backup/"original_flash.hex",backup/"original_eeprom.hex"
    read_log = _run(_command(program)+["-n","-U",f"flash:r:{flash_backup.name}:i",
                                               "-U",f"eeprom:r:{eeprom_backup.name}:i"],cwd=backup)
    if not flash_backup.is_file() or not eeprom_backup.is_file() or not flash_backup.stat().st_size or not eeprom_backup.stat().st_size:
        raise OSError("Could not save firmware/EEPROM backup. No flash write attempted.")
    (backup/"read.log").write_text(read_log,encoding="utf-8")
    # Revalidate the exact image just before programming and verify by readback.
    if sha256(image)!=entry["sha256"] or firmware_digest()!=manifest["firmware_sha256"]:
        raise ValueError("HEX or firmware source changed after backup; no flash write attempted.")
    try:
        log = _run(_command(program)+["-U",f"flash:w:{image.name}:i","-U",f"flash:v:{image.name}:i"],cwd=image.parent)
    except OSError as error:
        (backup/"upload_error.log").write_text(str(error),encoding="utf-8")
        raise OSError(f"Flash/verify failed. Original backup: {backup}\n{error}") from error
    (backup/"upload.log").write_text(log,encoding="utf-8")
    write_json(backup/"upload_receipt.json",dict(run_id=run_id,robot_id=robot_id,
               hex_sha256=entry["sha256"],verified=True,time=datetime.now().isoformat(timespec="seconds")))
    return backup


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest="action",required=True)
    e=sub.add_parser("export"); e.add_argument("--plan",type=Path,required=True)
    e.add_argument("--vendor",type=Path); e.add_argument("--toolchain",type=Path)
    p=sub.add_parser("probe"); p.add_argument("--avrdude",type=Path)
    f=sub.add_parser("flash"); f.add_argument("--plan",type=Path,required=True)
    f.add_argument("--robot",type=int,required=True); f.add_argument("--avrdude",type=Path)
    args=parser.parse_args()
    try:
        if args.action=="export":
            print(export_hex(args.plan,args.vendor,args.toolchain))
        elif args.action=="probe":
            check_connection(args.avrdude); print("ATmega328P connected; stock low fuse and EEPROM protection verified (read-only).")
        else:
            _, plan, ids, run_id, _=read_plan(args.plan)
            verify_export(args.plan)
            if args.robot not in ids:
                raise ValueError("Robot ID not in current plan.")
            check_connection(args.avrdude)
            print("Secure the robot with wheels off the surface, keep Petoi parked, and confirm the teacher permits replacing its firmware.")
            if input(f"Type FLASH {args.robot} to overwrite physical Pocket Bot {args.robot} with run {run_id}: ").strip()!=f"FLASH {args.robot}":
                print("Cancelled. No writes."); return
            print("Verified. Backup and log:",flash_robot(args.plan,args.robot,args.avrdude))
    except (OSError,ValueError,KeyError,subprocess.SubprocessError) as error:
        parser.exit(1,f"{error}\n")


if __name__=="__main__":
    main()
