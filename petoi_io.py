"""
petoi_io.py - the ONLY file that talks to the robot.

Everything else (vision, planning, mission) just calls forward(), turn_left(), grip_close() ...
So if your lab uses different commands, change them here and nothing else.

!! The defaults below are the usual Petoi OpenCat skill names. They are an ASSUMPTION:
!! check them against the command that already worked for you in the lab, and fill in the
!! gripper commands (None = not set yet) from your lab sheet / the Petoi app.

Usage
    robot = PetoiSerial(port="COM5")            # Windows port name; Linux: "/dev/ttyUSB0"  (find it with find_port.py)
    robot = PetoiSerial(dry_run=True)           # prints the commands, sends nothing
"""
import time

# ---------------------------------------------------------------- command table (EDIT ME)
CMD_FORWARD = "kwkF"          # walk forward (keeps walking until another command arrives)
CMD_BACKWARD = "kbk"          # walk backward
CMD_TURN_LEFT = "kvtL"        # measured on the lab robot (try_command.py --scan-turns): about -24 deg/s, drifts only ~0.4 cells per 90 deg
CMD_TURN_RIGHT = "kvtR"       # measured on the lab robot: about +20 deg/s, drifts only ~0.5 cells per 90 deg
CMD_STOP = "kbalance"         # stand still, balanced
CMD_STOP_CARRY = None         # stop used WHILE CARRYING the cylinder. None = same as CMD_STOP.
                              # If the claw lets go when the robot goes to balance (test in petoi_console.py: close, then stop),
                              # put here a stop that keeps the claw closed (ask the lab / Skill Composer), e.g. "kbalance" re-sent after "m2 <closed angle>".

# Gripper / arm. What the official Petoi docs say (docs.petoi.com, "Robot Arm" and "Serial Protocol"):
#   * the CLAW is joint index 2  ->  "m2 <angle>" moves it (angle in degrees, absolute, not additive); the docs do not say which
#     angle is open and which is closed: find them with petoi_console.py in small steps (a jammed claw can overheat)
#   * "m<joint> <angle>" moves ONE joint, e.g. "m0 30" / "m0 -30"; several can be combined: "m8 40 8 -35 0 50"
#   * built-in arm skills (type with the leading k):  kpickF = pick up the object in front of the arm,  kputF = place the grasped
#     object in front of the arm  (also ...D down, ...L left, ...R right),  kdropF, khunt, kshowOff, kclap
# An entry may be one command, a LIST of commands, and  ("command", seconds)  makes the program wait for a skill to finish:
#   CMD_GRIP_OPEN  = "m2 <open angle>"
#   CMD_GRIP_CLOSE = "m2 <closed angle>"          or   ("kpickF", 5.0)   (the skill closes AND lifts)
#   CMD_ARM_UP     = []                              (nothing to do if kpickF already lifted)  or joint commands of your arm
#   CMD_ARM_DOWN   = ("kputF", 5.0)                 (places the object and opens the claw)
# YOU MUST FIND the right angles / skills on the real robot: petoi_console.py. None = not set yet.
# --- Starting point that uses ONLY the built-in arm skills of the Bittle X+Arm (names confirmed by the Petoi skill list):
#       kpickF = pick up the object in front of the arm   (the skill itself opens, closes and lifts the claw - the angles are inside it)
#       kputF  = put the grasped object down in front of the arm
#     The number is how many SECONDS the program waits for the skill to finish. 6.0 is a GUESS: time each skill in petoi_console.py
#     and write the real duration (plus about 1 s). If the wait is too short, the next command can be ignored.
#     TEST THEM FIRST in petoi_console.py with the words close / down (and with the cylinder where the skill picks it up!).
CMD_GRIP_OPEN = []                    # nothing: kpickF opens the claw by itself (or use "m2 <open angle>" once you know it)
CMD_GRIP_CLOSE = "kpickF"      # grip AND lift
CMD_ARM_UP = []                       # nothing: kpickF already lifted the cylinder
CMD_ARM_DOWN = ("kputF", 6.0)         # put the cylinder down (on the target, if the target is in front of the arm)

# ARM READY - sent before every grip (manual.py / pickplace.py / grip_test.py).
#   Firmware fact (OpenCatEsp32, reaction.h / skill.h): any "m0".."m3" command (your put-down "m1 60;m2 30" and --after-put
#   "m1 20;m2 -20") sets the flag manualHeadQ. From then on kbalance AND the walking gaits keep joints 0-3 (the arm and the
#   claw) at those manual angles. So the robot walked up to the next cylinder with the claw half lowered and open: the jaw
#   touched the cylinder before kpickF started, and the skill pushed it away (the failed grip at 18:53, seen in run.mp4).
#   A bare "i" clears manualHeadQ. kbalance then folds the arm back to the standing posture that kpickF expects.
CMD_ARM_READY = ["i", ("kbalance", 1.5)]

# PUT-DOWN = kpickF PLAYED BACKWARDS  (manual.py --put-skill mirror)
#   The frames of kpickF come from the Bittle X+Arm firmware (OpenCatEsp32, src/InstinctBittleESP_arm.h, pickF[]).
#   Joint 1 = arm (75 = lowered to the table, -10 = raised), joint 2 = claw (65 = open, 0 = closed),
#   joints 8-15 = legs. "53,53,40,40,-28,-28,35,35" is the forward BOW in which kpickF grips the cylinder.
#   kpickF:  stand -> raise arm -> open claw -> lean -> BOW + lower arm (claw open) -> CLOSE claw -> stand up
#   mirror:  stand -> BOW + lower arm (claw CLOSED, still holding) -> OPEN claw -> lift arm out, lean back -> raise arm
#            -> CLOSE the claw high above the cylinder -> stand
#   The bow is the same, so the cylinder is set down where kpickF picked it up: at the GRIP POINT. The claw opens ONCE.
#   Each row = 16 joint angles + [speed (x/8), delay (x 50 ms), 0, 0]. Sent with the firmware's 'K' token (upload + play a
#   skill; it also releases the manual arm angles). Header: period -7 (7 frames, a behaviour), roll 0, pitch 0, ratio 1, loop 0 0 0.
MIRROR_PUT_HEADER = [-7, 0, 0, 1, 0, 0, 0]
MIRROR_PUT_ROWS = [
    #   0   arm claw   3    4    5    6    7 | legs 8-15                                    | speed delay
    [0,   0,   0,   0,   0,   0,   0,   0,  20,  20,  30,  30,  30,  30,  30,  30,    8,  0, 0, 0],   # stand, holding (= kpickF last frame)
    [0,  75,   0, -10,  10,  10, -20, -20,  53,  53,  40,  40, -28, -28,  35,  35,    4, 10, 0, 0],   # bow + lower the arm SLOWLY, claw closed
    [0,  75,  65, -10,  10,  10, -20, -20,  53,  53,  40,  40, -28, -28,  35,  35,    8, 10, 0, 0],   # open the claw: the cylinder stands on the table
    [0,  10,  65, -10,  10,  10, -20, -20,   5,   5,  10,  10,  20,  20,  50,  50,   12,  0, 0, 0],   # lift the open claw up and out, lean back
    [0, -10,  65,   0,   0,   0,   0,   0,  16,  16,  30,  30,  30,  30,  30,  30,   48,  0, 0, 0],   # arm fully raised, claw still open
    [0, -10,   0,   0,   0,   0,   0,   0,  16,  16,  30,  30,  30,  30,  30,  30,   32,  0, 0, 0],   # close the claw HIGH above the cylinder
    [0,   0,   0,   0,   0,   0,   0,   0,  20,  20,  30,  30,  30,  30,  30,  30,    8,  0, 0, 0],   # stand
]
MIRROR_PUT_SECONDS = 6.0              # the program waits at least this long before it sends anything else

BAUD = 115200
COMMAND_END = "\n"            # some firmware wants no newline: change to "" if nothing happens


USB_WORDS = ("CH340", "CH341", "CP210", "USB-SERIAL", "USB SERIAL", "FTDI", "USB TO UART", "PETOI", "BITTLE", "NYBBLE")


def list_ports():
    """All serial ports with a readable name. kind = 'usb' (a cable adapter), 'bluetooth' or 'other'."""
    from serial.tools import list_ports as lp
    out = []
    for p in lp.comports():
        text = f"{p.description} {p.hwid} {p.manufacturer or ''}".upper()
        kind = "bluetooth" if "BLUETOOTH" in text or "BTHENUM" in text else \
               "usb" if any(w in text for w in USB_WORDS) else "other"
        out.append(dict(port=p.device, description=p.description, hwid=p.hwid, kind=kind))
    return sorted(out, key=lambda d: (len(d["port"]), d["port"]))


def print_ports(ports):
    print(f"  {'port':8s} {'type':10s} description")
    for d in ports:
        print(f"  {d['port']:8s} {d['kind']:10s} {d['description']}")


class PetoiSerial:
    def __init__(self, port=None, baud=BAUD, dry_run=False):
        self.dry_run = dry_run
        self.ser = None
        if dry_run:
            print("[robot] DRY RUN: commands are only printed")
            return
        import serial                                   # pip install pyserial
        if port is None:                                # never guess blindly: only a single USB adapter is chosen automatically
            ports = list_ports()
            usb = [d for d in ports if d["kind"] == "usb"]
            if len(usb) == 1:
                port = usb[0]["port"]
                print(f"[robot] using the only USB serial adapter found: {port} ({usb[0]['description']})")
            else:
                print("[robot] Which port is the Petoi? I will not guess. Ports on this computer:")
                print_ports(ports)
                print("Run again with  --port COMx  (run  python find_port.py  to test them).")
                raise SystemExit(1)
        try:
            self.ser = serial.Serial(port, baud, timeout=1)
        except Exception as e:
            print(f"[robot] Cannot open {port}: {e}")
            print("  - Wrong port? (Bluetooth: use the OUTGOING port of the Petoi; USB: the 'USB-SERIAL / CH340 / CP210' one)")
            print("  - Is another program (Petoi app, Arduino monitor, another python) using it? Close it.")
            print("  - Run  python find_port.py --try  to see which ports can be opened.")
            raise SystemExit(1)
        time.sleep(2.5)                                 # the board restarts when the port opens
        print(f"[robot] connected on {port}")

    # ------------------------------------------------------------ low level
    def send(self, cmd):
        """Send one command, or a list of commands. An item may be  "m2 30"  or  ("kpickF", 4.0)  = send it, then wait 4 s
        (a built-in skill needs time to finish before the next command)."""
        if cmd is None:
            raise RuntimeError("This robot command is not set yet - edit the CMD_* table in petoi_io.py")
        if isinstance(cmd, tuple) and len(cmd) == 2 and isinstance(cmd[0], str):
            self.send(cmd[0])
            time.sleep(float(cmd[1]))
            return
        if isinstance(cmd, list):
            for c in cmd:
                self.send(c)
                time.sleep(0.15)
            return
        if self.dry_run:
            print(f"[robot] -> {cmd}")
            return
        self.ser.write((cmd + COMMAND_END).encode("ascii"))
        self.ser.flush()

    def send_skill(self, header, rows):
        """Upload a skill array with the 'K' token and play it at once: 'K' + the values as signed bytes + '~'
        (the same format as Petoi's ardSerial.py). No newline after it: the firmware takes the length from the header."""
        vals = list(header) + [v for row in rows for v in row]
        if any(not -128 <= v <= 127 for v in vals) or 126 in vals:       # 126 = '~' would end the upload early
            raise RuntimeError("skill values must be -128..127 and never 126")
        if self.dry_run:
            print(f"[robot] -> K skill: {len(rows)} frames, {len(vals)} bytes")
            return
        self.ser.write(b"K" + bytes(v & 0xFF for v in vals) + b"~")
        self.ser.flush()

    def mirror_put(self):  self.send_skill(MIRROR_PUT_HEADER, MIRROR_PUT_ROWS)

    def close(self):
        try:
            self.stop()
        finally:
            if self.ser is not None:
                self.ser.close()

    # ------------------------------------------------------------ what the mission uses
    def forward(self):    self.send(CMD_FORWARD)
    def backward(self):   self.send(CMD_BACKWARD)
    def turn_left(self):  self.send(CMD_TURN_LEFT)
    def turn_right(self): self.send(CMD_TURN_RIGHT)
    def stop(self):       self.send(CMD_STOP)
    def stop_carry(self): self.send(CMD_STOP if CMD_STOP_CARRY is None else CMD_STOP_CARRY)
    def grip_open(self):  self.send(CMD_GRIP_OPEN)
    def grip_close(self): self.send(CMD_GRIP_CLOSE)
    def arm_up(self):     self.send(CMD_ARM_UP)
    def arm_down(self):   self.send(CMD_ARM_DOWN)
    def arm_ready(self):  self.send(CMD_ARM_READY)