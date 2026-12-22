"""
petoi_console.py - type commands to the Petoi by hand and see what it answers. Use it to FIND the claw and arm commands.

  python petoi_console.py --port COM11          (real robot)
  python petoi_console.py --dry-run             (prints what it would send, no robot)

Type a command and press Enter. Examples (names used by Petoi's OpenCat firmware - check your lab sheet / the Petoi docs):
  kbalance        stand still        ksit  sit
  m0 30           move ONE joint: joint number, then angle in degrees (try joint 0, 1, 2, 3 with SMALL angles first)
Shortcuts that use the commands written in petoi_io.py:
  open  close  up  down        (CMD_GRIP_OPEN / CMD_GRIP_CLOSE / CMD_ARM_UP / CMD_ARM_DOWN - these are empty until you fill them in)
  fwd  back  left  right  stop
  ready                        releases the arm after m1 / m2 ("i") and folds it to the standing posture (kbalance).
                               After you type m1 / m2, kbalance and walking KEEP those arm angles until you type  ready  (or  i ).
q = quit (the robot is told to stand still).

HOW TO FIND THE CLAW COMMANDS (from the official Petoi docs: on the Bittle X+Arm the CLAW is joint 2):
  1. kbalance                      the robot stands
  2. m2 20    then   m2 -20        watch the claw: which direction opens it? Go on in small steps (m2 40, m2 60 ...).
                                   STOP at once if the claw buzzes or does not move any further: a jammed claw overheats.
  3. note the angle where it is wide open and the angle where it is closed
  4. skills:  put the cylinder in front of the arm and type  kpickF  (pick up the object in front), then  kputF  (put it down in front).
              Note how long each takes and WHERE it picks / puts.
CARRY TEST (important): after a successful  close  (or kpickF) the claw holds the cylinder. Now type  left , stop , fwd , stop :
does the cylinder STAY in the claw? 'stop' sends kbalance, which may reset the claw. If the cylinder drops, set CMD_STOP_CARRY in petoi_io.py.
Write what you found into petoi_io.py (CMD_GRIP_OPEN = "m2 <open angle>", CMD_GRIP_CLOSE = "m2 <closed angle>", ...), then test each
one here with  open / close / up / down.  A skill that needs time can be written as ("kpickF", 5.0): send it, then wait 5 seconds.

FIND THE ANGLES FOR A GENTLE PUT-DOWN (the skill kputF lifts the arm and then opens, so the cylinder FALLS):
  QUICKEST WAY:  type  sweep 2   (the claw over its whole range) and  sweep 1 20 80 10  (the arm) and watch which angle does what.
  If NOTHING moves, the joint number is wrong: try  sweep 0  ,  sweep 3  ,  sweep 8  until you see the claw move.

  The arm joint is 1, the claw joint is 2 (Petoi docs).  Type, one at a time, and WATCH the arm:
      m1 30     m1 50     m1 70        -> which angle puts the claw just above the table?  (call it LOWER)
      m2 -60    m2 -30    m2 0   m2 30 -> which angle OPENS the claw?  (call it OPEN)   and which CLOSES it?
  AFTER the put-down the robot backs away: if the arm is still over the cylinder it drags it along. Find an angle that LIFTS the arm:
      m1 0      m1 20     m1 -20      -> which angle holds the claw clear above the cylinder?  (call it UP)
      kbalance                        -> does the standing posture already lift the arm? (watch it)
  Then put the cylinder down gently with:
      python manual.py --port COMx --put-skill "m1 <LOWER>;1.5;m2 <OPEN>;1.0"
  (the robot lowers the arm, waits, opens the claw, waits). Write the same values into petoi_io.py as
  CMD_ARM_DOWN / CMD_GRIP_OPEN so every program uses them.
"""
import argparse
import threading
import time

from petoi_io import PetoiSerial

SHORT = {"open": "grip_open", "close": "grip_close", "up": "arm_up", "down": "arm_down", "stop": "stop", "ready": "arm_ready",
         "stopc": "stop_carry", "fwd": "forward", "back": "backward", "left": "turn_left", "right": "turn_right"}


def listen(ser, stop):
    while not stop.is_set():
        try:
            data = ser.readline()
        except Exception:
            break
        if data:
            print("   robot says:", data.decode(errors="replace").strip())


def sweep(robot, line):
    """sweep <joint> [from] [to] [step] [seconds]  - send m<joint> <angle> step by step and WAIT, so you can watch the arm.
    Examples:  sweep 2            the claw over its whole range
               sweep 1 20 80 10   the arm from 20 to 80 degrees in steps of 10
    Write down the angle at which the claw OPENS / CLOSES, or at which the arm reaches the table."""
    parts = line.split()
    joint = int(parts[1]) if len(parts) > 1 else 2
    a0 = int(parts[2]) if len(parts) > 2 else -60
    a1 = int(parts[3]) if len(parts) > 3 else 60
    step = int(parts[4]) if len(parts) > 4 else 20
    wait = float(parts[5]) if len(parts) > 5 else 1.5
    if step == 0:
        step = 20
    if (a1 - a0) * step < 0:
        step = -step
    print(f"sweeping joint {joint} from {a0} to {a1} in steps of {step}, {wait:.1f} s each - WATCH the arm and note the angles")
    for ang in range(a0, a1 + (1 if step > 0 else -1), step):
        cmd = f"m{joint} {ang}"
        print(f"   {cmd}")
        robot.send(cmd)
        time.sleep(wait)
    print("sweep done. Use the angles you noted:  --put-skill \"m1 <LOWER>;1.5;m2 <OPEN>;1.0\"  and  --after-retreat \"m2 <CLOSED>;1.0\"")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    robot = PetoiSerial(port=args.port, dry_run=args.dry_run)
    stop = threading.Event()
    if robot.ser is not None:
        threading.Thread(target=listen, args=(robot.ser, stop), daemon=True).start()
    print(__doc__)
    try:
        while True:
            try:
                line = input("> ").strip()
            except EOFError:
                break
            if not line:
                continue
            if line.lower() in ("q", "quit", "exit"):
                break
            try:
                if line.split()[0].lower() == "sweep":
                    sweep(robot, line)
                elif line in SHORT:
                    getattr(robot, SHORT[line])()
                else:
                    robot.send(line)
            except RuntimeError as e:
                print("  ", e)
    finally:
        stop.set()
        robot.close()
        print("closed (robot told to stand still)")


if __name__ == "__main__":
    main()