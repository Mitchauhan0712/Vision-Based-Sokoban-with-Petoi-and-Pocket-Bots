"""
find_port.py - which COM port is the Petoi?

  python find_port.py            list every serial port with its name
  python find_port.py --try      also test which ports can be opened (takes up to ~10 s per port)

How to read it
  * USB cable      -> a port named "USB-SERIAL CH340", "CP210x" or "USB Serial Device" (type: usb)
  * Bluetooth      -> Windows makes TWO ports per paired device (incoming + outgoing). Only the OUTGOING one works.
                     See: Windows Settings > Bluetooth & devices > More Bluetooth settings > COM Ports tab
                     (it shows the device name, e.g. Bittle..., and the direction).
  * "could not open ... semaphore timeout" = this is not the connected robot (or it is the incoming BT port).
"""
import sys
import threading

from petoi_io import BAUD, list_ports, print_ports


def try_open(port, result):
    import serial
    try:
        s = serial.Serial(port, BAUD, timeout=1)
        s.close()
        result[port] = "opens OK"
    except Exception as e:
        result[port] = "cannot open: " + str(e)[:70]


def main():
    ports = list_ports()
    if not ports:
        print("No serial ports found at all. Is the Petoi connected / paired?")
        return
    print_ports(ports)
    if "--try" in sys.argv:
        print("\nTrying to open each port (a wrong Bluetooth port can take ~10 s to fail)...")
        result, threads = {}, []
        for d in ports:
            t = threading.Thread(target=try_open, args=(d["port"], result), daemon=True)
            t.start()
            threads.append((d["port"], t))
        for port, t in threads:
            t.join(timeout=15)
            print(f"  {port:8s} {result.get(port, 'no answer after 15 s (probably not connected)')}")
        print("\nThe Petoi is one of the ports that 'opens OK'. Unplug / switch off the robot and run this again:")
        print("the port that disappears or changes to a failure is the robot.")
    print("\nThen run:  python pickplace.py --selftest-only --port COMx")


if __name__ == "__main__":
    main()
