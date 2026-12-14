#!/usr/bin/env python3
"""Save the sniffer's candump output to a log file, with MARKs typed from the keyboard.

Usage:
  python capture.py COM5                     # Windows (see Device Manager > Ports)
  python capture.py /dev/ttyACM0 -o captures/drive_select.log
  python capture.py COM5 --bitrate auto      # probe the bitrate first

While it runs, type a label and press Enter (e.g. "dynamic") to insert "# MARK n t dynamic";
an empty Enter inserts an unlabelled MARK (same as the BOOT button). Ctrl+C stops.

Logs go to ../captures/ by default; that folder is git-ignored because car logs can contain the VIN.
Needs pyserial:  pip install pyserial
"""

import argparse
import os
import sys
import threading
import time
from datetime import datetime

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing: pip install pyserial")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("port", help="serial port of the board, e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("-o", "--out", help="output file (default: captures/can-<date>-<time>.log)")
    ap.add_argument("--bitrate", help="set the bitrate before capturing: kbit/s or 'auto'")
    args = ap.parse_args()

    out = args.out or os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "captures",
        datetime.now().strftime("can-%Y%m%d-%H%M%S.log"))
    out = os.path.normpath(out)
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)

    ser = serial.Serial(args.port, 115200, timeout=0.1)
    ser.write(b"\rmode candump\r")
    if args.bitrate:
        ser.write(f"bitrate {args.bitrate}\r".encode("ascii"))

    def keyboard():
        for line in sys.stdin:
            label = line.strip()
            ser.write((f"mark {label}\r" if label else "mark\r").encode("ascii", "replace"))

    threading.Thread(target=keyboard, daemon=True).start()

    print(f"capturing to {out}")
    print("type a label + Enter to insert a MARK (empty Enter = unlabelled), Ctrl+C to stop")
    frames = 0
    last_status = time.time()
    pending = b""
    with open(out, "w", encoding="ascii", newline="\n") as f:
        f.write(f"# capture started {datetime.now().isoformat(timespec='seconds')} on {args.port}\n")
        try:
            while True:
                chunk = ser.read(4096)
                if chunk:
                    pending += chunk
                    *lines, pending = pending.split(b"\n")
                    for raw in lines:
                        text = raw.decode("ascii", "replace").rstrip("\r")
                        f.write(text + "\n")
                        if text.startswith("("):
                            frames += 1
                        elif text:
                            print(text)  # marks, notes, command replies
                now = time.time()
                if now - last_status >= 2:
                    print(f"  {frames} frames", file=sys.stderr)
                    last_status = now
                    f.flush()
        except KeyboardInterrupt:
            pass
    ser.close()
    print(f"saved {frames} frames to {out}")
    print(f"next: python {os.path.join(os.path.dirname(os.path.abspath(__file__)), 'find_signal.py')} \"{out}\"")


if __name__ == "__main__":
    main()
