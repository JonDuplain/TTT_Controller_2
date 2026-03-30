#!/usr/bin/env python3
"""
motor_commander.py — host-side interface for the TTT Controller.

Connects to the STM32 over the ST-Link virtual COM port (USART3 @ 115200 baud)
and provides an interactive REPL for sending position commands and viewing
live status.

Usage
-----
  python motor_commander.py                   # auto-detect port
  python motor_commander.py COM3              # Windows explicit port
  python motor_commander.py /dev/ttyACM0      # Linux explicit port
  python motor_commander.py COM3 --goto 90    # move to 90° then enter REPL
  python motor_commander.py COM3 --home       # home on connect then enter REPL

Commands (typed at the prompt or passed via --goto)
----------------------------------------------------
  p <deg>             Move to absolute position (degrees)
  h                   Home — zero position at current location
  e                   Emergency stop
  r                   Resume from emergency stop
  g <kp> <ki> <kd> <kf>   Update PIDF gains live
  s                   Request immediate status
  ?                   Show firmware help
  quit / exit / q     Exit this script
"""

import sys
import time
import threading
import argparse
import serial
import serial.tools.list_ports


BAUD = 115_200
TIMEOUT = 0.1  # serial read timeout (s)


# ---------------------------------------------------------------------------
# Port auto-detection
# ---------------------------------------------------------------------------

def find_stlink_port() -> str | None:
    """Return the first ST-Link CDC virtual COM port found, or None."""
    for p in serial.tools.list_ports.comports():
        desc = (p.description or "").lower()
        mfg  = (p.manufacturer or "").lower()
        if "stlink" in desc or "stm32" in desc or "stlink" in mfg:
            return p.device
    return None


def choose_port(explicit: str | None) -> str:
    if explicit:
        return explicit
    port = find_stlink_port()
    if port:
        print(f"[auto] Found ST-Link port: {port}")
        return port
    # Fall back — list all ports and let the user choose
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        sys.exit("No serial ports found. Connect the Nucleo and try again.")
    print("Available ports:")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device}  —  {p.description}")
    idx = int(input("Select port number: "))
    return ports[idx].device


# ---------------------------------------------------------------------------
# Live status display
# ---------------------------------------------------------------------------

# Latest parsed values from the STM32 status stream
_status_lock = threading.Lock()
_status = {"pos": None, "tgt": None, "err": None, "tach": None}


def _update_status(line: str):
    """Parse 'S pos=X tgt=Y err=Z tach=N' into _status."""
    vals = {}
    for token in line.split():
        if "=" in token:
            k, _, v = token.partition("=")
            vals[k] = v
    with _status_lock:
        if "pos"  in vals: _status["pos"]  = vals["pos"]
        if "tgt"  in vals: _status["tgt"]  = vals["tgt"]
        if "err"  in vals: _status["err"]  = vals["err"]
        if "tach" in vals: _status["tach"] = vals["tach"]


def _status_bar() -> str:
    with _status_lock:
        pos  = _status["pos"]  or "---"
        tgt  = _status["tgt"]  or "---"
        err  = _status["err"]  or "---"
        tach = _status["tach"] or "---"
    return f"  pos: {pos:>8}°   target: {tgt:>8}°   err: {err:>8}°   tach: {tach}"


def print_status():
    """Rewrite the status bar on the current line (no newline)."""
    bar = _status_bar()
    sys.stdout.write(f"\r\033[K\033[1m{bar}\033[0m")
    sys.stdout.flush()


def print_msg(msg: str):
    """Print a scrolling message, then redraw the status bar below it."""
    sys.stdout.write(f"\r\033[K{msg}\n")
    print_status()
    sys.stdout.flush()


# ---------------------------------------------------------------------------
# Background reader thread
# ---------------------------------------------------------------------------

class SerialReader(threading.Thread):
    """Reads lines from the STM32, updates the live status bar."""

    def __init__(self, ser: serial.Serial):
        super().__init__(daemon=True)
        self._ser  = ser
        self._stop = threading.Event()

    def stop(self):
        self._stop.set()

    def run(self):
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self._ser.read(64)
            except serial.SerialException:
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("ascii", errors="replace").rstrip()
                if not text:
                    continue
                if text.startswith("S ") and "pos=" in text:
                    _update_status(text)
                    print_status()
                else:
                    print_msg(text)


# ---------------------------------------------------------------------------
# Command sending helpers
# ---------------------------------------------------------------------------

def send(ser: serial.Serial, cmd: str):
    """Send a command string (adds newline if missing)."""
    if not cmd.endswith("\n"):
        cmd += "\n"
    ser.write(cmd.encode("ascii"))


def translate_input(user_input: str) -> str | None:
    """Map human-friendly input to the firmware protocol string.
    Returns None if the input should be handled locally (quit, etc.)."""
    s = user_input.strip()
    if not s:
        return None
    lower = s.lower()
    if lower in ("quit", "exit", "q"):
        return None  # caller handles exit

    first = lower[0]

    # p <deg>  — position command
    if first == "p":
        return s  # pass through verbatim (e.g. "P 90.5")

    # h, e, r, s, ?  — single-char commands
    if first in ("h", "e", "r", "s", "?"):
        return s

    # g <kp ki kd kf>
    if first == "g":
        return s

    # bare number: treat as "P <number>"
    try:
        float(s)
        return f"P {s}"
    except ValueError:
        pass

    return s  # pass anything else through and let the firmware respond


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="TTT Controller — motor position commander"
    )
    parser.add_argument(
        "port", nargs="?", default=None,
        help="Serial port (e.g. COM3 or /dev/ttyACM0). Auto-detected if omitted."
    )
    parser.add_argument(
        "--goto", type=float, default=None, metavar="DEG",
        help="Immediately send a position command after connecting."
    )
    parser.add_argument(
        "--home", action="store_true",
        help="Send H (home) command after connecting."
    )
    args = parser.parse_args()

    port = choose_port(args.port)

    print(f"Connecting to {port} @ {BAUD} baud …")
    try:
        ser = serial.Serial(port, BAUD, timeout=TIMEOUT)
    except serial.SerialException as exc:
        sys.exit(f"Could not open {port}: {exc}")

    time.sleep(0.2)  # let the STM32 finish its startup message

    reader = SerialReader(ser)
    reader.start()

    if args.home:
        send(ser, "H")
    if args.goto is not None:
        send(ser, f"P {args.goto:.2f}")

    print_msg("Commands: p <deg>  h  e  r  g <kp ki kd kf>  s  ?  quit")
    print_status()

    try:
        while True:
            try:
                # Input prompt on same line as status bar — user types after the bar
                raw = input("  > ")
            except EOFError:
                break

            lower = raw.strip().lower()
            if lower in ("quit", "exit", "q"):
                break

            fw_cmd = translate_input(raw)
            if fw_cmd is None:
                print_status()
                continue

            send(ser, fw_cmd)
            print_status()

    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write("\n")
        print("Sending emergency stop …")
        try:
            send(ser, "E")
        except Exception:
            pass
        reader.stop()
        ser.close()
        print("Disconnected.")


if __name__ == "__main__":
    main()
