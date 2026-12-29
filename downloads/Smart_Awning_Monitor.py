#!/usr/bin/env python3
"""
Smart Awning - Universal Live Serial Monitor (Windows / macOS / Linux)
Baud Rate: 9600

- On macOS & Linux: Works out-of-the-box with zero external libraries (uses built-in termios),
  or uses pyserial if installed.
- On Windows: Uses pyserial (automatically prompts or installs pyserial if missing).
- Saves all live logs to live_serial.log and lets you type commands (auto, open, close, deg 45, range 250 350, off).
"""

import glob
import os
import sys
import threading
import time
from datetime import datetime

BAUD_RATE = 9600
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_FILE = os.path.join(BASE_DIR, "live_serial.log")


def try_import_pyserial():
    try:
        import serial
        import serial.tools.list_ports
        return serial
    except ImportError:
        return None


def detect_port_pyserial(serial_mod):
    ports = list(serial_mod.tools.list_ports.comports())
    preferred = []
    fallback = []
    for p in ports:
        desc = f"{p.device} {p.description} {p.manufacturer or ''}".lower()
        if any(k in desc for k in ("arduino", "usbmodem", "usbserial", "ch340", "cp210", "acm", "usb")):
            preferred.append(p.device)
        elif "bluetooth" not in desc and "debug" not in desc:
            fallback.append(p.device)
    if preferred:
        return preferred[0]
    if len(fallback) == 1:
        return fallback[0]
    if fallback:
        print("Available serial ports:")
        for idx, dev in enumerate(fallback, 1):
            print(f"  {idx}) {dev}")
        choice = input("Select port number (Enter for 1): ").strip()
        try:
            return fallback[int(choice) - 1]
        except Exception:
            return fallback[0]
    return None


def run_with_pyserial(serial_mod):
    print("========================================================")
    print("   SMART AWNING - LIVE SERIAL MONITOR (9600 BAUD)       ")
    print("========================================================")
    print(f"Saving logs to: {LOG_FILE}")
    print("Commands: auto | open | close | deg 45 | range 250 350 | off | info\n")

    with open(LOG_FILE, "a", encoding="utf-8") as log_fp:
        log_fp.write(f"\n--- Session started {datetime.now().isoformat()} ---\n")
        while True:
            port = detect_port_pyserial(serial_mod)
            if not port:
                print("Waiting for Arduino USB connection... (Ctrl+C to quit)")
                time.sleep(1.5)
                continue

            try:
                ser = serial_mod.Serial(port, BAUD_RATE, timeout=0.2)
                print(f"[Connected to {port}]")
                stop_evt = threading.Event()

                def writer():
                    while not stop_evt.is_set():
                        try:
                            cmd = sys.stdin.readline()
                            if not cmd:
                                break
                            ser.write(cmd.encode("utf-8"))
                            ts = datetime.now().strftime("%H:%M:%S")
                            log_fp.write(f"[{ts}] >> CMD: {cmd.strip()}\n")
                            log_fp.flush()
                        except Exception:
                            break

                t = threading.Thread(target=writer, daemon=True)
                t.start()

                while True:
                    raw = ser.readline()
                    if raw:
                        line = raw.decode("utf-8", errors="replace").strip()
                        if line:
                            ts = datetime.now().strftime("%H:%M:%S")
                            out = f"[{ts}] {line}"
                            print(out, flush=True)
                            log_fp.write(out + "\n")
                            log_fp.flush()
            except KeyboardInterrupt:
                print("\nExiting monitor.")
                return
            except Exception as exc:
                print(f"[Disconnected: {exc}] Reconnecting...")
                time.sleep(1.5)


def run_posix_termios():
    import select
    import termios

    print("========================================================")
    print("   SMART AWNING - LIVE SERIAL MONITOR (9600 BAUD)       ")
    print("========================================================")
    print(f"Saving logs to: {LOG_FILE}")
    print("Commands: auto | open | close | deg 45 | range 250 350 | off | info\n")

    fd = None
    rx_buf = ""
    waiting = False

    with open(LOG_FILE, "a", encoding="utf-8") as log_fp:
        log_fp.write(f"\n--- Session started {datetime.now().isoformat()} ---\n")
        try:
            while True:
                if fd is None:
                    candidates = sorted(
                        glob.glob("/dev/cu.usbmodem*")
                        + glob.glob("/dev/cu.usbserial*")
                        + glob.glob("/dev/ttyACM*")
                        + glob.glob("/dev/ttyUSB*")
                    )
                    if not candidates:
                        if not waiting:
                            print("Waiting for Arduino USB connection... (Ctrl+C to quit)")
                            waiting = True
                        time.sleep(0.6)
                        continue
                    try:
                        port = candidates[0]
                        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                        attrs = termios.tcgetattr(fd)
                        attrs[0] = 0
                        attrs[1] = 0
                        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
                        attrs[3] = 0
                        attrs[4] = termios.B9600
                        attrs[5] = termios.B9600
                        attrs[6][termios.VMIN] = 0
                        attrs[6][termios.VTIME] = 0
                        termios.tcsetattr(fd, termios.TCSANOW, attrs)
                        waiting = False
                        print(f"[Connected to {port}]")
                    except OSError:
                        time.sleep(0.6)
                        continue

                watch = [fd, sys.stdin.fileno()] if sys.stdin.isatty() else [fd]
                readable, _, _ = select.select(watch, [], [], 0.2)

                if fd in readable:
                    try:
                        chunk = os.read(fd, 1024)
                        if not chunk:
                            raise OSError("USB disconnected")
                        rx_buf += chunk.decode("utf-8", errors="replace")
                        while "\n" in rx_buf:
                            line, rx_buf = rx_buf.split("\n", 1)
                            line = line.rstrip("\r")
                            if line.strip():
                                ts = datetime.now().strftime("%H:%M:%S")
                                out = f"[{ts}] {line}"
                                print(out, flush=True)
                                log_fp.write(out + "\n")
                                log_fp.flush()
                    except BlockingIOError:
                        pass
                    except OSError:
                        print("[USB disconnected] Waiting to reconnect...")
                        try:
                            os.close(fd)
                        except OSError:
                            pass
                        fd = None
                        rx_buf = ""

                if sys.stdin.isatty() and sys.stdin.fileno() in readable:
                    cmd = sys.stdin.readline()
                    if cmd and fd is not None:
                        os.write(fd, cmd.encode("utf-8"))
        except KeyboardInterrupt:
            print("\nExiting monitor.")
        finally:
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass


def main():
    serial_mod = try_import_pyserial()
    if serial_mod is not None:
        run_with_pyserial(serial_mod)
    elif os.name == "posix":
        run_posix_termios()
    else:
        print("Installing pyserial for Windows...")
        os.system(f'"{sys.executable}" -m pip install pyserial')
        serial_mod = try_import_pyserial()
        if serial_mod is not None:
            run_with_pyserial(serial_mod)
        else:
            print("Please install Python & run: pip install pyserial")
            input("Press Enter to exit...")


if __name__ == "__main__":
    main()
