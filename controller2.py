"""Boxput controller for the stock Spot terminal E-stop and hello_spot.py."""
from contextlib import ExitStack
from pathlib import Path
from selectors import DefaultSelector, EVENT_READ
import signal
import subprocess
import sys

from evdev import InputDevice, ecodes

ROBOT = "192.168.80.3"
PROJECT = Path("/home/workshop/Desktop/SpAWC/spAWC/")
HELLO = PROJECT / "boston_dynamics_tutorials" / "hello_spot" / "hello_spot.py"
ESTOP = PROJECT / "estop" / "estop_nogui.py"  # Set to your actual file.

# Add the Boxput keyboard path here if the arrows use a second event device.
DEVICES = ["/dev/input/event12"]
LEFT = ecodes.KEY_LEFT
RIGHT = ecodes.KEY_RIGHT
MIDDLE = ecodes.KEY_SELECT  # Use the code that printed "Middle button pressed".

SESSION = "spot-estop"
TARGET = "=" + SESSION + ":"
TITLE = "Estop w/o GUI running."


def tmux(*args, check=True):
    return subprocess.run(["tmux", *args], capture_output=True, text=True,
                          check=check, timeout=3)


def start_estop():
    if tmux("has-session", "-t", "=" + SESSION, check=False).returncode:
        tmux("new-session", "-d", "-s", SESSION, "-c", str(ESTOP.parent),
             sys.executable, "-u", str(ESTOP), ROBOT)


def screen():
    result = tmux("capture-pane", "-p", "-t", TARGET)
    return {line.strip() for line in result.stdout.splitlines()}


def send_key(key):
    tmux("send-keys", "-t", TARGET, "-l", key)


def run(selector):
    start_estop()
    motion = None
    ready = False
    released = False
    stop_seen = False
    print("Waiting for E-stop. To view it: tmux attach -t spot-estop", flush=True)
    try:
        while True:
            # Poll even with no button input so a lost E-stop session is detected.
            lines = screen()
            if TITLE in lines and not ready:
                send_key("s")
                ready = True
                print("Startup settle-and-stop requested.", flush=True)
            if ready and TITLE not in lines:
                raise RuntimeError("Lost the E-stop display.")
            if ready and "STOPPED" in lines and not released and not stop_seen:
                stop_seen = True
                print("STOPPED. Press RIGHT to request release.", flush=True)

            presses = []
            for device_key, _ in selector.select(timeout=0.2):
                for event in device_key.fileobj.read():
                    if event.type == ecodes.EV_SYN and event.code == ecodes.SYN_DROPPED:
                        raise RuntimeError("Controller lost input events.")
                    if event.type == ecodes.EV_KEY and event.value == 1:
                        presses.append(event.code)

            if not ready:
                continue
            if LEFT in presses:  # Stop wins if several buttons arrive together.
                released = False
                stop_seen = False
                send_key("s")
                if motion is not None and motion.poll() is None:
                    motion.terminate()
                print("Sent settle-and-stop request.", flush=True)
            elif RIGHT in presses:
                if stop_seen and (motion is None or motion.poll() is not None):
                    send_key("r")
                    released = True
                    stop_seen = False
                    print("Sent release request. Press MIDDLE separately.", flush=True)
            elif MIDDLE in presses:
                if not released or "NOT_STOPPED" not in screen():
                    print("Waiting for release and NOT_STOPPED status.", flush=True)
                elif motion is None or motion.poll() is not None:
                    motion = subprocess.Popen(
                        [sys.executable, "-u", str(HELLO), ROBOT], cwd=HELLO.parent)
                    print("Started hello_spot.py. LEFT is listening.", flush=True)
    finally:
        try:
            if ready:
                send_key("s")
        finally:
            if motion is not None and motion.poll() is None:
                motion.terminate()


def on_terminate(signum, frame):
    raise SystemExit(0)


def main():
    for script in (ESTOP, HELLO):
        if not script.is_file():
            raise SystemExit(f"Update the path at the top of controller.py: {script}")
    signal.signal(signal.SIGTERM, on_terminate)
    with ExitStack() as stack:
        selector = stack.enter_context(DefaultSelector())
        for path in DEVICES:
            device = InputDevice(path)
            stack.callback(device.close)
            stack.enter_context(device.grab_context())
            selector.register(device, EVENT_READ)
            print(f"Listening to {device.name} at {path}", flush=True)
        run(selector)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except subprocess.CalledProcessError as error:
        sys.exit(f"tmux failed: {error.stderr.strip()}")
