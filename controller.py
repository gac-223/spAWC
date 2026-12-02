from evdev import InputDevice, ecodes
import subprocess
from pathlib import Path

controller = InputDevice("/dev/input/event15")
action_button = ecodes.BTN_MIDDLE

spot_script = Path(home/workshop/Desktop/SpAWC/spAWC/boston_dynamics_tutorials/hello_spot).with_name("hello_spot.py")

def run_action():
    result = subprocess.run([sys.executable, str(spot_script), "192.168.80.3"])
    if result.returncode != 0:
        print("Function running, code: {result.returncode}", flush = True)

print(f"Listening to {controller.name}. Press Ctrl+X to stop.")

for event in controller.red_loop():
    if event.type == ecodes.EV_KEY and event.code == action_button:
        if event.value ==1:
            run_action()
