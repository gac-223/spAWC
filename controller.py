from evdev import InputDevice, ecodes
import subprocess
import sys
from pathlib import Path

controller = InputDevice("/dev/input/event12")
action_button = ecodes.KEY_SELECT

spot_script = "boston_dynamics_tutorials/hello_spot/hello_spot.py"

def run_action():
    print("middle button pressed")
    result = subprocess.run([sys.executable, str(spot_script), "192.168.80.3"])
    if result.returncode != 0:
        print("Function running, code: {result.returncode}", flush = True)

print(f"Listening to {controller.name}. Press Ctrl+X to stop.")

with controller.grab_context():
    print(f"testing {controller.path} ({controller.name}).", flush = True)
    
    for event in controller.read_loop():
        #if event.type != ecodes.EV_SYN:
         #   name = ecodes.bytype[event.type].get(event.code, event.code)
          #  print(f"{name} value={event.value}", flush = True)
        if event.type == ecodes.EV_KEY and event.code == action_button:
            if event.value ==1:
                run_action()
