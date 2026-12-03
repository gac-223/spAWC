"""Boxput controller for the stock Spot terminal E-stop and GraphNav."""
from contextlib import ExitStack
from pathlib import Path
from importlib.util import find_spec
from selectors import DefaultSelector, EVENT_READ
import pwd
import os
import signal
import subprocess
import sys
import uuid

from evdev import InputDevice, ecodes

ROBOT = "192.168.80.3"
PROJECT = Path("/home/workshop/Desktop/SpAWC/spAWC/")
SPOT_SSID = "spot-BD-12070006"
VENV_PYTHON = PROJECT / ".venv-test/bin/python3"
GRAPH_NAV_DIR = PROJECT / "fiducial_arm"  # Optional absolute directory containing your graph_nav.py.
WALK = Path("PROJECT/autowalk/carrie.walk")  # Or set the exact absolute map directory.
ESTOP = PROJECT / "estop" / "estop_nogui.py"  # Set to your actual file.

# Add the Boxput keyboard path here if the arrows use a second event device.
DEVICES = ["/dev/input/event12"]
UP = ecodes.KEY_UP
DOWN = ecodes.KEY_DOWN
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
             sys.executable, "-u", str(Path(__file__).resolve()), "--estop-worker")
        return True
    return False


def screen():
    result = tmux("capture-pane", "-p", "-t", TARGET)
    return {line.strip() for line in result.stdout.splitlines()}


def send_key(key):
    tmux("send-keys", "-t", TARGET, "-l", key)


def graph_nav_paths():
    module_dir = Path(GRAPH_NAV_DIR or Path.cwd()).expanduser().resolve()
    sys.path.insert(0, str(module_dir))
    if GRAPH_NAV_DIR is not None and not (module_dir / "graph_nav.py").is_file():
        raise SystemExit(f"GRAPH_NAV_DIR must contain graph_nav.py: {module_dir}")
    spec = find_spec("graph_nav")
    if spec is None:
        matches = sorted(PROJECT.rglob("graph_nav.py"))
        if len(matches) != 1:
            raise SystemExit(f"Set GRAPH_NAV_DIR to the folder containing your graph_nav.py. "
                             f"Found under {PROJECT}: {matches}")
        module_dir = matches[0].parent
        sys.path.insert(0, str(module_dir))
    else:
        module_dir = Path(spec.origin).resolve().parent

    walk = Path(WALK).expanduser()
    for candidate in (walk, module_dir / walk):
        if (candidate / "graph").is_file():
            return module_dir, candidate.resolve()
    matches = [] if walk.is_absolute() else sorted(
        p for p in PROJECT.rglob(walk.name) if (p / "graph").is_file())
    if len(matches) == 1:
        return module_dir, matches[0].resolve()
    raise SystemExit(f"Set WALK to the absolute carrie.walk folder containing graph. "
                     f"Configured: {walk}. Found under {PROJECT}: {matches}")


def run_walk():
    module_dir, walk = graph_nav_paths()
    print(f"GraphNav directory: {module_dir}\nWalk directory: {walk}", flush=True)
    from graph_nav import GraphNavInterface
    import bosdyn.client.util
    from bosdyn.client.lease import LeaseClient, LeaseKeepAlive

    sdk = bosdyn.client.create_standard_sdk("GraphNavClient")
    robot = sdk.create_robot(ROBOT)
    bosdyn.client.util.authenticate(robot)
    nav = GraphNavInterface(robot, str(walk))
    lease = robot.ensure_client(LeaseClient.default_service_name)
    with LeaseKeepAlive(lease, must_acquire=True, return_at_exit=True):
        try:
            print("5: Uploading the route", flush=True)
            nav._upload_graph_and_snapshots()
            print("2: Localizing to the nearest visible fiducial", flush=True)
            nav._set_initial_localization_fiducial()
            waypoint = nav._graph_nav_client.get_localization_state().localization.waypoint_id
            if not waypoint or waypoint not in {wp.id for wp in nav._current_graph.waypoints}:
                raise RuntimeError("Could not localize on the uploaded graph.")
            print(f"a: Starting patrol from {waypoint}", flush=True)
            nav._run_command_loop()
        finally:
            nav._on_quit()


def read_presses(selector, timeout=None):
    presses = []
    for device_key, _ in selector.select(timeout=timeout):
        for event in device_key.fileobj.read():
            if event.type == ecodes.EV_SYN and event.code == ecodes.SYN_DROPPED:
                raise RuntimeError("Controller lost input events.")
            if event.type == ecodes.EV_KEY and event.value == 1:
                presses.append(event.code)
    return presses


def run(selector):
    created_session = start_estop()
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

            presses = read_presses(selector, 0.2)
            if DOWN in presses:
                print("DOWN: ending controller session.", flush=True)
                return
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
                        [sys.executable, "-u", str(Path(__file__).resolve()), "--run-walk"])
                    print("Started GraphNav. LEFT is listening.", flush=True)
    finally:
        try:
            if ready:
                send_key("s")
            elif created_session:
                # Cancel startup if DOWN arrived before the interactive menu.
                tmux("kill-session", "-t", "=" + SESSION, check=False)
        finally:
            if motion is not None and motion.poll() is None:
                motion.terminate()
                try:
                    motion.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    motion.kill()
                    motion.wait()


def on_terminate(signum, frame):
    raise SystemExit(0)


def spot_profile():
    # Profile names can differ from SSIDs. Capture the active profile UUID once.
    rows = subprocess.check_output(
        ["nmcli", "-t", "-f", "UUID,TYPE", "connection", "show", "--active"], text=True)
    matches = []
    for row in rows.splitlines():
        profile, kind = row.split(":", 1)
        if kind in ("802-11-wireless", "wifi"):
            ssid = subprocess.check_output(
                ["nmcli", "-g", "802-11-wireless.ssid", "connection", "show",
                 "uuid", profile], text=True).rstrip("\n")
            if ssid == SPOT_SSID:
                matches.append(str(uuid.UUID(profile)))
    if len(matches) != 1:
        raise SystemExit(f"Connect the Pi to {SPOT_SSID} before generating the service.")
    return matches[0]


def load_robot_login():
    credentials = Path.home() / ".config/spot-controller/robot.env"
    if credentials.is_file():
        from dotenv import load_dotenv
        load_dotenv(credentials, override=True)


def print_service():
    """Generate a boot unit using the paths from the working Pi environment."""
    if not VENV_PYTHON.is_file():
        raise SystemExit(f"Missing virtual environment interpreter: {VENV_PYTHON}")
    profile = spot_profile()
    user = pwd.getpwuid(os.getuid()).pw_name
    paths = []
    for path in DEVICES:
        device = Path(path).resolve(strict=True)
        links = [link for folder in ("by-id", "by-path")
                 for link in sorted((Path("/dev/input") / folder).glob("*"))
                 if link.resolve() == device]
        paths.append(str(links[0] if links else device))
    def quoted(arg):
        return '"' + str(arg).replace('\\', '\\\\').replace('"', '\\"').replace('%', '%%') + '"'
    args = [VENV_PYTHON, "-u", Path(__file__).resolve(), "--standby", *paths]
    command = " ".join(quoted(arg).replace("$", "$$") for arg in args)
    print(f"""[Unit]
Description=Boxput controller standby listener
Wants=NetworkManager.service
After=NetworkManager.service
StartLimitIntervalSec=0

[Service]
User={user}
SupplementaryGroups=input
WorkingDirectory={PROJECT}
ExecStartPre=+/bin/sh -c '/usr/bin/nmcli -g UUID connection show --active | /usr/bin/grep -Fxq {profile} || exec /usr/bin/nmcli --wait 30 connection up uuid {profile}'
ExecStart={command}
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target""")


def usb_receiver(event_path):
    """Find the physical USB device shared by this receiver's HID interfaces."""
    node = (Path("/sys/class/input") / Path(event_path).resolve().name / "device").resolve()
    return next((parent for parent in node.parents
                 if (parent / "idVendor").is_file() and (parent / "idProduct").is_file()), None)


def block_receiver_pointer(stack, control_paths):
    controls = {Path(path).resolve() for path in control_paths}
    receivers = {usb_receiver(path) for path in controls} - {None}
    for path in sorted(Path("/dev/input").glob("event*")):
        if path in controls or usb_receiver(path) not in receivers:
            continue
        with ExitStack() as candidate:
            device = InputDevice(str(path))
            candidate.callback(device.close)
            caps = device.capabilities()
            relative = caps.get(ecodes.EV_REL, ())
            absolute = {axis for axis, _ in caps.get(ecodes.EV_ABS, ())}
            buttons = caps.get(ecodes.EV_KEY, ())
            if (ecodes.REL_X not in relative and ecodes.REL_Y not in relative
                    and ecodes.BTN_LEFT not in buttons
                    and not {ecodes.ABS_X, ecodes.ABS_Y}.issubset(absolute)):
                continue
            candidate.enter_context(device.grab_context())
            stack.enter_context(candidate.pop_all())
            print(f"Blocked receiver pointer: {device.name} at {path}", flush=True)


def main(standby=False, devices=None):
    if not ESTOP.is_file():
        raise SystemExit(f"Update the E-stop path: {ESTOP}")
    signal.signal(signal.SIGTERM, on_terminate)
    with ExitStack() as stack:
        selector = stack.enter_context(DefaultSelector())
        for path in devices or DEVICES:
            device = InputDevice(path)
            stack.callback(device.close)
            stack.enter_context(device.grab_context())
            selector.register(device, EVENT_READ)
            print(f"Listening to {device.name} at {path}", flush=True)
        block_receiver_pointer(stack, devices or DEVICES)
        if not standby:
            run(selector)
            return
        while True:
            print("Standby. Press UP to start the controller.", flush=True)
            while True:
                presses = read_presses(selector)
                if UP in presses and DOWN not in presses:
                    break
            run(selector)


if __name__ == "__main__":
    try:
        if sys.argv[1:] == ["--estop-worker"]:
            load_robot_login()
            os.execv(sys.executable, [sys.executable, "-u", str(ESTOP), ROBOT])
        elif sys.argv[1:] == ["--run-walk"]:
            load_robot_login()
            run_walk()
        elif sys.argv[1:] == ["--print-service"]:
            print_service()
        elif sys.argv[1:2] == ["--standby"]:
            main(standby=True, devices=sys.argv[2:])
        else:
            main()
    except KeyboardInterrupt:
        pass
    except subprocess.CalledProcessError as error:
        sys.exit(f"tmux failed: {error.stderr.strip()}")
