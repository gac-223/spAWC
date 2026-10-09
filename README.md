Boston Dynamics SPOT Automated Waste Collection

Requirements: Python3
Default Spot IP Address: 192.168.80.3

# Getting Started - (Only Do This Once)

1. Within the root of the project (first folder), create a file titled .env
2. Use .env.example as a template for creating your .env file
    Replace
    BOSDYN_CLIENT_USERNAME=username_in_battery_cavity
    BOSDYN_CLIENT_PASSWORD=password_in_battery_cavity

4. Open Terminal/Command Line
5. Within the Terminal, navigate to the spAWC project folder
6. Within the root of the project, create a virtual environment
    Run the command: python3 -m venv .venv

7. Start the virtual environment:
    command: source .venv/bin/activate

8. Install requirements:
    command: python3 -m pip install -r requirements.txt

9. Exit the virtual environment:
    command: deactivate


# Running Programs From Boston Dynamics Tutorials

1. Power on spot and connect to wifi
2.  Start the virtual environment (must be in root of project).
    command: source .venv/bin/activate

3. Ping spot at IP: 192.168.80.3
    command: ping 192.168.80.3

4. Ensure successful connection and exit using control c
5. Navigate to estop
    command: cd estop

6. Within certain files, there may be additional requirements. Install additional requirements
    command: python3 -m pip install -r requirements.txt

   In our final project, we will compile all requirements into one central requirements.txt file that will be installed once.

7. Run estop_nogui.py
    command: python3 estop_nogui.py 192.168.80.3

8. Provide spot user name and password if prompted
9. Open a new window in terminal
10. Navigate to the project
  
11. Navigate to boston_dynamics_tutorials.
    command: cd boston_dynamics_tutorials

12. Navigate to desired tutorial. In this example, we will use hello_spot.
    command: cd hello_spot
  
13. Within certain tutorials, there may be additional requirements. Install additional requirements
    command: python3 -m pip install -r requirements.txt

    In our final project, we will compile all requirements into one central requirements.txt file that will be installed once.

14. Run hello_spot.py
    command: python3 hello_spot.py 192.168.80.3

15. After program execution is finished, deactivate the virtual environment
    command: deactivate
