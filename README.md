# Boston Dynamics SPOT Automated Waste Collection (spAWC)



## System Requirements & Configuration
##Hey Jacob

- **Python Version:** Python 3

- **Default Spot IP Address:** `192.168.80.3`

- **WiFi Password:** nihx7bsaavd3

---



## Getting Started (One-Time Setup)



Follow these steps once to configure your environment and dependencies.



1. **Configure Environment Variables:**

   - In the project root directory, create a file named `.env`.

   - Use `.env.example` as a template and set your Spot credentials:

     ```env

     BOSDYN_CLIENT_USERNAME=username_in_battery_cavity

     BOSDYN_CLIENT_PASSWORD=password_in_battery_cavity

     ```



2. **Open Terminal / Command Line:**

   - Open your terminal and navigate to the project directory:

     ```bash

     cd /path/to/spAWC

     ```



3. **Create a Virtual Environment:**

   - Run the following command in the project root:

     ```bash

     python3 -m venv .venv

     ```



4. **Activate the Virtual Environment:**

   ```bash

   source .venv/bin/activate

   ```



5. **Install Base Requirements:**

   ```bash

   python3 -m pip install -r requirements.txt

   ```



6. **Deactivate the Virtual Environment:**

   ```bash

   deactivate

   ```



---



## Running Programs from Boston Dynamics Tutorials



### Step 1: Network Connection & Verification

1. Power on Spot and connect your machine to Spot's Wi-Fi network.

2. Activate your virtual environment from the root of the project:

   ```bash

   source .venv-test/bin/activate

   ```

3. Verify connection to Spot:

   ```bash

   ping 192.168.80.3

   ```

   *Press `Ctrl + C` once successful communication is confirmed.*



---



### Step 2: Initialize Software E-Stop (Terminal 1)

1. Navigate to the `estop` directory:

   ```bash

   cd estop

   ```



2. *(Optional)* Install module-specific requirements if needed:

   ```bash

   python3 -m pip install -r requirements.txt

   ```

   > **Note:** In the final project release, all dependencies will be unified into the root `requirements.txt`.



3. Run the non-GUI E-Stop service:

   ```bash

   python3 estop_nogui.py 192.168.80.3

   ```

4. Enter your Spot username and password when prompted. Keep this terminal running.



---



### Step 3: Run Tutorial Scripts (Terminal 2)

1. Open a **new terminal window** and navigate to your project directory.

2. Activate the virtual environment:

   ```bash

   source .venv/bin/activate

   ```

3. Navigate to the tutorials directory:

   ```bash

   cd boston_dynamics_tutorials

   ```

4. Change into your desired tutorial folder (e.g., `hello_spot`):

   ```bash

   cd hello_spot

   ```

5. *(Optional)* Install tutorial-specific dependencies if applicable:

   ```bash

   python3 -m pip install -r requirements.txt

   ```

6. Execute the tutorial script:

   ```bash

   python3 hello_spot.py 192.168.80.3

   ```



---



### Step 4: Teardown & Cleanup

Once execution is complete:

1. Deactivate the virtual environment in each terminal window:

   ```bash

   deactivate

   ```
