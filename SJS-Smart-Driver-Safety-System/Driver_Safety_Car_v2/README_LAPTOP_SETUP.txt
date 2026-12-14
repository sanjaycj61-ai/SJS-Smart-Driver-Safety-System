SMART DRIVER SAFETY CAR - LAPTOP PROGRAM SETUP (Windows)
=========================================================

WHAT THIS FOLDER DOES
The laptop program watches the camera video for drowsy eyes,
sends STOP/LOCK commands to the car, shows the dashboard,
and serves the phone control page.

WHAT YOU NEED
- Windows laptop with Python 3.10 or 3.11 (64-bit). Check with: python --version
  Note: mediapipe 0.10.21 does not install on Python 3.12 or newer.
- ESP32 car and ESP32-CAM powered and connected to the SAME Wi-Fi/hotspot as this laptop.
- The same SAFETY_TOKEN written in both .ino files.

STEP 1 - INSTALL PYTHON PACKAGES (once)
1. Open PowerShell in this folder.
2. Run:
     python -m pip install --upgrade pip
     python -m pip install -r requirements.txt

STEP 2 - SET THE TOKEN
Either type it when START_CLIENT.ps1 asks, or set it yourself:
     $env:SAFETY_TOKEN="your-token-here"

STEP 3 - START THE PROGRAM
Option A (easiest):
     .\START_CLIENT.ps1
  Press Enter at the IP prompts for automatic discovery.
Option B (manual):
     python Driver_Safety_Car_AUTO_IP.py
  or with fixed IPs:
     python Driver_Safety_Car_AUTO_IP.py --esp32 http://192.168.x.x --car http://192.168.x.y

Wait for:
     [AUTO IP] Camera: http://...
     [AUTO IP] Car:    http://...
If it says "not found": check the same Wi-Fi, firewall, and that the hotspot allows device-to-device traffic.

STEP 4 - OPEN THE PAGES (on the laptop)
- Dashboard (video, eye metrics, snapshots): http://127.0.0.1:5001
- Phone/car control page (local test):        http://127.0.0.1:5002
  Username: driver   Password: the [PHONE] Password line shown in the window.

STEP 5 - USE FROM A PHONE (optional, needs internet on the laptop)
1. Install cloudflared:   winget install --id Cloudflare.cloudflared -e
2. Open a NEW PowerShell and run:  .\START_TUNNEL.ps1
3. Open the https://....trycloudflare.com address on the phone.
4. Log in with driver / the printed password. Tap "Allow & Start GPS".
Keep the tunnel private: anyone with the link and password can drive the car.

STEP 6 - STOP
Press Ctrl+C in the Python window. Press Ctrl+C in the tunnel window if used.

TEST BEFORE DRIVING
- Wheels OFF the ground for all motor tests.
- Cover your eyes for about 1 second: dashboard shows DROWSY ALERT, car stops, camera buzzer sounds.
- Open your eyes: the car unlocks.
- Hold a button on the phone page: the car moves only while held.

TROUBLESHOOTING
- "Using the default token" message: set SAFETY_TOKEN; it must match the .ino files.
- Car says 401 Bad or missing token: the token differs between laptop and car.
- Dashboard video stays blank: check the camera IP and that http://<cam-ip>:81/stream opens in a browser.
- Wheels don't turn but the phone shows movement: check the TB6612 STBY, PWMA, PWMB wiring and motor battery.

SAFETY
Prototype for testing only. Not a certified driver monitoring system. Do not use on public roads.
The alcohol sensor reading is not a breath-alcohol measurement.
