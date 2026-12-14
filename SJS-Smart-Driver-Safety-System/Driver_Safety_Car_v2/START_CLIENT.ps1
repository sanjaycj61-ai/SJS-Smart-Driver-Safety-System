if (-not $env:SAFETY_TOKEN) {
  $env:SAFETY_TOKEN = Read-Host "Enter the same private token configured in both ESP32 secrets.h files"
}
if (-not $env:FLASK_SECRET) { $env:FLASK_SECRET = [guid]::NewGuid().ToString("N") }
if (-not $env:CAR_GPS_PIN) { $env:CAR_GPS_PIN = Read-Host "Set a private phone page PIN" }
python Driver_Safety_Car_AUTO_IP.py
