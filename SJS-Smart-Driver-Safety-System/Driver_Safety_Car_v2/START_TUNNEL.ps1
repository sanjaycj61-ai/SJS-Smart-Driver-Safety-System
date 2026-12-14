# Optional: makes the phone page reachable over HTTPS. Run in a SECOND PowerShell window.
# Only port 5002 is shared. Never share port 5001.
cloudflared tunnel --url http://127.0.0.1:5002
