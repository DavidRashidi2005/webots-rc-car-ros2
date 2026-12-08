# Mobile Web RC Controller

A lightweight, zero-dependency web app to drive your Webots (or real Jetson) RC car from any phone on the same Wi-Fi network.

<p align="center">
  <img src="../assets/webapp.png" width="280" alt="Mobile Web RC Controller UI"><br>
  <em>Multi-touch mobile interface: Spring/Cruise toggle, LED signals, emergency STOP, and live /motor_cmd + /servo sliders.</em>
</p>

## Features
- **Multi-touch sliders:** Vertical speed slider (`-500` to `+500` RPM → `/motor_cmd`) + horizontal steering slider (`-6` to `+6` → `/servo`).
- **Spring / Cruise mode:** Defaults to auto-stop when you lift your thumb, with a toggle for Cruise hold.
- **Lighting controls:** Headlights, left/right turn signals, and hazards via `/LEDs`.
- **Watchdog failsafe:** Automatically sends `x` to `/motor_cmd` and `0` to `/servo` if the phone disconnects for more than `1.5 s` or if you switch/close the browser tab.

## Quick Start
```bash
python3 web_controller/server.py
```

Open the Wi-Fi **`Phone URL`** printed at startup (for example `http://<your-lan-ip>:8080` on your Wi-Fi interface — avoid VPN interface IPs like `wg-*` or `10.x` if your phone is on Wi-Fi).

### Troubleshooting Phone Connection
1. Make sure your phone is on the **same Wi-Fi network** as this PC.
2. If the page still times out from your phone, allow port `8080` through UFW:
   ```bash
   sudo ufw allow 8080/tcp
   ```
3. Optional flags:
   ```bash
   python3 web_controller/server.py --port 8080 --host 0.0.0.0
   ```
