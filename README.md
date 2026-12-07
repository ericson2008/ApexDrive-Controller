# ApexDrive Controller (PC Server + Native Android APK + Web PWA)

Turn your Android phone into an ultra-low-latency wireless steering wheel, flight yoke, helicopter collective, fishing controller, or PS5 DualSense gamepad for PC games (**GTA V, Forza, Euro Truck Simulator 2, Assetto Corsa, Fishing Planet**, and more) — **without video streaming**.

---

## Quick Start (Easy Windows Installer)

### 1. Install on Windows PC
1. Download or open **`dist/ApexDrive-Setup.exe`** and double-click it.
2. It automatically:
   - Installs `apexdrive-server.exe`, `ApexDrive.apk`, and `ApexDriveTelemetry.cs` into `%LOCALAPPDATA%\ApexDrive`
   - Creates a **Desktop** & **Start Menu** shortcut (`ApexDrive Server`)
   - Configures **Windows Firewall** rules (`UDP 9001` and `TCP 8000`)
   - Checks for the **ViGEmBus** virtual Xbox 360 driver (and opens the download page if missing)
   - Launches **ApexDrive Server** (runs in the **System Tray** when closed with `X`)

### 2. Connect Your Phone (2 Options)

#### Option A — Native Android App (Lowest Latency, 125Hz UDP + Tilt + Haptics)
1. Copy **`ApexDrive.apk`** from `dist/` (or `%LOCALAPPDATA%\ApexDrive\`) to your Android phone and install it.
2. Open **ApexDrive Native** on your phone and pick your game profile (**GTA V**, **Fernbus Sim**, **Sim Racing**, **Plane**, **Heli**, **Fishing Planet**, **RV / Long Haul**, or **PS5 Pad**).
3. Look at the **IP address** shown in the **ApexDrive Server** window on your PC (e.g. `192.168.1.50`).
4. Enter that IP in the phone app and tap **CONNECT** until it turns green (`LIVE <ms>`).

#### Option B — Web PWA (No APK Install Needed)
1. Click **Copy PWA URL** in the **ApexDrive Server** window (`http://<your-pc-ip>:8000`).
2. Open that URL in Chrome/Safari on your phone (and optionally tap **Add to Home Screen**).

### 3. Optional: GTA V Story Mode Telemetry (RPM, Speed, Gear, Drift Assist)
1. Install **ScriptHookV** + **ScriptHookVDotNet v3** into your GTA V folder.
2. Copy **`dist/ApexDriveTelemetry.cs`** into `<GTA V Folder>\scripts\ApexDriveTelemetry.cs`.

---

## Repository Structure
- `dist/` — Ready-to-play `ApexDrive-Setup.exe` installer, `apexdrive-server.exe`, `ApexDrive.apk`, and `ApexDriveTelemetry.cs`
- `server/` — Rust Windows Desktop + System Tray server (`eframe` + `axum` + `ViGEmBus` + `UDP 9001` + `PWA`)
- `mobile-native/` — Pure Rust Android APK (`egui` + `NetEngine` + `WIFI_MODE_FULL_LOW_LATENCY` + 200Hz native tilt)
- `gtav-telemetry/` — GTA V Story Mode `ScriptHookVDotNet` telemetry mod
- `installer/` — `install.bat` and IExpress `.sed` script to rebuild `ApexDrive-Setup.exe`

---

## Building from Source
- **PC Server**: `cd server && cargo build --release`
- **Android APK**: `cd mobile-native && cargo apk build --release --lib`
- **Installer**: `iexpress.exe /N installer\ApexDrive.sed`
