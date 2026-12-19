<p align="center">
  <img src=".github/assets/banner.png" alt="Space Calibrator" width="100%">
</p>

<p align="center">
  <a href="https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator/releases/latest"><img src=".github/assets/download.svg" alt="Download Space Calibrator" width="109" height="38"></a>
  <a href="#install"><img src=".github/assets/install.svg" alt="Install Space Calibrator" width="75" height="38"></a>
  <a href="docs/tracking.md"><img src=".github/assets/logs.svg" alt="Tracking logs" width="66" height="38"></a>
</p>

<p align="center">
  <a href="https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator/releases/latest"><img src="https://img.shields.io/github/v/release/RealWhyKnot/OpenVR-SpaceCalibrator?label=&amp;color=235fad" height="24" alt="Latest stable version"></a>
  <a href="https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator/releases"><img src="https://img.shields.io/github/v/release/RealWhyKnot/OpenVR-SpaceCalibrator?include_prereleases&amp;filter=*-beta&amp;label=&amp;color=365573" height="24" alt="Latest beta version"></a>
</p>

Space Calibrator lines up two tracking systems in SteamVR, like lighthouse trackers or controllers with a standalone headset. This is my fork of Space Calibrator 1.5.1 for 64-bit Windows.

## What this fork adds

Alongside **One-Shot** and updated **Continuous** calibration, this fork adds **Head-Lock** mode, which locks alignment directly to a tracker mounted on your headset. In **Settings**, you can hide that tracker from games during Continuous or Head-Lock, and copy, paste, or restore your SteamVR play area bounds.

**Smoothing** calms idle jitter on calibrated trackers while keeping fast movement responsive (controllers stay unsmoothed unless you opt in), and steadies finger tracking on Valve Index controllers. The same tab has per-stick **Joystick acceleration** with either a build-up ramp or a locked speed cap across SteamVR apps.

**Base stations** controls 1.0 and 2.0 base stations over Bluetooth LE: wake, sleep, standby (2.0 on current firmware), identify, and automatic wake on SteamVR start and power down on exit. For 2.0 stations, you can change tracking channels or use **Fix channels** when stations share one.

## Install

Close SteamVR, then download `OpenVR-SpaceCalibrator-Setup-<version>.exe` from the [latest release](https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator/releases/latest) (or browse [all releases](https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator/releases)) and run it. It installs for your Windows account without an admin prompt, replaces any existing Space Calibrator driver registration including the Steam copy, enables `activateMultipleDrivers`, and sets the overlay to start with SteamVR.

For a portable install, unzip `OpenVR-SpaceCalibrator-<version>.zip` somewhere permanent, close SteamVR, and run `install.ps1`. Run `uninstall.ps1` to unregister it later.

To uninstall the installer build, use Windows **Installed apps** (or **Apps & features**). Uninstalling removes the app, driver registration, logs, and your saved settings and calibrations.

## Updates

Stable builds follow stable releases, and beta builds follow the newest release on either channel. The overlay checks GitHub on startup, verifies the installer's SHA-256 checksum, and installs the update after SteamVR closes.

Change update settings or check manually under **Settings > Updates**, and see your installed version in the sidebar footer or on **About**. Updater logs go to `%LOCALAPPDATA%\SpaceCalibrator\update.log`.

## Reporting bugs

Turn on **Debug logs** under **Settings > Diagnostics & Maintenance**, reproduce the bug, and attach the logs from `%USERPROFILE%\AppData\LocalLow\SpaceCalibrator\Logs` (plus `update.log` for updater issues) when you open an issue.

> [!TIP]
> Click **Mark logs** right after a jump or drift to save the preceding second of motion. The [tracking log guide](docs/tracking.md) explains how to inspect a session, export poses and driver callbacks to CSV, and review a recording before you share it.

## Building

Requires Visual Studio 2022 or newer (C++ workload), CMake 3.24+, and Git.

```powershell
git clone --recurse-submodules https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator.git
cd OpenVR-SpaceCalibrator
./build.ps1
```

`build.ps1` builds the overlay and driver as a `dev` build (update checks off, debug logs on). Close SteamVR and run `scripts/install.ps1` to register your build.

Pushing a `vYYYY.M.D.N` tag publishes a release (add `-beta` for a prerelease).

## Contributing

I maintain this fork on my own, so open an issue before sending a PR. See [CONTRIBUTING.md](CONTRIBUTING.md). For security issues, see [SECURITY.md](.github/SECURITY.md).

## License

MIT. See [LICENSE](LICENSE). Bundled libraries and fonts keep their own licenses in [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).

<sub>Image courtesy of the Earth Science and Remote Sensing Unit, NASA Johnson Space Center ([ISS007-E-7304](https://science.nasa.gov/earth/earth-observatory/watching-the-world-go-by/)).</sub>
