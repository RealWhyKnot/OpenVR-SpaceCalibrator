# Space Calibrator

My fork of Space Calibrator 1.5.1 for lining up two tracking systems in SteamVR (like lighthouse trackers with a standalone headset).

Added in this fork:
- Head-Lock calibration mode (locks alignment to a headset-mounted tracker) and updated Continuous calibration
- Tracker smoothing, with an optional toggle for controllers
- Index finger smoothing
- Joystick acceleration (build-up ramp and locked speed cap per stick)
- Base station power and 2.0 channel control over Bluetooth LE

## Install

Download `OpenVR-SpaceCalibrator-Setup-<version>.exe` from [Releases](https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator/releases) and run it. It installs per user (no admin prompt), replaces any existing Space Calibrator driver registration including the Steam build, enables `activateMultipleDrivers`, and sets the overlay to launch with SteamVR.

For a portable install, unzip `OpenVR-SpaceCalibrator-<version>.zip` somewhere permanent, close SteamVR, and run `install.ps1` (use `uninstall.ps1` to remove it later).

To uninstall the installer version, use Windows **Installed apps** (or **Apps & features**). That removes the app, driver registration, and all saved settings and calibrations.

## Updates

The overlay checks GitHub on startup and applies updates once SteamVR closes. Check **Settings > Updates** for update settings, status, or errors, and the sidebar footer or **About** page for the current version. Updater logs live at `%LOCALAPPDATA%\SpaceCalibrator\update.log`.

## Reporting bugs

Turn on **Debug logs** under **Settings > Diagnostics & Maintenance**, reproduce the issue, and attach the logs from `%USERPROFILE%\AppData\LocalLow\SpaceCalibrator\Logs` (plus `update.log` for updater issues) when you [open an issue](https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator/issues/new/choose).

Use **Mark logs** to save recent motion around a problem. The [tracking log guide](docs/tracking.md) explains how to check a session, export poses and driver callbacks to CSV, and review the data before sharing it.

## Building

Requires Visual Studio 2022 or newer (C++ workload), CMake 3.24+, and Git.

```powershell
git clone --recurse-submodules https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator.git
cd OpenVR-SpaceCalibrator
./build.ps1
```

`build.ps1` builds the overlay and driver. Run `scripts/install.ps1` to register your build with SteamVR.

Pushing a `vYYYY.M.D.N` tag publishes a release (add `-beta` for a prerelease).

## Contributing

This repo is solo-maintained, so open an issue before sending a PR. See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

MIT. See [LICENSE](LICENSE). Bundled libraries and fonts keep their own licenses in [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).
