# Space Calibrator

My fork of Space Calibrator 1.5.1 for lining up two tracking systems in SteamVR (like lighthouse trackers with a standalone headset).

Added in this fork:
- Tracker smoothing
- Index controller finger smoothing
- Joystick acceleration
- Base station power control over Bluetooth LE

## Install

Download `OpenVR-SpaceCalibrator-Setup-<version>.exe` from [Releases](https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator/releases) and run it. It installs per user (no admin prompt), replaces any existing Space Calibrator driver registration including the Steam build, enables `activateMultipleDrivers`, and sets the overlay to launch with SteamVR.

For a portable install, unzip the release archive somewhere permanent, close SteamVR, and run `install.ps1`.

To uninstall, use Windows **Apps & features**. That removes the app, driver registration, and all saved settings and calibrations.

## Updates

The overlay checks GitHub on startup and applies updates once SteamVR closes. Check **Settings > Updates** for the current version or update errors; logs live at `%LOCALAPPDATA%\SpaceCalibrator\update.log`.

## Reporting bugs

Turn on **Enable debug logs** on the Calibration page, reproduce the issue, and attach the logs from `%USERPROFILE%\AppData\LocalLow\SpaceCalibrator\Logs` (plus `update.log` for updater issues) when you [open an issue](https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator/issues/new/choose).

## Building

Requires Visual Studio 2022 (C++ workload), CMake 3.24+, and Git.

```powershell
git clone --recurse-submodules https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator.git
cd OpenVR-SpaceCalibrator
./build.ps1
```

`build.ps1` builds and runs the tests. Run `scripts/install.ps1` to register your build with SteamVR, or `.github/lint/lint.ps1` to fix formatting.

Pushing a `vYYYY.M.D.N` tag publishes a release (add `-beta` for a prerelease).

## Contributing

This repo is solo-maintained, so open an issue before sending a PR. See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

MIT. See [LICENSE](LICENSE). Bundled libraries and fonts keep their own licenses in [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).
