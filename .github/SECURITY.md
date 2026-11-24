# Security policy

Space Calibrator installs a SteamVR driver and updates itself from GitHub.

## Reporting

Please don't open a public issue. Use [a private security advisory](https://github.com/RealWhyKnot/OpenVR-SpaceCalibrator/security/advisories/new) so we can work out a fix before anything is published.

I try to reply within 7 days. There's no bug bounty.

## In scope

- The updater accepting a file that doesn't match the published checksum.
- The installer or driver doing more than the README says, such as writing outside its own folders.
- Anything that lets another program on the network or PC control the driver without the user's say.

## Out of scope

- Problems in SteamVR or other drivers.
- Attacks that need admin access to your PC already.
