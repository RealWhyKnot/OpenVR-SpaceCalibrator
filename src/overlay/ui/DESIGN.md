# Space Calibrator UI

VR users open Space Calibrator on desktop or inside the SteamVR dashboard to align mixed tracking spaces, manage base stations, and tune tracker smoothing.

Direction: crisp, quiet dark desktop utility with cool-slate tinted neutrals, flat elevated cards, and one clear primary action per screen.

## Geometry and Shell

- Desktop window: `960 x 620` default, `760 x 520` minimum, resizable.
- VR dashboard texture: `1000 x 640`, with an aspect-preserving mirror in the desktop window while the dashboard is open.
- Left navigation rail: full window height, `208 px` on desktop and `224 px` in VR (`bgRail`, `1 px` right border `borderSubtle`). Shows the app title, primary pages (`Calibration`, `Base stations`, `Smoothing`, `Settings`), a hairline divider, reference pages (`Learn`, `About`), and a bottom pinned footer with SteamVR connection status, version (or staged update notice), and `VR dashboard active` in overlay mode.
- Active navigation item: `bgSurfaceRaised` fill with a `3 x 20 px` rounded `accentBright` left bar.
- Main content pane (`content`): fills remaining width and full window height with `24 x 20 px` padding (`16 x 16 px` below `600 px` pane width) and caps inner page width at `920 px` on wide windows.

## Typography, Spacing, and Radii

Two pre-rasterized Inter + Material Icons font sets avoid scaling blur:

- Desktop (`runningInOverlay == false`): `13 px` small, `16 px` body (+ `16 px` merged icons, `GlyphOffset(0, 2)`), `19 px` section, `24 px` page heading. `FramePadding(12, 8)` produces `32 px` controls. Scrollbar `12 px`.
- VR dashboard (`runningInOverlay == true`): `15 px` small, `18 px` body (+ `18 px` merged icons, `GlyphOffset(0, 2.5)`), `21 px` section, `26 px` page heading. `FramePadding(14, 9)` produces `36 px` controls. Scrollbar `16 px`.
- Spacing steps: `4, 8, 12, 16, 24 px` (`ItemSpacing = 8`, `kSectionGap = 16`, `kPanelPadding = 16`).
- Radii: `8 px` cards and popups, `6 px` controls and nav items, `4 px` slider grabs.

## Color Tokens (`ui::Colors()` in `Style.h` / `Style.cpp`)

No page or widget hardcodes `ImVec4` colors; every surface, border, text, and status color reads from `ui::Colors()`:

- Surfaces: `bgRail` `#101318`, `bgCanvas` `#151920`, `bgSurface` `#1B2029`, `bgSurfaceRaised` `#222833`, `bgSunken` `#12161C`, `bgControl` `#252C38` (hover `#2E3645`, active `#364052`), `bgDisabled` `#181D25`.
- Borders: `borderSubtle` `#2A313E` (cards, hairlines, rail edge), `borderControl` `#616E84` (`3.15:1` on `bgSurface` for inputs, checkboxes, and secondary buttons).
- Text: `textPrimary` `#EDF1F7`, `textNavInactive` `#B8C1D1`, `textMuted` `#9AA5B8` (`>= 5.5:1` on all surfaces), `textDisabled` `#8893A6`, `textOnAccent` `#F8FAFC`.
- Accent and focus: `accent` `#2563C8` (hover `#2E70DB`, active `#1D51A8`), `accentBright` `#5898FF` (active rail bar, focus ring `ImGuiCol_NavHighlight`, checkmarks, slider grabs).
- Semantic status: `statusOk` `#4ADE80` (`statusOkFill` `#1B6B3A`), `statusPending` `#F6BD52`, `statusError` `#F87C7C`, `statusInfo` `#6BA6FF`, `danger` `#9E2A32` (hover `#B5333C`, active `#872229`).

## Screens

- **Calibration**: Header with right-aligned `Choose devices`; Devices card (2 equal columns with model, tracking status, and system/serial line); Calibration Mode & Action card (sunken segmented `One-Shot | Continuous | Head-Lock` control with neutral raised active state, 1-line summary, reserved-height tone-tinted status banner with determinate progress and blocker guidance, sole Primary CTA + inline `Head-Lock options`); compact Active Alignment summary card with 1-click `Edit`. `Choose devices` opens centered with 2-column space pickers, bordered 5-row lists, and `Identify devices`.
- **Base stations**: Header with `Wake all` (Primary) and `Sleep all` / `Standby all` (Secondary); conditional channel conflict banner; calm empty/BLE-off card; card per station with responsive Power + Tools button row and `36 x 36 px` rounded-square 8x2 channel picker; inline `Power automation` card below stations (enabling auto-enables wake, sleep on exit, and standby when none were set).
- **Smoothing**: Two cards: Tracker & Index finger smoothing (2 equal columns `>= 440 px`) and Joystick acceleration (Left stick | Right stick `>= 440 px` with consistent `BeginDisabledLook`).
- **Settings**: Conditional driver conflict card; matched-height 2-column grid (`>= 600 px`) with Tracking (tucked `Playspace overrides` disclosure) + Saved calibration on the left and Play area bounds + Updates on the right; full-width Diagnostics & Maintenance card with `Debug logs`, `Show raw poses`, and one unified `Reset offsets & smoothing` button (resets offsets, scale, and smoothing). `Edit saved calibration` opens centered with a 3-column grid including `Playspace scale` (`%.4f`).
- **Learn**: Desktop master-detail split (`196 px` topic card + article card `>= 560 px`, stacked below) showing the selected guide immediately with concise steps.
- **About**: Three cards: App header card (version tag and 9-word tagline), Runtime status card (2x2 live metadata: `SteamVR`, `Driver`, `Profile`, `Updates`), and Credits & License card (2 columns `>= 440 px`, stacked below).
