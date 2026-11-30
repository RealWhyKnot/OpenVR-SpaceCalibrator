# Space Calibrator

VR users open the dashboard to align tracking spaces or restore a headset tracker. The desktop uses the same ImGui pages in a resizable window.

Keep the dark desktop style. The navigation bar keeps all six pages one click away. Use icons with the labels when they fit and mark the current destination with an underline. Each destination opens at its heading. The footer shows the SteamVR connection and the installed version.

The desktop opens at 900 × 480 and can shrink to 720 × 472. The dashboard has its own 1000 × 480 texture and larger controls, with a fitted mirror while it is open. At wider desktop sizes the work area is centered and capped at 1040 pixels. Keep the work at the top and let users choose how much desktop space to give the window.

Calibration puts the reference and tracker beside mode, status and the main action when the body has at least 768 pixels. Below that width the devices sit next to each other above the controls. Choose devices stays at the top in both layouts. The status reserves room for recovery instructions and progress so the action stays in place from detection through calibration. Long device names use an ellipsis with a full-name tooltip.

Base stations puts shared power controls at the top and shows each station's status and controls in the list. Open channel choices or power automation when needed. Smoothing keeps tracker and finger controls together beside joystick acceleration. Sliders stop at 272 pixels for trackers and fingers and 240 pixels for sticks.

Settings puts tracking and saved calibration beside play area bounds and updates. Saved calibration edits open in a dialog. Diagnostic controls sit below both columns, with raw poses opening across the full width. The Settings and Smoothing grids stack below 648 pixels of body width. Learn groups task guides and keeps a way back to the guide list. About shows the version, contributors and license.

Style.cpp defines the palette, Inter at 22 pixels for text, 24 for sections and 30 for page headings. The page shell uses 16-pixel horizontal padding. Main controls are 40 pixels high on desktop and 42 in the dashboard. Use the shared ImGui widgets and Material glyphs. Blue marks the main action or selected mode, gray marks secondary actions, and red marks destructive confirmations.
