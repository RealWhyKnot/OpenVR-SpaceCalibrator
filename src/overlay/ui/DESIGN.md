# Space Calibrator

VR users open the dashboard to align tracking spaces or restore a headset tracker. The desktop uses the same ImGui pages in a resizable window.

Keep the dark desktop style. After seeing the first release, the user asked us to make better use of the empty space. A single navigation bar keeps all six pages one click away and returns the sidebar width to the work area. Use icons with the labels when they fit. The footer shows the SteamVR connection and the installed version.

The desktop opens at 900 × 480 and can shrink to 720 × 472. The dashboard has its own 1000 × 480 texture and larger controls, with a fitted mirror while it is open. At wider desktop sizes the work area is centered and capped at 1040 pixels. Keep the work at the top and let users choose how much desktop space to give the window.

Calibration puts the headset and tracker beside mode, status and the main action when the body has at least 768 pixels. Below that width the devices sit next to each other above the controls. The status reserves room for recovery instructions and progress so the action stays in place from detection through calibration. Choose devices opens the existing picker, and long device names use an ellipsis with a full-name tooltip.

Settings puts tracking and saved calibration beside bounds and updates. Maintenance controls sit below both columns, with raw poses opening across the full width. Smoothing puts tracker and finger controls beside joystick acceleration and keeps the two sticks together. The Settings and Smoothing grids reflow below 648 pixels of body width. Sliders stop at 272 pixels for trackers and fingers and 240 pixels for sticks. Base stations, Learn and About keep their dedicated pages.

Style.cpp defines the palette, Inter at 22 and 30 pixels, 14-pixel default window padding, 8-pixel vertical item spacing and rounded corners. The page shell uses 16-pixel horizontal padding and section gaps. Main controls are 40 pixels high on desktop and 42 in the dashboard. Use the shared ImGui widgets and Material glyphs.
