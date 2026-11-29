# Space Calibrator

VR users open the dashboard to align tracking spaces or restore a headset tracker. The desktop uses the same ImGui screens.

Keep the existing dark desktop style. The sidebar stays in place. Calibration starts with the headset and tracker, followed by mode, status and the primary action. Device selection opens on demand. Settings handles saved calibration, bounds, offsets, updates and diagnostics. The Smoothing and Base stations pages keep their dedicated controls.

Style.cpp defines the palette, Inter at 22 and 30 pixels, 14-pixel padding, 8-pixel vertical item spacing and rounded corners. Use the shared ImGui widgets and Material glyphs. Calibration actions use a 36-pixel control height. Device cards have matching heights and fit long names on one line with a tooltip.
