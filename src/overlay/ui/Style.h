#pragma once

struct ImFont;

namespace ui {

	extern ImFont* fontBody;
	extern ImFont* fontHeading;
	extern ImFont* fontSection;

	void LoadFonts();
	void ApplyStyle();

}
