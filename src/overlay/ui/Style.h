#pragma once

#include <imgui/imgui.h>

namespace ui {

	struct Palette
	{
		ImVec4 bgRail;
		ImVec4 bgCanvas;
		ImVec4 bgSurface;
		ImVec4 bgSurfaceRaised;
		ImVec4 bgSunken;
		ImVec4 bgControl;
		ImVec4 bgControlHover;
		ImVec4 bgControlActive;
		ImVec4 bgDisabled;

		ImVec4 borderSubtle;
		ImVec4 borderControl;

		ImVec4 textPrimary;
		ImVec4 textNavInactive;
		ImVec4 textMuted;
		ImVec4 textDisabled;
		ImVec4 textOnAccent;

		ImVec4 accent;
		ImVec4 accentHover;
		ImVec4 accentActive;
		ImVec4 accentBright;

		ImVec4 statusOk;
		ImVec4 statusOkFill;
		ImVec4 statusPending;
		ImVec4 statusError;
		ImVec4 statusInfo;

		ImVec4 danger;
		ImVec4 dangerHover;
		ImVec4 dangerActive;
	};

	struct FontSet
	{
		ImFont* small = nullptr;
		ImFont* body = nullptr;
		ImFont* section = nullptr;
		ImFont* heading = nullptr;
	};

	extern ImFont* fontSmall;
	extern ImFont* fontBody;
	extern ImFont* fontSection;
	extern ImFont* fontHeading;

	extern FontSet desktopFonts;
	extern FontSet overlayFonts;

	const Palette& Colors();
	void LoadFonts();
	void ApplyStyle();
	void SelectDensity(bool runningInOverlay);

}
