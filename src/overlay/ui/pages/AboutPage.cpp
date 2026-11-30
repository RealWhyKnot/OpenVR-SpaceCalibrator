#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/Widgets.h"
#include "Version.h"

#include <imgui/imgui.h>

void DrawAboutPage()
{
	ui::TextHeading("About");
	ui::SectionHeading("Space Calibrator");
	ImGui::TextDisabled("Version " SPACECAL_VERSION_STRING " (" SPACECAL_CHANNEL ")");
	ui::TextWrapped("Lines up mixed VR tracking systems in one play space, with drift correction and tracker smoothing.");
	ImGui::Spacing();
	ui::SectionHeading("Contributors");
	ui::TextWrapped("tach, pushrax, bd_, ArcticFox, hekky, pimaker");
	ImGui::Spacing();
	ui::SectionHeading("License");
	ui::TextWrapped("MIT. See LICENSE and NOTICE in the install folder.");
}
