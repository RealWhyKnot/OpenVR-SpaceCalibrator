#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/Widgets.h"
#include "Version.h"

#include <imgui/imgui.h>

void DrawAboutPage()
{
	ui::TextHeading("Space Calibrator");
	ImGui::Text("Version v" SPACECAL_VERSION_STRING " (" SPACECAL_CHANNEL ")");
	ImGui::Spacing();
	ui::TextWrapped("Lines up mixed VR tracking systems in one play space, with drift correction and tracker smoothing.");
	ImGui::Spacing();
	ImGui::Separator();
	ImGui::Spacing();
	ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
	ui::TextWrapped("Space Calibrator contributors:");
	ui::TextWrapped("tach, pushrax, bd_, ArcticFox, hekky, pimaker");
	ImGui::Spacing();
	ui::TextWrapped("Licensed under the MIT license. See LICENSE and NOTICE in the install folder.");
	ImGui::PopStyleColor();
}
