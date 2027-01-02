#include "stdafx.h"
#include "UiCommon.h"
#include "Style.h"
#include "Widgets.h"
#include "Configuration.h"
#include "Updater.h"
#include "Version.h"

#include <imgui/imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

static std::string UpdateFailureNote(const std::string& error)
{
	int code = 0;
	if (sscanf_s(error.c_str(), "request failed: %d", &code) == 1 && (code == 12002 || code == 12007 || code == 12029 || code == 12030)) {
		return "Can't reach GitHub (error " + std::to_string(code) + "). Press Check now to retry.";
	}
	const std::string helper = "could not start the update helper: ";
	if (error.rfind(helper, 0) == 0) {
		return "Update installer couldn't start (error " + error.substr(helper.size()) + "). Press Check now.";
	}
	const std::string write = "could not write ";
	if (error.rfind(write, 0) == 0) {
		return "Couldn't save the update installer. Press Check now to retry.";
	}
	return "Update check failed. Press Check now to retry.";
}

void DrawUpdatePrompt()
{
	static bool shown = false;
	if (UpdaterCtx.state != UpdateState::Available) {
		shown = false;
	}
	else if (!shown && !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel)) {
		ImGui::OpenPopup("Update available");
		shown = true;
	}

	const ImGuiIO& io = ImGui::GetIO();
	ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x * 0.5f, io.DisplaySize.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2(std::max(1.0f, std::min(560.0f, io.DisplaySize.x - 48.0f)), 0.0f), ImGuiCond_Always);
	const ImGuiWindowFlags flags = ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
	                               ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize;
	if (!ImGui::BeginPopupModal("Update available", nullptr, flags)) {
		return;
	}
	const ImGuiStyle& style = ImGui::GetStyle();
	ImGui::Spacing();
	ImGui::Text("Space Calibrator %s", UpdaterCtx.available.tag.c_str());
	ImGui::TextDisabled("Installed: v" SPACECAL_VERSION_STRING " (" SPACECAL_CHANNEL ")");
	ImGui::Spacing();
	ui::TextWrapped("Downloads now. Installs after SteamVR closes.");
	ImGui::Spacing();
	ImGui::Separator();
	ImGui::Spacing();
	const ImVec2 button((ImGui::GetContentRegionAvail().x - style.ItemSpacing.x * 2.0f) / 3.0f, 0.0f);
	if (ui::ActionButton("Later", ui::ActionKind::Secondary, button) || ui::PopupEscapePressed()) {
		UpdaterCtx.Later();
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ui::ActionButton("Skip this version", ui::ActionKind::Secondary, button)) {
		UpdaterCtx.Skip();
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ui::ActionButton("Update", ui::ActionKind::Primary, button)) {
		UpdaterCtx.Update();
		ImGui::CloseCurrentPopup();
	}
	ImGui::Spacing();
	ImGui::EndPopup();
}

void DrawUpdatesPanel()
{
	const bool dev = UpdaterCtx.Channel() == spacecal::UpdateChannel::Dev && UpdaterCtx.state == UpdateState::Idle;
	if (dev) {
		ui::SectionHeading("Updates");
		ImGui::TextDisabled("Update checks are off in development builds.");
		return;
	}

	const ImGuiStyle& style = ImGui::GetStyle();
	const float rowTop = ImGui::GetCursorPosY();
	const float buttonHeight = ImGui::GetFrameHeight();
	const float sectionHeight = ui::fontSection ? ui::fontSection->FontSize : ImGui::GetFontSize();
	const float headingOffset = std::max(0.0f, std::floor((buttonHeight - sectionHeight) * 0.5f));
	const float avail = ImGui::GetContentRegionAvail().x;
	const float rowLeft = ImGui::GetCursorScreenPos().x;
	const float rowRight = rowLeft + avail;

	const float checkWidth = ImGui::CalcTextSize("Check now").x + style.FramePadding.x * 2.0f;
	const bool available = UpdaterCtx.state == UpdateState::Available;
	const float updateWidth = available ? ImGui::CalcTextSize("Update").x + style.FramePadding.x * 2.0f + style.ItemSpacing.x : 0.0f;
	const float actionsWidth = checkWidth + updateWidth;

	ImGui::PushFont(ui::fontSection);
	const float headingWidth = ImGui::CalcTextSize("Updates").x;
	ImGui::PopFont();
	const bool sameLine = (rowRight - actionsWidth) >= (rowLeft + headingWidth + style.ItemSpacing.x);

	if (sameLine) ImGui::SetCursorPosY(rowTop + headingOffset);
	ui::SectionHeading("Updates");

	if (sameLine) {
		ImGui::SetCursorPosY(rowTop);
		ui::SameLineAt(rowRight - actionsWidth);
	}
	ui::BeginDisabledLook(UpdaterCtx.state == UpdateState::Checking);
	if (ui::ActionButton("Check now")) {
		UpdaterCtx.StartCheck(true);
	}
	ui::EndDisabledLook();
	if (available) {
		ImGui::SameLine();
		if (ui::ActionButton("Update", ui::ActionKind::Primary)) {
			UpdaterCtx.Update();
		}
	}
	if (sameLine) {
		ImGui::SetCursorPosY(rowTop + buttonHeight + style.ItemSpacing.y);
	}

	if (ImGui::Checkbox("Check at startup", &UpdaterCtx.settings.checkOnStartup)) SaveUpdateSettings(UpdaterCtx.settings);
	if (ImGui::Checkbox("Install automatically", &UpdaterCtx.settings.autoInstall)) SaveUpdateSettings(UpdaterCtx.settings);
	ui::Tooltip("Updates install after SteamVR closes.");
	if (UpdaterCtx.state == UpdateState::Failed) {
		ui::Note("update_failed", ui::NoteTone::Error, UpdateFailureNote(UpdaterCtx.error).c_str());
	}
	else if (UpdaterCtx.state == UpdateState::Staged) {
		ImGui::TextDisabled("Update installs on SteamVR exit.");
	}
	else {
		std::string status = UpdaterCtx.StatusText();
		if (!status.empty()) {
			const unsigned char first = static_cast<unsigned char>(status[0]);
			if (first >= 'a' && first <= 'z') status[0] = static_cast<char>(first - ('a' - 'A'));
			ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
			ui::TextFit(status.c_str(), ImGui::GetContentRegionAvail().x);
			ImGui::PopStyleColor();
		}
	}
	if (!UpdaterCtx.lastRunNote.empty()) {
		ui::Note("update_last_run", ui::NoteTone::Pending, UpdaterCtx.lastRunNote.c_str());
	}
}
