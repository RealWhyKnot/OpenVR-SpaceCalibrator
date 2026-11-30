#include "stdafx.h"
#include "UiCommon.h"
#include "Widgets.h"
#include "Configuration.h"
#include "Updater.h"
#include "Version.h"

#include <imgui/imgui.h>

#include <cstdio>
#include <string>

static std::string UpdateFailureNote(const std::string& error)
{
	int code = 0;
	if (sscanf_s(error.c_str(), "request failed: %d", &code) == 1 && (code == 12002 || code == 12007 || code == 12029 || code == 12030)) {
		return "Couldn't reach GitHub to check for updates. Check your internet connection, then press Check now. (error " +
		       std::to_string(code) + ")";
	}
	const std::string helper = "could not start the update helper: ";
	if (error.rfind(helper, 0) == 0) {
		return "The update installer couldn't start (error " + error.substr(helper.size()) +
		       "). Press Check now to retry, or download it from GitHub releases.";
	}
	const std::string write = "could not write ";
	if (error.rfind(write, 0) == 0) {
		return "Couldn't save the update helper to " + error.substr(write.size()) + ". Press Check now to try again.";
	}
	return "Update check failed (" + error + "). Press Check now to try again.";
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

	auto& io = ImGui::GetIO();
	ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x * 0.5f, io.DisplaySize.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2(620.0f, 0.0f), ImGuiCond_Always);
	const ImGuiWindowFlags flags = ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
	                               ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize;
	if (!ImGui::BeginPopupModal("Update available", nullptr, flags)) {
		return;
	}
	ImGuiStyle& style = ImGui::GetStyle();
	ImGui::Spacing();
	ImGui::Text("Space Calibrator %s", UpdaterCtx.available.tag.c_str());
	ImGui::TextDisabled("Installed: v" SPACECAL_VERSION_STRING " (" SPACECAL_CHANNEL ")");
	ImGui::Spacing();
	ui::TextWrapped("Downloads now. Installs after SteamVR closes.");
	ImGui::Spacing();
	ImGui::Separator();
	ImGui::Spacing();
	const ImVec2 button((ImGui::GetContentRegionAvail().x - style.ItemSpacing.x * 2.0f) / 3.0f, 0.0f);
	if (ui::ActionButton("Later", ui::ActionKind::Secondary, button) || ImGui::IsKeyPressed(ImGuiKey_Escape)) {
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
	const bool dev = UpdaterCtx.Channel() == spacecal::UpdateChannel::Dev;
	if (dev) {
		ui::SectionHeading("Updates");
		ImGui::TextDisabled("Update checks are off in development builds.");
	}
	else {
		ImGui::AlignTextToFramePadding();
		ui::SectionHeading("Updates");
		ImGui::SameLine();
		ui::BeginDisabledLook(UpdaterCtx.state == UpdateState::Checking);
		if (ui::ActionButton("Check now")) {
			UpdaterCtx.StartCheck(true);
		}
		ui::EndDisabledLook();
		if (UpdaterCtx.state == UpdateState::Available) {
			ImGui::SameLine();
			if (ui::ActionButton("Update", ui::ActionKind::Primary)) {
				UpdaterCtx.Update();
			}
		}
		if (ImGui::Checkbox("Check at startup", &UpdaterCtx.settings.checkOnStartup)) SaveUpdateSettings(UpdaterCtx.settings);
		if (ImGui::Checkbox("Install automatically", &UpdaterCtx.settings.autoInstall)) SaveUpdateSettings(UpdaterCtx.settings);
		ui::Tooltip("Updates install after SteamVR closes.");
		if (UpdaterCtx.state == UpdateState::Failed) {
			ui::Note("update_failed", ui::NoteTone::Error, UpdateFailureNote(UpdaterCtx.error).c_str());
		}
		else {
			std::string status = UpdaterCtx.StatusText();
			if (!status.empty()) {
				ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
				ui::TextWrapped("%s", status.c_str());
				ImGui::PopStyleColor();
			}
		}
		if (!UpdaterCtx.lastRunNote.empty()) {
			ui::Note("update_last_run", ui::NoteTone::Pending, UpdaterCtx.lastRunNote.c_str());
		}
	}
}
