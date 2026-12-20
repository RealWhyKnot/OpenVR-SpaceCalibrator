#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/Presentation.h"
#include "ui/Style.h"
#include "ui/Widgets.h"
#include "Calibration.h"
#include "DriverConflictState.h"
#include "Updater.h"
#include "VRSession.h"
#include "Version.h"

#include <imgui/imgui.h>

#include <algorithm>
#include <cmath>

namespace {

	void DrawMetaCell(const char* label, const char* value, const ImVec4& color)
	{
		ImGui::PushFont(ui::fontSmall);
		ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
		ImGui::TextUnformatted(label);
		ImGui::PopStyleColor();
		ImGui::PopFont();

		ImGui::PushStyleColor(ImGuiCol_Text, color);
		ImGui::TextUnformatted(value);
		ImGui::PopStyleColor();
	}

	void DrawContributors(bool withSpacing)
	{
		ui::SectionHeading("Contributors");
		if (withSpacing) ImGui::Spacing();
		ImGui::TextUnformatted("WhyKnot (main contributor)");
		ImGui::TextDisabled("Earlier: tach, pushrax, bd_,");
		ImGui::TextDisabled("ArcticFox, hekky, pimaker");
	}

}

void DrawAboutPage()
{
	const ui::Palette& p = ui::Colors();
	ui::TextHeading("About");

	ui::BeginPanel("About app");
	const char* versionTag = "v" SPACECAL_VERSION_STRING " (" SPACECAL_CHANNEL ")";
	const float rowTop = ImGui::GetCursorPosY();
	const float sectionHeight = ui::fontSection ? ui::fontSection->FontSize : ImGui::GetFontSize();
	const float bodyHeight = ui::fontBody ? ui::fontBody->FontSize : ImGui::GetFontSize();
	const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
	const float tagWidth = ImGui::CalcTextSize(versionTag).x;

	ui::SectionHeading("Space Calibrator");
	ImGui::SetCursorPosY(rowTop + std::max(0.0f, std::floor((sectionHeight - bodyHeight) * 0.5f)));
	ui::SameLineAt(right - tagWidth);
	ImGui::TextDisabled("%s", versionTag);
	ImGui::SetCursorPosY(rowTop + sectionHeight + ImGui::GetStyle().ItemSpacing.y);
	ImGui::Spacing();

	ui::TextWrapped("Aligns mixed VR spaces with drift correction and smoothing.");
	ui::EndPanel();

	ui::CardGap();

	ui::BeginPanel("About runtime");
	ui::SectionHeading("Runtime status");
	ImGui::Spacing();

	const char* steamVrText = "Offline";
	ImVec4 steamVrColor = p.textMuted;
	if (VRSess.state == VRConnectionState::Connected) {
		steamVrText = "Connected";
		steamVrColor = p.statusOk;
	}
	else if (VRSess.state == VRConnectionState::Connecting) {
		steamVrText = "Connecting...";
		steamVrColor = p.statusPending;
	}

	const char* driverText = "Waiting for SteamVR";
	ImVec4 driverColor = p.textMuted;
	if (DriverConflictCtx.report.tier == spacecal::ConflictTier::Blocking) {
		driverText = "Conflict detected";
		driverColor = p.statusError;
	}
	else if (VRSess.driverNotLoaded) {
		driverText = "Add-on disabled";
		driverColor = p.statusError;
	}
	else if (DriverConflictCtx.report.tier == spacecal::ConflictTier::Warning) {
		driverText = "Second driver installed";
		driverColor = p.statusPending;
	}
	else if (VRSess.state == VRConnectionState::Connected) {
		driverText = "Active";
		driverColor = p.statusOk;
	}

	const char* profileText = CalCtx.validProfile ? "Saved profile active" : "No calibration saved";
	const ImVec4 profileColor = CalCtx.validProfile ? p.statusOk : p.textMuted;

	const char* updateText = "Up to date";
	ImVec4 updateColor = p.textMuted;
	if (UpdaterCtx.Channel() == spacecal::UpdateChannel::Dev) {
		updateText = "Dev build";
	}
	else if (UpdaterCtx.state == UpdateState::Available) {
		updateText = "Update available";
		updateColor = p.statusInfo;
	}
	else if (UpdaterCtx.state == UpdateState::Staged) {
		updateText = "Update staged";
		updateColor = p.statusPending;
	}
	else if (UpdaterCtx.state == UpdateState::Failed) {
		updateText = "Check failed";
		updateColor = p.statusError;
	}

	ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ui::kSectionGap * 0.5f, 6.0f));
	if (ImGui::BeginTable("AboutMeta", 2, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX)) {
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(0);
		DrawMetaCell("SteamVR", steamVrText, steamVrColor);
		ImGui::TableSetColumnIndex(1);
		DrawMetaCell("Driver", driverText, driverColor);

		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(0);
		DrawMetaCell("Profile", profileText, profileColor);
		ImGui::TableSetColumnIndex(1);
		DrawMetaCell("Updates", updateText, updateColor);
		ImGui::EndTable();
	}
	ImGui::PopStyleVar();
	ui::EndPanel();

	ui::CardGap();

	ui::BeginPanel("About credits");
	const bool twoCol = ImGui::GetContentRegionAvail().x >= 440.0f;
	if (twoCol) {
		ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ui::kSectionGap * 0.75f, 0.0f));
		if (ImGui::BeginTable("CreditsTable", 2,
		                      ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX | ImGuiTableFlags_BordersInnerV)) {
			ui::NextSectionColumn();
			DrawContributors(true);

			ui::NextSectionColumn();
			ui::SectionHeading("License");
			ImGui::Spacing();
			ImGui::TextUnformatted("MIT License.");
			ImGui::TextDisabled("See LICENSE and NOTICE.");
			ImGui::EndTable();
		}
		ImGui::PopStyleVar();
	}
	else {
		DrawContributors(false);
		ui::Hairline();
		ui::SectionHeading("License");
		ImGui::TextUnformatted("MIT License.");
		ImGui::TextDisabled("See LICENSE and NOTICE.");
	}
	ui::EndPanel();
}
