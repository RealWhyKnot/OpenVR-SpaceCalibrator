#include "stdafx.h"
#include "UserInterface.h"
#include "UiCommon.h"
#include "Presentation.h"
#include "Sidebar.h"
#include "Style.h"
#include "Widgets.h"

#include <imgui/imgui.h>

#include <algorithm>

void BuildMainWindow(bool runningInOverlay)
{
	ui::SelectDensity(runningInOverlay);
	ImGui::PushFont(ui::fontBody);

	auto& io = ImGui::GetIO();
	ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f), ImGuiCond_Always);
	ImGui::SetNextWindowSize(io.DisplaySize, ImGuiCond_Always);

	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
	const bool open = ImGui::Begin("SpaceCalibrator", nullptr, bareWindowFlags);
	ImGui::PopStyleVar();
	if (!open) {
		ImGui::End();
		ImGui::PopFont();
		return;
	}

	ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ui::Colors().accentBright);

	const float railWidth = runningInOverlay ? ui::kRailWidthOverlay : ui::kRailWidthDesktop;
	const float paneWidth = std::max(1.0f, io.DisplaySize.x - railWidth);

	ImGui::SetCursorPos(ImVec2(0.0f, 0.0f));
	ui::DrawNavigationRail(railWidth, io.DisplaySize.y, runningInOverlay);

	ImGui::SetCursorPos(ImVec2(railWidth, 0.0f));
	const auto page = ui::CurrentPage();
	static auto previousPage = page;
	if (page != previousPage) ImGui::SetNextWindowScroll(ImVec2(0.0f, 0.0f));
	previousPage = page;

	const ImVec2 contentPadding = paneWidth < 600.0f ? ImVec2(16.0f, 16.0f) : ImVec2(24.0f, 20.0f);
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, contentPadding);
	ImGui::BeginChild("content", ImVec2(paneWidth, io.DisplaySize.y), ImGuiChildFlags_AlwaysUseWindowPadding);
	ImGui::PopStyleVar();

	TickIdentifyPulses();

	const float contentWidth = std::max(1.0f, std::min(ImGui::GetContentRegionAvail().x, ui::kContentMaxWidth));
	ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(0.0f, 0.0f));
	const bool inCap = ImGui::BeginTable("##content_cap", 1, ImGuiTableFlags_SizingFixedFit, ImVec2(contentWidth, 0.0f));
	if (inCap) {
		ImGui::TableSetupColumn("##c", ImGuiTableColumnFlags_WidthFixed, contentWidth);
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(0);
	}
	ImGui::PopStyleVar();

	switch (page) {
		case ui::Page::Calibration: DrawCalibrationPage(); break;
		case ui::Page::BaseStations: DrawBaseStationsPage(); break;
		case ui::Page::Smoothing: DrawSmoothingPage(); break;
		case ui::Page::Settings: CCal_DrawSettings(); break;
		case ui::Page::Learn: DrawLearnPage(); break;
		case ui::Page::About: DrawAboutPage(); break;
	}

	if (inCap) {
		ImGui::EndTable();
	}

	DrawLegacyCleanupPopup();
	DrawUpdatePrompt();
	ui::RecordPopupState();

	ImGui::EndChild();

	ImGui::PopStyleColor();
	ImGui::End();
	ImGui::PopFont();
}
