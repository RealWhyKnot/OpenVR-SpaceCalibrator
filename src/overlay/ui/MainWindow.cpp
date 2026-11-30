#include "stdafx.h"
#include "UserInterface.h"
#include "UiCommon.h"
#include "Presentation.h"
#include "Sidebar.h"
#include "Widgets.h"
#include "DriverConflictState.h"
#include "Updater.h"
#include "Version.h"

#include <imgui/imgui.h>

#include <algorithm>
#include <cmath>

static void DrawFooter(float left, float width, float height, bool runningInOverlay)
{
	ImGui::SetCursorPos(ImVec2(left, ImGui::GetWindowHeight() - height));
	ImGui::PushStyleColor(ImGuiCol_ChildBg, ImGui::GetStyleColorVec4(ImGuiCol_MenuBarBg));
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(ui::kSectionGap, 8.0f));
	ImGui::BeginChild("bottom line", ImVec2(width, height), ImGuiChildFlags_AlwaysUseWindowPadding,
	                  ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	ImGui::PopStyleVar();

	ImGui::TextDisabled("v" SPACECAL_VERSION_STRING " (" SPACECAL_CHANNEL ")");
	if (runningInOverlay) {
		ImGui::SameLine(0.0f, ui::kSectionGap);
		ImGui::TextDisabled("Close dashboard to use desktop mouse");
	}
	const std::string updateStatus = UpdaterCtx.StatusText();
	if (!updateStatus.empty()) {
		ImGui::SameLine(0.0f, ui::kSectionGap);
		const float room = ImGui::GetContentRegionAvail().x - ui::ConnectionStatusWidth() - ui::kSectionGap;
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		ui::TextFit(updateStatus.c_str(), room);
		ImGui::PopStyleColor();
	}
	ui::DrawConnectionStatus();
	ImGui::EndChild();
	ImGui::PopStyleColor();
}

void BuildMainWindow(bool runningInOverlay)
{
	auto& io = ImGui::GetIO();

	ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f), ImGuiCond_Always);
	ImGui::SetNextWindowSize(io.DisplaySize, ImGuiCond_Always);

	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
	bool open = ImGui::Begin("SpaceCalibrator", nullptr, bareWindowFlags);
	ImGui::PopStyleVar();
	if (!open) {
		ImGui::End();
		return;
	}

	const auto& style = ImGui::GetStyle();
	const float width = std::min(io.DisplaySize.x, ui::kWorkAreaWidth);
	const float left = std::floor((io.DisplaySize.x - width) * 0.5f);
	const float footerHeight = ImGui::GetTextLineHeight() + 16.0f;
	ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(style.FramePadding.x, runningInOverlay ? 10.0f : 9.0f));
	ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImGui::GetStyleColorVec4(ImGuiCol_SliderGrab));

	ImGui::SetCursorPosX(left);
	ui::DrawNavigationBar(width);

	ImGui::SetCursorPosX(left);
	ImGui::SetCursorPosY(ImGui::GetCursorPosY() - style.ItemSpacing.y);
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(ui::kSectionGap, 8.0f));
	ImGui::BeginChild("content", ImVec2(width, -footerHeight), ImGuiChildFlags_AlwaysUseWindowPadding);
	ImGui::PopStyleVar();

	TickIdentifyPulses();

	const bool driverBlocked = DriverConflictCtx.report.tier == spacecal::ConflictTier::Blocking;
	if (ui::CurrentPage() != ui::Page::Settings && ui::CurrentPage() != ui::Page::Calibration) {
		DrawDriverConflictPanel();
	}

	switch (ui::CurrentPage()) {
		case ui::Page::Calibration: DrawCalibrationPage(); break;
		case ui::Page::BaseStations: DrawBaseStationsPage(); break;
		case ui::Page::Smoothing:
			if (!driverBlocked) DrawSmoothingPage();
			break;
		case ui::Page::Settings: CCal_DrawSettings(); break;
		case ui::Page::Learn: DrawLearnPage(); break;
		case ui::Page::About: DrawAboutPage(); break;
	}

	DrawLegacyCleanupPopup();
	DrawUpdatePrompt();

	ImGui::EndChild();

	DrawFooter(left, width, footerHeight, runningInOverlay);

	ImGui::PopStyleColor();
	ImGui::PopStyleVar();
	ImGui::End();
}
