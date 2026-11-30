#include "stdafx.h"
#include "UserInterface.h"
#include "UiCommon.h"
#include "Presentation.h"
#include "Sidebar.h"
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

	if (!runningInOverlay && UpdaterCtx.state == UpdateState::Staged)
		ImGui::TextDisabled("Update installs when SteamVR closes");
	else
		ImGui::TextDisabled("v" SPACECAL_VERSION_STRING " (" SPACECAL_CHANNEL ")");
	if (runningInOverlay) {
		ImGui::SameLine(0.0f, ui::kSectionGap);
		ImGui::TextDisabled("Close dashboard to use the desktop mouse");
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
	const auto page = ui::CurrentPage();
	static auto previousPage = page;
	if (page != previousPage) ImGui::SetNextWindowScroll(ImVec2(0.0f, 0.0f));
	previousPage = page;
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(ui::kSectionGap, 8.0f));
	ImGui::BeginChild("content", ImVec2(width, -footerHeight), ImGuiChildFlags_AlwaysUseWindowPadding);
	ImGui::PopStyleVar();

	TickIdentifyPulses();

	switch (page) {
		case ui::Page::Calibration: DrawCalibrationPage(); break;
		case ui::Page::BaseStations: DrawBaseStationsPage(); break;
		case ui::Page::Smoothing: DrawSmoothingPage(); break;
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
