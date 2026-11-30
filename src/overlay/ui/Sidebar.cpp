#include "stdafx.h"
#include "Sidebar.h"
#include "IconGlyphs.h"
#include "VRSession.h"

#include <imgui/imgui.h>

namespace ui {

	static Page currentPage = Page::Calibration;

	Page CurrentPage()
	{
		return currentPage;
	}

	void SetPage(Page page)
	{
		currentPage = page;
	}

	struct SidebarEntry
	{
		Page page;
		const char* labelWithIcon;
		const char* label;
	};

	static const SidebarEntry kEntries[] = {
	    {Page::Calibration, ICON_MI_MY_LOCATION "  Calibration###Calibration", "Calibration###Calibration"},
	    {Page::BaseStations, ICON_MI_SENSORS "  Base stations###Base stations", "Base stations###Base stations"},
	    {Page::Smoothing, ICON_MI_WAVES "  Smoothing###Smoothing", "Smoothing###Smoothing"},
	    {Page::Settings, ICON_MI_SETTINGS "  Settings###Settings", "Settings###Settings"},
	    {Page::Learn, ICON_MI_SCHOOL "  Learn###Learn", "Learn###Learn"},
	    {Page::About, ICON_MI_INFO "  About###About", "About###About"},
	};

	float ConnectionStatusWidth()
	{
		return ImGui::CalcTextSize(ICON_MI_CLOSE "  SteamVR off").x;
	}

	void DrawConnectionStatus()
	{
		const char* label = ICON_MI_CLOSE "  SteamVR off";
		ImVec4 color(1.0f, 0.52f, 0.52f, 1.0f);
		if (VRSess.state == VRConnectionState::Connected) {
			label = ICON_MI_CHECK "  SteamVR";
			color = ImVec4(0.35f, 0.85f, 0.45f, 1.0f);
		}
		else if (VRSess.state == VRConnectionState::Connecting) {
			label = ICON_MI_SYNC "  Connecting";
			color = ImVec4(1.0f, 0.75f, 0.3f, 1.0f);
		}
		const float right = ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x;
		ImGui::SameLine(right - ImGui::CalcTextSize(label).x);
		ImGui::TextColored(color, "%s", label);
	}

	void DrawNavigationBar(float width)
	{
		constexpr float paddingY = 8.0f;
		constexpr float gap = 4.0f;
		const auto& style = ImGui::GetStyle();
		ImGui::PushStyleColor(ImGuiCol_ChildBg, ImGui::GetStyleColorVec4(ImGuiCol_MenuBarBg));
		ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(16.0f, paddingY));
		ImGui::BeginChild("navigation", ImVec2(width, ImGui::GetFrameHeight() + paddingY * 2.0f), ImGuiChildFlags_AlwaysUseWindowPadding,
		                  ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
		ImGui::PopStyleVar();

		float withIcons = 0.0f;
		for (const auto& entry : kEntries) {
			withIcons += ImGui::CalcTextSize(entry.labelWithIcon, nullptr, true).x + style.FramePadding.x * 2.0f + gap;
		}
		const bool showIcons = withIcons - gap <= ImGui::GetContentRegionAvail().x;
		for (const auto& entry : kEntries) {
			if (&entry != kEntries) ImGui::SameLine(0.0f, gap);
			const bool active = currentPage == entry.page;
			ImGui::PushStyleColor(ImGuiCol_Button, active ? ImGui::GetStyleColorVec4(ImGuiCol_Button) : ImVec4(0, 0, 0, 0));
			if (ImGui::Button(showIcons ? entry.labelWithIcon : entry.label)) currentPage = entry.page;
			ImGui::PopStyleColor();
		}

		ImGui::EndChild();
		ImGui::PopStyleColor();
	}

}
