#include "stdafx.h"
#include "Sidebar.h"
#include "IconGlyphs.h"
#include "Presentation.h"
#include "VRSession.h"
#include "Widgets.h"

#include <imgui/imgui.h>

#include <algorithm>
#include <cmath>
#include <iterator>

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

	void DrawConnectionStatus()
	{
		const char* label = ICON_MI_CLOSE "  SteamVR off";
		auto tone = NoteTone::Error;
		if (VRSess.state == VRConnectionState::Connected) {
			label = ICON_MI_CHECK "  SteamVR connected";
			tone = NoteTone::Ok;
		}
		else if (VRSess.state == VRConnectionState::Connecting) {
			label = ICON_MI_SYNC "  Connecting to SteamVR";
			tone = NoteTone::Pending;
		}
		const float right = ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x;
		ImGui::SameLine(right - ImGui::CalcTextSize(label).x);
		ImGui::TextColored(StatusColor(tone), "%s", label);
	}

	void DrawNavigationBar(float width)
	{
		constexpr float paddingY = 8.0f;
		constexpr float gap = 4.0f;
		const auto& style = ImGui::GetStyle();
		ImGui::PushStyleColor(ImGuiCol_ChildBg, ImGui::GetStyleColorVec4(ImGuiCol_MenuBarBg));
		ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(kSectionGap, paddingY));
		ImGui::BeginChild("navigation", ImVec2(width, ImGui::GetFrameHeight() + paddingY * 2.0f), ImGuiChildFlags_AlwaysUseWindowPadding,
		                  ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
		ImGui::PopStyleVar();

		const float gapsAndPadding = (std::size(kEntries) - 1) * gap + std::size(kEntries) * style.FramePadding.x * 2.0f;
		float withIcons = gapsAndPadding;
		float textOnly = gapsAndPadding;
		for (const auto& entry : kEntries) {
			withIcons += ImGui::CalcTextSize(entry.labelWithIcon, nullptr, true).x;
			textOnly += ImGui::CalcTextSize(entry.label, nullptr, true).x;
		}
		const float available = ImGui::GetContentRegionAvail().x;
		const bool showIcons = withIcons <= available;
		const float extra = std::max(0.0f, std::floor((available - (showIcons ? withIcons : textOnly)) / std::size(kEntries)));
		ImVec2 markStart, markEnd;
		for (const auto& entry : kEntries) {
			if (&entry != kEntries) ImGui::SameLine(0.0f, gap);
			const bool active = currentPage == entry.page;
			const char* label = showIcons ? entry.labelWithIcon : entry.label;
			const float labelWidth = ImGui::CalcTextSize(label, nullptr, true).x;
			ImGui::PushStyleColor(ImGuiCol_Button, active ? style.Colors[ImGuiCol_FrameBg] : ImVec4(0, 0, 0, 0));
			ImGui::PushStyleColor(ImGuiCol_ButtonHovered, style.Colors[ImGuiCol_FrameBgHovered]);
			ImGui::PushStyleColor(ImGuiCol_ButtonActive, style.Colors[ImGuiCol_FrameBgActive]);
			if (ImGui::Button(label, ImVec2(labelWidth + style.FramePadding.x * 2.0f + extra, 0.0f))) SetPage(entry.page);
			ImGui::PopStyleColor(3);
			if (currentPage == entry.page) {
				markStart = ImGui::GetItemRectMin();
				markEnd = ImGui::GetItemRectMax();
			}
		}
		ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(markStart.x + 8.0f, markEnd.y + 2.0f), ImVec2(markEnd.x - 8.0f, markEnd.y + 5.0f),
		                                          ImGui::GetColorU32(ImGuiCol_CheckMark), 1.5f);

		ImGui::EndChild();
		ImGui::PopStyleColor();
	}

}
