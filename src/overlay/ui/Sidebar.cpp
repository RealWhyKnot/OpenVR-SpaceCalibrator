#include "stdafx.h"
#include "Sidebar.h"
#include "IconGlyphs.h"
#include "Presentation.h"
#include "Style.h"
#include "Updater.h"
#include "VRSession.h"
#include "Version.h"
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

	namespace {

		struct SidebarEntry
		{
			Page page;
			const char* label;
		};

		constexpr SidebarEntry kPrimaryEntries[] = {
		    {Page::Calibration, ICON_MI_MY_LOCATION "  Calibration###Calibration"},
		    {Page::BaseStations, ICON_MI_SENSORS "  Base stations###Base stations"},
		    {Page::Smoothing, ICON_MI_WAVES "  Smoothing###Smoothing"},
		    {Page::Settings, ICON_MI_SETTINGS "  Settings###Settings"},
		};

		constexpr SidebarEntry kReferenceEntries[] = {
		    {Page::Learn, ICON_MI_SCHOOL "  Learn###Learn"},
		    {Page::About, ICON_MI_INFO "  About###About"},
		};

		constexpr float kRailPadX = 12.0f;
		constexpr float kRailPadY = 12.0f;
		constexpr float kItemPadX = 12.0f;
		constexpr float kTextAlignedX = kRailPadX + kItemPadX;

		void DrawRailGroup(const SidebarEntry* entries, size_t count, float itemWidth, float itemHeight)
		{
			ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(kItemPadX, 0.0f));
			ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8.0f, 4.0f));
			for (size_t i = 0; i < count; ++i) {
				const SidebarEntry& entry = entries[i];
				if (NavButton(entry.label, currentPage == entry.page, ImVec2(itemWidth, itemHeight))) {
					SetPage(entry.page);
				}
			}
			ImGui::PopStyleVar(2);
		}

		void DrawRailFooter(float width, float height, bool runningInOverlay)
		{
			const Palette& p = Colors();
			const float bodyLine = fontBody ? fontBody->FontSize : ImGui::GetTextLineHeight();
			const float smallLine = fontSmall ? fontSmall->FontSize : ImGui::GetTextLineHeight();
			const float lineGap = 4.0f;
			const float footerContent = bodyLine + lineGap + smallLine + (runningInOverlay ? (lineGap + smallLine) : 0.0f);
			const float footerHeight = 12.0f + footerContent + kRailPadY + 1.0f;
			const float dividerY = std::max(ImGui::GetCursorPosY() + 8.0f, height - footerHeight);

			const ImVec2 winPos = ImGui::GetWindowPos();
			ImGui::GetWindowDrawList()->AddLine(ImVec2(winPos.x, winPos.y + dividerY), ImVec2(winPos.x + width - 1.0f, winPos.y + dividerY),
			                                    ImGui::GetColorU32(p.borderSubtle), 1.0f);

			const float line1Y = dividerY + 13.0f;
			ImGui::SetCursorPos(ImVec2(kTextAlignedX, line1Y));
			const float avail = std::max(1.0f, width - kTextAlignedX - kRailPadX);

			const char* statusLabel = ICON_MI_CLOSE "  SteamVR off";
			NoteTone tone = NoteTone::Error;
			if (VRSess.state == VRConnectionState::Connected) {
				statusLabel = ICON_MI_CHECK "  SteamVR connected";
				tone = NoteTone::Ok;
			}
			else if (VRSess.state == VRConnectionState::Connecting) {
				statusLabel = ICON_MI_SYNC "  Connecting...";
				tone = NoteTone::Pending;
			}

			ImGui::PushStyleColor(ImGuiCol_Text, StatusColor(tone));
			TextFit(statusLabel, avail);
			ImGui::PopStyleColor();

			const float line2Y = line1Y + bodyLine + lineGap;
			ImGui::SetCursorPos(ImVec2(kTextAlignedX, line2Y));
			ImGui::PushFont(fontSmall);
			if (!runningInOverlay && UpdaterCtx.state == UpdateState::Staged) {
				ImGui::PushStyleColor(ImGuiCol_Text, p.statusPending);
				TextFit("Update installs on exit", avail);
				ImGui::PopStyleColor();
				Tooltip("Update installs when SteamVR closes.");
			}
			else {
				ImGui::PushStyleColor(ImGuiCol_Text, p.textMuted);
				TextFit("v" SPACECAL_VERSION_STRING " (" SPACECAL_CHANNEL ")", avail);
				ImGui::PopStyleColor();
			}

			if (runningInOverlay) {
				ImGui::SetCursorPos(ImVec2(kTextAlignedX, line2Y + smallLine + lineGap));
				ImGui::PushStyleColor(ImGuiCol_Text, p.textMuted);
				TextFit("VR dashboard active", avail);
				ImGui::PopStyleColor();
				Tooltip("Close the VR dashboard to use the desktop mouse.");
			}
			ImGui::PopFont();
		}

	}

	void DrawNavigationRail(float width, float height, bool runningInOverlay)
	{
		const Palette& p = Colors();
		const float itemHeight = runningInOverlay ? 40.0f : 36.0f;

		ImGui::PushStyleColor(ImGuiCol_ChildBg, p.bgRail);
		ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(kRailPadX, kRailPadY));
		ImGui::BeginChild("navigation", ImVec2(width, height), ImGuiChildFlags_AlwaysUseWindowPadding,
		                  ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
		ImGui::PopStyleVar();

		ImGui::SetCursorPosX(kTextAlignedX);
		ImGui::PushFont(fontSection);
		ImGui::TextUnformatted("Space Calibrator");
		ImGui::PopFont();
		ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 8.0f);

		const float itemWidth = ImGui::GetContentRegionAvail().x;
		DrawRailGroup(kPrimaryEntries, std::size(kPrimaryEntries), itemWidth, itemHeight);

		ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 4.0f);
		ImGui::Separator();
		ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 4.0f);

		DrawRailGroup(kReferenceEntries, std::size(kReferenceEntries), itemWidth, itemHeight);

		DrawRailFooter(width, height, runningInOverlay);

		const ImVec2 winPos = ImGui::GetWindowPos();
		ImGui::GetWindowDrawList()->AddLine(ImVec2(winPos.x + width - 1.0f, winPos.y), ImVec2(winPos.x + width - 1.0f, winPos.y + height),
		                                    ImGui::GetColorU32(p.borderSubtle), 1.0f);

		ImGui::EndChild();
		ImGui::PopStyleColor();
	}

}
