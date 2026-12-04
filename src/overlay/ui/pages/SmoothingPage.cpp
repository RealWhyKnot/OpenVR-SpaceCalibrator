#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/Presentation.h"
#include "ui/Sidebar.h"
#include "ui/Style.h"
#include "ui/Widgets.h"
#include "Calibration.h"
#include "DriverConflictState.h"
#include "PoseFilter.h"
#include "StickSettings.h"
#include "StickSmoothingMath.h"

#include <imgui/imgui.h>

#include <algorithm>
#include <cstdio>
#include <string>

namespace {

	void SmoothingTooltip(const char* text, const char* why = "")
	{
		if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
			ui::Tooltip((std::string(text) + why).c_str(), ImGuiHoveredFlags_AllowWhenDisabled);
		}
	}

	void DrawTrackerSmoothing()
	{
		ui::SectionHeading("Tracker smoothing");

		int strength = CalCtx.smoothingParams.strength;
		ImGui::SetNextItemWidth(std::min(220.0f, ImGui::GetContentRegionAvail().x));
		ImGui::SliderInt("##Smoothing", &strength, 0, 100, strength > 0 ? "%d%%" : "0% (Off)", ImGuiSliderFlags_AlwaysClamp);
		bool changed = ImGui::IsItemDeactivatedAfterEdit();
		ui::Tooltip("Steadies trackers in the calibrated space. Higher is calmer at rest; fast movement stays responsive.",
		            ImGuiHoveredFlags_AllowWhenDisabled);
		CalCtx.smoothingParams.strength = static_cast<uint8_t>(strength);

		changed |= ImGui::Checkbox("Also smooth controllers", &CalCtx.smoothControllers);
		SmoothingTooltip("Smooth controllers from the target space too. Off by default.");

		if (changed) {
			ApplySmoothingSettings();
		}
	}

	void DrawFingerSmoothing()
	{
		ui::SectionHeading("Index finger smoothing");
		int strength = CalCtx.fingerSmoothing.strength;
		ImGui::SetNextItemWidth(std::min(220.0f, ImGui::GetContentRegionAvail().x));
		ImGui::SliderInt("##fingers", &strength, 0, 100, strength > 0 ? "%d%%" : "0% (Off)", ImGuiSliderFlags_AlwaysClamp);
		const bool changed = ImGui::IsItemDeactivatedAfterEdit();
		SmoothingTooltip("Steadies finger tracking on Valve Index controllers.");
		CalCtx.fingerSmoothing.strength = static_cast<uint8_t>(strength);
		if (changed) ApplySmoothingSettings();

		ImGui::PushFont(ui::fontSmall);
		ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
		ImGui::TextUnformatted("Valve Index controllers only.");
		ImGui::PopStyleColor();
		ImGui::PopFont();
	}

	bool StickStrengthSlider(uint16_t& pushMs, bool locked, const char* why)
	{
		using namespace spacecal::stick_settings;
		int percent = StrengthForPushMs(pushMs);
		ImGui::SetNextItemWidth(std::min(216.0f, ImGui::GetContentRegionAvail().x));
		if (ImGui::SliderInt("##strength", &percent, kPercentStep, 100, pushMs > 0 ? "%d%%" : "No build-up",
		                     ImGuiSliderFlags_AlwaysClamp)) {
			pushMs = PushMsForStrength(SnapPercent(percent));
		}
		const bool changed = ImGui::IsItemDeactivatedAfterEdit();
		if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
			const double fullSeconds = spacecal::stick::kMaxPushSeconds;
			char tooltip[256];
			std::snprintf(tooltip, sizeof tooltip,
			              "How gently speed builds up when you push the stick.\n"
			              "50%% takes %.0f s, 100%% takes %.0f s to reach %s.",
			              fullSeconds * 0.5, fullSeconds, locked ? "the locked speed" : "full speed");
			SmoothingTooltip(tooltip, why);
		}
		return changed;
	}

	bool StickLockedSlider(uint8_t& lockedPct, bool turning, const char* why)
	{
		using namespace spacecal::stick_settings;
		int percent = ClampLockedPercent(lockedPct);
		ImGui::SetNextItemWidth(std::min(216.0f, ImGui::GetContentRegionAvail().x));
		if (ImGui::SliderInt("##locked", &percent, kMinLockedPercent, 100, "%d%% speed", ImGuiSliderFlags_AlwaysClamp)) {
			lockedPct = ClampLockedPercent(SnapPercent(percent));
		}
		const bool changed = ImGui::IsItemDeactivatedAfterEdit();
		SmoothingTooltip(turning ? "The fastest the stick turns while held. Raise if snap turning stops reacting."
		                         : "The fastest the stick moves while held. Raise if a game stops reacting.",
		                 why);
		return changed;
	}

	bool StickModePicker(bool& locked, const char* why)
	{
		static const char* kModeNote = "Build up: speed rises the longer you hold the stick.\n"
		                               "Locked: builds up, then levels off at the speed cap.";
		int mode = locked ? 1 : 0;
		ImGui::SetNextItemWidth(std::min(200.0f, ImGui::GetContentRegionAvail().x));
		const bool changed = ImGui::Combo("##mode", &mode, "Build up\0Locked\0");
		if (changed) locked = mode == 1;
		SmoothingTooltip(kModeNote, why);
		return changed;
	}

	void DrawStickColumn(int hand, bool& dirty)
	{
		static const char* kStickLabels[2] = {"Left stick", "Right stick"};
		static const char* kStickNotes[2] = {"Turns this stick's speed setting on across SteamVR apps.",
		                                     "Turns this stick's speed setting on across SteamVR apps.\n"
		                                     "Low speeds can delay or prevent snap turning."};
		static const char* kTurnOnFirst = "\nTurn this stick on first.";
		static const char* kLockModeFirst = "\nSwitch mode to Locked first.";

		protocol::StickRampConfig& stick = CalCtx.stickSmoothing.sticks[hand];
		ImGui::PushID(hand);
		if (ImGui::Checkbox(kStickLabels[hand], &CalCtx.stickOn[hand])) {
			if (CalCtx.stickOn[hand]) spacecal::stick_settings::PrepareToTurnOn(stick, CalCtx.stickLocked[hand]);
			dirty = true;
		}
		SmoothingTooltip(kStickNotes[hand]);

		const char* offWhy = CalCtx.stickOn[hand] ? "" : kTurnOnFirst;
		ui::BeginDisabledLook(!CalCtx.stickOn[hand]);
		dirty |= StickModePicker(CalCtx.stickLocked[hand], offWhy);
		ImGui::TextUnformatted("Build-up strength");
		dirty |= StickStrengthSlider(stick.pushMs, CalCtx.stickLocked[hand], offWhy);
		ui::BeginDisabledLook(!CalCtx.stickLocked[hand]);
		ImGui::TextUnformatted("Speed cap");
		dirty |= StickLockedSlider(stick.lockedPct, hand == spacecal::stick::kTurnHand,
		                           !CalCtx.stickOn[hand]       ? kTurnOnFirst
		                           : !CalCtx.stickLocked[hand] ? kLockModeFirst
		                                                       : "");
		ui::EndDisabledLook();
		ui::EndDisabledLook();
		ImGui::PopID();
	}

}

void DrawSmoothingPage()
{
	ui::TextHeading("Smoothing");
	const bool blocked = DriverConflictCtx.report.tier == spacecal::ConflictTier::Blocking;
	if (blocked && ui::BeginNote("Smoothing unavailable", ui::NoteTone::Error)) {
		ui::TextWrapped("Smoothing needs the Space Calibrator driver.");
		if (ui::ActionButton("Driver settings", ui::ActionKind::Primary)) ui::SetPage(ui::Page::Settings);
		ui::EndNote();
		ui::CardGap();
	}

	ui::BeginDisabledLook(blocked);

	ui::BeginPanel("Tracker and finger smoothing");
	const bool twoColTrackers = ImGui::GetContentRegionAvail().x >= 440.0f;
	if (twoColTrackers) {
		ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ui::kSectionGap * 0.75f, 0.0f));
		if (ImGui::BeginTable("tracker_finger_grid", 2,
		                      ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX | ImGuiTableFlags_BordersInnerV)) {
			ui::NextSectionColumn();
			DrawTrackerSmoothing();
			ui::NextSectionColumn();
			DrawFingerSmoothing();
			ImGui::EndTable();
		}
		ImGui::PopStyleVar();
	}
	else {
		DrawTrackerSmoothing();
		ui::Hairline();
		DrawFingerSmoothing();
	}
	ui::EndPanel();

	ui::CardGap();

	ui::BeginPanel("Joystick acceleration");
	ui::SectionHeading("Joystick acceleration");
	ImGui::PushFont(ui::fontSmall);
	ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
	ImGui::TextUnformatted("Applies to SteamVR menus and apps.");
	ImGui::PopStyleColor();
	ImGui::PopFont();
	ImGui::Spacing();

	bool dirty = false;
	const bool twoColSticks = ImGui::GetContentRegionAvail().x >= 440.0f;
	if (twoColSticks) {
		ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ui::kSectionGap * 0.75f, 0.0f));
		if (ImGui::BeginTable("stick_grid", 2,
		                      ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX | ImGuiTableFlags_BordersInnerV)) {
			ui::NextSectionColumn();
			DrawStickColumn(0, dirty);
			ui::NextSectionColumn();
			DrawStickColumn(1, dirty);
			ImGui::EndTable();
		}
		ImGui::PopStyleVar();
	}
	else {
		DrawStickColumn(0, dirty);
		ui::Hairline();
		DrawStickColumn(1, dirty);
	}
	if (dirty) ApplySmoothingSettings();
	ui::EndPanel();

	ui::EndDisabledLook();
}
