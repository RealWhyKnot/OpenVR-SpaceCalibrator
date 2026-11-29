#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/Widgets.h"
#include "Calibration.h"
#include "PoseFilter.h"
#include "StickSettings.h"
#include "StickSmoothingMath.h"

#include <imgui/imgui.h>
#include "imgui_extensions.h"

#include <string>
#include <vector>

static void SmoothingTooltip(const char* text, const char* why = "")
{
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
		ImGui::SetTooltip("%s%s", text, why);
	}
}

void DrawSmoothingPanel(ImVec2 panel_size)
{
	ImGui::BeginGroupPanel("Tracker smoothing", panel_size);

	int strength = CalCtx.smoothingParams.strength;
	ImGui::SliderInt("Smoothing", &strength, 0, 100, strength > 0 ? "%d%%" : "off", ImGuiSliderFlags_AlwaysClamp);
	bool changed = ImGui::IsItemDeactivatedAfterEdit();
	ui::Tooltip("Steadies trackers in the calibrated space. 0 is off. Higher is calmer at rest; fast movement stays responsive. "
	            "Applies now and saves with the profile.",
	            ImGuiHoveredFlags_AllowWhenDisabled);
	CalCtx.smoothingParams.strength = (uint8_t)strength;

	changed |= ImGui::Checkbox("Also smooth controllers", &CalCtx.smoothControllers);
	SmoothingTooltip("Smooth controllers from the target space too. Off by default: controller input is latency sensitive.");

	if (changed) {
		ApplySmoothingSettings();
	}

	ImGui::EndGroupPanel();
}

static bool StickStrengthSlider(uint16_t& pushMs, bool locked, const char* why)
{
	using namespace spacecal::stick_settings;
	int percent = StrengthForPushMs(pushMs);
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (ImGui::SliderInt("##strength", &percent, kPercentStep, 100, pushMs > 0 ? "%d%%" : "no build-up", ImGuiSliderFlags_AlwaysClamp)) {
		pushMs = PushMsForStrength(SnapPercent(percent));
	}
	const bool changed = ImGui::IsItemDeactivatedAfterEdit();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
		const double fullSeconds = spacecal::stick::kMaxPushSeconds;
		ImGui::SetTooltip("How gently speed builds up when you push the stick.\n"
		                  "Higher takes longer to reach %s: 50%% takes %.0f s, 100%% takes %.0f s.%s",
		                  locked ? "the locked speed" : "full speed", fullSeconds * 0.5, fullSeconds, why);
	}
	return changed;
}

static bool StickLockedSlider(uint8_t& lockedPct, bool turning, const char* why)
{
	using namespace spacecal::stick_settings;
	int percent = ClampLockedPercent(lockedPct);
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (ImGui::SliderInt("##locked", &percent, kMinLockedPercent, 100, "%d%% speed", ImGuiSliderFlags_AlwaysClamp)) {
		lockedPct = ClampLockedPercent(SnapPercent(percent));
	}
	const bool changed = ImGui::IsItemDeactivatedAfterEdit();
	SmoothingTooltip(turning ? "The fastest the stick turns, however long you hold it.\n"
	                           "Gentle pushes work the same as in Build up.\n"
	                           "If turning stops working, raise it."
	                         : "The fastest the stick moves, however long you hold it.\n"
	                           "A full push builds up to this speed and smaller pushes level off lower.\n"
	                           "If a game stops reacting to the stick, raise it.",
	                 why);
	return changed;
}

static bool StickModePicker(bool& locked, const char* why)
{
	static const char* kModeNote = "Build up: speed rises the longer you hold the stick.\n"
	                               "Locked: speed builds up the same way, then levels off at the speed you set.";
	int mode = locked ? 1 : 0;
	ImGui::SetNextItemWidth(-FLT_MIN);
	const bool changed = ImGui::Combo("##mode", &mode, "Build up\0Locked\0");
	if (changed) locked = mode == 1;
	SmoothingTooltip(kModeNote, why);
	return changed;
}

void DrawStickSmoothingPanel(ImVec2 panel_size)
{
	static const char* kStickLabels[2] = {"Left stick", "Right stick"};
	static const char* kStickNotes[2] = {
	    "Turns this stick's speed setting on. Applies to every app, including SteamVR menus.",
	    "Turns this stick's speed setting on. Applies to every app, including SteamVR menus.\n"
	    "With snap turning, the build-up makes each snap fire later, and a low Locked speed can stop snaps firing."};
	static const char* kTurnOnFirst = "\nTurn this stick on first.";

	ImGui::BeginGroupPanel("Joystick acceleration", panel_size);

	bool dirty = false;
	if (ImGui::BeginTable("stick_grid", 2, ImGuiTableFlags_SizingStretchSame)) {
		ImGui::TableNextRow();
		for (int hand = 0; hand < 2; ++hand) {
			protocol::StickRampConfig& stick = CalCtx.stickSmoothing.sticks[hand];
			ImGui::PushID(hand);
			ImGui::TableSetColumnIndex(hand);
			if (ImGui::Checkbox(kStickLabels[hand], &CalCtx.stickOn[hand])) {
				if (CalCtx.stickOn[hand]) spacecal::stick_settings::PrepareToTurnOn(stick, CalCtx.stickLocked[hand]);
				dirty = true;
			}
			SmoothingTooltip(kStickNotes[hand]);
			const char* offWhy = CalCtx.stickOn[hand] ? "" : kTurnOnFirst;
			ImGui::BeginDisabled(!CalCtx.stickOn[hand]);
			dirty |= StickModePicker(CalCtx.stickLocked[hand], offWhy);
			ImGui::TextUnformatted("Strength");
			dirty |= StickStrengthSlider(stick.pushMs, CalCtx.stickLocked[hand], offWhy);
			if (CalCtx.stickLocked[hand]) {
				ImGui::TextUnformatted("Speed cap");
				dirty |= StickLockedSlider(stick.lockedPct, hand == spacecal::stick::kTurnHand, offWhy);
			}
			ImGui::EndDisabled();
			ImGui::PopID();
		}
		ImGui::EndTable();
	}

	if (dirty) {
		ApplySmoothingSettings();
	}

	ImGui::EndGroupPanel();
}

void DrawFingerSmoothingPanel(ImVec2 panel_size)
{
	ImGui::BeginGroupPanel("Index finger smoothing", panel_size);
	int strength = CalCtx.fingerSmoothing.strength;
	ImGui::SliderInt("Strength##fingers", &strength, 0, 100, strength > 0 ? "%d%%" : "Off", ImGuiSliderFlags_AlwaysClamp);
	const bool changed = ImGui::IsItemDeactivatedAfterEdit();
	SmoothingTooltip("Higher strength steadies finger movement on Valve Index controllers.");
	CalCtx.fingerSmoothing.strength = static_cast<uint8_t>(strength);
	if (changed) ApplySmoothingSettings();
	ImGui::EndGroupPanel();
}
