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

struct SmoothingStatsRow
{
	std::string label;
	protocol::SmoothingStats stats;
};

static void RefreshSmoothingStats(std::vector<SmoothingStatsRow>& rows)
{
	rows.clear();
	if (!vr::VRSystem()) {
		return;
	}
	for (const VRDevice& device : LoadVRState().devices) {
		if (device.id < 0) continue;
		const bool tracker = device.deviceClass == vr::TrackedDeviceClass_GenericTracker;
		const bool controller = device.deviceClass == vr::TrackedDeviceClass_Controller;
		if (!tracker && !controller) continue;
		if (device.trackingSystem != CalCtx.targetTrackingSystem) continue;
		if (controller && !CalCtx.smoothControllers) continue;
		protocol::SmoothingStats stats;
		if (!QuerySmoothingStats(device.id, stats) || !stats.active) {
			continue;
		}
		rows.push_back({device.serial, stats});
	}
}

void DrawSmoothingPanel(ImVec2 panel_size)
{
	static std::vector<SmoothingStatsRow> rows;
	static double lastRefresh = -1.0;

	ImGui::BeginGroupPanel("Tracker smoothing", panel_size);

	int strength = CalCtx.smoothingParams.strength;
	ImGui::SliderInt("Smoothing", &strength, 0, 100, strength > 0 ? "%d%%" : "off", ImGuiSliderFlags_AlwaysClamp);
	bool changed = ImGui::IsItemDeactivatedAfterEdit();
	SmoothingTooltip("Steadies every tracker in the calibrated target space, in place. No extra devices are created.\n"
	                 "0 turns it off. Higher is calmer when the tracker is still; fast movement stays responsive at any setting.\n"
	                 "Takes effect immediately and is saved with the profile.");
	CalCtx.smoothingParams.strength = (uint8_t)strength;

	changed |= ImGui::Checkbox("Also smooth controllers", &CalCtx.smoothControllers);
	SmoothingTooltip("Smooth controllers from the target space too. Off by default: controller input is latency sensitive.");

	if (changed) {
		ApplySmoothingSettings();
	}

	if (CalCtx.smoothingParams.strength > 0) {
		const double now = ImGui::GetTime();
		if (now - lastRefresh > 0.5) {
			RefreshSmoothingStats(rows);
			lastRefresh = now;
		}
		if (rows.empty()) {
			ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
			ui::TextWrapped("No smoothed devices yet. Smoothing follows the calibrated target space, so a profile must be active.");
			ImGui::PopStyleColor();
		}
		else if (ImGui::BeginTable("SmoothingStats", 4, ImGuiTableFlags_SizingStretchProp)) {
			ImGui::TableSetupColumn("Device");
			ImGui::TableSetupColumn("State");
			ImGui::TableSetupColumn("Position jitter (mm)");
			ImGui::TableSetupColumn("Reseeds");
			ImGui::TableHeadersRow();
			for (const auto& row : rows) {
				ImGui::TableNextRow();
				ImGui::TableSetColumnIndex(0);
				ImGui::Text("%s", row.label.c_str());
				ImGui::TableSetColumnIndex(1);
				ImGui::Text("%s", spacecal::StepResultName((spacecal::StepResult)row.stats.lastResult));
				ImGui::TableSetColumnIndex(2);
				ImGui::Text("%.2f -> %.2f", row.stats.rawJitterMm, row.stats.smoothJitterMm);
				ImGui::TableSetColumnIndex(3);
				ImGui::Text("%u", row.stats.reseeds);
			}
			ImGui::EndTable();
			SmoothingTooltip("Frame-to-frame movement, raw -> smoothed, averaged over the last second.\n"
			                 "Reseeds count gaps and jumps where the filter restarted from the raw pose.");
		}
	}

	ImGui::EndGroupPanel();
}

static bool StickSecondsSlider(const char* id, uint16_t& ms, double maxSeconds, int stepMs, const char* tooltip, const char* why)
{
	float seconds = ms / 1000.0f;
	const char* format = ms == 0 ? "off" : (ms % 100 == 0 ? "%.1f s" : "%.2f s");
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (ImGui::SliderFloat(id, &seconds, 0.0f, (float)maxSeconds, format, ImGuiSliderFlags_AlwaysClamp)) {
		ms = (uint16_t)(std::lround(seconds * 1000.0f / stepMs) * stepMs);
	}
	const bool changed = ImGui::IsItemDeactivatedAfterEdit();
	SmoothingTooltip(tooltip, why);
	return changed;
}

static bool StickStrengthSlider(uint16_t& pushMs, bool locked, float width, const char* why)
{
	using namespace spacecal::stick_settings;
	int percent = StrengthForPushMs(pushMs);
	ImGui::SetNextItemWidth(width);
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
	bool changed = false;
	if (ImGui::RadioButton("Build up", !locked)) {
		changed = locked;
		locked = false;
	}
	SmoothingTooltip(kModeNote, why);
	ImGui::SameLine();
	if (ImGui::RadioButton("Locked", locked)) {
		changed = !locked;
		locked = true;
	}
	SmoothingTooltip(kModeNote, why);
	return changed;
}

static bool StickStartSpeedSlider(uint8_t& strength, const char* why)
{
	using namespace spacecal::stick_settings;
	int start = 100 - ClampPercent(strength);
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (ImGui::SliderInt("##start", &start, 0, 100, "%d%%", ImGuiSliderFlags_AlwaysClamp)) {
		strength = (uint8_t)(100 - SnapPercent(start));
	}
	const bool changed = ImGui::IsItemDeactivatedAfterEdit();
	SmoothingTooltip("How fast a push starts before it builds up.\n"
	                 "0% starts from a standstill. 40% starts at 40% speed and builds up the rest.\n"
	                 "Raise it if the start of a push doesn't move you in game.",
	                 why);
	return changed;
}

void DrawStickSmoothingPanel(ImVec2 panel_size)
{
	static const char* kStickLabels[2] = {"Left stick (movement)", "Right stick (turning)"};
	static const char* kStickNotes[2] = {
	    "Turns this stick's speed setting on. Applies to every app, including SteamVR menus.",
	    "Turns this stick's speed setting on. Applies to every app, including SteamVR menus.\n"
	    "With snap turning, the build-up makes each snap fire later, and a low Locked speed can stop snaps firing."};
	static const char* kTurnOnFirst = "\nTurn this stick on first.";
	static const char* kBuildUpOnly = "\nOnly used when the stick builds up.";
	static const char* kStartUnderFull = "\nOnly used when Start speed is under 100%.";

	ImGui::BeginGroupPanel("Joystick acceleration", panel_size);

	ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
	ui::TextWrapped("Speed eases in and out instead of jumping. Locked also caps it at a speed you set. Useful for filming.");
	ImGui::PopStyleColor();

	bool dirty = false;
	if (ImGui::BeginTable("stick_grid", 3, ImGuiTableFlags_SizingStretchProp)) {
		ImGui::TableSetupColumn("Stick", ImGuiTableColumnFlags_WidthFixed);
		ImGui::TableSetupColumn("Mode", ImGuiTableColumnFlags_WidthFixed);
		ImGui::TableSetupColumn("Strength", ImGuiTableColumnFlags_WidthStretch, 1.0f);
		ImGui::TableHeadersRow();
		for (int hand = 0; hand < 2; ++hand) {
			protocol::StickRampConfig& stick = CalCtx.stickSmoothing.sticks[hand];
			ImGui::PushID(hand);
			ImGui::TableNextRow();
			ImGui::TableSetColumnIndex(0);
			if (ImGui::Checkbox(kStickLabels[hand], &CalCtx.stickOn[hand])) {
				if (CalCtx.stickOn[hand]) spacecal::stick_settings::PrepareToTurnOn(stick, CalCtx.stickLocked[hand]);
				dirty = true;
			}
			SmoothingTooltip(kStickNotes[hand]);
			const char* offWhy = CalCtx.stickOn[hand] ? "" : kTurnOnFirst;
			ImGui::BeginDisabled(!CalCtx.stickOn[hand]);
			ImGui::TableSetColumnIndex(1);
			dirty |= StickModePicker(CalCtx.stickLocked[hand], offWhy);
			ImGui::TableSetColumnIndex(2);
			if (CalCtx.stickLocked[hand]) {
				const float half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
				dirty |= StickStrengthSlider(stick.pushMs, true, half, offWhy);
				ImGui::SameLine();
				dirty |= StickLockedSlider(stick.lockedPct, hand == spacecal::stick::kTurnHand, offWhy);
			}
			else {
				dirty |= StickStrengthSlider(stick.pushMs, false, -FLT_MIN, offWhy);
			}
			ImGui::EndDisabled();
			ImGui::PopID();
		}
		ImGui::EndTable();
	}

	ui::GroupGap();
	if (ui::TreeNode("Fine-tune", ImGuiTreeNodeFlags_SpanAvailWidth)) {
		if (ImGui::BeginTable("stick_fine", 4, ImGuiTableFlags_SizingStretchProp)) {
			ImGui::TableSetupColumn("Stick", ImGuiTableColumnFlags_WidthFixed);
			ImGui::TableSetupColumn("Start speed", ImGuiTableColumnFlags_WidthStretch, 1.0f);
			ImGui::TableSetupColumn("Delay", ImGuiTableColumnFlags_WidthStretch, 1.0f);
			ImGui::TableSetupColumn("Stop", ImGuiTableColumnFlags_WidthStretch, 1.0f);
			ImGui::TableHeadersRow();
			for (int hand = 0; hand < 2; ++hand) {
				protocol::StickRampConfig& stick = CalCtx.stickSmoothing.sticks[hand];
				ImGui::PushID(hand);
				ImGui::TableNextRow();
				ImGui::TableSetColumnIndex(0);
				ImGui::AlignTextToFramePadding();
				ImGui::TextUnformatted(kStickLabels[hand]);
				const char* offWhy = CalCtx.stickOn[hand] ? "" : kTurnOnFirst;
				ImGui::BeginDisabled(!CalCtx.stickOn[hand]);
				ImGui::TableSetColumnIndex(1);
				const bool buildsUp = stick.pushMs > 0;
				const char* startWhy = offWhy[0] ? offWhy : (buildsUp ? "" : kBuildUpOnly);
				ImGui::BeginDisabled(!buildsUp);
				dirty |= StickStartSpeedSlider(stick.strength, startWhy);
				ImGui::EndDisabled();
				ImGui::TableSetColumnIndex(2);
				ImGui::BeginDisabled(!buildsUp || stick.strength == 0);
				dirty |= StickSecondsSlider("##delay", stick.delayMs, spacecal::stick::kMaxDelaySeconds, 100,
				                            "How long a push holds the start speed before it builds up.\n"
				                            "Taps shorter than this stay at the start speed, for small moves while framing a shot.\n"
				                            "At 0% start speed a short tap doesn't move at all.\n"
				                            "Off = builds up right away.",
				                            startWhy[0] ? startWhy : (stick.strength == 0 ? kStartUnderFull : ""));
				ImGui::EndDisabled();
				ImGui::TableSetColumnIndex(3);
				dirty |=
				    StickSecondsSlider("##stop", stick.releaseMs, spacecal::stick::kMaxReleaseSeconds, 250,
					                   "How long the stick takes to glide to a stop after you let go.\nOff = stops instantly.", offWhy);
				ImGui::EndDisabled();
				ImGui::PopID();
			}
			ImGui::EndTable();
		}
		ImGui::TreePop();
	}

	if (dirty) {
		ApplySmoothingSettings();
	}

	ImGui::EndGroupPanel();
}

void DrawFingerSmoothingPanel(ImVec2 panel_size)
{
	static const char* kFingerLabels[5] = {"Thumb", "Index", "Middle", "Ring", "Pinky"};
	static const char* kHandLabels[2] = {"Left", "Right"};

	ImGui::BeginGroupPanel("Finger smoothing", panel_size);

	ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
	ui::TextWrapped("Valve Index controllers only. Finger movement is smoothed before it reaches the game.");
	ImGui::PopStyleColor();

	bool dirty = false;

	int strength = CalCtx.fingerSmoothing.strength;
	ImGui::SliderInt("Strength##fingers", &strength, 0, 100, strength > 0 ? "%d%%" : "off", ImGuiSliderFlags_AlwaysClamp);
	dirty |= ImGui::IsItemDeactivatedAfterEdit();
	SmoothingTooltip("0 = no smoothing (each frame snaps to the incoming bones).\n"
	                 "50 = moderate, a good starting point.\n"
	                 "100 = heaviest smoothing. Fingers lag noticeably but never fully freeze.\n"
	                 "Applied to every enabled finger below; per-finger values override it.");
	CalCtx.fingerSmoothing.strength = (uint8_t)strength;

	ui::GroupGap();
	if (ui::TreeNode("Per finger", ImGuiTreeNodeFlags_SpanAvailWidth)) {
		if (ImGui::BeginTable("fingers_grid", 6, ImGuiTableFlags_SizingStretchProp)) {
			ImGui::TableSetupColumn("Hand", ImGuiTableColumnFlags_WidthFixed);
			for (int f = 0; f < 5; ++f) {
				ImGui::TableSetupColumn(kFingerLabels[f], ImGuiTableColumnFlags_WidthStretch, 1.0f);
			}
			ImGui::TableHeadersRow();
			for (int hand = 0; hand < 2; ++hand) {
				ImGui::TableNextRow();
				ImGui::TableSetColumnIndex(0);
				ImGui::AlignTextToFramePadding();
				ImGui::TextUnformatted(kHandLabels[hand]);
				for (int f = 0; f < 5; ++f) {
					ImGui::TableSetColumnIndex(f + 1);
					const int bit = protocol::FingerBit(hand, f);
					bool enabled = ((CalCtx.fingerSmoothing.fingerMask >> bit) & 1u) != 0;
					ImGui::PushID(bit);
					if (ImGui::Checkbox("##finger", &enabled)) {
						if (enabled) {
							CalCtx.fingerSmoothing.fingerMask |= (uint16_t)(1u << bit);
						}
						else {
							CalCtx.fingerSmoothing.fingerMask &= (uint16_t)~(1u << bit);
						}
						dirty = true;
					}
					SmoothingTooltip("Smooth this finger.");
					ImGui::SameLine();
					int value = CalCtx.fingerSmoothing.perFinger[bit];
					ImGui::SetNextItemWidth(-FLT_MIN);
					ImGui::BeginDisabled(!enabled || CalCtx.fingerSmoothing.strength == 0);
					if (ImGui::SliderInt("##perfinger", &value, 0, 100, value > 0 ? "%d" : "global")) {
						CalCtx.fingerSmoothing.perFinger[bit] = (uint8_t)value;
					}
					dirty |= ImGui::IsItemDeactivatedAfterEdit();
					ImGui::EndDisabled();
					if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
						ImGui::SetTooltip("%s %s\n0 = use the global strength (%d).", kHandLabels[hand], kFingerLabels[f],
						                  (int)CalCtx.fingerSmoothing.strength);
					}
					ImGui::PopID();
				}
			}
			ImGui::EndTable();
		}

		if (ImGui::Button("Enable all fingers")) {
			CalCtx.fingerSmoothing.fingerMask = protocol::kAllFingersMask;
			dirty = true;
		}
		ImGui::SameLine();
		if (ImGui::Button("Disable all fingers")) {
			CalCtx.fingerSmoothing.fingerMask = 0;
			dirty = true;
		}
		ImGui::TreePop();
	}

	if (dirty) {
		ApplySmoothingSettings();
	}

	ImGui::EndGroupPanel();
}
