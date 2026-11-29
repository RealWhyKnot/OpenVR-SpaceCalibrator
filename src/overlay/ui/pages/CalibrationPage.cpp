#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/IconGlyphs.h"
#include "ui/Sidebar.h"
#include "ui/Widgets.h"
#include "AutoDetectController.h"
#include "Calibration.h"
#include "DriverConflictState.h"
#include "HeadLockStatus.h"
#include "VRSession.h"

#include <imgui/imgui.h>

namespace {

	enum class Mode
	{
		OneShot,
		Continuous,
		HeadLock
	};
	constexpr float kControlHeight = 36.0f;

	bool IsTracking(int id)
	{
		if (id < 0 || id >= vr::k_unMaxTrackedDeviceCount) return false;
		const auto& pose = CalCtx.devicePoses[id];
		return pose.deviceIsConnected && pose.poseIsValid && pose.result == vr::TrackingResult_Running_OK;
	}

	void DeviceCard(const char* title, const char* icon, const StandbyDevice& device, int id, float width)
	{
		const bool connected = VRSess.state == VRConnectionState::Connected;
		const auto& style = ImGui::GetStyle();
		const float cardHeight = 2.0f * style.WindowPadding.y + 3.0f * ImGui::GetTextLineHeightWithSpacing();
		ImGui::BeginChild(title, ImVec2(width, cardHeight), ImGuiChildFlags_Borders | ImGuiChildFlags_AlwaysUseWindowPadding,
		                  ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
		ImGui::Text("%s  %s", icon, title);
		const char* name = !device.model.empty()    ? device.model.c_str()
		                   : !device.serial.empty() ? device.serial.c_str()
		                                            : "Choose a device";
		ui::TextFit(name, ImGui::GetContentRegionAvail().x);
		if (connected && IsTracking(id)) {
			ImGui::TextColored(ImVec4(0.35f, 0.85f, 0.45f, 1.0f), ICON_MI_CHECK " Tracking");
		}
		else {
			ImGui::TextDisabled("%s", !connected ? "Offline"
			                          : id < 0   ? (device.serial.empty() ? "Unselected" : "Missing")
			                                     : "Waiting for tracking");
		}
		ImGui::EndChild();
	}

	void ChooseDevicesDialog(const VRState& state)
	{
		ImGui::SetNextWindowSize(ImVec2(std::min(760.0f, ImGui::GetIO().DisplaySize.x - 32.0f), 0.0f), ImGuiCond_Always);
		if (!ImGui::BeginPopupModal("Choose devices", nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoResize)) return;
		BuildSystemSelection(state);
		BuildDeviceSelections(state);
		if (ImGui::Button("Use devices")) {
			UseChosenDevices();
			ImGui::CloseCurrentPopup();
		}
		ImGui::SameLine();
		if (ImGui::Button("Use automatic")) {
			ResetChosenDevices();
			ImGui::CloseCurrentPopup();
		}
		if (AutoDetectController::Get().HasResult()) {
			ImGui::SameLine();
			if (ImGui::Button("Undo detection")) {
				AutoDetectController::Get().Undo();
				ImGui::CloseCurrentPopup();
			}
		}
		ImGui::SameLine();
		if (ImGui::Button("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
	}

	std::string Status(const DeviceSelection& selection, bool running, bool continuous, bool headLock)
	{
		if (DriverConflictCtx.fixQueued) return "Restart SteamVR to finish driver repair.";
		if (DriverConflictCtx.report.tier == spacecal::ConflictTier::Blocking) return "SteamVR loaded a different driver.";
		if (VRSess.driverNotLoaded) return "Enable the Space Calibrator add-on in SteamVR.";
		if (VRSess.state != VRConnectionState::Connected) return "Waiting for SteamVR.";
		if (!CalCtx.failureReason.empty()) return CalCtx.failureReason;
		if (selection.referenceID < 0) return "Connect or choose a headset.";
		if (selection.targetID < 0) {
			if (!selection.targetStandby.serial.empty()) return "Waiting for your tracker.";
			return AutoDetectController::Get().Active() ? "Turn and tilt to find your tracker." : "Connect or choose a tracker.";
		}
		if (continuous) {
			const auto report = GetHeadLockReport();
			if (headLock || report.stage == spacecal::HeadLockStage::Handback) return spacecal::HeadLockStatusFor(report, true).text;
		}
		if (running && !IsTracking(selection.referenceID)) return "Waiting for headset tracking.";
		if (running && !IsTracking(selection.targetID)) return "Waiting for tracker tracking.";
		if (continuous)
			return CalCtx.hasAppliedCalibrationResult ? "Continuous calibration active." : "Turn and tilt with the devices together.";
		if (running) return "Hold the devices together. Turn and tilt.";
		if (CalCtx.calibrationSaved) return "Calibration saved.";
		return "Ready to calibrate.";
	}

}

void DrawCalibrationPage()
{
	static Mode mode = Mode::Continuous;
	static spacecal::CalibrationMode lastPreference = static_cast<spacecal::CalibrationMode>(-1);
	if (lastPreference != CalCtx.calibrationMode) {
		lastPreference = CalCtx.calibrationMode;
		mode = lastPreference == spacecal::CalibrationMode::HeadLock ? Mode::HeadLock : Mode::Continuous;
	}
	const bool continuous = CalCtx.state == CalibrationState::Continuous || CalCtx.state == CalibrationState::ContinuousStandby;
	const bool oneShot = CalCtx.state == CalibrationState::Begin || CalCtx.state == CalibrationState::Rotation ||
	                     CalCtx.state == CalibrationState::Translation;
	const bool running = oneShot || continuous;
	const bool busy = running || CalCtx.state == CalibrationState::Editing;
	const bool blocked = DriverConflictCtx.report.tier == spacecal::ConflictTier::Blocking;
	const bool advisory = DriverConflictCtx.report.tier == spacecal::ConflictTier::Warning && !DriverConflictCtx.dismissed;
	const VRState& state = LoadVRState();
	const DeviceSelection selection = CalibrationDeviceSelection(state, mode == Mode::OneShot, running);

	ui::TextHeading("Calibration");
	const float gap = ImGui::GetStyle().ItemSpacing.x;
	const float cardWidth = (ImGui::GetContentRegionAvail().x - gap) / 2.0f;
	DeviceCard("Headset", ICON_MI_VISIBILITY, selection.referenceStandby, selection.referenceID, cardWidth);
	ImGui::SameLine();
	DeviceCard("Tracker", ICON_MI_SENSORS, selection.targetStandby, selection.targetID, cardWidth);

	ImGui::Spacing();
	const char* modes[] = {"One-Shot", "Continuous", "Head-Lock"};
	const char* tips[] = {"Line up two devices once.", "Keep two tracking spaces aligned.", "Use a tracker mounted on the headset."};
	ImGui::BeginDisabled(busy);
	for (int index = 0; index < 3; ++index) {
		if (index) ImGui::SameLine();
		const bool active = mode == static_cast<Mode>(index);
		ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(active ? ImGuiCol_ButtonActive : ImGuiCol_FrameBg));
		if (ImGui::Button(modes[index], ImVec2(0.0f, kControlHeight))) mode = static_cast<Mode>(index);
		ImGui::PopStyleColor();
		ui::Tooltip(tips[index]);
	}
	ImGui::EndDisabled();

	const std::string status = Status(selection, running, continuous, mode == Mode::HeadLock);
	ImGui::BeginChild("Calibration status", ImVec2(0.0f, ImGui::GetTextLineHeightWithSpacing() + 6.0f), ImGuiChildFlags_None,
	                  ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	ui::TextFit(status.empty() ? "Learning mount." : status.c_str(), ImGui::GetContentRegionAvail().x);
	ImGui::EndChild();
	if (oneShot || (continuous && !CalCtx.hasAppliedCalibrationResult && selection.targetID >= 0)) {
		ImGui::ProgressBar(-static_cast<float>(ImGui::GetTime()), ImVec2(-FLT_MIN, 4.0f), "");
	}
	else {
		ImGui::Dummy(ImVec2(1.0f, 4.0f));
	}

	const bool connected = VRSess.state == VRConnectionState::Connected;
	const bool headsetRequired = mode == Mode::HeadLock && selection.referenceID != vr::k_unTrackedDeviceIndex_Hmd;
	const bool repair = blocked || advisory;
	const char* action = repair && !running             ? "Repair driver###Calibration action"
	                     : continuous                   ? "Stop calibration###Calibration action"
	                     : oneShot                      ? "Cancel###Calibration action"
	                     : CalCtx.failureReason.empty() ? "Start calibration###Calibration action"
	                                                    : "Try again###Calibration action";
	ImGui::BeginDisabled(!repair && !running &&
	                     (!connected || busy || selection.referenceID < 0 || selection.targetID < 0 || headsetRequired));
	if (ImGui::Button(action, ImVec2(184.0f, kControlHeight))) {
		if (continuous)
			EndContinuousCalibration();
		else if (oneShot)
			CancelCalibration();
		else if (repair)
			ui::SetPage(ui::Page::Settings);
		else {
			CalCtx.CommitSelection(selection);
			if (mode == Mode::OneShot)
				StartCalibration();
			else {
				SetCalibrationMode(mode == Mode::HeadLock ? spacecal::CalibrationMode::HeadLock : spacecal::CalibrationMode::Continuous);
				StartContinuousCalibration();
			}
		}
	}
	ImGui::EndDisabled();
	if (headsetRequired) ui::Tooltip("Choose the headset to use Head-Lock.", ImGuiHoveredFlags_AllowWhenDisabled);
	ImGui::SameLine();
	ImGui::BeginDisabled(busy || !connected);
	if (ImGui::Button("Choose devices", ImVec2(0.0f, kControlHeight))) {
		BeginChooseDevices(selection);
		ImGui::OpenPopup("Choose devices");
	}
	ImGui::EndDisabled();
	ChooseDevicesDialog(state);

	if (continuous && mode == Mode::HeadLock) {
		if (ImGui::Button("Head-Lock options", ImVec2(0.0f, kControlHeight))) ImGui::OpenPopup("Head-Lock options");
		if (ImGui::BeginPopup("Head-Lock options")) {
			if (ImGui::MenuItem("Re-lock now")) RelockHeadset(false);
			if (ImGui::MenuItem("Relearn mount")) RelockHeadset(true);
			if (ImGui::MenuItem("Use Continuous")) SetCalibrationMode(spacecal::CalibrationMode::Continuous);
			ImGui::EndPopup();
		}
	}
}
