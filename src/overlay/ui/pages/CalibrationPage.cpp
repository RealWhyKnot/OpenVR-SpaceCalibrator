#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/IconGlyphs.h"
#include "ui/Presentation.h"
#include "ui/Sidebar.h"
#include "ui/Style.h"
#include "ui/Widgets.h"
#include "AutoDetectController.h"
#include "Calibration.h"
#include "DriverConflictState.h"
#include "HeadLockStatus.h"
#include "VRSession.h"

#include <imgui/imgui.h>

#include <algorithm>
#include <cmath>

namespace {

	constexpr float kProgressHeight = 6.0f;

	enum class Mode
	{
		OneShot,
		Continuous,
		HeadLock
	};
	bool IsTracking(int id)
	{
		if (id < 0 || id >= vr::k_unMaxTrackedDeviceCount) return false;
		const auto& pose = CalCtx.devicePoses[id];
		return pose.deviceIsConnected && pose.poseIsValid && pose.result == vr::TrackingResult_Running_OK;
	}

	void DrawDeviceDetails(const char* title, const char* icon, const StandbyDevice& device, int id)
	{
		const bool connected = VRSess.state == VRConnectionState::Connected;
		const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
		ImGui::Text("%s  %s", icon, title);
		const bool tracking = connected && IsTracking(id);
		const char* status = tracking                ? ICON_MI_CHECK " Tracking"
		                     : !connected            ? "Offline"
		                     : id >= 0               ? "Not tracking"
		                     : device.serial.empty() ? ""
		                                             : "Missing";
		if (*status) {
			ui::SameLineAt(right - ImGui::CalcTextSize(status).x);
			if (tracking)
				ImGui::TextColored(ui::StatusColor(ui::NoteTone::Ok), "%s", status);
			else
				ImGui::TextDisabled("%s", status);
		}

		const char* name = !device.model.empty() ? device.model.c_str() : !device.serial.empty() ? device.serial.c_str() : "No device";
		ui::TextFit(name, ImGui::GetContentRegionAvail().x);
	}

	void ChooseDevicesDialog(const VRState& state)
	{
		ImGui::SetNextWindowSize(ImVec2(std::min(760.0f, ImGui::GetIO().DisplaySize.x - 32.0f), 0.0f), ImGuiCond_Always);
		if (!ImGui::BeginPopupModal("Choose devices", nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoResize)) return;
		BuildSystemSelection(state);
		BuildDeviceSelections(state);
		if (ui::ActionButton("Use devices", ui::ActionKind::Primary)) {
			UseChosenDevices();
			ImGui::CloseCurrentPopup();
		}
		ImGui::SameLine();
		if (ui::ActionButton("Use automatic")) {
			ResetChosenDevices();
			ImGui::CloseCurrentPopup();
		}
		if (AutoDetectController::Get().HasResult()) {
			ImGui::SameLine();
			if (ui::ActionButton("Undo detection")) {
				AutoDetectController::Get().Undo();
				ImGui::CloseCurrentPopup();
			}
		}
		ImGui::SameLine();
		if (ui::ActionButton("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
	}

	void DrawCalibrationDevices(const DeviceSelection& selection, bool sideBySide, float width, bool headset)
	{
		const char* referenceRole = headset ? "Headset" : "Reference";
		const char* referenceIcon = headset ? ICON_MI_VISIBILITY : ICON_MI_MY_LOCATION;
		ui::BeginPanel("Calibration devices", width);
		if (sideBySide) {
			ui::SectionHeading("Devices");
			DrawDeviceDetails(referenceRole, referenceIcon, selection.referenceStandby, selection.referenceID);
			ImGui::Separator();
			DrawDeviceDetails("Tracker", ICON_MI_SENSORS, selection.targetStandby, selection.targetID);
		}
		else {
			ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ui::kSectionGap * 0.5f, 0.0f));
			if (ImGui::BeginTable("Device pair", 2,
			                      ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX | ImGuiTableFlags_BordersInnerV)) {
				ui::NextSectionColumn();
				DrawDeviceDetails(referenceRole, referenceIcon, selection.referenceStandby, selection.referenceID);
				ui::NextSectionColumn();
				DrawDeviceDetails("Tracker", ICON_MI_SENSORS, selection.targetStandby, selection.targetID);
				ImGui::EndTable();
			}
			ImGui::PopStyleVar();
		}
		ui::EndPanel();
	}

	std::string Status(const DeviceSelection& selection, bool running, bool continuous, bool headLock)
	{
		if (DriverConflictCtx.fixQueued) return "Restart SteamVR to finish driver repair.";
		if (DriverConflictCtx.report.tier == spacecal::ConflictTier::Blocking) return "SteamVR loaded a different Space Calibrator driver.";
		if (!running && DriverConflictCtx.report.tier == spacecal::ConflictTier::Warning && !DriverConflictCtx.dismissed)
			return "SteamVR has another Space Calibrator driver.";
		if (VRSess.driverNotLoaded) return "Enable the Space Calibrator add-on in SteamVR.";
		if (VRSess.state == VRConnectionState::Disconnected) return "Start SteamVR to calibrate.";
		if (VRSess.state != VRConnectionState::Connected) return "Connecting to SteamVR...";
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

	float CalibrationStatusHeight(float width)
	{
		float height = ImGui::GetTextLineHeight() * 2.0f;
		for (const char* text :
		     {kFailureReferenceNotTracking, kFailureReferenceNoPairs, kFailureReferenceLate, kFailureTargetLate, kFailurePairTiming})
			height = std::max(height, ImGui::CalcTextSize(text, nullptr, false, width).y);
		return height;
	}

	void DrawCalibrationStatus(const DeviceSelection& selection, bool oneShot, bool continuous, bool headLock)
	{
		const std::string status = Status(selection, oneShot || continuous, continuous, headLock);
		const bool showError = !CalCtx.failureReason.empty() && status == CalCtx.failureReason;
		const float height = CalibrationStatusHeight(ImGui::GetContentRegionAvail().x);
		ImGui::BeginChild("Calibration status", ImVec2(0.0f, height), ImGuiChildFlags_None,
		                  ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
		if (showError) ImGui::PushStyleColor(ImGuiCol_Text, ui::StatusColor(ui::NoteTone::Error));
		if (status == kFailureSamplesMismatch)
			ImGui::TextWrapped("Samples didn't line up.\nHold the devices together. Turn and tilt.");
		else
			ImGui::TextWrapped("%s", status.empty() ? "Learning mount." : status.c_str());
		if (showError) ImGui::PopStyleColor();
		ImGui::EndChild();

		const bool detecting = selection.targetID < 0 && selection.targetStandby.serial.empty() && AutoDetectController::Get().Active();
		const bool working = oneShot || (continuous && !CalCtx.hasAppliedCalibrationResult && selection.targetID >= 0);
		if (detecting || working)
			ImGui::ProgressBar(-static_cast<float>(ImGui::GetTime()), ImVec2(-FLT_MIN, kProgressHeight), "");
		else
			ImGui::Dummy(ImVec2(1.0f, kProgressHeight));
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
	const bool connected = VRSess.state == VRConnectionState::Connected;

	const float width = ImGui::GetContentRegionAvail().x;
	const bool sideBySide = width >= 768.0f;
	const float gap = ui::kSectionGap;
	const float devicesWidth = sideBySide ? std::floor(width * 0.37f) : width;
	ImGui::BeginGroup();
	ui::TextHeading("Calibration");
	ImGui::EndGroup();
	const float buttonWidth = ImGui::CalcTextSize("Choose devices").x + ImGui::GetStyle().FramePadding.x * 2.0f;
	ui::SameLineAt(ImGui::GetItemRectMin().x + width - std::ceil(buttonWidth));
	ui::BeginDisabledLook(busy || !connected);
	const bool choose = ui::ActionButton("Choose devices");
	ui::EndDisabledLook();
	if (choose) {
		BeginChooseDevices(selection);
		ImGui::OpenPopup("Choose devices");
	}
	const bool headset = selection.referenceID == vr::k_unTrackedDeviceIndex_Hmd || (selection.referenceID < 0 && mode != Mode::OneShot);
	if (sideBySide) {
		const float controlsWidth = width - devicesWidth - gap - 2.0f * ui::kSectionGap;
		const float height = 2.0f * ui::kPanelPaddingY + ui::fontSection->FontSize + 4.0f * ImGui::GetStyle().ItemSpacing.y +
		                     2.0f * ImGui::GetFrameHeight() + CalibrationStatusHeight(controlsWidth) + kProgressHeight;
		ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, height), ImVec2(FLT_MAX, FLT_MAX));
	}
	DrawCalibrationDevices(selection, sideBySide, devicesWidth, headset);
	ChooseDevicesDialog(state);
	if (sideBySide)
		ImGui::SameLine(0.0f, gap);
	else
		ImGui::Spacing();

	ui::BeginPanel("Calibration controls");
	ui::SectionHeading("Calibration mode");

	const char* modes[] = {"One-Shot", "Continuous", "Head-Lock"};
	const char* tips[] = {"Line up two devices once.", "Keep two tracking spaces aligned.", "Use a tracker mounted on the headset."};
	constexpr float modeGap = 4.0f;
	const float modeWidth = std::min(156.0f, std::floor((ImGui::GetContentRegionAvail().x - modeGap * 2.0f) / 3.0f));
	ImGui::BeginDisabled(busy);
	for (int index = 0; index < 3; ++index) {
		if (index) ImGui::SameLine(0.0f, modeGap);
		const bool active = mode == static_cast<Mode>(index);
		if (ui::ActionButton(modes[index], active ? ui::ActionKind::Primary : ui::ActionKind::Secondary, ImVec2(modeWidth, 0.0f)))
			mode = static_cast<Mode>(index);
		ui::Tooltip(tips[index]);
	}
	ImGui::EndDisabled();

	DrawCalibrationStatus(selection, oneShot, continuous, mode == Mode::HeadLock);

	const bool headsetRequired = mode == Mode::HeadLock && selection.referenceID != vr::k_unTrackedDeviceIndex_Hmd;
	const bool repair = blocked || advisory;
	const char* action = repair && !running             ? "Driver settings###Calibration action"
	                     : continuous                   ? "Stop calibration###Calibration action"
	                     : oneShot                      ? "Cancel###Calibration action"
	                     : CalCtx.failureReason.empty() ? "Start calibration###Calibration action"
	                                                    : "Try again###Calibration action";
	ui::BeginDisabledLook(!repair && !running &&
	                      (!connected || busy || selection.referenceID < 0 || selection.targetID < 0 || headsetRequired));
	if (ui::ActionButton(action, running ? ui::ActionKind::Secondary : ui::ActionKind::Primary, ImVec2(208.0f, 0.0f))) {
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
	ui::EndDisabledLook();
	if (headsetRequired) ui::Tooltip("Choose the headset to use Head-Lock.", ImGuiHoveredFlags_AllowWhenDisabled);

	if (continuous && mode == Mode::HeadLock) {
		ImGui::SameLine();
		if (ui::ActionButton("Head-Lock options")) ImGui::OpenPopup("Head-Lock options");
		if (ImGui::BeginPopup("Head-Lock options")) {
			if (ImGui::MenuItem("Re-lock now")) RelockHeadset(false);
			if (ImGui::MenuItem("Relearn mount")) RelockHeadset(true);
			if (ImGui::MenuItem("Use Continuous")) SetCalibrationMode(spacecal::CalibrationMode::Continuous);
			ImGui::EndPopup();
		}
	}
	ui::EndPanel();
}
