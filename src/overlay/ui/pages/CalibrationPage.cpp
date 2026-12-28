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
#include <cstdio>
#include <string>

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

	void DrawDeviceTile(const char* title, const char* icon, const StandbyDevice& device, int id)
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

		char meta[192] = {};
		if (!device.trackingSystem.empty() && !device.serial.empty()) {
			std::snprintf(meta, sizeof meta, "%s | %s", GetPrettyTrackingSystemName(device.trackingSystem), device.serial.c_str());
		}
		else if (!device.trackingSystem.empty()) {
			std::snprintf(meta, sizeof meta, "%s", GetPrettyTrackingSystemName(device.trackingSystem));
		}
		else if (!device.serial.empty()) {
			std::snprintf(meta, sizeof meta, "%s", device.serial.c_str());
		}
		ImGui::PushFont(ui::fontSmall);
		ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
		ui::TextFit(meta[0] ? meta : " ", ImGui::GetContentRegionAvail().x);
		ImGui::PopStyleColor();
		ImGui::PopFont();
	}

	void ChooseDevicesDialog(const VRState& state)
	{
		const ImGuiIO& io = ImGui::GetIO();
		ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x * 0.5f, io.DisplaySize.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
		ImGui::SetNextWindowSize(ImVec2(std::min(720.0f, io.DisplaySize.x - 48.0f), 0.0f), ImGuiCond_Always);
		const ImGuiWindowFlags flags =
		    ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse;
		if (!ImGui::BeginPopupModal("Choose devices", nullptr, flags)) return;
		const bool hadChild = ui::PopupHasActiveChild();

		BuildSystemSelection(state);
		ImGui::Spacing();
		BuildDeviceSelections(state);
		ImGui::Spacing();
		ImGui::Separator();
		ImGui::Spacing();

		DrawIdentifyDevicesButton();

		const ImGuiStyle& style = ImGui::GetStyle();
		const bool hasUndo = AutoDetectController::Get().HasResult();
		auto btnWidth = [&](const char* text) {
			return ImGui::CalcTextSize(text, nullptr, true).x + style.FramePadding.x * 2.0f;
		};
		float rightWidth = btnWidth("Cancel") + btnWidth("Use automatic") + btnWidth("Use devices") + style.ItemSpacing.x * 2.0f;
		if (hasUndo) rightWidth += btnWidth("Undo detection") + style.ItemSpacing.x;
		const float rowRight = ImGui::GetWindowPos().x + ImGui::GetWindowContentRegionMax().x;
		const float nextLeft = ImGui::GetItemRectMax().x + style.ItemSpacing.x;
		if (rowRight - rightWidth >= nextLeft) ui::SameLineAt(rowRight - rightWidth);

		if (ui::ActionButton("Cancel") || ui::PopupEscapePressed(hadChild)) ImGui::CloseCurrentPopup();
		ImGui::SameLine();
		if (ui::ActionButton("Use automatic")) {
			ResetChosenDevices();
			ImGui::CloseCurrentPopup();
		}
		if (hasUndo) {
			ImGui::SameLine();
			if (ui::ActionButton("Undo detection")) {
				AutoDetectController::Get().Undo();
				ImGui::CloseCurrentPopup();
			}
		}
		ImGui::SameLine();
		if (ui::ActionButton("Use devices", ui::ActionKind::Primary)) {
			UseChosenDevices();
			ImGui::CloseCurrentPopup();
		}
		ImGui::EndPopup();
	}

	void DrawDevicesCard(const DeviceSelection& selection, bool headset)
	{
		const char* referenceRole = headset ? "Headset" : "Reference";
		const char* referenceIcon = headset ? ICON_MI_VISIBILITY : ICON_MI_MY_LOCATION;
		ui::BeginPanel("Calibration devices");
		ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ui::kSectionGap * 0.75f, 0.0f));
		if (ImGui::BeginTable("Device pair", 2,
		                      ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX | ImGuiTableFlags_BordersInnerV)) {
			ui::NextSectionColumn();
			DrawDeviceTile(referenceRole, referenceIcon, selection.referenceStandby, selection.referenceID);
			ui::NextSectionColumn();
			DrawDeviceTile("Tracker", ICON_MI_SENSORS, selection.targetStandby, selection.targetID);
			ImGui::EndTable();
		}
		ImGui::PopStyleVar();
		ui::EndPanel();
	}

	struct StatusDisplay
	{
		const char* text = "";
		ui::NoteTone tone = ui::NoteTone::Info;
	};

	StatusDisplay BuildStatus(const DeviceSelection& selection, bool oneShot, bool continuous, bool headLock, bool headset)
	{
		const bool running = oneShot || continuous;
		if (DriverConflictCtx.fixQueued) return {"Restart SteamVR to finish driver repair.", ui::NoteTone::Pending};
		if (DriverConflictCtx.report.tier == spacecal::ConflictTier::Blocking)
			return {"Wrong Space Calibrator driver loaded.", ui::NoteTone::Error};
		if (!running && DriverConflictCtx.report.tier == spacecal::ConflictTier::Warning && !DriverConflictCtx.dismissed)
			return {"Second Space Calibrator driver detected.", ui::NoteTone::Pending};
		if (VRSess.driverNotLoaded) return {"Enable the Space Calibrator add-on in SteamVR.", ui::NoteTone::Error};
		if (VRSess.state == VRConnectionState::Disconnected) return {"Start SteamVR to calibrate.", ui::NoteTone::Error};
		if (VRSess.state != VRConnectionState::Connected) return {"Connecting to SteamVR...", ui::NoteTone::Pending};
		if (!CalCtx.failureReason.empty()) {
			if (CalCtx.failureReason == kFailureSamplesMismatch)
				return {"Samples didn't match.\nHold devices together and try again.", ui::NoteTone::Error};
			if (CalCtx.failureReason == kFailureReferenceNotTracking)
				return {headset ? "Headset isn't tracking. Check tracking, then retry."
				                : "Reference device isn't tracking. Check tracking, then retry.",
				        ui::NoteTone::Error};
			if (CalCtx.failureReason == kFailureTargetNotTracking)
				return {"Tracker isn't tracking. Check tracking, then retry.", ui::NoteTone::Error};
			if (CalCtx.failureReason == kFailureReferenceNoPairs)
				return {headset ? "No poses from headset. Try again." : "No poses from reference device. Try again.", ui::NoteTone::Error};
			if (CalCtx.failureReason == kFailureReferenceLate)
				return {"Reference poses arrived late. Check connection, then retry.", ui::NoteTone::Error};
			if (CalCtx.failureReason == kFailureTargetLate)
				return {"Tracker poses arrived late. Check connection, then retry.", ui::NoteTone::Error};
			if (CalCtx.failureReason == kFailurePairTiming) return {"Device poses arrived too far apart. Try again.", ui::NoteTone::Error};
			return {CalCtx.failureReason.c_str(), ui::NoteTone::Error};
		}
		if (selection.referenceID < 0)
			return {headset ? "Connect or choose a headset." : "Connect or choose a reference device.", ui::NoteTone::Info};
		if (selection.targetID < 0) {
			if (!selection.targetStandby.serial.empty()) return {"Waiting for your tracker.", ui::NoteTone::Pending};
			if (AutoDetectController::Get().Active()) return {"Turn and tilt to find your tracker.", ui::NoteTone::Pending};
			return {"Connect or choose a tracker.", ui::NoteTone::Info};
		}
		if (continuous) {
			const auto report = GetHeadLockReport();
			if (headLock || report.stage == spacecal::HeadLockStage::Handback) {
				const auto hl = spacecal::HeadLockStatusFor(report, true);
				static std::string headLockText;
				headLockText = hl.text;
				return {headLockText.empty() ? "Learning mount." : headLockText.c_str(),
				        hl.tone == spacecal::HeadLockStatusTone::Ok ? ui::NoteTone::Ok : ui::NoteTone::Pending};
			}
		}
		if (running && !IsTracking(selection.referenceID))
			return {headset ? "Waiting for headset tracking." : "Waiting for reference device tracking.", ui::NoteTone::Pending};
		if (running && !IsTracking(selection.targetID)) return {"Waiting for tracker tracking.", ui::NoteTone::Pending};
		if (continuous) {
			if (CalCtx.hasAppliedCalibrationResult) return {"Continuous calibration active.", ui::NoteTone::Ok};
			if (!CalCtx.activeBlocker.empty()) return {CalCtx.activeBlocker.c_str(), ui::NoteTone::Pending};
			return {"Turn and tilt with the devices together.", ui::NoteTone::Pending};
		}
		if (oneShot) {
			if (!CalCtx.activeBlocker.empty()) return {CalCtx.activeBlocker.c_str(), ui::NoteTone::Pending};
			return {"Hold the devices together. Turn and tilt.", ui::NoteTone::Pending};
		}
		if (CalCtx.calibrationSaved) return {"Calibration saved.", ui::NoteTone::Ok};
		return {"Ready to calibrate.", ui::NoteTone::Info};
	}

	float CalibrationStatusHeight(float width)
	{
		static float cachedWidth = -1.0f;
		static const ImFont* cachedFont = nullptr;
		static float cachedFontSize = -1.0f;
		static float cachedHeight = 0.0f;
		const ImFont* font = ImGui::GetFont();
		const float fontSize = ImGui::GetFontSize();
		if (cachedWidth == width && cachedFont == font && cachedFontSize == fontSize) {
			return cachedHeight;
		}
		float height = ImGui::GetTextLineHeight() * 2.0f;
		for (const char* text :
		     {kFailureReferenceNotTracking, kFailureReferenceNoPairs, kFailureReferenceLate, kFailureTargetLate, kFailurePairTiming,
		      "Samples didn't line up.\nHold the devices together. Turn and tilt.", "Turn and tilt on another axis."}) {
			height = std::max(height, ImGui::CalcTextSize(text, nullptr, false, width).y);
		}
		cachedWidth = width;
		cachedFont = font;
		cachedFontSize = fontSize;
		cachedHeight = height;
		return height;
	}

	float LatestDeterminateProgress()
	{
		for (auto it = CalCtx.messages.rbegin(); it != CalCtx.messages.rend(); ++it) {
			if (it->type == CalibrationContext::Message::Progress && it->target > 0) {
				return std::clamp(static_cast<float>(it->progress) / static_cast<float>(it->target), 0.0f, 1.0f);
			}
		}
		return -1.0f;
	}

	void DrawSegmentedMode(Mode& mode, bool busy)
	{
		const ui::Palette& p = ui::Colors();
		static const char* kModes[] = {"One-Shot", "Continuous", "Head-Lock"};
		static const char* kTips[] = {"Line up two devices once.", "Keep two tracking spaces aligned.",
		                              "Use a tracker mounted on the headset."};

		constexpr float kTrackPad = 4.0f;
		constexpr float kSegGap = 4.0f;
		const float avail = ImGui::GetContentRegionAvail().x;
		const float segWidth = std::floor(std::min(124.0f, std::max(72.0f, (avail - kTrackPad * 2.0f - kSegGap * 2.0f) / 3.0f)));
		const float trackWidth = segWidth * 3.0f + kSegGap * 2.0f + kTrackPad * 2.0f;
		const float trackHeight = ImGui::GetFrameHeight() + kTrackPad * 2.0f;

		ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(kTrackPad, kTrackPad));
		ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 6.0f);
		ImGui::PushStyleColor(ImGuiCol_ChildBg, p.bgSunken);
		ImGui::BeginChild("ModeSegmentedTrack", ImVec2(trackWidth, trackHeight), ImGuiChildFlags_Borders,
		                  ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
		ImGui::PopStyleColor();
		ImGui::PopStyleVar(2);

		ui::BeginDisabledLook(busy);
		for (int index = 0; index < 3; ++index) {
			if (index) ImGui::SameLine(0.0f, kSegGap);
			const bool active = mode == static_cast<Mode>(index);
			ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, active ? 1.0f : 0.0f);
			ImGui::PushStyleColor(ImGuiCol_Button, active ? p.bgSurfaceRaised : ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
			ImGui::PushStyleColor(ImGuiCol_ButtonHovered, active ? p.bgControlHover : p.bgControl);
			ImGui::PushStyleColor(ImGuiCol_ButtonActive, active ? p.bgControlActive : p.bgControlHover);
			ImGui::PushStyleColor(ImGuiCol_Border, active ? p.accentBright : p.borderSubtle);
			ImGui::PushStyleColor(ImGuiCol_Text, active ? p.textPrimary : (busy ? p.textDisabled : p.textMuted));
			if (ImGui::Button(kModes[index], ImVec2(segWidth, 0.0f))) mode = static_cast<Mode>(index);
			ImGui::PopStyleColor(5);
			ImGui::PopStyleVar();
			ui::Tooltip(kTips[index], ImGuiHoveredFlags_AllowWhenDisabled);
		}
		ui::EndDisabledLook();

		ImGui::PushStyleColor(ImGuiCol_Border, p.borderSubtle);
		ImGui::EndChild();
		ImGui::PopStyleColor();
	}

	void DrawCalibrationStatus(const DeviceSelection& selection, bool oneShot, bool continuous, bool headLock, bool headset)
	{
		const StatusDisplay status = BuildStatus(selection, oneShot, continuous, headLock, headset);
		const float wrapWidth = std::max(1.0f, ImGui::GetContentRegionAvail().x - ui::kSectionGap * 2.0f);
		const float textHeight = CalibrationStatusHeight(wrapWidth);
		const float reserved = textHeight + ImGui::GetStyle().ItemSpacing.y + kProgressHeight;

		if (ui::BeginNote("Calibration status", status.tone, reserved)) {
			const float textTop = ImGui::GetCursorPosY();
			if (status.tone == ui::NoteTone::Error) ImGui::PushStyleColor(ImGuiCol_Text, ui::StatusColor(ui::NoteTone::Error));
			ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + wrapWidth);
			ImGui::TextUnformatted(status.text);
			ImGui::PopTextWrapPos();
			if (status.tone == ui::NoteTone::Error) ImGui::PopStyleColor();

			ImGui::SetCursorPosY(textTop + textHeight + ImGui::GetStyle().ItemSpacing.y);
			const bool detecting = selection.targetID < 0 && selection.targetStandby.serial.empty() && AutoDetectController::Get().Active();
			const bool working = oneShot || (continuous && !CalCtx.hasAppliedCalibrationResult && selection.targetID >= 0);
			if (oneShot) {
				const float determinate = LatestDeterminateProgress();
				const float fraction = determinate >= 0.0f ? determinate : -static_cast<float>(ImGui::GetTime());
				ImGui::ProgressBar(fraction, ImVec2(-FLT_MIN, kProgressHeight), "");
			}
			else if (detecting || working) {
				ImGui::ProgressBar(-static_cast<float>(ImGui::GetTime()), ImVec2(-FLT_MIN, kProgressHeight), "");
			}
			else {
				ImGui::Dummy(ImVec2(1.0f, kProgressHeight));
			}
			ui::EndNote();
		}
	}

	void DrawAlignmentSummaryCard(bool busy)
	{
		ui::BeginPanel("Active alignment");
		if (CalCtx.validProfile) {
			const float editWidth = ImGui::CalcTextSize("Edit").x + ImGui::GetStyle().FramePadding.x * 2.0f;
			const float avail = ImGui::GetContentRegionAvail().x;
			const float rowRight = ImGui::GetCursorScreenPos().x + avail;
			const auto& refSystem =
			    CalCtx.hasSelectionBeforeCommit ? CalCtx.selectionBeforeCommit.referenceTrackingSystem : CalCtx.referenceTrackingSystem;
			const auto& targetSystem =
			    CalCtx.hasSelectionBeforeCommit ? CalCtx.selectionBeforeCommit.targetTrackingSystem : CalCtx.targetTrackingSystem;
			const bool active = CalCtx.enabled;
			char summary[192] = {};
			std::snprintf(summary, sizeof summary, "%s: %s -> %s", active ? "Active" : "Saved (inactive)",
			              GetPrettyTrackingSystemName(refSystem), GetPrettyTrackingSystemName(targetSystem));

			ImGui::AlignTextToFramePadding();
			ImGui::TextColored(ui::StatusColor(active ? ui::NoteTone::Ok : ui::NoteTone::Info), "%s",
			                   active ? ICON_MI_CHECK : ICON_MI_INFO);
			ImGui::SameLine(0.0f, 8.0f);
			ui::TextFit(summary, std::max(1.0f, avail - editWidth - 32.0f));

			ui::SameLineAt(rowRight - editWidth);
			ui::BeginDisabledLook(busy);
			if (ui::ActionButton("Edit")) {
				OpenSavedCalibrationEditor();
			}
			ui::EndDisabledLook();

			const spacecal::CalibrationUncertainty uncertainty = GetCalibrationUncertainty();
			const std::string uncertaintyText = spacecal::FormatCalibrationUncertainty(uncertainty);
			if (!uncertaintyText.empty()) {
				ImGui::PushFont(ui::fontSmall);
				ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
				ui::TextFit(uncertaintyText.c_str(), avail);
				ImGui::PopStyleColor();
				ImGui::PopFont();
				ui::Tooltip("Per-axis 1-sigma rotation (X/Y/Z deg), position (X/Y/Z mm), and mount observability.");
			}
		}
		else {
			ImGui::AlignTextToFramePadding();
			ImGui::TextDisabled("No saved calibration");
		}
		ui::EndPanel();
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
	if (running) {
		mode =
		    oneShot ? Mode::OneShot : (CalCtx.calibrationMode == spacecal::CalibrationMode::HeadLock ? Mode::HeadLock : Mode::Continuous);
	}
	const bool busy = running || CalCtx.state == CalibrationState::Editing;
	const bool blocked = DriverConflictCtx.report.tier == spacecal::ConflictTier::Blocking;
	const bool advisory = DriverConflictCtx.report.tier == spacecal::ConflictTier::Warning && !DriverConflictCtx.dismissed;
	const VRState& state = LoadVRState();
	const DeviceSelection selection = CalibrationDeviceSelection(state, mode == Mode::OneShot, running);
	const bool connected = VRSess.state == VRConnectionState::Connected;

	const float width = ImGui::GetContentRegionAvail().x;
	const float headerTop = ImGui::GetCursorPosY();
	const float buttonHeight = ImGui::GetFrameHeight();
	const float buttonWidth = ImGui::CalcTextSize("Choose devices").x + ImGui::GetStyle().FramePadding.x * 2.0f;
	const float headerRight = ImGui::GetCursorScreenPos().x + width;

	ui::TextHeading("Calibration", buttonHeight);
	ImGui::SetCursorPosY(headerTop);
	ui::SameLineAt(headerRight - std::ceil(buttonWidth));
	ui::BeginDisabledLook(busy || !connected);
	const bool choose = ui::ActionButton("Choose devices");
	ui::EndDisabledLook();
	if (choose) {
		BeginChooseDevices(selection);
		ImGui::OpenPopup("Choose devices");
	}
	ImGui::SetCursorPosY(headerTop + buttonHeight + ui::kSectionGap);

	const bool headset = selection.referenceID == vr::k_unTrackedDeviceIndex_Hmd || (selection.referenceID < 0 && mode != Mode::OneShot);
	DrawDevicesCard(selection, headset);
	ChooseDevicesDialog(state);

	ui::CardGap();

	ui::BeginPanel("Calibration controls");
	ui::SectionHeading("Calibration mode");
	DrawSegmentedMode(mode, busy);

	static const char* kModeSummaries[] = {
	    "Align two tracking spaces once.",
	    "Keep two tracking spaces aligned while playing.",
	    "Lock alignment with a headset-mounted tracker.",
	};
	ImGui::PushFont(ui::fontSmall);
	ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
	ui::TextFit(kModeSummaries[static_cast<int>(mode)], ImGui::GetContentRegionAvail().x);
	ImGui::PopStyleColor();
	ImGui::PopFont();

	ImGui::Spacing();
	DrawCalibrationStatus(selection, oneShot, continuous, mode == Mode::HeadLock, headset);
	ImGui::Spacing();

	const bool headsetRequired = mode == Mode::HeadLock && selection.referenceID != vr::k_unTrackedDeviceIndex_Hmd;
	const bool repair = blocked || advisory;
	const char* action = repair && !running             ? "Driver settings###Calibration action"
	                     : continuous                   ? "Stop calibration###Calibration action"
	                     : oneShot                      ? "Cancel###Calibration action"
	                     : CalCtx.failureReason.empty() ? "Start calibration###Calibration action"
	                                                    : "Try again###Calibration action";
	ui::BeginDisabledLook(!repair && !running &&
	                      (!connected || busy || selection.referenceID < 0 || selection.targetID < 0 || headsetRequired));
	if (ui::ActionButton(action, running ? ui::ActionKind::Secondary : ui::ActionKind::Primary, ImVec2(196.0f, 0.0f))) {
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

	ui::CardGap();

	DrawAlignmentSummaryCard(busy);
}
