#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/Widgets.h"
#include "Calibration.h"
#include "CalibrationMetrics.h"
#include "VRSession.h"
#include "Configuration.h"
#include "LegacyInstall.h"

#include <imgui/imgui.h>
#include "imgui_extensions.h"

#include <shellapi.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <string>

static bool AcceptValue(double& value, double candidate, bool positive)
{
	if (!std::isfinite(candidate) || (positive && candidate <= 0.0)) return false;
	value = candidate;
	return true;
}

static float LabelColumn(std::initializer_list<const char*> labels)
{
	float widest = 0.0f;
	for (const char* label : labels)
		widest = std::max(widest, ImGui::CalcTextSize(label).x);
	return widest + ImGui::GetStyle().ItemSpacing.x;
}

static bool DrawVectorElement(const char* label, float column, double& value, bool positive = false)
{
	ImGui::PushID(label);
	ImGui::AlignTextToFramePadding();
	ImGui::TextUnformatted(label);
	ImGui::SameLine(column);
	ImGui::SetNextItemWidth(128.0f);
	double edited = value;
	if (ImGui::InputDouble("##value", &edited, 0, 0, "%.4f")) AcceptValue(value, edited, positive);
	const bool commit = ImGui::IsItemDeactivatedAfterEdit();
	ImGui::PopID();
	return commit;
}

static void InputProfileValue(const char* label, double* value, double step, double stepFast, bool positive = false)
{
	double edited = *value;
	if (ImGui::InputDouble(label, &edited, step, stepFast, "%.8f")) {
		AcceptValue(*value, edited, positive);
	}
}

static bool DrawCleanupActions(bool hasLegacy, bool dismissible)
{
	static std::string error;
	const LegacyCleanupState state = PollLegacyCleanup();
	const char* status = "";
	switch (state) {
		case LegacyCleanupState::Queued: status = "Cleanup starts when SteamVR closes."; break;
		case LegacyCleanupState::Removed: status = "Old Space Calibrator files and entries removed."; break;
		case LegacyCleanupState::Failed: status = "Cleanup was incomplete. Try again."; break;
		default: status = "An old Space Calibrator install was found."; break;
	}
	ui::TextWrapped("%s", error.empty() ? status : error.c_str());
	if (hasLegacy && state != LegacyCleanupState::Removed) {
		ImGui::BeginDisabled(state == LegacyCleanupState::Queued);
		const char* button = state == LegacyCleanupState::Failed || !error.empty() ? "Retry cleanup" : "Remove old version";
		if (ImGui::Button(button, ImVec2(0.0f, 36.0f))) {
			error.clear();
			QueueLegacyUninstall(DetectLegacyInstalls(), error);
		}
		ImGui::EndDisabled();
		if (dismissible) ImGui::SameLine();
	}
	return dismissible && ImGui::Button(state == LegacyCleanupState::Removed ? "Done" : "Close", ImVec2(0.0f, 36.0f));
}

void DrawLegacyCleanupPopup()
{
	static bool dismissed = false;
	if (dismissed || !IsGithubVersionInstalled()) return;
	const ImVec2 screen = ImGui::GetIO().DisplaySize;
	ImGui::SetNextWindowPos(ImVec2(screen.x * 0.5f, screen.y * 0.5f), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2(std::min(550.0f, screen.x - 32.0f), 150.0f), ImGuiCond_Always);
	ImGui::OpenPopup("Old Space Calibrator install");
	if (ImGui::BeginPopupModal("Old Space Calibrator install", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize)) {
		if (DrawCleanupActions(true, true)) {
			dismissed = true;
			ImGui::CloseCurrentPopup();
		}
		ImGui::EndPopup();
	}
}

static void DrawLegacyInstallPanel(ImVec2 panelSize)
{
	static const LegacyInstallInfo info = DetectLegacyInstalls();
	if (!info.AnyRemovable() && !info.steamAppInstalled && PollLegacyCleanup() == LegacyCleanupState::Idle) return;
	ImGui::BeginGroupPanel("Old Space Calibrator versions", panelSize);
	if (info.AnyRemovable() || PollLegacyCleanup() != LegacyCleanupState::Idle) DrawCleanupActions(info.AnyRemovable(), false);
	if (info.steamAppInstalled) {
		if (ImGui::Button("Open Steam to uninstall")) {
			ShellExecuteW(nullptr, L"open", L"steam://uninstall/3368750", nullptr, nullptr, SW_SHOWNORMAL);
		}
	}
	ImGui::EndGroupPanel();
}

static void DrawSavedCalibration(ImVec2 panelSize)
{
	static Eigen::Vector3d rotation, translation;
	static double scale;
	const bool editing = CalCtx.state == CalibrationState::Editing;
	const bool idle = CalCtx.state == CalibrationState::None;
	const bool live = VRSess.state == VRConnectionState::Connected;
	ImGui::BeginGroupPanel("Saved calibration", panelSize);
	if (editing) {
		BuildProfileEditor();
		if (ImGui::Button("Save profile")) {
			SaveProfile(CalCtx);
			CalCtx.state = CalibrationState::None;
		}
		ImGui::SameLine();
		if (ImGui::Button("Cancel")) {
			CalCtx.calibratedRotation = rotation;
			CalCtx.calibratedTranslation = translation;
			CalCtx.calibratedScale = scale;
			CalCtx.state = CalibrationState::None;
			SaveProfile(CalCtx);
		}
	}
	else {
		ImGui::BeginDisabled(!idle || !CalCtx.validProfile);
		if (ImGui::Button("Edit calibration")) {
			rotation = CalCtx.calibratedRotation;
			translation = CalCtx.calibratedTranslation;
			scale = CalCtx.calibratedScale;
			CalCtx.state = CalibrationState::Editing;
		}
		ImGui::SameLine();
		if (ImGui::Button("Clear calibration")) ImGui::OpenPopup("Clear calibration?");
		ImGui::EndDisabled();
	}
	if (ui::ConfirmPopup("Clear calibration?", "Delete the saved calibration and its boundary?", "Clear calibration")) {
		CalCtx.Clear();
		SaveProfile(CalCtx);
	}
	ImGui::EndGroupPanel();

	ImGui::BeginGroupPanel("Chaperone bounds", panelSize);
	ImGui::BeginDisabled(!live);
	if (ImGui::Button("Copy bounds")) {
		LoadChaperoneBounds();
		SaveProfile(CalCtx);
	}
	ImGui::SameLine();
	ImGui::BeginDisabled(!CalCtx.chaperone.valid);
	if (ImGui::Button("Paste bounds")) ImGui::OpenPopup("Paste chaperone bounds?");
	ImGui::EndDisabled();
	ImGui::EndDisabled();
	if (CalCtx.chaperone.valid && ImGui::Checkbox("Restore saved bounds after reset", &CalCtx.chaperone.autoApply)) SaveProfile(CalCtx);
	if (ui::ConfirmPopup("Paste chaperone bounds?", "Replace the current SteamVR boundary?", "Paste bounds")) ApplyChaperoneBounds();
	ImGui::EndGroupPanel();
}

void CCal_DrawSettings()
{
	const ImVec2 panelSize{ImGui::GetWindowContentRegionWidth(), 0};
	bool save = false;

	DrawDriverConflictPanel();
	ImGui::BeginGroupPanel("Tracking", panelSize);
	save |= ImGui::Checkbox("Hide tracker during calibration", &CalCtx.quashTargetInContinuous);
	ui::Tooltip("Keeps the selected tracker out of games during Continuous or Head-Lock.");
	const float column = LabelColumn({"Offset X (m)", "Playspace scale"});
	save |= DrawVectorElement("Offset X (m)", column, CalCtx.continuousCalibrationOffset.x());
	save |= DrawVectorElement("Offset Y (m)", column, CalCtx.continuousCalibrationOffset.y());
	save |= DrawVectorElement("Offset Z (m)", column, CalCtx.continuousCalibrationOffset.z());
	save |= DrawVectorElement("Playspace scale", column, CalCtx.calibratedScale, true);
	if (ImGui::Button("Reset offsets and scale")) {
		CalCtx.continuousCalibrationOffset.setZero();
		CalCtx.calibratedScale = 1.0;
		save = true;
	}
	ImGui::EndGroupPanel();

	DrawSavedCalibration(panelSize);
	DrawUpdatesPanel(panelSize);
	DrawLegacyInstallPanel(panelSize);
	ImGui::BeginGroupPanel("Diagnostics", panelSize);
	ImGui::BeginDisabled(Metrics::LogsForcedOn());
	ImGui::Checkbox("Enable debug logs", &Metrics::enableLogs);
	ImGui::EndDisabled();
	if (Metrics::enableLogs && ImGui::Button("Mark logs")) Metrics::WriteLogAnnotation("MARK LOGS");
	if (Metrics::LogsForcedOn() && ImGui::Button("Force break calibration")) DebugApplyRandomOffset();
	ImGui::EndGroupPanel();
	DrawRawPosePanel(panelSize);

	if (ImGui::Button("Reset settings")) ImGui::OpenPopup("Reset settings?");
	if (ui::ConfirmPopup("Reset settings?", "Reset tracker offsets and smoothing?", "Reset settings")) {
		CalCtx.continuousCalibrationOffset.setZero();
		CalCtx.ResetSmoothingConfig();
		save = true;
		ApplySmoothingSettings();
	}
	if (save) SaveProfile(CalCtx);
}

struct ProfileField
{
	const char* id;
	const char* label;
	double* value;
	double step;
	double stepFast;
	bool positive;
};

static void DrawProfileFields(std::initializer_list<ProfileField> fields, int columns, float left, float cell)
{
	const float stride = cell + ImGui::GetStyle().ItemSpacing.x;
	const ProfileField* begin = fields.begin();
	for (const ProfileField* row = begin; row < fields.end(); row += columns) {
		const ProfileField* rowEnd = std::min(row + columns, fields.end());
		for (const ProfileField* field = row; field < rowEnd; ++field) {
			if (field != row) ui::SameLineAt(left + stride * (float)(field - row));
			ui::TextFit(field->label, cell);
		}
		for (const ProfileField* field = row; field < rowEnd; ++field) {
			if (field != row) ui::SameLineAt(left + stride * (float)(field - row));
			ImGui::SetNextItemWidth(cell);
			InputProfileValue(field->id, field->value, field->step, field->stepFast, field->positive);
		}
	}
}

void BuildProfileEditor()
{
	const ImGuiStyle& style = ImGui::GetStyle();
	const float avail = ImGui::GetContentRegionAvail().x;
	const float stepButtons = (ImGui::GetFrameHeight() + style.ItemInnerSpacing.x) * 2.0f;
	const float fieldWidth = ImGui::CalcTextSize("-0000.00000000").x + style.FramePadding.x * 2.0f + stepButtons;
	const int columns = ui::FittingColumns(3, fieldWidth, avail);
	const float cell = (avail - style.ItemSpacing.x * (float)(columns - 1)) / (float)columns;
	const float left = ImGui::GetCursorScreenPos().x;

	DrawProfileFields({{"##Yaw", "Yaw (degrees)", &CalCtx.calibratedRotation(1), 0.1, 1.0, false},
	                   {"##Pitch", "Pitch (degrees)", &CalCtx.calibratedRotation(2), 0.1, 1.0, false},
	                   {"##Roll", "Roll (degrees)", &CalCtx.calibratedRotation(0), 0.1, 1.0, false}},
	                  columns, left, cell);
	DrawProfileFields({{"##X", "X (cm)", &CalCtx.calibratedTranslation(0), 1.0, 10.0, false},
	                   {"##Y", "Y (cm)", &CalCtx.calibratedTranslation(1), 1.0, 10.0, false},
	                   {"##Z", "Z (cm)", &CalCtx.calibratedTranslation(2), 1.0, 10.0, false}},
	                  columns, left, cell);
}
