#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/Presentation.h"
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

static bool DrawNumberField(const char* label, float width, double& value, bool positive = false)
{
	ImGui::PushID(label);
	ImGui::SetNextItemWidth(width);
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
		case LegacyCleanupState::Removed: status = "Old files and entries removed."; break;
		case LegacyCleanupState::Failed: status = "Cleanup was incomplete. Try again."; break;
		default: status = "An old Space Calibrator install was found."; break;
	}
	ui::TextWrapped("%s", error.empty() ? status : error.c_str());
	if (hasLegacy && state != LegacyCleanupState::Removed) {
		ImGui::BeginDisabled(state == LegacyCleanupState::Queued);
		const char* button = state == LegacyCleanupState::Failed || !error.empty() ? "Retry cleanup" : "Remove old version";
		if (ImGui::Button(button)) {
			error.clear();
			QueueLegacyUninstall(DetectLegacyInstalls(), error);
		}
		ImGui::EndDisabled();
		if (dismissible) ImGui::SameLine();
	}
	return dismissible && (ImGui::Button(state == LegacyCleanupState::Removed ? "Done" : "Close") || ImGui::IsKeyPressed(ImGuiKey_Escape));
}

void DrawLegacyCleanupPopup()
{
	static bool dismissed = false;
	if (dismissed || !IsGithubVersionInstalled()) return;
	const ImVec2 screen = ImGui::GetIO().DisplaySize;
	ImGui::SetNextWindowPos(ImVec2(screen.x * 0.5f, screen.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2(std::min(416.0f, screen.x - 32.0f), 0.0f), ImGuiCond_Always);
	ImGui::OpenPopup("Old Space Calibrator install");
	if (ImGui::BeginPopupModal("Old Space Calibrator install", nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove)) {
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
	ImGui::BeginGroupPanel("Saved calibration", panelSize);
	if (editing) {
		const auto& style = ImGui::GetStyle();
		constexpr float saveWidth = 128.0f;
		constexpr float cancelWidth = 120.0f;
		const float buttonsWidth = saveWidth + style.ItemSpacing.x + cancelWidth;
		const float remaining = ImGui::GetContentRegionAvail().x - buttonsWidth;
		BuildProfileEditor();
		ImGui::SetCursorPosX(ImGui::GetCursorPosX() + std::max(0.0f, remaining));
		if (ImGui::Button("Save profile", ImVec2(saveWidth, 0.0f))) {
			SaveProfile(CalCtx);
			CalCtx.state = CalibrationState::None;
		}
		ImGui::SameLine();
		if (ImGui::Button("Cancel", ImVec2(cancelWidth, 0.0f))) {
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
		if (ImGui::Button("Clear")) ImGui::OpenPopup("Clear calibration?");
		ImGui::EndDisabled();
	}
	if (ui::ConfirmPopup("Clear calibration?", "Delete the saved calibration and its boundary?", "Clear calibration")) {
		CalCtx.Clear();
		SaveProfile(CalCtx);
	}
	ImGui::EndGroupPanel();
}

static void DrawBoundsControls(ImVec2 panelSize)
{
	const bool live = VRSess.state == VRConnectionState::Connected;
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
	if (CalCtx.chaperone.valid && ImGui::Checkbox("Restore bounds after reset", &CalCtx.chaperone.autoApply)) SaveProfile(CalCtx);
	if (ui::ConfirmPopup("Paste chaperone bounds?", "Replace the current SteamVR boundary?", "Paste bounds")) ApplyChaperoneBounds();
	ImGui::EndGroupPanel();
}

static bool DrawTrackingSettings(ImVec2 panelSize)
{
	ImGui::BeginGroupPanel("Tracking", panelSize);
	bool save = ImGui::Checkbox("Hide tracker during calibration", &CalCtx.quashTargetInContinuous);
	ui::Tooltip("Keeps the selected tracker out of games during Continuous or Head-Lock.");
	const char* axes[] = {"X offset, m", "Y offset, m", "Z offset, m"};
	const auto& style = ImGui::GetStyle();
	const float gap = style.ItemSpacing.x;
	const float width = ImGui::GetContentRegionAvail().x;
	const float fieldWidth = std::floor(std::min(120.0f, (width - gap * 2.0f) / 3.0f));
	const float left = ImGui::GetCursorScreenPos().x;
	ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(gap, 4.0f));
	for (int axis = 0; axis < 3; ++axis) {
		if (axis) ui::SameLineAt(left + axis * (fieldWidth + gap));
		ImGui::TextUnformatted(axes[axis]);
	}
	for (int axis = 0; axis < 3; ++axis) {
		if (axis) ui::SameLineAt(left + axis * (fieldWidth + gap));
		save |= DrawNumberField(axes[axis], fieldWidth, CalCtx.continuousCalibrationOffset[axis]);
	}
	ImGui::PopStyleVar();

	constexpr char scaleLabel[] = "Playspace scale";
	constexpr char resetLabel[] = "Reset###Reset offsets and scale";
	constexpr float scaleWidth = 96.0f;
	constexpr float fieldGap = 4.0f;
	const float resetWidth = ImGui::CalcTextSize(resetLabel, nullptr, true).x + style.FramePadding.x * 2.0f;
	const float resetLeft = left + fieldWidth * 3.0f + gap * 2.0f - resetWidth;
	ImGui::AlignTextToFramePadding();
	ImGui::TextUnformatted(scaleLabel);
	ImGui::SameLine(0.0f, fieldGap);
	save |= DrawNumberField(scaleLabel, scaleWidth, CalCtx.calibratedScale, true);
	if (resetLeft >= ImGui::GetItemRectMax().x + fieldGap) ui::SameLineAt(resetLeft);
	ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_FrameBg));
	if (ImGui::Button(resetLabel)) {
		CalCtx.continuousCalibrationOffset.setZero();
		CalCtx.calibratedScale = 1.0;
		save = true;
	}
	ImGui::PopStyleColor();
	ui::Tooltip("Reset the tracker offsets and playspace scale.");
	ImGui::EndGroupPanel();
	return save;
}

static bool DrawMaintenance()
{
	const char* resetLabel = "Reset settings";
	const float resetLeft = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(resetLabel).x -
	                        ImGui::GetStyle().FramePadding.x * 2.0f;
	ImGui::Separator();
	ImGui::BeginDisabled(Metrics::LogsForcedOn());
	ImGui::Checkbox("Enable debug logs", &Metrics::enableLogs);
	ImGui::EndDisabled();
	ImGui::SameLine(0.0f, ui::kSectionGap);
	const bool showPoses = ui::TreeNode("Show raw poses", ImGuiTreeNodeFlags_FramePadding | ImGuiTreeNodeFlags_NoTreePushOnOpen);
	const float afterPoses = ImGui::GetItemRectMax().x + ImGui::GetStyle().ItemInnerSpacing.x;
	ui::Tooltip("What each device's driver reports before smoothing or calibration offsets.");
	float next = afterPoses;
	if (Metrics::enableLogs) {
		ui::SameLineAt(afterPoses);
		if (ImGui::Button("Mark logs")) Metrics::WriteLogAnnotation("MARK LOGS");
		next = ImGui::GetItemRectMax().x + ImGui::GetStyle().ItemInnerSpacing.x;
	}

	bool save = false;
	if (resetLeft >= next) ui::SameLineAt(resetLeft);
	if (ImGui::Button(resetLabel)) ImGui::OpenPopup("Reset settings?");
	if (ui::ConfirmPopup("Reset settings?", "Reset tracker offsets and smoothing?", "Reset settings")) {
		CalCtx.continuousCalibrationOffset.setZero();
		CalCtx.ResetSmoothingConfig();
		save = true;
		ApplySmoothingSettings();
	}
	if (Metrics::LogsForcedOn() && ImGui::Button("Force break calibration")) DebugApplyRandomOffset();
	if (showPoses) DrawRawPoseTable();
	return save;
}

void CCal_DrawSettings()
{
	const ImVec2 panelSize(-1.0f, 0.0f);
	const bool editing = CalCtx.state == CalibrationState::Editing;
	const int columns = ImGui::GetContentRegionAvail().x >= 648.0f ? 2 : 1;
	bool save = false;
	DrawDriverConflictPanel();
	if (editing) DrawSavedCalibration(panelSize);

	ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ui::kSectionGap * 0.5f, 0.0f));
	if (ImGui::BeginTable("Settings sections", columns, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX)) {
		ImGui::TableNextColumn();
		save |= DrawTrackingSettings(panelSize);
		if (!editing) DrawSavedCalibration(panelSize);
		if (columns == 2) ImGui::TableNextColumn();
		DrawBoundsControls(panelSize);
		DrawUpdatesPanel(panelSize);
		ImGui::EndTable();
	}
	ImGui::PopStyleVar();
	save |= DrawMaintenance();
	DrawLegacyInstallPanel(panelSize);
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
	for (const ProfileField* row = fields.begin(); row < fields.end();) {
		const ProfileField* rowEnd = row + std::min<std::ptrdiff_t>(columns, fields.end() - row);
		for (const ProfileField* field = row; field < rowEnd; ++field) {
			if (field != row) ui::SameLineAt(left + stride * (float)(field - row));
			ui::TextFit(field->label, cell);
		}
		for (const ProfileField* field = row; field < rowEnd; ++field) {
			if (field != row) ui::SameLineAt(left + stride * (float)(field - row));
			ImGui::SetNextItemWidth(cell);
			InputProfileValue(field->id, field->value, field->step, field->stepFast, field->positive);
		}
		row = rowEnd;
	}
}

void BuildProfileEditor()
{
	const ImGuiStyle& style = ImGui::GetStyle();
	const float avail = ImGui::GetContentRegionAvail().x;
	const float stepButtons = (ImGui::GetFrameHeight() + style.ItemInnerSpacing.x) * 2.0f;
	const float fieldWidth = ImGui::CalcTextSize("-0000.00000000").x + style.FramePadding.x * 2.0f + stepButtons;
	const int columns = std::clamp(static_cast<int>((avail + style.ItemSpacing.x) / (fieldWidth + style.ItemSpacing.x)), 1, 3);
	const float cell = (avail - style.ItemSpacing.x * (float)(columns - 1)) / (float)columns;
	const float left = ImGui::GetCursorScreenPos().x;

	const ProfileField yaw{"##Yaw", "Yaw (degrees)", &CalCtx.calibratedRotation(1), 0.1, 1.0, false};
	const ProfileField pitch{"##Pitch", "Pitch (degrees)", &CalCtx.calibratedRotation(2), 0.1, 1.0, false};
	const ProfileField roll{"##Roll", "Roll (degrees)", &CalCtx.calibratedRotation(0), 0.1, 1.0, false};
	const ProfileField translationX{"##X", "X (cm)", &CalCtx.calibratedTranslation(0), 1.0, 10.0, false};
	const ProfileField translationY{"##Y", "Y (cm)", &CalCtx.calibratedTranslation(1), 1.0, 10.0, false};
	const ProfileField translationZ{"##Z", "Z (cm)", &CalCtx.calibratedTranslation(2), 1.0, 10.0, false};
	DrawProfileFields(columns == 2 ? std::initializer_list<ProfileField>{yaw, translationX, pitch, translationY, roll, translationZ}
	                               : std::initializer_list<ProfileField>{yaw, pitch, roll, translationX, translationY, translationZ},
	                  columns, left, cell);
}
