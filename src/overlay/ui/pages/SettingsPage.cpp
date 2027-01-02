#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/Presentation.h"
#include "ui/Sidebar.h"
#include "ui/Style.h"
#include "ui/Widgets.h"
#include "Calibration.h"
#include "CalibrationMetrics.h"
#include "VRSession.h"
#include "Configuration.h"
#include "LegacyInstall.h"

#include <imgui/imgui.h>

#include <shellapi.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <string>

namespace {

	bool pendingOpenEditCalibration = false;
	Eigen::Vector3d editBackupRotation = Eigen::Vector3d::Zero();
	Eigen::Vector3d editBackupTranslation = Eigen::Vector3d::Zero();
	double editBackupScale = 1.0;

	bool AcceptValue(double& value, double candidate, bool positive)
	{
		if (!std::isfinite(candidate) || (positive && candidate <= 0.0)) return false;
		value = candidate;
		return true;
	}

	bool DrawNumberField(const char* label, float width, double& value, bool positive = false)
	{
		ImGui::PushID(label);
		ImGui::SetNextItemWidth(width);
		double edited = value;
		if (ImGui::InputDouble("##value", &edited, 0, 0, "%.4f")) AcceptValue(value, edited, positive);
		const bool commit = ImGui::IsItemDeactivatedAfterEdit();
		ImGui::PopID();
		return commit;
	}

	void InputProfileValue(const char* label, double* value, double step, double stepFast, bool positive = false)
	{
		double edited = *value;
		if (ImGui::InputDouble(label, &edited, step, stepFast, "%.4f")) {
			AcceptValue(*value, edited, positive);
		}
	}

	bool DrawCleanupActions(bool hasLegacy, bool dismissible, bool hadActiveChild = false)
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
			if (ui::ActionButton(button, ui::ActionKind::Destructive)) {
				error.clear();
				QueueLegacyUninstall(DetectLegacyInstalls(), error);
			}
			ImGui::EndDisabled();
			if (dismissible) ImGui::SameLine();
		}
		return dismissible &&
		       (ui::ActionButton(state == LegacyCleanupState::Removed ? "Done" : "Close") || ui::PopupEscapePressed(hadActiveChild));
	}

	void DrawLegacyInstallPanel()
	{
		static const LegacyInstallInfo info = DetectLegacyInstalls();
		if (!info.AnyRemovable() && !info.steamAppInstalled && PollLegacyCleanup() == LegacyCleanupState::Idle) return;
		ui::CardGap();
		ui::BeginPanel("Legacy install card");
		ui::SectionHeading("Old installations");
		if (info.AnyRemovable() || PollLegacyCleanup() != LegacyCleanupState::Idle) DrawCleanupActions(info.AnyRemovable(), false);
		if (info.steamAppInstalled) {
			if (ui::ActionButton("Open Steam to uninstall")) {
				ShellExecuteW(nullptr, L"open", L"steam://uninstall/3368750", nullptr, nullptr, SW_SHOWNORMAL);
			}
		}
		ui::EndPanel();
	}

	void DrawSavedCalibration(bool& openEditCalibration, bool& openClearCalibration)
	{
		const bool idle = CalCtx.state == CalibrationState::None;
		ui::SectionHeading("Saved calibration");

		if (pendingOpenEditCalibration) {
			pendingOpenEditCalibration = false;
			if (CalCtx.validProfile && idle) {
				openEditCalibration = true;
			}
		}

		if (!CalCtx.validProfile) {
			ImGui::TextDisabled("No calibration saved.");
		}
		else {
			const ImGuiStyle& style = ImGui::GetStyle();
			const float editW = ImGui::CalcTextSize("Edit calibration").x + style.FramePadding.x * 2.0f;
			const float clearW = ImGui::CalcTextSize("Clear calibration").x + style.FramePadding.x * 2.0f;
			const bool sameRow = (editW + style.ItemSpacing.x + clearW) <= ImGui::GetContentRegionAvail().x;

			ImGui::TextColored(ui::StatusColor(ui::NoteTone::Ok), "Active");
			ui::BeginDisabledLook(!idle);
			if (ui::ActionButton("Edit calibration")) openEditCalibration = true;
			if (sameRow) ImGui::SameLine();
			if (ui::ActionButton("Clear calibration")) openClearCalibration = true;
			ui::EndDisabledLook();
		}
	}

	void DrawBoundsControls(bool& openPasteBounds)
	{
		const bool live = VRSess.state == VRConnectionState::Connected;
		ui::SectionHeading("Play area bounds");
		ui::BeginDisabledLook(!live);
		if (ui::ActionButton("Copy bounds")) {
			LoadChaperoneBounds();
			SaveProfile(CalCtx);
		}
		ImGui::SameLine();
		ui::BeginDisabledLook(!CalCtx.chaperone.valid);
		if (ui::ActionButton("Paste bounds")) openPasteBounds = true;
		ui::EndDisabledLook();
		ui::EndDisabledLook();
		if (CalCtx.chaperone.valid) {
			if (ImGui::Checkbox("Restore bounds after reset", &CalCtx.chaperone.autoApply)) SaveProfile(CalCtx);
		}
		else {
			ImGui::TextDisabled("%s", live ? "No bounds copied." : "Start SteamVR to copy bounds.");
		}
	}

	bool DrawTrackingSettings()
	{
		ui::SectionHeading("Tracking");
		bool save = ImGui::Checkbox("Hide tracker during calibration", &CalCtx.quashTargetInContinuous);
		ui::Tooltip("Keeps the selected tracker out of games during Continuous or Head-Lock.");

		if (ui::TreeNode("Playspace overrides", ImGuiTreeNodeFlags_FramePadding)) {
			const char* axes[] = {"X offset (m)", "Y offset (m)", "Z offset (m)"};
			const ImGuiStyle& style = ImGui::GetStyle();
			const float gap = style.ItemSpacing.x;
			const float width = ImGui::GetContentRegionAvail().x;
			const float fieldWidth = std::floor(std::min(116.0f, std::max(64.0f, (width - gap * 2.0f) / 3.0f)));
			const float left = ImGui::GetCursorScreenPos().x;
			ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(gap, 4.0f));
			for (int axis = 0; axis < 3; ++axis) {
				if (axis) ui::SameLineAt(left + axis * (fieldWidth + gap));
				ImGui::PushFont(ui::fontSmall);
				ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
				ImGui::TextUnformatted(axes[axis]);
				ImGui::PopStyleColor();
				ImGui::PopFont();
			}
			for (int axis = 0; axis < 3; ++axis) {
				if (axis) ui::SameLineAt(left + axis * (fieldWidth + gap));
				save |= DrawNumberField(axes[axis], fieldWidth, CalCtx.continuousCalibrationOffset[axis]);
			}
			ImGui::PopStyleVar();

			ImGui::AlignTextToFramePadding();
			ImGui::TextUnformatted("Playspace scale");
			ImGui::SameLine();
			save |= DrawNumberField("Playspace scale", 96.0f, CalCtx.calibratedScale, true);
			ui::Tooltip("Playspace scale. 1.0 keeps the original size.");
			ImGui::TreePop();
		}
		return save;
	}

	bool DrawMaintenanceCard()
	{
		bool save = false;
		ui::BeginPanel("Diagnostics card");
		ui::SectionHeading("Diagnostics & Maintenance");

		const char* resetLabel = "Reset offsets & smoothing###Reset settings";

		ImGui::BeginDisabled(Metrics::LogsForcedOn());
		ImGui::Checkbox("Debug logs", &Metrics::enableLogs);
		ImGui::EndDisabled();

		if (Metrics::enableLogs) {
			ImGui::SameLine();
			if (ui::ActionButton("Mark logs")) Metrics::WriteLogAnnotation("MARK LOGS");
		}

		ImGui::SameLine(0.0f, ui::kSectionGap);
		if (ui::ActionButton(resetLabel)) ImGui::OpenPopup("Reset settings?");
		ui::Tooltip("Resets playspace offsets, scale, and all smoothing settings.");

		if (ui::ConfirmPopup("Reset settings?", "Reset playspace offsets, scale, and smoothing?", "Reset all",
		                     ui::ActionKind::Destructive)) {
			CalCtx.continuousCalibrationOffset.setZero();
			CalCtx.calibratedScale = 1.0;
			CalCtx.ResetSmoothingConfig();
			save = true;
			ApplySmoothingSettings();
		}

		if (Metrics::LogsForcedOn()) {
			ImGui::SameLine();
			if (ui::ActionButton("Force break calibration")) DebugApplyRandomOffset();
		}

		const bool showPoses = ui::TreeNode("Show raw poses", ImGuiTreeNodeFlags_FramePadding | ImGuiTreeNodeFlags_NoTreePushOnOpen);
		ui::Tooltip("What each device's driver reports before smoothing or calibration offsets.");

		if (showPoses) {
			ImGui::Spacing();
			DrawRawPoseTable();
		}
		ui::EndPanel();
		return save;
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

	void DrawProfileFields(std::initializer_list<ProfileField> fields, int columns, float left, float cell)
	{
		const float stride = cell + ImGui::GetStyle().ItemSpacing.x;
		for (const ProfileField* row = fields.begin(); row < fields.end();) {
			const ProfileField* rowEnd = row + std::min<std::ptrdiff_t>(columns, fields.end() - row);
			for (const ProfileField* field = row; field < rowEnd; ++field) {
				if (field != row) ui::SameLineAt(left + stride * static_cast<float>(field - row));
				ImGui::PushFont(ui::fontSmall);
				ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
				ui::TextFit(field->label, cell);
				ImGui::PopStyleColor();
				ImGui::PopFont();
			}
			for (const ProfileField* field = row; field < rowEnd; ++field) {
				if (field != row) ui::SameLineAt(left + stride * static_cast<float>(field - row));
				ImGui::SetNextItemWidth(cell);
				InputProfileValue(field->id, field->value, field->step, field->stepFast, field->positive);
			}
			ImGui::Spacing();
			row = rowEnd;
		}
	}

}

void OpenSavedCalibrationEditor()
{
	ui::SetPage(ui::Page::Settings);
	pendingOpenEditCalibration = true;
}

void DrawLegacyCleanupPopup()
{
	static bool dismissed = false;
	static bool opened = false;
	if (dismissed || !IsGithubVersionInstalled()) {
		opened = false;
		return;
	}
	if (!opened && !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel)) {
		ImGui::OpenPopup("Old Space Calibrator install");
		opened = true;
	}
	if (!ImGui::IsPopupOpen("Old Space Calibrator install")) return;
	const ImVec2 screen = ImGui::GetIO().DisplaySize;
	ImGui::SetNextWindowPos(ImVec2(screen.x * 0.5f, screen.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2(std::max(1.0f, std::min(416.0f, screen.x - 32.0f)), 0.0f), ImGuiCond_Always);
	if (ImGui::BeginPopupModal("Old Space Calibrator install", nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove)) {
		const bool hadChild = ui::PopupHasActiveChild();
		if (DrawCleanupActions(true, true, hadChild)) {
			dismissed = true;
			opened = false;
			ImGui::CloseCurrentPopup();
		}
		ImGui::EndPopup();
	}
}

void CCal_DrawSettings()
{
	ui::TextHeading("Settings");
	bool save = false;
	bool openEditCalibration = false;
	bool openClearCalibration = false;
	bool openPasteBounds = false;
	DrawDriverConflictPanel();

	const float avail = ImGui::GetContentRegionAvail().x;
	const int columns = avail >= 600.0f ? 2 : 1;

	static int lastColumns = 0;
	static float leftIntrinsic = 0.0f;
	static float rightIntrinsic = 0.0f;
	if (lastColumns != columns) {
		lastColumns = columns;
		leftIntrinsic = 0.0f;
		rightIntrinsic = 0.0f;
	}
	const float matchedHeight = columns == 2 ? std::max(leftIntrinsic, rightIntrinsic) : 0.0f;

	if (columns == 2) {
		const float cardWidth = std::floor((avail - ui::kSectionGap) * 0.5f);
		ui::BeginPanel("Tracking card", cardWidth, matchedHeight);
		save |= DrawTrackingSettings();
		ui::Hairline();
		DrawSavedCalibration(openEditCalibration, openClearCalibration);
		leftIntrinsic = std::max(0.0f, ImGui::GetCursorPosY() - ImGui::GetStyle().ItemSpacing.y + ui::kPanelPaddingY);
		ui::EndPanel();

		ImGui::SameLine(0.0f, ui::kSectionGap);

		ui::BeginPanel("Bounds and updates card", avail - cardWidth - ui::kSectionGap, matchedHeight);
		DrawBoundsControls(openPasteBounds);
		ui::Hairline();
		DrawUpdatesPanel();
		rightIntrinsic = std::max(0.0f, ImGui::GetCursorPosY() - ImGui::GetStyle().ItemSpacing.y + ui::kPanelPaddingY);
		ui::EndPanel();
	}
	else if (avail >= 480.0f) {
		ui::BeginPanel("Tracking card");
		ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ui::kSectionGap * 0.75f, 0.0f));
		if (ImGui::BeginTable("TrackingSplit", 2, ImGuiTableFlags_NoPadOuterX | ImGuiTableFlags_BordersInnerV)) {
			ImGui::TableSetupColumn("Tracking", ImGuiTableColumnFlags_WidthFixed, 268.0f);
			ImGui::TableSetupColumn("Saved", ImGuiTableColumnFlags_WidthStretch);
			ui::NextSectionColumn();
			save |= DrawTrackingSettings();
			ui::NextSectionColumn();
			DrawSavedCalibration(openEditCalibration, openClearCalibration);
			ImGui::EndTable();
		}
		ImGui::PopStyleVar();
		ui::EndPanel();

		ui::CardGap();

		ui::BeginPanel("Bounds and updates card");
		ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ui::kSectionGap * 0.75f, 0.0f));
		if (ImGui::BeginTable("BoundsSplit", 2, ImGuiTableFlags_NoPadOuterX | ImGuiTableFlags_BordersInnerV)) {
			ImGui::TableSetupColumn("Bounds", ImGuiTableColumnFlags_WidthFixed, 244.0f);
			ImGui::TableSetupColumn("Updates", ImGuiTableColumnFlags_WidthStretch);
			ui::NextSectionColumn();
			DrawBoundsControls(openPasteBounds);
			ui::NextSectionColumn();
			DrawUpdatesPanel();
			ImGui::EndTable();
		}
		ImGui::PopStyleVar();
		ui::EndPanel();
	}
	else {
		ui::BeginPanel("Tracking card");
		save |= DrawTrackingSettings();
		ui::Hairline();
		DrawSavedCalibration(openEditCalibration, openClearCalibration);
		ui::EndPanel();

		ui::CardGap();

		ui::BeginPanel("Bounds and updates card");
		DrawBoundsControls(openPasteBounds);
		ui::Hairline();
		DrawUpdatesPanel();
		ui::EndPanel();
	}

	ui::CardGap();
	save |= DrawMaintenanceCard();
	DrawLegacyInstallPanel();

	if (openClearCalibration) ImGui::OpenPopup("Clear calibration?");
	if (ui::ConfirmPopup("Clear calibration?", "Delete the saved calibration and its boundary?", "Clear calibration",
	                     ui::ActionKind::Destructive)) {
		CalCtx.Clear();
		SaveProfile(CalCtx);
		ScanAndApplyProfile(CalCtx);
	}

	if (openPasteBounds) ImGui::OpenPopup("Paste chaperone bounds?");
	if (ui::ConfirmPopup("Paste chaperone bounds?", "Replace the current SteamVR boundary?", "Paste bounds", ui::ActionKind::Destructive)) {
		ApplyChaperoneBounds();
	}

	bool openedEditThisFrame = false;
	if (openEditCalibration && CalCtx.validProfile && CalCtx.state == CalibrationState::None) {
		editBackupRotation = CalCtx.calibratedRotation;
		editBackupTranslation = CalCtx.calibratedTranslation;
		editBackupScale = CalCtx.calibratedScale;
		CalCtx.state = CalibrationState::Editing;
		ImGui::OpenPopup("Edit saved calibration");
		openedEditThisFrame = true;
	}

	const ImGuiIO& io = ImGui::GetIO();
	ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x * 0.5f, io.DisplaySize.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2(std::max(1.0f, std::min(680.0f, io.DisplaySize.x - 48.0f)), 0.0f), ImGuiCond_Always);
	const ImGuiWindowFlags editFlags =
	    ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse;
	if (ImGui::BeginPopupModal("Edit saved calibration", nullptr, editFlags)) {
		const bool hadChild = ui::PopupHasActiveChild();
		BuildProfileEditor();
		ImGui::Spacing();
		ImGui::Separator();
		ImGui::Spacing();
		if (ui::ActionButton("Save profile", ui::ActionKind::Primary)) {
			SaveProfile(CalCtx);
			CalCtx.state = CalibrationState::None;
			ScanAndApplyProfile(CalCtx);
			ImGui::CloseCurrentPopup();
		}
		ImGui::SameLine();
		if (ui::ActionButton("Cancel") || ui::PopupEscapePressed(hadChild)) {
			CalCtx.calibratedRotation = editBackupRotation;
			CalCtx.calibratedTranslation = editBackupTranslation;
			CalCtx.calibratedScale = editBackupScale;
			CalCtx.state = CalibrationState::None;
			SaveProfile(CalCtx);
			ScanAndApplyProfile(CalCtx);
			ImGui::CloseCurrentPopup();
		}
		ImGui::EndPopup();
	}

	if (CalCtx.state == CalibrationState::Editing && !openedEditThisFrame && !ImGui::IsPopupOpen("Edit saved calibration")) {
		CalCtx.calibratedRotation = editBackupRotation;
		CalCtx.calibratedTranslation = editBackupTranslation;
		CalCtx.calibratedScale = editBackupScale;
		CalCtx.state = CalibrationState::None;
		SaveProfile(CalCtx);
		ScanAndApplyProfile(CalCtx);
	}

	if (save) SaveProfile(CalCtx);
}

void BuildProfileEditor()
{
	const ImGuiStyle& style = ImGui::GetStyle();
	const float avail = ImGui::GetContentRegionAvail().x;
	const float stepButtons = (ImGui::GetFrameHeight() + style.ItemInnerSpacing.x) * 2.0f;
	const float fieldWidth = ImGui::CalcTextSize("-0000.0000").x + style.FramePadding.x * 2.0f + stepButtons;
	const int columns = std::clamp(static_cast<int>((avail + style.ItemSpacing.x) / (fieldWidth + style.ItemSpacing.x)), 1, 3);
	const float cell = std::floor((avail - style.ItemSpacing.x * static_cast<float>(columns - 1)) / static_cast<float>(columns));
	const float left = ImGui::GetCursorScreenPos().x;

	const ProfileField yaw{"##Yaw", "Yaw (degrees)", &CalCtx.calibratedRotation(1), 0.1, 1.0, false};
	const ProfileField pitch{"##Pitch", "Pitch (degrees)", &CalCtx.calibratedRotation(2), 0.1, 1.0, false};
	const ProfileField roll{"##Roll", "Roll (degrees)", &CalCtx.calibratedRotation(0), 0.1, 1.0, false};
	const ProfileField translationX{"##X", "X (cm)", &CalCtx.calibratedTranslation(0), 1.0, 10.0, false};
	const ProfileField translationY{"##Y", "Y (cm)", &CalCtx.calibratedTranslation(1), 1.0, 10.0, false};
	const ProfileField translationZ{"##Z", "Z (cm)", &CalCtx.calibratedTranslation(2), 1.0, 10.0, false};
	const ProfileField scaleField{"##Scale", "Playspace scale", &CalCtx.calibratedScale, 0.01, 0.1, true};

	DrawProfileFields(columns == 2
	                      ? std::initializer_list<ProfileField>{yaw, translationX, pitch, translationY, roll, translationZ, scaleField}
						  : std::initializer_list<ProfileField>{yaw, pitch, roll, translationX, translationY, translationZ, scaleField},
	                  columns, left, cell);
}
