#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/IconGlyphs.h"
#include "ui/Presentation.h"
#include "ui/Style.h"
#include "ui/Widgets.h"
#include "basestations/BaseStationsController.h"

#include <imgui/imgui.h>
#include <imgui/imgui_internal.h>

#include <openvr.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>

namespace {

	using namespace spacecal::basestations;

	constexpr float kChannelButtonSize = 36.0f;

	std::string nickEditKey;
	char nickBuffer[64] = {};

	struct PendingChannel
	{
		bool open = false;
		std::string serial;
		uint64_t address = 0;
		std::string text;
		uint8_t channel = 0;
	};
	PendingChannel pendingChannel;
	std::map<std::string, uint8_t> pendingFix;
	std::string pendingFixText;

	std::string StationName(const Station& station)
	{
		return station.nickname.empty() ? station.serial : station.nickname;
	}

	std::string ChannelMoveText(const Station& station, uint8_t channel)
	{
		std::string text = StationName(station) + " moves";
		if (station.channel >= 1 && station.channel <= 16) text += " from channel " + std::to_string(station.channel);
		return text + " to channel " + std::to_string(channel) + ".";
	}

	ImVec4 ToneColor(StatusTone tone)
	{
		switch (tone) {
			case StatusTone::Ok: return ui::StatusColor(ui::NoteTone::Ok);
			case StatusTone::Pending: return ui::StatusColor(ui::NoteTone::Pending);
			case StatusTone::Error: return ui::StatusColor(ui::NoteTone::Error);
			case StatusTone::Info: return ui::StatusColor(ui::NoteTone::Info);
			default: return ui::Colors().textMuted;
		}
	}

	void Tooltip(const char* text)
	{
		ui::Tooltip(text, ImGuiHoveredFlags_AllowWhenDisabled);
	}

	float ButtonWidth(const char* label)
	{
		return ImGui::CalcTextSize(label, nullptr, true).x + ImGui::GetStyle().FramePadding.x * 2.0f;
	}

	bool ReadSteamVrNativePowerManagement()
	{
		auto* settings = vr::VRSettings();
		if (!settings) return false;
		vr::EVRSettingsError err = vr::VRSettingsError_None;
		const bool bluetooth = settings->GetBool(vr::k_pch_Lighthouse_Section, vr::k_pch_Lighthouse_EnableBluetooth_Bool, &err);
		if (err != vr::VRSettingsError_None || !bluetooth) return false;
		char managed[256] = {};
		err = vr::VRSettingsError_None;
		settings->GetString(vr::k_pch_Lighthouse_Section, vr::k_pch_Lighthouse_PowerManagedBaseStations2_String, managed, sizeof managed,
		                    &err);
		return err == vr::VRSettingsError_None && managed[0] != '\0';
	}

	bool SteamVrNativePowerManagementLooksActive()
	{
		constexpr double kRecheckSeconds = 1.0;
		static bool active = false;
		static bool checked = false;
		static double checkedAt = 0.0;
		const double now = ImGui::GetTime();
		if (!checked || now < checkedAt || now - checkedAt >= kRecheckSeconds) {
			active = ReadSteamVrNativePowerManagement();
			checked = true;
			checkedAt = now;
		}
		return active;
	}

	void DrawChannelGrid(const Station& station, const std::map<uint8_t, std::string>& occupancy)
	{
		const ui::Palette& p = ui::Colors();
		ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f);
		for (uint8_t ch = 1; ch <= 16; ++ch) {
			if (((ch - 1) % 8) != 0) ImGui::SameLine();
			char label[16];
			snprintf(label, sizeof label, "%u##ch%u", ch, ch);
			const ImVec2 size(kChannelButtonSize, kChannelButtonSize);
			switch (ClassifyChannelSlot(ch, station, occupancy)) {
				case ChannelSlot::Current: {
					ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
					ImGui::PushStyleColor(ImGuiCol_Button, p.statusOkFill);
					ImGui::PushStyleColor(ImGuiCol_ButtonHovered, p.statusOkFill);
					ImGui::PushStyleColor(ImGuiCol_ButtonActive, p.statusOkFill);
					ImGui::PushStyleColor(ImGuiCol_Text, p.textOnAccent);
					ImGui::Button(label, size);
					ImGui::PopStyleColor(4);
					ImGui::PopStyleVar();
					Tooltip("Current channel.");
					break;
				}
				case ChannelSlot::Taken: {
					ui::BeginDisabledLook(true);
					ImGui::Button(label, size);
					ui::EndDisabledLook();
					const auto it = occupancy.find(ch);
					const std::string why = "Used by " + (it != occupancy.end() ? it->second : std::string("another station"));
					Tooltip(why.c_str());
					break;
				}
				case ChannelSlot::Free:
					if (ui::ActionButton(label, ui::ActionKind::Secondary, size)) {
						pendingChannel.open = true;
						pendingChannel.serial = station.serial;
						pendingChannel.address = station.address;
						pendingChannel.channel = ch;
						pendingChannel.text = ChannelMoveText(station, ch);
						ImGui::CloseCurrentPopup();
					}
					break;
			}
		}
		ImGui::PopStyleVar();
	}

	void DrawNicknameEditor(BaseStationsController& ctl, const Station& station, bool focus, bool hadPopupOnEntry)
	{
		const ImGuiStyle& style = ImGui::GetStyle();
		const float avail = ImGui::GetContentRegionAvail().x;
		const float saveWidth = ButtonWidth("Save name");
		const float cancelWidth = ButtonWidth("Cancel");
		const float buttonsWidth = saveWidth + cancelWidth + style.ItemSpacing.x;
		const float inputWidth = std::min(180.0f, std::max(110.0f, avail - buttonsWidth - style.ItemSpacing.x));

		ImGui::Spacing();
		ImGui::PushFont(ui::fontSmall);
		ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
		ImGui::TextUnformatted("Station name");
		ImGui::PopStyleColor();
		ImGui::PopFont();

		const ImGuiID activeBefore = ImGui::GetActiveID();
		if (focus) ImGui::SetKeyboardFocusHere();
		ImGui::SetNextItemWidth(inputWidth);
		const bool entered = ImGui::InputTextWithHint("##nickname", station.serial.c_str(), nickBuffer, sizeof nickBuffer,
		                                              ImGuiInputTextFlags_EnterReturnsTrue);
		const ImGuiID inputId = ImGui::GetItemID();
		const bool canCancelByEscape =
		    !hadPopupOnEntry && !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel) &&
		    (activeBefore == 0 || activeBefore == inputId) && !ImGui::IsAnyItemActive() && ImGui::IsKeyPressed(ImGuiKey_Escape, false);
		ImGui::SameLine();
		const bool saved = ui::ActionButton("Save name", ui::ActionKind::Primary);
		ImGui::SameLine();
		const bool canceled = ui::ActionButton("Cancel") || canCancelByEscape;
		if (entered || saved) ctl.SetNickname(station.serial, nickBuffer);
		if (entered || saved || canceled) nickEditKey.clear();
	}

	bool HasChannelConflict(const std::vector<Station>& stations)
	{
		uint8_t seen[17] = {};
		for (const Station& s : stations) {
			if (s.kind != StationKind::V2 || s.channel < 1 || s.channel > 16) continue;
			if (++seen[s.channel] > 1) return true;
		}
		return false;
	}

	void DrawStationPanel(BaseStationsController& ctl, const Station& station, const std::vector<Station>& stations, bool bluetoothFailed,
	                      bool hadPopupOnEntry)
	{
		const std::string stationKey = StationKey(station);
		ImGui::PushID(stationKey.c_str());
		if (ui::BeginPanel("station")) {
			const bool unseen = bluetoothFailed || !station.seenByBle;
			const bool notV2 = station.kind != StationKind::V2;
			const StatusLabel power = station.isFaulty     ? StatusLabel{"Fault reported", StatusTone::Error}
			                          : bluetoothFailed    ? StatusLabel{"Bluetooth off", StatusTone::Idle}
			                          : !station.seenByBle ? StatusLabel{"Not seen (BLE)", StatusTone::Idle}
			                                               : PowerStateBadge(station);
			const char* details = station.kind == StationKind::V1 ? (station.seenBySteamVr ? "1.0 | Used by SteamVR" : "1.0")
			                      : !notV2                        ? (station.seenBySteamVr ? "2.0 | Used by SteamVR" : "2.0")
			                      : station.seenBySteamVr         ? "Used by SteamVR"
			                                                      : "";

			const float avail = ImGui::GetContentRegionAvail().x;
			const float rowRight = ImGui::GetCursorScreenPos().x + avail;
			const float statusWidth = ImGui::CalcTextSize(power.label).x;
			const float statusLeft = rowRight - statusWidth;
			const char* title = station.nickname.empty() ? station.serial.c_str() : station.nickname.c_str();

			const float topY = ImGui::GetCursorPosY();
			const float sectionH = ui::fontSection ? ui::fontSection->FontSize : ImGui::GetFontSize();
			const float bodyH = ui::fontBody ? ui::fontBody->FontSize : ImGui::GetFontSize();

			ImGui::PushFont(ui::fontSection);
			ui::TextFit(title, std::max(1.0f, avail - statusWidth - 16.0f));
			ImGui::PopFont();

			ImGui::SetCursorPosY(topY + std::max(0.0f, std::floor((sectionH - bodyH) * 0.5f)));
			ui::SameLineAt(statusLeft);
			ImGui::TextColored(ToneColor(power.tone), "%s", power.label);
			if (station.isFaulty)
				Tooltip("The station is reporting a fault.");
			else if (!station.seenByBle && !bluetoothFailed)
				Tooltip("Station not seen over Bluetooth.");
			ImGui::SetCursorPosY(topY + sectionH + 4.0f);

			if (details[0] != '\0') {
				ImGui::PushFont(ui::fontSmall);
				ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
				ImGui::TextUnformatted(details);
				ImGui::PopStyleColor();
				ImGui::PopFont();
			}

			ImGui::Spacing();

			const ImGuiStyle& style = ImGui::GetStyle();
			char channelButton[40];
			if (station.channel) {
				snprintf(channelButton, sizeof channelButton, "Channel %u###Station channel", static_cast<unsigned>(station.channel));
			}
			else {
				snprintf(channelButton, sizeof channelButton, "Set channel###Station channel");
			}
			constexpr float kGroupGap = 12.0f;
			const float powerWidth = ButtonWidth("Wake") + ButtonWidth("Standby") + ButtonWidth("Sleep") + style.ItemSpacing.x * 2.0f;
			const float renameWidth = ButtonWidth("Rename");
			float middleToolsWidth = ButtonWidth("Identify");
			if (!notV2) middleToolsWidth += style.ItemSpacing.x + ButtonWidth(channelButton);
			const float totalWidth = powerWidth + kGroupGap + middleToolsWidth + style.ItemSpacing.x + renameWidth;
			const bool singleRow = totalWidth <= avail;

			ui::BeginDisabledLook(unseen);
			if (ui::ActionButton("Wake")) ctl.RequestPower(station, PowerCommand::Wake);
			ui::EndDisabledLook();
			if (unseen) Tooltip("Station unavailable over Bluetooth.");
			ImGui::SameLine();
			const bool standbyDisabled = unseen || notV2 || !station.standbySupported;
			ui::BeginDisabledLook(standbyDisabled);
			if (ui::ActionButton("Standby")) ctl.RequestPower(station, PowerCommand::Standby);
			ui::EndDisabledLook();
			Tooltip(unseen            ? "Station unavailable over Bluetooth."
			        : standbyDisabled ? "Standby requires a 2.0 station on current firmware."
			                          : "Put station into standby (keeps motors ready).");
			ImGui::SameLine();
			ui::BeginDisabledLook(unseen);
			if (ui::ActionButton("Sleep")) ctl.RequestPower(station, PowerCommand::Sleep);
			ui::EndDisabledLook();
			if (unseen) Tooltip("Station unavailable over Bluetooth.");

			if (singleRow) ImGui::SameLine(0.0f, kGroupGap);

			ui::BeginDisabledLook(unseen || notV2);
			if (ui::ActionButton("Identify")) ctl.RequestIdentify(station);
			ui::EndDisabledLook();
			Tooltip(unseen ? "Station unavailable over Bluetooth." : "Flash the status light on a 2.0 station.");
			if (!notV2) {
				ImGui::SameLine();
				ui::BeginDisabledLook(unseen);
				if (ui::ActionButton(channelButton)) ImGui::OpenPopup("Station channel");
				ui::EndDisabledLook();
				Tooltip(unseen ? "Station unavailable over Bluetooth." : "Assign a unique tracking channel.");
				if (ImGui::BeginPopup("Station channel")) {
					ui::SectionHeading("Choose a channel");
					ImGui::Spacing();
					ImGui::BeginDisabled(unseen);
					const auto occupancy = ChannelOccupancy(stations);
					DrawChannelGrid(station, occupancy);
					ImGui::EndDisabled();
					ImGui::EndPopup();
				}
			}

			const float afterTools = ImGui::GetItemRectMax().x + style.ItemSpacing.x;
			if (rowRight - renameWidth >= afterTools)
				ui::SameLineAt(rowRight - renameWidth);
			else
				ImGui::SameLine();
			const bool rename = ui::ActionButton("Rename");
			if (rename) {
				nickEditKey = stationKey;
				snprintf(nickBuffer, sizeof nickBuffer, "%s", station.nickname.c_str());
			}
			if (nickEditKey == stationKey) DrawNicknameEditor(ctl, station, rename, hadPopupOnEntry);
		}
		ui::EndPanel();
		ImGui::PopID();
	}

	void DrawAutomationCard(BaseStationsController& ctl)
	{
		ui::BeginPanel("Power automation");
		ui::SectionHeading("Power automation");
		auto& automation = ctl.Settings().automation;
		bool changed = false;
		bool enabled = automation.powerManagement;
		if (ImGui::Checkbox("Enable power automation", &enabled)) {
			SetPowerManagementEnabled(automation, enabled);
			changed = true;
		}
		Tooltip("Wakes stations when SteamVR starts and powers them down on exit.");
		if (automation.powerManagement) {
			ImGui::Indent(ui::CheckboxLabelIndent());
			changed |= ImGui::Checkbox("Wake on SteamVR start", &automation.wakeOnStart);
			Tooltip("Wakes stations seen over Bluetooth after Space Calibrator connects to SteamVR.");

			ui::BeginDisabledLook(!automation.wakeOnStart);
			changed |= ImGui::Checkbox("Power down on SteamVR exit", &automation.sleepOnExit);
			ui::EndDisabledLook();
			Tooltip(!automation.wakeOnStart ? "Requires Wake on SteamVR start." : "Powers stations down when SteamVR closes.");

			changed |= ImGui::Checkbox("Use standby instead of sleep", &automation.useStandby);
			Tooltip("Uses standby for 2.0 stations on current firmware. Older stations use sleep.");
			ImGui::Unindent(ui::CheckboxLabelIndent());
		}
		if (changed) ctl.SaveSettings();

		if (automation.powerManagement && SteamVrNativePowerManagementLooksActive()) {
			ImGui::Spacing();
			ui::Note("power_conflict", ui::NoteTone::Pending, "SteamVR manages power too. Disable automation here or in SteamVR.");
		}
		ui::EndPanel();
	}

}

void DrawBaseStationsPage()
{
	auto& ctl = BaseStationsController::Get();
	ctl.EnsureStarted();

	const auto& stations = ctl.Stations();
	const bool bluetoothFailed = ctl.BluetoothFailed();
	const bool canControl = !bluetoothFailed && std::ranges::any_of(stations, &Station::seenByBle);
	const bool standby = ctl.Settings().automation.useStandby;
	const char* powerDown = standby ? "Standby all###Sleep all" : "Sleep all###Sleep all";
	const ImGuiStyle& style = ImGui::GetStyle();
	const float actionsWidth = ButtonWidth("Wake all") + ButtonWidth(powerDown) + style.ItemSpacing.x;
	const float headerTop = ImGui::GetCursorPosY();
	const float buttonHeight = ImGui::GetFrameHeight();
	const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;

	ui::TextHeading("Base stations", buttonHeight);
	ImGui::SetCursorPosY(headerTop);
	ui::SameLineAt(right - std::ceil(actionsWidth));
	ui::BeginDisabledLook(!canControl);
	if (ui::ActionButton("Wake all", ui::ActionKind::Primary)) ctl.RequestPowerAll(PowerCommand::Wake);
	if (!canControl) Tooltip("Waiting for stations over Bluetooth.");
	ImGui::SameLine();
	if (ui::ActionButton(powerDown)) ctl.RequestPowerAll(standby ? PowerCommand::Standby : PowerCommand::Sleep);
	if (!canControl) Tooltip("Waiting for stations over Bluetooth.");
	ui::EndDisabledLook();
	ImGui::SetCursorPosY(headerTop + buttonHeight + ui::kSectionGap);

	const bool hadPopupOnEntry = ui::AnyPopupOpenOrClosing();
	if (HasChannelConflict(stations)) {
		bool fixClicked = false;
		if (ui::BeginNote("channel_conflict", ui::NoteTone::Error)) {
			const float buttonWidth = ButtonWidth("Fix channels");
			const float buttonLeft = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x - buttonWidth;
			ImGui::AlignTextToFramePadding();
			ImGui::TextUnformatted("Some 2.0 stations share a tracking channel.");
			ui::SameLineAt(buttonLeft);
			fixClicked = ui::ActionButton("Fix channels", ui::ActionKind::Primary);
			ui::EndNote();
		}
		if (fixClicked) {
			pendingFix = AutoAssignChannels(stations);
			pendingFixText.clear();
			for (const auto& [serial, channel] : pendingFix) {
				for (const Station& station : stations) {
					if (station.serial != serial) continue;
					if (!pendingFixText.empty()) pendingFixText += '\n';
					pendingFixText += ChannelMoveText(station, channel);
				}
			}
			if (!pendingFix.empty()) ImGui::OpenPopup("Fix channels?");
		}
		ui::CardGap();
	}
	if (ui::ConfirmPopup("Fix channels?", pendingFixText.c_str(), "Fix channels")) {
		for (const auto& [serial, channel] : pendingFix) {
			ctl.RequestChannel(serial, channel);
		}
	}

	if (!nickEditKey.empty()) {
		bool editTargetVisible = false;
		for (const Station& station : stations) {
			if (StationKey(station) == nickEditKey) {
				editTargetVisible = true;
				break;
			}
		}
		if (!editTargetVisible) nickEditKey.clear();
	}

	if (bluetoothFailed || stations.empty()) {
		ui::BeginPanel("basestations_empty");
		if (bluetoothFailed) {
			ImGui::TextColored(ui::StatusColor(ui::NoteTone::Error), "%s", ICON_MI_BLUETOOTH);
			ImGui::SameLine(0.0f, 8.0f);
			ui::TextWrapped("Bluetooth is unavailable. Enable Bluetooth and restart Space Calibrator.");
		}
		else {
			ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().textMuted);
			ImGui::Text("%s  Looking for base stations over Bluetooth...", ICON_MI_BLUETOOTH);
			ImGui::PopStyleColor();
		}
		ui::EndPanel();
		ui::CardGap();
	}

	for (size_t i = 0; i < stations.size(); ++i) {
		DrawStationPanel(ctl, stations[i], stations, bluetoothFailed, hadPopupOnEntry);
		ui::CardGap();
	}

	DrawAutomationCard(ctl);

	if (pendingChannel.open) {
		pendingChannel.open = false;
		ImGui::OpenPopup("Change channel?");
	}
	if (ui::ConfirmPopup("Change channel?", pendingChannel.text.c_str(), "Change channel")) {
		ctl.RequestChannel(pendingChannel.serial, pendingChannel.channel, pendingChannel.address);
	}
}
