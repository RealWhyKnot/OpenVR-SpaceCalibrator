#include "stdafx.h"
#include "ui/UiCommon.h"
#include "ui/Style.h"
#include "ui/Widgets.h"
#include "basestations/BaseStationsController.h"

#include <imgui/imgui.h>

#include <openvr.h>

#include <algorithm>
#include <cstdio>
#include <map>
#include <string>

namespace {

	using namespace spacecal::basestations;

	constexpr float kChannelButtonSize = 44.0f;

	std::string nickEditSerial;
	char nickBuffer[64] = {};

	struct PendingChannel
	{
		bool open = false;
		std::string serial;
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
			case StatusTone::Info: return ImVec4(0.55f, 0.75f, 1.0f, 1.0f);
			default: return ImVec4(0.72f, 0.72f, 0.72f, 1.0f);
		}
	}

	void Tooltip(const char* text)
	{
		ui::Tooltip(text, ImGuiHoveredFlags_AllowWhenDisabled);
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
		ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, kChannelButtonSize * 0.5f);
		for (uint8_t ch = 1; ch <= 16; ++ch) {
			if (((ch - 1) % 8) != 0) ImGui::SameLine();
			char label[16];
			snprintf(label, sizeof label, "%u##ch%u", ch, ch);
			const ImVec2 size(kChannelButtonSize, kChannelButtonSize);
			switch (ClassifyChannelSlot(ch, station, occupancy)) {
				case ChannelSlot::Current: {
					const ImVec4 current(0.14f, 0.48f, 0.26f, 1.0f);
					ImGui::PushStyleColor(ImGuiCol_Button, current);
					ImGui::PushStyleColor(ImGuiCol_ButtonHovered, current);
					ImGui::PushStyleColor(ImGuiCol_ButtonActive, current);
					ImGui::Button(label, size);
					ImGui::PopStyleColor(3);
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
						pendingChannel.channel = ch;
						pendingChannel.text = ChannelMoveText(station, ch);
						ImGui::CloseCurrentPopup();
					}
					break;
			}
		}
		ImGui::PopStyleVar();
	}

	void DrawNicknameEditor(BaseStationsController& ctl, const Station& station, bool focus)
	{
		ImGui::AlignTextToFramePadding();
		ImGui::TextUnformatted("Station name");
		ImGui::SameLine();
		if (focus) ImGui::SetKeyboardFocusHere();
		ImGui::SetNextItemWidth(240.0f);
		const bool entered = ImGui::InputTextWithHint("##nickname", station.serial.c_str(), nickBuffer, sizeof nickBuffer,
		                                              ImGuiInputTextFlags_EnterReturnsTrue);
		ImGui::SameLine();
		const bool saved = ui::ActionButton("Save name", ui::ActionKind::Primary);
		ImGui::SameLine();
		const bool canceled = ui::ActionButton("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape);
		if (entered || saved) ctl.SetNickname(station.serial, nickBuffer);
		if (entered || saved || canceled) nickEditSerial.clear();
	}

	void DrawStationPanel(BaseStationsController& ctl, const Station& station, const std::map<uint8_t, std::string>& occupancy,
	                      bool bluetoothFailed)
	{
		ImGui::PushID(station.serial.c_str());
		if (ui::BeginPanel("station")) {
			const bool unseen = bluetoothFailed || !station.seenByBle;
			const bool notV2 = station.kind != StationKind::V2;
			const StatusLabel power = station.isFaulty     ? StatusLabel{"Fault reported", StatusTone::Error}
			                          : bluetoothFailed    ? StatusLabel{"Bluetooth unavailable", StatusTone::Idle}
			                          : !station.seenByBle ? StatusLabel{"Not seen over Bluetooth", StatusTone::Idle}
			                                               : PowerStateBadge(station);
			const char* model = station.kind == StationKind::V1 ? "1.0" : notV2 ? "" : "2.0";
			std::string details = model;
			if (station.seenBySteamVr) {
				if (!details.empty()) details += "  ·  ";
				details += "Used by SteamVR";
			}
			const float statusWidth = ImGui::CalcTextSize(power.label).x;
			const float detailsWidth = details.empty() ? 0.0f : ImGui::CalcTextSize(details.c_str()).x + 16.0f;
			const float statusLeft = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x - statusWidth;
			const std::string title = StationName(station);
			ImGui::PushFont(ui::fontSection);
			ui::TextFit(title.c_str(), ImGui::GetContentRegionAvail().x - statusWidth - detailsWidth - 16.0f);
			ImGui::PopFont();
			if (!details.empty()) {
				ImGui::SameLine(0.0f, 16.0f);
				ImGui::TextDisabled("%s", details.c_str());
			}
			ui::SameLineAt(statusLeft);
			ImGui::TextColored(ToneColor(power.tone), "%s", power.label);
			if (station.isFaulty) Tooltip("The station is reporting a fault.");

			ui::BeginDisabledLook(unseen);
			if (ui::ActionButton("Wake")) ctl.RequestPower(station, PowerCommand::Wake);
			ui::EndDisabledLook();
			if (unseen) Tooltip("Station unavailable over Bluetooth.");
			ImGui::SameLine();
			ui::BeginDisabledLook(unseen || notV2 || !station.standbySupported);
			if (ui::ActionButton("Standby")) ctl.RequestPower(station, PowerCommand::Standby);
			ui::EndDisabledLook();
			Tooltip(unseen ? "Station unavailable over Bluetooth." : "Standby requires a 2.0 station on current firmware.");
			ImGui::SameLine();
			ui::BeginDisabledLook(unseen);
			if (ui::ActionButton("Sleep")) ctl.RequestPower(station, PowerCommand::Sleep);
			ui::EndDisabledLook();
			if (unseen) Tooltip("Station unavailable over Bluetooth.");
			ImGui::SameLine();
			ui::BeginDisabledLook(unseen || notV2);
			if (ui::ActionButton("Identify")) ctl.RequestIdentify(station);
			ui::EndDisabledLook();
			Tooltip(unseen ? "Station unavailable over Bluetooth." : "Flash the status light on a 2.0 station.");
			if (!notV2) {
				ImGui::SameLine();
				const std::string channel = station.channel ? "Channel " + std::to_string(station.channel) : "Set channel";
				ui::BeginDisabledLook(unseen);
				if (ui::ActionButton((channel + "###Station channel").c_str())) ImGui::OpenPopup("Station channel");
				ui::EndDisabledLook();
				Tooltip(unseen ? "Station unavailable over Bluetooth." : "Assign a unique tracking channel.");
				if (ImGui::BeginPopup("Station channel")) {
					ui::SectionHeading("Choose a channel");
					ImGui::BeginDisabled(unseen);
					DrawChannelGrid(station, occupancy);
					ImGui::EndDisabled();
					ImGui::EndPopup();
				}
			}
			ImGui::SameLine();
			const bool rename = ui::ActionButton("Rename");
			if (rename) {
				nickEditSerial = station.serial;
				snprintf(nickBuffer, sizeof nickBuffer, "%s", station.nickname.c_str());
			}
			if (nickEditSerial == station.serial) DrawNicknameEditor(ctl, station, rename);
		}
		ui::EndPanel();
		ImGui::PopID();
	}

	void DrawAutomationSettings(BaseStationsController& ctl)
	{
		auto& automation = ctl.Settings().automation;
		bool changed = false;
		changed |= ImGui::Checkbox("Enable power automation", &automation.powerManagement);
		Tooltip("Turns on the options below. Not recommended if other SteamVR PCs share these stations.");
		if (automation.powerManagement) {
			ImGui::Indent(ui::CheckboxLabelIndent());
			changed |= ImGui::Checkbox("Wake on SteamVR start", &automation.wakeOnStart);
			Tooltip("Wakes every station seen over Bluetooth during the first minute after Space Calibrator connects to SteamVR.");
			changed |= ImGui::Checkbox("Power down on SteamVR exit", &automation.sleepOnExit);
			Tooltip("Powers stations down when SteamVR closes. Only runs in sessions where Wake on SteamVR start fired.");
			changed |= ImGui::Checkbox("Use standby instead of sleep", &automation.useStandby);
			Tooltip("Use standby for automatic and manual power-down. Stations that lack standby still use sleep.");
			ImGui::Unindent(ui::CheckboxLabelIndent());
		}
		if (changed) ctl.SaveSettings();

		if (automation.powerManagement && SteamVrNativePowerManagementLooksActive()) {
			ui::Note("power_conflict", ui::NoteTone::Pending, "SteamVR also manages power. Turn off power automation here or in SteamVR.");
		}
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
	const auto& style = ImGui::GetStyle();
	const float actionsWidth = ImGui::CalcTextSize("Wake all").x + ImGui::CalcTextSize(powerDown, nullptr, true).x +
	                           ImGui::CalcTextSize("Power automation").x + 6.0f * style.FramePadding.x + 2.0f * style.ItemSpacing.x;
	const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
	ImGui::BeginGroup();
	ui::TextHeading("Base stations");
	ImGui::EndGroup();
	ui::SameLineAt(right - actionsWidth);
	ui::BeginDisabledLook(!canControl);
	if (ui::ActionButton("Wake all", ui::ActionKind::Primary)) ctl.RequestPowerAll(PowerCommand::Wake);
	if (!canControl) Tooltip("Waiting for stations over Bluetooth.");
	ImGui::SameLine();
	if (ui::ActionButton(powerDown)) ctl.RequestPowerAll(standby ? PowerCommand::Standby : PowerCommand::Sleep);
	if (!canControl) Tooltip("Waiting for stations over Bluetooth.");
	ui::EndDisabledLook();
	ImGui::SameLine();
	if (ui::ActionButton("Power automation")) ImGui::OpenPopup("Power automation");
	const ImVec2 screen = ImGui::GetIO().DisplaySize;
	ImGui::SetNextWindowPos(ImVec2(screen.x * 0.5f, screen.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2(480.0f, 0.0f), ImGuiCond_Always);
	if (ImGui::BeginPopupModal("Power automation", nullptr,
	                           ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove)) {
		DrawAutomationSettings(ctl);
		if (ui::ActionButton("Close") || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
	}

	if (bluetoothFailed) {
		ui::Note("bluetooth_failed", ui::NoteTone::Error,
		         "Bluetooth is unavailable. Turn it on or connect an adapter, then restart Space Calibrator.");
	}
	else if (stations.empty()) {
		ImGui::TextDisabled("Looking for base stations over Bluetooth...");
	}

	const auto conflicts = ConflictingChannels(stations);
	if (!conflicts.empty()) {
		bool fixClicked = false;
		if (ui::BeginNote("channel_conflict", ui::NoteTone::Error)) {
			const float buttonWidth = ImGui::CalcTextSize("Fix channels").x + 2.0f * style.FramePadding.x;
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
		ImGui::Spacing();
	}
	if (ui::ConfirmPopup("Fix channels?", pendingFixText.c_str(), "Fix channels")) {
		for (const auto& [serial, channel] : pendingFix) {
			ctl.RequestChannel(serial, channel);
		}
	}

	if (!nickEditSerial.empty()) {
		bool editTargetVisible = false;
		for (const Station& station : stations) {
			if (station.serial == nickEditSerial) {
				editTargetVisible = true;
				break;
			}
		}
		if (!editTargetVisible) nickEditSerial.clear();
	}

	const auto occupancy = ChannelOccupancy(stations);
	for (const Station& station : stations) {
		DrawStationPanel(ctl, station, occupancy, bluetoothFailed);
	}

	if (pendingChannel.open) {
		pendingChannel.open = false;
		ImGui::OpenPopup("Change channel?");
	}
	if (ui::ConfirmPopup("Change channel?", pendingChannel.text.c_str(), "Change channel")) {
		ctl.RequestChannel(pendingChannel.serial, pendingChannel.channel);
	}
}
