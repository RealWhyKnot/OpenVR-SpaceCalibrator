#include "stdafx.h"
#include "BaseStationsController.h"
#include "Configuration.h"

#include <openvr.h>

#include <cstdio>
#include <thread>

namespace spacecal::basestations {

	namespace {
		constexpr int kCommandRetries = 4;
		constexpr double kOpenVrRefreshSec = 1.0;

		bool SameAdvert(const NamedAdvert& a, const NamedAdvert& b)
		{
			if (a.address != b.address || a.name != b.name || a.kind != b.kind || a.v2State.has_value() != b.v2State.has_value()) {
				return false;
			}
			if (!a.v2State) return true;
			return a.v2State->channel == b.v2State->channel && a.v2State->powerState == b.v2State->powerState &&
			       a.v2State->isFaulty == b.v2State->isFaulty && a.v2State->oldFirmware == b.v2State->oldFirmware;
		}

		bool SameReferences(const std::vector<OpenVrReference>& a, const std::vector<OpenVrReference>& b)
		{
			if (a.size() != b.size()) return false;
			for (size_t i = 0; i < a.size(); ++i) {
				if (a[i].serial != b[i].serial || a[i].model != b[i].model) return false;
			}
			return true;
		}
	}

	BaseStationsController& BaseStationsController::Get()
	{
		static BaseStationsController instance;
		return instance;
	}

	BaseStationsController::BaseStationsController()
	{
		LoadBaseStationsSettings(settings_);
	}

	bool BaseStationsController::BluetoothFailed() const
	{
		return client_ && client_->ScanFailed();
	}

	void BaseStationsController::EnsureStarted()
	{
		if (client_) return;
		client_ = CreateWinRtBleClient();
		client_->StartScan();
	}

	void BaseStationsController::SaveSettings()
	{
		SaveBaseStationsSettings(settings_);
	}

	bool BaseStationsController::SetNickname(const std::string& serial, const std::string& value)
	{
		if (!ApplyNickname(settings_.nicknames, serial, value)) return false;
		stationsDirty_ = true;
		SaveSettings();
		return true;
	}

	void BaseStationsController::Tick(bool vrConnected)
	{
		if (!client_) {
			prevVrConnected_ = vrConnected;
			return;
		}

		for (DiscoveredAdvert& advert : client_->DrainAdverts()) {
			const StationKind kind = ClassifyAdvertName(advert.name);
			if (kind == StationKind::Unknown) continue;
			NamedAdvert named;
			named.address = advert.address;
			named.name = std::move(advert.name);
			named.kind = kind;
			if (kind == StationKind::V2) named.v2State = DecodeV2ManufacturerData(advert.manufacturerData);
			const auto existing = adverts_.find(named.address);
			if (existing != adverts_.end() && SameAdvert(existing->second, named)) continue;
			adverts_[named.address] = std::move(named);
			stationsDirty_ = true;
		}

		DrainResults();

		const auto now = std::chrono::steady_clock::now();
		if (vrConnected && std::chrono::duration<double>(now - lastOpenVrRefresh_).count() >= kOpenVrRefreshSec) {
			lastOpenVrRefresh_ = now;
			RefreshOpenVrReferences();
		}
		if (!vrConnected && !openvrRefs_.empty()) {
			openvrRefs_.clear();
			stationsDirty_ = true;
		}

		if (stationsDirty_) {
			RebuildStations();
			stationsDirty_ = false;
		}
		TickIntents();

		const double nowSec = std::chrono::duration<double>(now.time_since_epoch()).count();
		const AutomationAction action = EvaluateAutomation(automationState_, prevVrConnected_, vrConnected, settings_.automation);
		prevVrConnected_ = vrConnected;
		if (action == AutomationAction::WakeAll) {
			BeginStartupWake(automationState_, nowSec);
		}
		else if (action != AutomationAction::None) {
			const PowerCommand command = action == AutomationAction::StandbyAll ? PowerCommand::Standby : PowerCommand::Sleep;
			for (const Station& station : stations_) {
				RequestPower(station, command);
			}
		}

		for (const Station& station : stations_) {
			if (ShouldWakeAtStartup(automationState_, station, vrConnected, nowSec)) {
				RequestPower(station, PowerCommand::Wake);
			}
		}
	}

	void BaseStationsController::Shutdown()
	{
		if (!client_) return;

		const AutomationAction action = EvaluateAutomation(automationState_, prevVrConnected_, false, settings_.automation);
		prevVrConnected_ = false;
		if (action != AutomationAction::None) {
			const PowerCommand command = action == AutomationAction::StandbyAll ? PowerCommand::Standby : PowerCommand::Sleep;
			for (const Station& station : stations_) {
				RequestPower(station, command);
			}
		}

		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
		while (pendingWrites_ > 0 && std::chrono::steady_clock::now() < deadline) {
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
			DrainResults();
		}
		client_.reset();
	}

	void BaseStationsController::RefreshOpenVrReferences()
	{
		auto* system = vr::VRSystem();
		if (!system) return;
		std::vector<OpenVrReference> refs;
		char buffer[vr::k_unMaxPropertyStringSize] = {};
		for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
			if (system->GetTrackedDeviceClass(id) != vr::TrackedDeviceClass_TrackingReference) continue;
			OpenVrReference ref;
			vr::ETrackedPropertyError err = vr::TrackedProp_Success;
			system->GetStringTrackedDeviceProperty(id, vr::Prop_SerialNumber_String, buffer, sizeof buffer, &err);
			if (err != vr::TrackedProp_Success) continue;
			ref.serial = buffer;
			err = vr::TrackedProp_Success;
			system->GetStringTrackedDeviceProperty(id, vr::Prop_ModelNumber_String, buffer, sizeof buffer, &err);
			if (err == vr::TrackedProp_Success) ref.model = buffer;
			refs.push_back(std::move(ref));
		}
		if (SameReferences(refs, openvrRefs_)) return;
		openvrRefs_ = std::move(refs);
		stationsDirty_ = true;
	}

	void BaseStationsController::RebuildStations()
	{
		std::vector<NamedAdvert> adverts;
		adverts.reserve(adverts_.size());
		for (const auto& [address, advert] : adverts_)
			adverts.push_back(advert);
		stations_ = MergeDiscovery(adverts, openvrRefs_);
		for (Station& station : stations_) {
			const auto nick = settings_.nicknames.find(station.serial);
			if (nick != settings_.nicknames.end()) station.nickname = nick->second;
		}
	}

	static bool IsPowerLabel(std::string_view label)
	{
		return label.rfind("power:", 0) == 0 || label.rfind("power_v1:", 0) == 0;
	}

	static double SteadyNowSec()
	{
		return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
	}

	void BaseStationsController::TickIntents()
	{
		if (intents_.empty()) return;
		const double nowSec = SteadyNowSec();
		std::set<uint64_t> activeAddresses;
		for (const Station& station : stations_) {
			if (station.seenByBle) activeAddresses.insert(station.address);
		}
		for (auto it = intents_.begin(); it != intents_.end();) {
			if (activeAddresses.count(it->first) == 0) {
				it = intents_.erase(it);
			}
			else {
				++it;
			}
		}
		for (const Station& station : stations_) {
			if (!station.seenByBle) continue;
			auto it = intents_.find(station.address);
			if (it == intents_.end()) continue;
			if (it->second.phase != IntentPhase::Pending) {
				intents_.erase(it);
				continue;
			}
			const bool observable = station.kind == StationKind::V2 && station.seenByBle;
			bool writeInFlight = false;
			if (!inFlightPower_.empty()) {
				const auto flying = inFlightPower_.find(station.address);
				writeInFlight = flying != inFlightPower_.end() && flying->second > 0;
			}
			const IntentAction action = TickIntent(it->second, station.powerState, observable, nowSec, writeInFlight);
			if (action == IntentAction::SendCommand) {
				SendPowerWrite(station, it->second.target);
			}
			else if (action == IntentAction::Done) {
				intents_.erase(it);
			}
		}
	}

	void BaseStationsController::RequestPower(const Station& station, PowerCommand command)
	{
		if (!station.seenByBle || !client_) return;
		BeginIntent(intents_[station.address], command, kCommandRetries, SteadyNowSec());
		SendPowerWrite(station, command);
	}

	void BaseStationsController::RequestPowerAll(PowerCommand command)
	{
		for (const Station& station : stations_) {
			RequestPower(station, command);
		}
	}

	void BaseStationsController::SendPowerWrite(const Station& station, PowerCommand command)
	{
		BleWriteRequest request;
		request.address = station.address;
		if (station.kind == StationKind::V2) {
			request.label = "power:" + station.serial;
			request.serviceUuid = std::string(kV2ServiceUuid);
			request.characteristicUuid = std::string(kV2PowerCharUuid);
			request.writes = EncodeV2PowerWrites(command, station.standbySupported);
		}
		else {
			request.label = "power_v1:" + station.serial;
			request.serviceUuid = std::string(kV1ServiceUuid);
			request.characteristicUuid = std::string(kV1PowerCharUuid);
			const auto packet = command == PowerCommand::Wake ? EncodeV1PowerPacket(kV1CommandOn, 0, kV1GenericId)
			                                                  : EncodeV1PowerPacket(kV1CommandTimedOff, kV1SleepTimeoutSec, kV1GenericId);
			request.writes = {{packet.begin(), packet.end()}};
		}
		Enqueue(std::move(request));
	}

	void BaseStationsController::RequestChannel(const std::string& serial, uint8_t channel, uint64_t address)
	{
		if (!client_) return;
		for (const Station& station : stations_) {
			if (station.kind != StationKind::V2 || !station.seenByBle) continue;
			if (address != 0 ? station.address != address : station.serial != serial) continue;
			const auto write = EncodeV2ChannelWrite(channel);
			if (!write) return;
			BleWriteRequest request;
			request.address = station.address;
			request.label = "channel:" + station.serial;
			request.serviceUuid = std::string(kV2ServiceUuid);
			request.characteristicUuid = std::string(kV2ChannelCharUuid);
			request.writes = {{write->begin(), write->end()}};
			Enqueue(std::move(request));
			return;
		}
	}

	void BaseStationsController::RequestIdentify(const Station& station)
	{
		if (!client_ || station.kind != StationKind::V2 || !station.seenByBle) return;
		const auto write = EncodeV2IdentifyWrite();
		BleWriteRequest request;
		request.address = station.address;
		request.label = "identify:" + station.serial;
		request.serviceUuid = std::string(kV2ServiceUuid);
		request.characteristicUuid = std::string(kV2IdentifyCharUuid);
		request.writes = {{write.begin(), write.end()}};
		Enqueue(std::move(request));
	}

	void BaseStationsController::Enqueue(BleWriteRequest request)
	{
		++pendingWrites_;
		if (IsPowerLabel(request.label)) {
			++inFlightPower_[request.address];
		}
		client_->EnqueueWrite(std::move(request));
	}

	void BaseStationsController::DrainResults()
	{
		for (const BleWriteResult& result : client_->DrainWriteResults()) {
			--pendingWrites_;
			if (IsPowerLabel(result.label)) {
				const auto flying = inFlightPower_.find(result.address);
				if (flying != inFlightPower_.end() && --flying->second <= 0) inFlightPower_.erase(flying);
			}
			if (!result.ok) {
				fprintf(stderr, "basestations: command '%s' failed after retries\n", result.label.c_str());
			}
		}
	}

}
