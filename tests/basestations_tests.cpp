#include "basestations/BaseStationsLogic.h"
#include "basestations/BaseStationsSettings.h"

#include <cstdio>
#include <functional>

namespace {

	using namespace spacecal::basestations;

	int failures = 0;

#define CHECK(cond)                                                                                                                        \
	do {                                                                                                                                   \
		if (!(cond)) {                                                                                                                     \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);                                                                     \
			++failures;                                                                                                                    \
		}                                                                                                                                  \
	} while (0)

	NamedAdvert MakeV2Advert(const std::string& name, uint8_t channel, PowerState state, bool faulty = false)
	{
		NamedAdvert advert;
		advert.address = std::hash<std::string>{}(name);
		advert.name = name;
		advert.kind = StationKind::V2;
		V2AdvertState v2;
		v2.channel = channel;
		v2.powerState = state;
		v2.isFaulty = faulty;
		advert.v2State = v2;
		return advert;
	}

	Station MakeStation(const std::string& serial, StationKind kind, uint8_t channel = 0, PowerState state = PowerState::Unknown)
	{
		Station station;
		station.serial = serial;
		station.kind = kind;
		station.channel = channel;
		station.powerState = state;
		station.seenByBle = kind != StationKind::Unknown;
		return station;
	}

	void TestAdvertNames()
	{
		CHECK(ClassifyAdvertName("LHB-12345678") == StationKind::V2);
		CHECK(ClassifyAdvertName("LHB-00000000") == StationKind::Unknown);
		CHECK(ClassifyAdvertName("HTC BS A1B2C3") == StationKind::V1);
		CHECK(ClassifyAdvertName("HTC BS 000000") == StationKind::Unknown);
		CHECK(ClassifyAdvertName("SomeHeadphones") == StationKind::Unknown);
		CHECK(ClassifyAdvertName("") == StationKind::Unknown);
	}

	void TestV2ManufacturerData()
	{
		const std::vector<uint8_t> data{0x00, 0x00, 0x0D, 0x00, 0x0B, 0x00, 0x00};
		const auto state = DecodeV2ManufacturerData(data);
		CHECK(state.has_value());
		CHECK(state->channel == 13);
		CHECK(state->powerState == PowerState::AwakeFromStandby);
		CHECK(!state->isFaulty);
		CHECK(!state->oldFirmware);

		const auto faulty = DecodeV2ManufacturerData({0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01});
		CHECK(faulty.has_value() && faulty->isFaulty && faulty->powerState == PowerState::Sleeping);

		const auto oldFw = DecodeV2ManufacturerData({0x00, 0x00, 0x02, 0x00, 0x03, 0x00, 0x00});
		CHECK(oldFw.has_value() && oldFw->oldFirmware && IsAwake(oldFw->powerState));

		CHECK(!DecodeV2ManufacturerData({0x00, 0x00, 0x01}).has_value());
		CHECK(!DecodeV2ManufacturerData({}).has_value());
	}

	void TestPowerWrites()
	{
		const auto wake = EncodeV2PowerWrites(PowerCommand::Wake, true);
		CHECK(wake.size() == 1 && wake[0] == std::vector<uint8_t>{0x01});

		const auto standby = EncodeV2PowerWrites(PowerCommand::Standby, true);
		CHECK(standby.size() == 1 && standby[0] == std::vector<uint8_t>{0x02});

		const auto sleep = EncodeV2PowerWrites(PowerCommand::Sleep, true);
		CHECK(sleep.size() == 2 && sleep[0] == std::vector<uint8_t>{0x01} && sleep[1] == std::vector<uint8_t>{0x00});

		CHECK(EncodeV2PowerWrites(PowerCommand::Standby, false) == sleep);

		CHECK(!EncodeV2ChannelWrite(0).has_value());
		CHECK(!EncodeV2ChannelWrite(17).has_value());
		const auto ch = EncodeV2ChannelWrite(16);
		CHECK(ch.has_value() && (*ch)[0] == 16);
	}

	void TestV1Packet()
	{
		const auto packet = EncodeV1PowerPacket(kV1CommandTimedOff, 0x0102, 0xAABBCCDDu);
		CHECK(packet.size() == 20);
		CHECK(packet[0] == 0x12);
		CHECK(packet[1] == kV1CommandTimedOff);
		CHECK(packet[2] == 0x01 && packet[3] == 0x02);
		CHECK(packet[4] == 0xDD && packet[5] == 0xCC && packet[6] == 0xBB && packet[7] == 0xAA);
		for (size_t i = 8; i < packet.size(); ++i)
			CHECK(packet[i] == 0x00);
	}

	void TestPowerStateBadge()
	{
		Station faulty = MakeStation("LHB-1", StationKind::V2, 1, PowerState::AwakeFromSleep);
		faulty.isFaulty = true;
		CHECK(PowerStateBadge(faulty).tone == StatusTone::Error);
		CHECK(std::string(PowerStateBadge(faulty).label) == "Active");

		Station v1Unseen = MakeStation("LHB-STEAMVR", StationKind::Unknown);
		v1Unseen.seenByBle = false;
		CHECK(std::string(PowerStateBadge(v1Unseen).label) == "Not seen over Bluetooth");

		CHECK(PowerStateBadge(MakeStation("LHB-2", StationKind::V2, 2, PowerState::Standby)).tone == StatusTone::Pending);
		for (const PowerState awake : {PowerState::AwakeOldFirmware, PowerState::AwakeFromSleep, PowerState::AwakeFromStandby}) {
			CHECK(PowerStateBadge(MakeStation("LHB-4", StationKind::V2, 4, awake)).tone == StatusTone::Ok);
		}
	}

	void TestChannels()
	{
		const std::vector<Station> stations = {
		    MakeStation("LHB-A", StationKind::V2, 3),
		    MakeStation("LHB-B", StationKind::V2, 0),
		    MakeStation("LHB-C", StationKind::V2, 17),
		    MakeStation("HTC BS XX1234", StationKind::V1, 5),
		};
		const auto occupancy = ChannelOccupancy(stations);
		CHECK(occupancy.size() == 1 && occupancy.at(3) == "LHB-A");

		const Station self = MakeStation("LHB-A", StationKind::V2, 3);
		const auto occ2 = ChannelOccupancy({self, MakeStation("LHB-B", StationKind::V2, 7)});
		CHECK(ClassifyChannelSlot(3, self, occ2) == ChannelSlot::Current);
		CHECK(ClassifyChannelSlot(7, self, occ2) == ChannelSlot::Taken);
		CHECK(ClassifyChannelSlot(8, self, occ2) == ChannelSlot::Free);
	}

	void TestMerge()
	{
		auto joined = MergeDiscovery({MakeV2Advert("LHB-AAAA1111", 3, PowerState::AwakeFromSleep)}, {{"LHB-AAAA1111", "Valve SR Imp"}});
		CHECK(joined.size() == 1 && joined[0].seenByBle && joined[0].seenBySteamVr && joined[0].channel == 3);

		auto unjoined = MergeDiscovery({MakeV2Advert("LHB-AAAA1111", 3, PowerState::Sleeping)}, {{"LHB-BBBB2222", "Valve SR Imp"}});
		CHECK(unjoined.size() == 2);

		NamedAdvert v1;
		v1.address = 42;
		v1.name = "HTC BS C3D4E5";
		v1.kind = StationKind::V1;
		auto v1Joined = MergeDiscovery({v1}, {{"LHB-11C3D4E5", "HTC V1"}});
		CHECK(v1Joined.size() == 1 && v1Joined[0].seenByBle && v1Joined[0].seenBySteamVr && v1Joined[0].serial == "LHB-11C3D4E5");
	}

	void TestConflictsAndAssign()
	{
		const auto stations = MergeDiscovery({MakeV2Advert("LHB-AAAA1111", 5, PowerState::AwakeFromSleep),
		                                      MakeV2Advert("LHB-BBBB2222", 5, PowerState::AwakeFromSleep),
		                                      MakeV2Advert("LHB-CCCC3333", 7, PowerState::AwakeFromSleep)},
		                                     {});
		const auto conflicts = ConflictingChannels(stations);
		CHECK(conflicts.size() == 1 && conflicts.count(5) == 1);

		const auto assignments = AutoAssignChannels(stations);
		CHECK(assignments.size() == 1);
		const uint8_t assigned = assignments.begin()->second;
		CHECK(assigned != 5 && assigned != 7 && assigned >= 1 && assigned <= 16);
	}

	void TestNicknames()
	{
		std::map<std::string, std::string> nicknames;
		CHECK(ApplyNickname(nicknames, "LHB-A", "Front left"));
		CHECK(nicknames.at("LHB-A") == "Front left");
		CHECK(!ApplyNickname(nicknames, "LHB-A", "Front left"));
		CHECK(ApplyNickname(nicknames, "LHB-A", "Desk"));
		CHECK(ApplyNickname(nicknames, "LHB-A", ""));
		CHECK(nicknames.empty());
		CHECK(!ApplyNickname(nicknames, "LHB-A", ""));
	}

	void TestIntents()
	{
		PowerIntent intent;
		const double gap = kIntentRetryIntervalSec + 0.1;
		BeginIntent(intent, PowerCommand::Wake, 2, 100.0);
		CHECK(TickIntent(intent, PowerState::Sleeping, true, 100.0 + gap, false) == IntentAction::SendCommand);
		CHECK(TickIntent(intent, PowerState::AwakeFromSleep, true, 100.0 + gap, false) == IntentAction::Done);
		CHECK(intent.phase == IntentPhase::Confirmed);

		PowerIntent failing;
		BeginIntent(failing, PowerCommand::Sleep, 1, 100.0);
		CHECK(TickIntent(failing, PowerState::AwakeFromSleep, true, 100.0 + gap, false) == IntentAction::SendCommand);
		CHECK(TickIntent(failing, PowerState::AwakeFromSleep, true, 100.0 + 2 * gap, false) == IntentAction::Done);
		CHECK(failing.phase == IntentPhase::Failed);

		PowerIntent blind;
		BeginIntent(blind, PowerCommand::Wake, 2, 100.0);
		CHECK(TickIntent(blind, PowerState::Unknown, false, 100.0, false) == IntentAction::Done);
		CHECK(blind.phase == IntentPhase::Confirmed);
	}

	void TestIntentRetryGating()
	{
		PowerIntent intent;
		BeginIntent(intent, PowerCommand::Wake, 4, 10.0);
		for (int frame = 1; frame <= 10; ++frame) {
			CHECK(TickIntent(intent, PowerState::Sleeping, true, 10.0 + frame / 90.0, false) == IntentAction::None);
		}
		CHECK(intent.retriesLeft == 4);

		CHECK(TickIntent(intent, PowerState::Sleeping, true, 10.0 + kIntentRetryIntervalSec, false) == IntentAction::SendCommand);
		CHECK(intent.retriesLeft == 3);
		CHECK(TickIntent(intent, PowerState::Sleeping, true, 10.0 + kIntentRetryIntervalSec + 0.05, false) == IntentAction::None);

		const double later = 10.0 + 3 * kIntentRetryIntervalSec;
		CHECK(TickIntent(intent, PowerState::Sleeping, true, later, true) == IntentAction::None);
		CHECK(intent.retriesLeft == 3);
		CHECK(TickIntent(intent, PowerState::Sleeping, true, later, false) == IntentAction::SendCommand);
		CHECK(intent.retriesLeft == 2);

		CHECK(TickIntent(intent, PowerState::AwakeFromSleep, true, later + 0.01, true) == IntentAction::Done);
		CHECK(intent.phase == IntentPhase::Confirmed);

		PowerIntent exhausted;
		BeginIntent(exhausted, PowerCommand::Sleep, 0, 0.0);
		CHECK(TickIntent(exhausted, PowerState::AwakeFromSleep, true, 0.5, false) == IntentAction::None);
		CHECK(exhausted.phase == IntentPhase::Pending);
		CHECK(TickIntent(exhausted, PowerState::AwakeFromSleep, true, kIntentRetryIntervalSec, true) == IntentAction::None);
		CHECK(TickIntent(exhausted, PowerState::AwakeFromSleep, true, kIntentRetryIntervalSec, false) == IntentAction::Done);
		CHECK(exhausted.phase == IntentPhase::Failed);
	}

	void TestAutomation()
	{
		AutomationSettings settings;
		settings.powerManagement = true;
		settings.wakeOnStart = true;
		settings.sleepOnExit = true;

		AutomationState state;
		CHECK(EvaluateAutomation(state, false, false, settings) == AutomationAction::None);
		CHECK(EvaluateAutomation(state, false, true, settings) == AutomationAction::WakeAll);
		CHECK(EvaluateAutomation(state, true, true, settings) == AutomationAction::None);
		CHECK(EvaluateAutomation(state, true, false, settings) == AutomationAction::SleepAll);

		settings.useStandby = true;
		CHECK(EvaluateAutomation(state, false, true, settings) == AutomationAction::WakeAll);
		CHECK(EvaluateAutomation(state, true, false, settings) == AutomationAction::StandbyAll);

		settings.powerManagement = false;
		CHECK(EvaluateAutomation(state, false, true, settings) == AutomationAction::None);

		AutomationSettings noWake;
		noWake.powerManagement = true;
		noWake.sleepOnExit = true;
		AutomationState fresh;
		CHECK(EvaluateAutomation(fresh, false, true, noWake) == AutomationAction::None);
		CHECK(EvaluateAutomation(fresh, true, false, noWake) == AutomationAction::None);

		AutomationSettings defaults;
		SetPowerManagementEnabled(defaults, true);
		CHECK(defaults.powerManagement && defaults.wakeOnStart && defaults.sleepOnExit && defaults.useStandby);

		SetPowerManagementEnabled(defaults, false);
		CHECK(!defaults.powerManagement && defaults.wakeOnStart && defaults.sleepOnExit && defaults.useStandby);

		AutomationSettings custom;
		custom.wakeOnStart = true;
		custom.sleepOnExit = false;
		custom.useStandby = false;
		SetPowerManagementEnabled(custom, true);
		CHECK(custom.powerManagement && custom.wakeOnStart && !custom.sleepOnExit && !custom.useStandby);
	}

	void TestStartupWake()
	{
		const Station first = MakeStation("LHB-AAAA1111", StationKind::V2, 1, PowerState::Sleeping);
		const Station late = MakeStation("LHB-BBBB2222", StationKind::V2, 2, PowerState::Sleeping);
		const Station v1 = MakeStation("HTC BS 814DA4", StationKind::V1);
		Station unseen = MakeStation("LHB-CCCC3333", StationKind::V2, 3, PowerState::Sleeping);
		unseen.seenByBle = false;

		AutomationState state;
		CHECK(!ShouldWakeAtStartup(state, first, true, 100.0));

		BeginStartupWake(state, 100.0);
		CHECK(!ShouldWakeAtStartup(state, unseen, true, 100.5));
		CHECK(ShouldWakeAtStartup(state, first, true, 101.0));
		CHECK(!ShouldWakeAtStartup(state, first, true, 102.0));
		CHECK(ShouldWakeAtStartup(state, late, true, 130.0));
		CHECK(!ShouldWakeAtStartup(state, v1, false, 131.0));
		CHECK(!ShouldWakeAtStartup(state, v1, true, 100.0 + kStartupWakeWindowSec));

		BeginStartupWake(state, 500.0);
		CHECK(ShouldWakeAtStartup(state, first, true, 500.0));
		CHECK(ShouldWakeAtStartup(state, v1, true, 501.0));
	}

	void TestWriteRetries()
	{
		int writes = 0;
		int waits = 0;
		std::chrono::milliseconds waited{0};
		auto wait = [&](std::chrono::milliseconds delay) {
			++waits;
			waited += delay;
			return true;
		};

		RetryOutcome outcome = WriteWithRetries(
		    [&] {
			    ++writes;
			    return false;
		    },
		    wait);
		CHECK(!outcome.ok);
		CHECK(outcome.attempts == kWriteRetries + 1);
		CHECK(writes == kWriteRetries + 1);
		CHECK(waits == kWriteRetries);
		CHECK(waited == std::chrono::seconds(8));

		writes = waits = 0;
		outcome = WriteWithRetries([&] { return ++writes == 3; }, wait);
		CHECK(outcome.ok && outcome.attempts == 3 && writes == 3 && waits == 2);

		writes = waits = 0;
		outcome = WriteWithRetries(
		    [&] {
			    ++writes;
			    return true;
		    },
		    wait);
		CHECK(outcome.ok && outcome.attempts == 1 && waits == 0);

		writes = waits = 0;
		outcome = WriteWithRetries(
		    [&] {
			    ++writes;
			    return false;
		    },
		    [&](std::chrono::milliseconds) { return ++waits < 2; });
		CHECK(!outcome.ok && outcome.attempts == 2 && writes == 2 && waits == 2);
	}

	void TestSettingsRoundTrip()
	{
		BaseStationsSettings settings;
		settings.automation.powerManagement = true;
		settings.automation.wakeOnStart = true;
		settings.automation.useStandby = true;
		settings.nicknames["LHB-AAAA1111"] = "Front left";
		settings.nicknames["LHB-BBBB2222"] = "Desk";

		const BaseStationsSettings loaded = ParseBaseStationsSettings(SerializeBaseStationsSettings(settings));
		CHECK(loaded.automation.powerManagement);
		CHECK(loaded.automation.wakeOnStart);
		CHECK(!loaded.automation.sleepOnExit);
		CHECK(loaded.automation.useStandby);
		CHECK(loaded.nicknames.size() == 2);
		CHECK(loaded.nicknames.at("LHB-AAAA1111") == "Front left");

		const BaseStationsSettings garbage = ParseBaseStationsSettings("not json");
		CHECK(!garbage.automation.powerManagement && garbage.nicknames.empty());

		const BaseStationsSettings emptyObj = ParseBaseStationsSettings("{}");
		CHECK(!emptyObj.automation.powerManagement && !emptyObj.automation.wakeOnStart && emptyObj.nicknames.empty());

		const BaseStationsSettings partial = ParseBaseStationsSettings("{\"power_management\":true,\"nicknames\":{\"LHB-1\":\"\"}}");
		CHECK(partial.automation.powerManagement && !partial.automation.wakeOnStart && partial.nicknames.empty());
	}

}

int main()
{
	TestAdvertNames();
	TestV2ManufacturerData();
	TestPowerWrites();
	TestV1Packet();
	TestPowerStateBadge();
	TestChannels();
	TestMerge();
	TestConflictsAndAssign();
	TestNicknames();
	TestIntents();
	TestIntentRetryGating();
	TestAutomation();
	TestStartupWake();
	TestWriteRetries();
	TestSettingsRoundTrip();

	if (failures == 0) {
		std::printf("basestations_tests: all tests passed\n");
		return 0;
	}
	std::printf("basestations_tests: %d failure(s)\n", failures);
	return 1;
}
