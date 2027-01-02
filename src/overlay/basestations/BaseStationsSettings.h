#pragma once

#include "BaseStationsLogic.h"
#include "SafeJson.h"

#include <picojson.h>

#include <map>
#include <string>

namespace spacecal::basestations {

	struct BaseStationsSettings
	{
		AutomationSettings automation;
		std::map<std::string, std::string> nicknames;
	};

	inline std::string SerializeBaseStationsSettings(const BaseStationsSettings& settings)
	{
		picojson::object obj;
		obj["power_management"].set<bool>(settings.automation.powerManagement);
		obj["wake_on_start"].set<bool>(settings.automation.wakeOnStart);
		obj["sleep_on_exit"].set<bool>(settings.automation.sleepOnExit);
		obj["use_standby"].set<bool>(settings.automation.useStandby);
		picojson::object nicknames;
		for (const auto& [serial, nickname] : settings.nicknames) {
			std::string value = nickname;
			nicknames[serial].set<std::string>(value);
		}
		obj["nicknames"].set<picojson::object>(nicknames);
		picojson::value v;
		v.set<picojson::object>(obj);
		return v.serialize();
	}

	inline BaseStationsSettings ParseBaseStationsSettings(const std::string& text)
	{
		BaseStationsSettings settings;
		picojson::value v;
		auto err = spacecal::ParseJson(v, text);
		if (!err.empty() || !v.is<picojson::object>()) {
			return settings;
		}
		const auto& obj = v.get<picojson::object>();
		auto boolField = [&](const char* key) {
			const auto it = obj.find(key);
			return it != obj.end() && it->second.evaluate_as_boolean();
		};
		settings.automation.powerManagement = boolField("power_management");
		settings.automation.wakeOnStart = boolField("wake_on_start");
		settings.automation.sleepOnExit = boolField("sleep_on_exit");
		settings.automation.useStandby = boolField("use_standby");
		if (const auto it = obj.find("nicknames"); it != obj.end() && it->second.is<picojson::object>()) {
			for (const auto& [serial, value] : it->second.get<picojson::object>()) {
				if (value.is<std::string>() && !value.get<std::string>().empty()) {
					settings.nicknames[serial] = value.get<std::string>();
				}
			}
		}
		return settings;
	}

}
