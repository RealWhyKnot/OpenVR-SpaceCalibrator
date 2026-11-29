#include "stdafx.h"
#include "AutoDetectController.h"
#include "DeviceAutoDetect.h"
#include "VRSession.h"

#include <algorithm>

AutoDetectController& AutoDetectController::Get()
{
	static AutoDetectController instance;
	return instance;
}

void AutoDetectController::Cancel()
{
	cancelled_ = true;
	running_ = false;
}

void AutoDetectController::Undo()
{
	Cancel();
	selection_.targetID = -1;
	selection_.targetStandby = {};
	selection_.targetTrackingSystem.clear();
}

void AutoDetectController::Tick(double time)
{
	running_ = false;
	if (VRSess.state != VRConnectionState::Connected) {
		lastStateRefresh_ = -INFINITY;
		return;
	}
	if (CalCtx.state != CalibrationState::None) return;

	if (time - lastStateRefresh_ >= 1.0) {
		lastStateRefresh_ = time;
		VRState state = VRState::Load();
		state.DropIgnoredTrackingSystems();
		const auto headset = [](const VRDevice& device) {
			return device.connected && device.deviceClass == vr::TrackedDeviceClass_HMD;
		};
		const auto found = std::find_if(state.devices.begin(), state.devices.end(), headset);
		const DeviceSelection previous = selection_;
		selection_ = {};
		if (found != state.devices.end()) {
			const VRDevice& device = *found;
			selection_.referenceID = device.id;
			selection_.referenceTrackingSystem = device.trackingSystem;
			selection_.referenceStandby = {device.trackingSystem, device.model, device.serial};
			if (CalCtx.mountHeadset.MatchesIdentity(selection_.referenceStandby) && !CalCtx.mountTracker.serial.empty()) {
				selection_.targetStandby = CalCtx.mountTracker;
				selection_.targetTrackingSystem = CalCtx.mountTracker.trackingSystem;
				for (const VRDevice& tracker : state.devices) {
					if (tracker.connected && tracker.deviceClass == vr::TrackedDeviceClass_GenericTracker &&
					    tracker.trackingSystem == CalCtx.mountTracker.trackingSystem && tracker.serial == CalCtx.mountTracker.serial) {
						selection_.targetID = tracker.id;
						break;
					}
				}
			}
			else if (!cancelled_ && previous.targetID >= 0 && previous.referenceStandby.MatchesIdentity(selection_.referenceStandby)) {
				selection_.targetID =
				    state.FindDevice(previous.targetTrackingSystem, previous.targetStandby.model, previous.targetStandby.serial);
				if (selection_.targetID >= 0) {
					selection_.targetStandby = previous.targetStandby;
					selection_.targetTrackingSystem = previous.targetTrackingSystem;
				}
			}
		}
		if (cachedState_.devices != state.devices) {
			for (auto& candidate : candidates_)
				candidate = {};
		}
		cachedState_ = std::move(state);
	}

	const int headsetId = selection_.referenceID;
	if (cancelled_ || headsetId < 0 || !selection_.targetStandby.serial.empty()) return;

	const bool evaluate = time - lastEvaluation_ >= 0.75;
	spacecal::autodetect::Confidence confidence;
	for (const VRDevice& device : cachedState_.devices) {
		if (device.deviceClass != vr::TrackedDeviceClass_GenericTracker || !device.connected || device.serial.empty() ||
		    device.trackingSystem == selection_.referenceTrackingSystem)
			continue;
		running_ = true;
		auto& candidate = candidates_[device.id];
		Sample sample;
		double timestamp;
		uint64_t continuity;
		if (!ReadDetectionPair(headsetId, device.id, sample, timestamp, continuity)) {
			candidate = {};
			continue;
		}
		if (candidate.continuity != continuity || timestamp - candidate.timestamp > 0.65) candidate.samples.clear();
		candidate.continuity = continuity;
		if (timestamp > candidate.timestamp) {
			candidate.timestamp = timestamp;
			candidate.samples.push_back(sample);
		}
		while (!candidate.samples.empty() && (timestamp - candidate.samples.front().timestamp > 6.0 || candidate.samples.size() > 80))
			candidate.samples.pop_front();
		if (evaluate && candidate.samples.size() >= 16) confidence.Add(device.id, FitRigidCalibration(candidate.samples).score);
	}
	if (!evaluate) return;
	lastEvaluation_ = time;
	const int winner = confidence.Winner();
	if (winner < 0) return;
	const auto& device = *std::find_if(cachedState_.devices.begin(), cachedState_.devices.end(),
	                                   [winner](const VRDevice& entry) { return entry.id == winner; });
	selection_.targetID = device.id;
	selection_.targetTrackingSystem = device.trackingSystem;
	selection_.targetStandby = {device.trackingSystem, device.model, device.serial};
	running_ = false;
}
