#pragma once

#include "Calibration.h"
#include "CalibrationSample.h"

#include <array>

class AutoDetectController
{
public:
	static AutoDetectController& Get();

	void Tick(double time);
	void Cancel();
	void Undo();
	void Resume() { cancelled_ = false; }
	bool Active() const { return running_; }
	bool Cancelled() const { return cancelled_; }
	bool HasResult() const { return selection_.targetID >= 0; }
	const DeviceSelection& Selection() const { return selection_; }

private:
	struct Candidate
	{
		std::deque<Sample> samples;
		double timestamp = -INFINITY;
		uint64_t continuity = 0;
	};

	std::array<Candidate, vr::k_unMaxTrackedDeviceCount> candidates_;
	DeviceSelection selection_;
	VRState cachedState_;
	bool running_ = false;
	bool cancelled_ = false;
	double lastStateRefresh_ = -INFINITY;
	double lastEvaluation_ = -INFINITY;
};
