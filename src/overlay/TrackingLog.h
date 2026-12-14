#pragma once

#include <openvr.h>
#include "PoseHealth.h"

#include <memory>
#include <string>

struct VRDevice;
enum class SolveRejection;
class CalibrationCalc;

namespace spacecal::tracking {

	struct Context
	{
		int reference = -1, target = -1;
		int state = 0, mode = 0;
		uint64_t generation = 0;
		bool validProfile = false, frozen = false, quashTarget = false, smoothControllers = false;
		uint8_t smoothing = 0;
		double scale = 1;
		vr::HmdVector3d_t translation{};
		vr::HmdQuaternion_t rotation{1, 0, 0, 0};
	};

	class Log
	{
	public:
		Log();
		~Log();
		bool Active() const { return session_ != nullptr; }
		void Start(double qpc, double appTime, double metricsTime, const std::string& driverBuild);
		void Stop();
		void Device(const VRDevice& device);
		void Callback(double time, const protocol::DriverPoseShmem::AugmentedPose& frame);
		void Runtime(int id, double time, const vr::TrackedDevicePose_t& pose);
		void Pair(PairAvailability availability, const PairTiming& timing, bool admitted);
		void Solve(bool solved, bool fromFilter, SolveRejection rejection);
		void FilterBatch(const CalibrationCalc& calibration);
		void FilterHold();
		void Fallback();
		void HeadLock(double time, int phase, const protocol::HeadLockStatus& status);
		void Tick(double qpc, const Context& context, uint64_t skipped);
		void Mark(double qpc);

	private:
		struct Session;
		std::unique_ptr<Session> session_;
		double retryAt_ = 0;
	};

	double ClockSeconds(int64_t ticks);
	double ClockSeconds();
	Log& Current();

}
