#pragma once

#include "TrackingLog.h"

#include <array>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

namespace spacecal::tracking {
	constexpr size_t deviceCount = vr::k_unMaxTrackedDeviceCount;
	constexpr double windowSeconds = 30.0;

	struct Range
	{
		uint64_t count = 0;
		double min = INFINITY, max = -INFINITY, mean = 0, m2 = 0;

		void Add(double value)
		{
			if (!std::isfinite(value)) return;
			min = (std::min)(min, value);
			max = (std::max)(max, value);
			const double delta = value - mean;
			mean += delta / static_cast<double>(++count);
			m2 += delta * (value - mean);
		}
	};

	struct Health
	{
		uint64_t count = 0, disconnected = 0, invalid = 0, usable = 0, losses = 0, recoveries = 0;
		double lostMs = 0, longestLossMs = 0;
		std::array<uint64_t, 7> results{};
	};

	struct DeviceSummary
	{
		int id = -1, deviceClass = 0, role = 0;
		std::string system, model;
		Health driver, runtime;
		uint64_t gaps = 0, outOfOrder = 0, badPose = 0, badRuntimePose = 0, badOffset = 0;
		uint64_t recovering = 0, unavailable = 0;
		uint64_t basisChanges = 0, epochChanges = 0, jumps = 0;
		double first = NAN, last = NAN, maxAgeMs = 0;
		Range intervals, offsets, steps, turns, speeds, angularSpeeds;
	};

	struct DevicePose
	{
		int id = -1;
		double callback = NAN, offset = NAN;
		bool connected = false, valid = false, usable = false;
		int result = 0;
		protocol::PoseAdmission admission = protocol::PoseAdmission::Unavailable;
		uint32_t epoch = 0, basis = 0;
		headlock::Pose world{};
		double runtime = NAN;
		vr::TrackedDevicePose_t runtimePose{};
	};

	struct Frame
	{
		double time = 0;
		Context context{};
		std::vector<DevicePose> poses;
	};

	struct Pairs
	{
		uint64_t gap = 0, waiting = 0, skewed = 0, fresh = 0, admitted = 0, locked = 0;
		uint64_t solves = 0, applied = 0, filter = 0, lowRotation = 0, validation = 0, noisier = 0;
		std::array<uint64_t, static_cast<size_t>(PairRejection::Count)> rejections{};
		Range lag, rawSkew, residual;
	};

	struct FilterStats
	{
		uint64_t batches = 0, failed = 0, provisional = 0, verified = 0, softLocked = 0;
		uint64_t holds = 0, fallbacks = 0, restarts = 0, mountChanges = 0, mountChecks = 0, accepted = 0;
		Range noiseMm, noiseDeg, jumpScale, mountEig;
		const char* lastRejection = nullptr;
	};

	struct LockStats
	{
		uint64_t polls = 0, changes = 0;
		std::array<uint64_t, protocol::HeadLockReasonOriginUnverified + 1> reasons{};
		std::array<uint64_t, protocol::HeadLockExiting + 1> states{};
		int phase = 0;
		protocol::HeadLockStatus last{};
		Range innovationMm, innovationDeg, deltaMm, deltaDeg, trackerAge;
	};

	struct Trigger
	{
		const char* name = nullptr;
		int id = -1;
		double time = 0;
	};

	struct CallbackSample
	{
		double time;
		protocol::DriverPoseShmem::AugmentedPose frame;
	};

	struct Packet
	{
		const char* kind = "window";
		double start = 0, end = 0;
		uint64_t ticks = 0, skipped = 0, suppressed = 0, dropped = 0;
		Context context{};
		Trigger trigger{};
		Pairs pairs;
		LockStats lock;
		FilterStats filter;
		std::vector<DeviceSummary> devices;
		std::vector<Frame> frames;
		std::vector<CallbackSample> callbacks;
		bool callbacksTruncated = false;
	};

	struct Header
	{
		double qpc, app, metrics;
		int64_t unixMs;
		std::string driverBuild;
	};

	class Journal
	{
	public:
		explicit Journal(Header header);
		~Journal();
		void Submit(Packet&& packet);

	private:
		void Run();
		const Header header_;
		std::mutex mutex_;
		std::condition_variable wake_;
		std::deque<Packet> queue_;
		uint64_t dropped_ = 0;
		bool stopping_ = false;
		std::thread worker_;
	};

}
