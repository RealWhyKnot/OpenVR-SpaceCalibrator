#include "TrackingData.h"
#include "CalibrationCalc.h"
#include "CalibrationMetrics.h"
#include "VRState.h"

#include <algorithm>
#include <chrono>
#include <utility>

namespace spacecal::tracking {
	namespace {
		bool ValidId(int id)
		{
			return id >= 0 && static_cast<size_t>(id) < deviceCount;
		}

		size_t ResultIndex(int result)
		{
			switch (result) {
				case vr::TrackingResult_Uninitialized: return 0;
				case vr::TrackingResult_Calibrating_InProgress: return 1;
				case vr::TrackingResult_Calibrating_OutOfRange: return 2;
				case vr::TrackingResult_Running_OK: return 3;
				case vr::TrackingResult_Running_OutOfRange: return 4;
				case vr::TrackingResult_Fallback_RotationOnly: return 5;
				default: return 6;
			}
		}

		struct Availability
		{
			double last = NAN, lost = NAN;
			bool good = false;

			void Account(Health& stats, double time)
			{
				if (std::isfinite(lost) && time > last) {
					stats.lostMs += (time - last) * 1000;
					stats.longestLossMs = (std::max)(stats.longestLossMs, (time - lost) * 1000);
				}
				last = std::isfinite(last) ? (std::max)(last, time) : time;
			}

			bool Observe(Health& stats, double time, bool connected, bool valid, int result, bool usable)
			{
				++stats.count;
				stats.disconnected += !connected;
				stats.invalid += !valid;
				stats.usable += usable;
				++stats.results[ResultIndex(result)];
				const bool loss = good && !usable;
				const bool recovered = usable && std::isfinite(lost);
				Account(stats, time);
				if (loss) ++stats.losses;
				if (recovered) ++stats.recoveries;
				if (usable)
					lost = NAN;
				else if (!std::isfinite(lost))
					lost = last;
				good = usable;
				return loss;
			}
		};

		struct LiveDevice
		{
			DevicePose pose;
			Availability driver, runtime;
			bool streaming = false;
		};

		std::string SafeLabel(const std::string& text, const std::string& serial)
		{
			if (!serial.empty() && text.find(serial) != std::string::npos) return {};
			std::string result = text.substr(0, 96);
			for (auto& c : result)
				if (static_cast<unsigned char>(c) < 32 || static_cast<unsigned char>(c) > 126) c = '?';
			return result;
		}

		bool InClip(const Packet& packet, int id)
		{
			return packet.trigger.id == id || packet.context.reference == id || packet.context.target == id;
		}

		class CallbackHistory
		{
		public:
			void Push(double time, const protocol::DriverPoseShmem::AugmentedPose& frame, Packet& incident)
			{
				auto& slot = samples_[next_];
				if (size_ == samples_.size())
					overwritten_ = (std::max)(overwritten_, slot.time);
				else
					++size_;
				slot = {time, frame};
				next_ = (next_ + 1) % samples_.size();
				if (!incident.trigger.name || std::abs(time - incident.trigger.time) > halfSpan || !InClip(incident, frame.deviceId))
					return;
				if (incident.callbacks.size() < clipLimit)
					incident.callbacks.push_back(slot);
				else
					incident.callbacksTruncated = true;
			}

			void Copy(Packet& packet, bool manual) const
			{
				const auto start = packet.trigger.time - (manual ? 1.0 : halfSpan);
				const auto limit = manual ? samples_.size() : clipLimit / 2;
				packet.callbacksTruncated = overwritten_ >= start;
				packet.callbacks.reserve(manual ? size_ : clipLimit);
				for (size_t i = 1; i <= size_; ++i) {
					const auto& sample = samples_[(next_ + samples_.size() - i) % samples_.size()];
					if (sample.time < start || (!manual && !InClip(packet, sample.frame.deviceId))) continue;
					if (packet.callbacks.size() == limit) {
						packet.callbacksTruncated = true;
						break;
					}
					packet.callbacks.push_back(sample);
				}
				std::reverse(packet.callbacks.begin(), packet.callbacks.end());
			}

		private:
			static constexpr size_t clipLimit = 1024;
			static constexpr double halfSpan = 0.25;
			std::array<CallbackSample, 2048> samples_{};
			size_t next_ = 0, size_ = 0;
			double overwritten_ = -INFINITY;
		};

		void ClearCounts(DeviceSummary& stats)
		{
			DeviceSummary next;
			next.id = stats.id;
			next.deviceClass = stats.deviceClass;
			next.role = stats.role;
			next.system = std::move(stats.system);
			next.model = std::move(stats.model);
			stats = std::move(next);
		}
	}

	struct Log::Session
	{
		explicit Session(const Header& header) : journal(header)
		{
			window.start = latest = header.qpc;
			window.devices.resize(deviceCount);
			for (auto& frame : history)
				frame.poses.reserve(deviceCount);
		}

		void TriggerAt(const char* name, int id, double time)
		{
			const bool calibrating = id < 0 || id == window.context.reference || id == window.context.target;
			double& allowedAt = calibrating ? nextCalibrationIncident : nextIncident;
			if (time < allowedAt || incident.trigger.name) {
				++window.suppressed;
				return;
			}
			allowedAt = time + windowSeconds;
			incident.kind = "incident";
			incident.trigger = {name, id, time};
			incident.start = time;
			incident.context = window.context;
			incident.frames.reserve(48);
			CopyHistory(incident);
			callbacks.Copy(incident, false);
		}

		void CopyHistory(Packet& packet) const
		{
			for (size_t i = 0; i < history.size(); ++i) {
				const auto& frame = history[(next + i) % history.size()];
				if (frame.time < packet.trigger.time - 1.0 || frame.poses.empty()) continue;
				packet.start = (std::min)(packet.start, frame.time);
				packet.frames.push_back(frame);
			}
		}

		void FlushIncident()
		{
			if (!incident.trigger.name) return;
			incident.end = latest;
			incident.context = window.context;
			journal.Submit(std::move(incident));
			incident = {};
		}

		void FlushWindow()
		{
			if (!window.ticks) return;
			window.end = latest;
			Packet nextWindow;
			nextWindow.start = latest;
			nextWindow.context = window.context;
			nextWindow.devices = window.devices;
			for (size_t i = 0; i < deviceCount; ++i) {
				auto& stats = window.devices[i];
				if (stats.id < 0) continue;
				devices[i].driver.Account(stats.driver, latest);
				devices[i].runtime.Account(stats.runtime, latest);
				ClearCounts(nextWindow.devices[i]);
			}
			journal.Submit(std::move(window));
			window = std::move(nextWindow);
		}

		void Gap(LiveDevice& live, DeviceSummary& stats)
		{
			if (!live.streaming) return;
			live.streaming = false;
			++stats.gaps;
			TriggerAt("callback_gap", stats.id, live.pose.callback + kStalePoseSec);
		}

		Journal journal;
		std::array<LiveDevice, deviceCount> devices{};
		Packet window, incident;
		CallbackHistory callbacks;
		std::array<Frame, 21> history{};
		size_t next = 0;
		double latest = 0, nextSample = 0, nextIncident = 0, nextCalibrationIncident = 0, nextMark = 0;
		bool haveLock = false;
		uint8_t state = 0, reason = 0;
		uint32_t rebase = 0;
	};

	double ClockSeconds(int64_t ticks)
	{
		static const double frequency = [] {
			LARGE_INTEGER value;
			QueryPerformanceFrequency(&value);
			return static_cast<double>(value.QuadPart);
		}();
		return static_cast<double>(ticks) / frequency;
	}

	double ClockSeconds()
	{
		LARGE_INTEGER now;
		QueryPerformanceCounter(&now);
		return ClockSeconds(now.QuadPart);
	}

	Log& Current()
	{
		static Log instance;
		return instance;
	}

	Log::Log() = default;
	Log::~Log()
	{
		Stop();
	}

	void Log::Start(double qpc, double appTime, double metricsTime, const std::string& driverBuild)
	{
		if (session_ || !std::isfinite(qpc) || qpc < retryAt_) return;
		const auto utc = std::chrono::system_clock::now().time_since_epoch();
		const auto unixMs = std::chrono::duration_cast<std::chrono::milliseconds>(utc).count();
		try {
			session_ = std::make_unique<Session>(Header{qpc, appTime, metricsTime, unixMs, SafeLabel(driverBuild, {})});
		}
		catch (const std::system_error&) {
			retryAt_ = qpc + windowSeconds;
			Metrics::WriteDiagnosticEvent(Metrics::DiagnosticKind::Lifecycle,
			                              "Tracking log writer could not start. Retrying in 30 seconds.");
		}
	}

	void Log::Stop()
	{
		if (!session_) return;
		session_->FlushIncident();
		session_->FlushWindow();
		session_.reset();
	}

	void Log::Device(const VRDevice& device)
	{
		if (!session_ || !ValidId(device.id)) return;
		auto& stats = session_->window.devices[device.id];
		stats.id = device.id;
		stats.deviceClass = device.deviceClass;
		stats.role = device.controllerRole;
		stats.model = SafeLabel(device.model, device.serial);
		stats.system = SafeLabel(device.trackingSystem, device.serial);
	}

	void Log::Callback(double time, const protocol::DriverPoseShmem::AugmentedPose& frame)
	{
		if (!session_ || !ValidId(frame.deviceId) || !std::isfinite(time)) return;
		const int id = frame.deviceId;
		auto& live = session_->devices[id];
		auto& stats = session_->window.devices[id];
		auto& pose = live.pose;
		pose.id = stats.id = id;
		const auto& input = frame.pose;
		const bool wasSeen = std::isfinite(pose.callback);
		const double dt = time - pose.callback;
		if (wasSeen) {
			if (dt > kStalePoseSec) session_->Gap(live, stats);
			if (dt < 0)
				++stats.outOfOrder;
			else
				stats.intervals.Add(dt * 1000);
			if (pose.basis != frame.referenceBasisGeneration) {
				++stats.basisChanges;
				session_->TriggerAt("basis_change", id, time);
			}
			if (pose.epoch != frame.continuityEpoch) ++stats.epochChanges;
		}
		live.streaming = wasSeen && dt <= kStalePoseSec;
		if (!std::isfinite(stats.first)) stats.first = time;
		stats.last = time;
		const bool finite = PoseIsFinite(input);
		const bool offsetOk = headlock::ValidPoseOffset(input.poseTimeOffset);
		const bool usable = input.poseIsValid && input.deviceIsConnected && input.result == vr::TrackingResult_Running_OK && finite &&
		                    offsetOk && frame.admission == protocol::PoseAdmission::Ready;
		stats.badPose += !finite;
		stats.badOffset += !offsetOk;
		stats.recovering += frame.admission == protocol::PoseAdmission::RecoveringOrigin;
		stats.unavailable += frame.admission == protocol::PoseAdmission::Unavailable;
		stats.offsets.Add(input.poseTimeOffset * 1000);
		if (live.driver.Observe(stats.driver, time, input.deviceIsConnected, input.poseIsValid, input.result, usable))
			session_->TriggerAt("driver_loss", id, time);
		if (usable) {
			const auto world = DriverPoseWorld(input);
			if (pose.usable && dt > 0 && dt <= kStalePoseSec && pose.basis == frame.referenceBasisGeneration) {
				const double step = headlock::Distance(world, pose.world);
				const double angle = headlock::Turn(world, pose.world) / headlock::kDeg;
				stats.steps.Add(step * 1000);
				stats.turns.Add(angle);
				if (step > (std::max)(0.100, 6 * dt) || angle > (std::max)(15.0, 720 * dt)) {
					++stats.jumps;
					session_->TriggerAt("large_step", id, time);
				}
			}
			pose.world = world;
		}
		pose.callback = time;
		pose.offset = input.poseTimeOffset;
		pose.valid = input.poseIsValid;
		pose.connected = input.deviceIsConnected;
		pose.result = input.result;
		pose.usable = usable;
		pose.admission = frame.admission;
		pose.epoch = frame.continuityEpoch;
		pose.basis = frame.referenceBasisGeneration;
		session_->callbacks.Push(time, frame, session_->incident);
	}

	void Log::Runtime(int id, double time, const vr::TrackedDevicePose_t& pose)
	{
		if (!session_ || !ValidId(id) || !std::isfinite(time)) return;
		auto& live = session_->devices[id];
		auto& stats = session_->window.devices[id];
		if (!pose.bDeviceIsConnected && stats.id < 0) return;
		live.pose.id = stats.id = id;
		live.pose.runtime = time;
		live.pose.runtimePose = pose;
		bool usable = pose.bDeviceIsConnected && pose.bPoseIsValid;
		if (usable) {
			for (const auto& row : pose.mDeviceToAbsoluteTracking.m)
				for (float v : row)
					usable = usable && std::isfinite(v);
			stats.badRuntimePose += !usable;
		}
		usable = usable && pose.eTrackingResult == vr::TrackingResult_Running_OK;
		if (live.runtime.Observe(stats.runtime, time, pose.bDeviceIsConnected, pose.bPoseIsValid, pose.eTrackingResult, usable))
			session_->TriggerAt("runtime_loss", id, time);
		if (usable) {
			const auto norm = [](const auto& v) {
				return std::hypot(v.v[0], v.v[1], v.v[2]);
			};
			stats.speeds.Add(norm(pose.vVelocity));
			stats.angularSpeeds.Add(norm(pose.vAngularVelocity) / headlock::kDeg);
		}
	}

	void Log::Pair(PairAvailability availability, const PairTiming& timing, bool admitted)
	{
		if (!session_) return;
		auto& pairs = session_->window.pairs;
		switch (availability) {
			case PairAvailability::Gap: ++pairs.gap; return;
			case PairAvailability::Waiting: ++pairs.waiting; return;
			case PairAvailability::Skewed: ++pairs.skewed; break;
			case PairAvailability::Fresh: ++pairs.fresh; break;
		}
		const auto reason = static_cast<size_t>(timing.rejection);
		if (reason < pairs.rejections.size()) ++pairs.rejections[reason];
		pairs.admitted += admitted;
		pairs.locked += timing.lagLocked;
		if (timing.lagLocked) pairs.lag.Add(timing.lag * 1000);
		pairs.rawSkew.Add((timing.referenceTime - timing.targetTime) * 1000);
		pairs.residual.Add(timing.ResidualSeconds() * 1000);
	}

	void Log::Solve(bool applied, bool fromFilter, SolveRejection rejection)
	{
		if (!session_) return;
		auto& pairs = session_->window.pairs;
		++pairs.solves;
		if (applied) {
			++pairs.applied;
			pairs.filter += fromFilter;
		}
		else {
			pairs.lowRotation += rejection == SolveRejection::LowRotation;
			pairs.validation += rejection == SolveRejection::FailedValidation;
			pairs.noisier += rejection == SolveRejection::NoisierThanCurrent;
		}
	}

	void Log::FilterBatch(const CalibrationCalc& calibration)
	{
		if (!session_) return;
		const auto& filter = calibration.Filter();
		auto& stats = session_->window.filter;
		++stats.batches;
		stats.failed += !filter.LastBatchOk();
		stats.provisional += calibration.FilterActive() && !calibration.FilterMountVerified();
		stats.verified += calibration.FilterMountVerified();
		stats.softLocked += filter.SoftLocked();
		stats.noiseMm.Add(filter.NoiseFloorMm());
		stats.noiseDeg.Add(filter.NoiseFloorDeg());
		stats.jumpScale.Add(filter.CurrentJumpThresholdScale());
		stats.restarts += filter.LastEvent().kind == jointcal::FilterEvent::Jump;
		stats.mountChanges += filter.LastEvent().kind == jointcal::FilterEvent::MountReplace;
		const auto& check = filter.LastMountDiag();
		if (check.evaluated) {
			++stats.mountChecks;
			stats.accepted += check.accepted;
			stats.mountEig.Add(check.maxEig);
			if (!check.accepted) stats.lastRejection = jointcal::MountRejectName(check.reject);
		}
	}

	void Log::FilterHold()
	{
		if (session_) ++session_->window.filter.holds;
	}

	void Log::Fallback()
	{
		if (session_) ++session_->window.filter.fallbacks;
	}

	void Log::HeadLock(double time, int phase, const protocol::HeadLockStatus& status)
	{
		if (!session_) return;
		auto& s = *session_;
		auto& lock = s.window.lock;
		if (s.haveLock && (s.state != status.state || s.reason != status.reason || s.rebase != status.rebaseGeneration)) {
			++lock.changes;
			if (s.rebase != status.rebaseGeneration)
				s.TriggerAt("rebase", -1, time);
			else if (status.state == protocol::HeadLockHolding)
				s.TriggerAt("hold", -1, time);
		}
		s.haveLock = true;
		s.state = status.state;
		s.reason = status.reason;
		s.rebase = status.rebaseGeneration;
		++lock.polls;
		if (status.reason < lock.reasons.size()) ++lock.reasons[status.reason];
		if (status.state < lock.states.size()) ++lock.states[status.state];
		lock.innovationMm.Add(status.innovationMm);
		lock.innovationDeg.Add(status.innovationDeg);
		lock.deltaMm.Add(status.deltaMm);
		lock.deltaDeg.Add(status.deltaDeg);
		lock.trackerAge.Add(status.trackerAgeMs);
		lock.phase = phase;
		lock.last = status;
	}

	void Log::Tick(double qpc, const Context& context, uint64_t skipped)
	{
		if (!session_ || !std::isfinite(qpc)) return;
		auto& s = *session_;
		s.latest = qpc;
		s.window.context = context;
		s.window.skipped += skipped;
		if (skipped) s.TriggerAt("missed_callbacks", -1, qpc);
		++s.window.ticks;
		auto& frame = s.history[s.next];
		frame.poses.clear();
		frame.time = -INFINITY;
		frame.context = context;
		for (auto& device : s.devices) {
			const auto& pose = device.pose;
			if (pose.id < 0) continue;
			auto& stats = s.window.devices[pose.id];
			if (std::isfinite(pose.callback)) {
				const double age = qpc - pose.callback;
				stats.maxAgeMs = (std::max)(stats.maxAgeMs, age * 1000);
				if (age > kStalePoseSec) s.Gap(device, stats);
			}
			frame.poses.push_back(pose);
		}
		frame.time = qpc;
		s.next = (s.next + 1) % s.history.size();
		if (qpc >= s.nextSample) {
			if (!frame.poses.empty()) s.window.frames.push_back(frame);
			s.nextSample = qpc + 1.0;
		}
		if (s.incident.trigger.name) {
			s.incident.frames.push_back(frame);
			if (qpc - s.incident.trigger.time >= 1.0 || s.incident.frames.size() >= 48) s.FlushIncident();
		}
		if (qpc - s.window.start >= windowSeconds) s.FlushWindow();
	}

	void Log::Mark(double qpc)
	{
		if (!session_ || !std::isfinite(qpc) || qpc < session_->nextMark) return;
		session_->nextMark = qpc + 1.0;
		Packet packet;
		packet.kind = "mark";
		packet.start = packet.end = qpc;
		packet.trigger = {"user", -1, qpc};
		packet.context = session_->window.context;
		session_->CopyHistory(packet);
		session_->callbacks.Copy(packet, true);
		session_->journal.Submit(std::move(packet));
	}

}
