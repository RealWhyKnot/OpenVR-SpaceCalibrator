#include "ServerTrackedDeviceProvider.h"
#include "BuildId.h"
#include "Logging.h"
#include "HookGate.h"
#include "InterfaceHookInjector.h"
#include "IsometryTransform.h"
#include "SkeletalHook.h"
#include "StickHook.h"
#include "Version.h"

#include <array>
#include <chrono>
#include <cmath>
#include <ctime>
#include <limits>
#include <random>

namespace {
	void ResetHeadLockLogThrottle();
	double QpcSeconds(int64_t ticks);

	std::wstring DefaultDriverLogFolder()
	{
		const DWORD overrideLength = GetEnvironmentVariableW(L"SPACECAL_LOG_DIR", nullptr, 0);
		const auto* variable = overrideLength ? L"SPACECAL_LOG_DIR" : L"USERPROFILE";
		const DWORD capacity = overrideLength ? overrideLength : GetEnvironmentVariableW(variable, nullptr, 0);
		if (!capacity) return {};
		std::wstring folder(capacity, L'\0');
		const DWORD length = GetEnvironmentVariableW(variable, folder.data(), capacity);
		if (!length || length >= capacity) return {};
		folder.resize(length);
		if (!overrideLength) folder += L"\\AppData\\LocalLow\\SpaceCalibrator\\Logs";
		return folder;
	}

	bool DriverHeadLockTraceEnvEnabled()
	{
		char value[2]{};
		return GetEnvironmentVariableA("SPACECAL_HEADLOCK_TRACE", value, sizeof value) == 1 && value[0] == '1';
	}

	void LogClockCorrelation(double qpcSec)
	{
		const auto now = std::chrono::system_clock::now();
		const auto secs = std::chrono::time_point_cast<std::chrono::seconds>(now);
		const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - secs).count();
		const std::time_t tt = std::chrono::system_clock::to_time_t(secs);
		std::tm utc{};
		gmtime_s(&utc, &tt);
		LOG("driver session clock utc=%04d-%02d-%02dT%02d:%02d:%02d.%03lldZ qpc=%.6f", utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday,
		    utc.tm_hour, utc.tm_min, utc.tm_sec, (long long)ms, qpcSec);
	}
}

vr::EVRInitError ServerTrackedDeviceProvider::Init(vr::IVRDriverContext* pDriverContext)
{
	std::lock_guard lock(lifecycleMutex);
	if (sessionActive || retainedHookState) return vr::VRInitError_Driver_Failed;
	return InitSession(pDriverContext);
}

vr::EVRInitError ServerTrackedDeviceProvider::InitSession(vr::IVRDriverContext* pDriverContext)
try {
	TRACE("ServerTrackedDeviceProvider::Init()");
	if (!pDriverContext) return vr::VRInitError_Init_InterfaceNotFound;
	OpenOwnedLogFileIfDefault();
	LOG("OpenVR-SpaceCalibratorDriver " SPACECAL_VERSION_STRING " build " SPACECAL_BUILD_ID " starting");
	const auto contextResult = vr::InitServerDriverContext(pDriverContext);
	if (contextResult != vr::VRInitError_None) {
		vr::CleanupDriverContext();
		CloseOwnedLogFileIfOpen();
		return contextResult;
	}
	if (!shmem.Create(OPENVR_SPACECALIBRATOR_SHMEM_NAME)) {
		LOG("%s", "Could not acquire pose shared memory for the driver");
		vr::CleanupDriverContext();
		CloseOwnedLogFileIfOpen();
		return vr::VRInitError_Driver_Failed;
	}

	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
		transforms[id] = DeviceTransform{};
		ipcDesired[id] = DesiredTransform{};
		ipcRejectLogged[id] = false;
		lastStatsSnapshots[id] = SmoothingStatsSnapshot{};
		desiredLocks[id].Write(ipcDesired[id]);
		statsLocks[id].Write(SmoothingStatsSnapshot{});
		trackerSnapshots[id].writeIndex.store(0, std::memory_order_relaxed);
		for (auto& slot : trackerSnapshots[id].slots) {
			slot.Write(TrackerSnapshot{});
		}
	}
	ipcFingerCfg = protocol::FingerSmoothingConfig{};
	fingerCfgLock.Write(ipcFingerCfg);
	fingerSmoothingEnabled_.store(false, std::memory_order_release);
	headLock = HeadLockRuntime{};
	ipcHeadLock = {protocol::DefaultHeadLockConfig(), 0};
	headLockCfgLock.Write(ipcHeadLock);
	headLockStatusLock.Write(headLock.published);
	headLockOriginEvent.store(0, std::memory_order_relaxed);
	headLockTracker.store(UINT32_MAX, std::memory_order_relaxed);
	ResetHeadLockLogThrottle();
	const auto logFolder = DefaultDriverLogFolder();
	headLockTrace.Configure(logFolder, !logFolder.empty() && DriverHeadLockTraceEnvEnabled() ? logFolder + L"\\headlock_trace.txt" : L"");
	LogClockCorrelation(QpcSeconds(HeadLockNow()));

	ipcSettings = DriverSettings{};
	auto& alignmentSpeedParams = ipcSettings.alignment;

	alignmentSpeedParams.thr_rot_tiny = 0.1f * (EIGEN_PI / 180.0f);
	alignmentSpeedParams.thr_rot_small = 1.0f * (EIGEN_PI / 180.0f);
	alignmentSpeedParams.thr_rot_large = 5.0f * (EIGEN_PI / 180.0f);

	alignmentSpeedParams.thr_trans_tiny = 0.1f / 1000.0;
	alignmentSpeedParams.thr_trans_small = 1.0f / 1000.0;
	alignmentSpeedParams.thr_trans_large = 20.0f / 1000.0;

	alignmentSpeedParams.align_speed_tiny = 0.05f;
	alignmentSpeedParams.align_speed_small = 0.2f;
	alignmentSpeedParams.align_speed_large = 2.0f;

	settingsLock.Write(ipcSettings);

	spacecal::skeletal_hook::Init(this);
	spacecal::stick_hook::Init();
	if (InstallHooks(pDriverContext) && server.Run()) {
		OpenHooks(this);
		sessionActive = true;
		return vr::VRInitError_None;
	}
	CleanupSession();
	return vr::VRInitError_Driver_Failed;
}
catch (...) {
	LOG("%s", "Driver startup failed with an exception");
	CleanupSession();
	return vr::VRInitError_Driver_Failed;
}

void ServerTrackedDeviceProvider::Cleanup()
{
	std::lock_guard lock(lifecycleMutex);
	CleanupSession();
}

void ServerTrackedDeviceProvider::CleanupSession()
{
	TRACE("ServerTrackedDeviceProvider::Cleanup()");
	sessionActive = false;
	retainedHookState = !CloseAndDrainHooks();
	server.Stop();
	if (!retainedHookState) {
		spacecal::skeletal_hook::Shutdown();
		spacecal::stick_hook::Shutdown();
		shmem.Close();
		VR_CLEANUP_SERVER_DRIVER_CONTEXT();
	}
	headLockTrace.CloseStream();
	if (!retainedHookState) {
		LOG("%s", "OpenVR-SpaceCalibratorDriver stopped");
	}
	LogFlush();
	if (!retainedHookState) {
		CloseOwnedLogFileIfOpen();
	}
}

namespace {


	double QpcFrequency()
	{
		static const double frequency = [] {
			LARGE_INTEGER value{};
			QueryPerformanceFrequency(&value);
			return (double)value.QuadPart;
		}();
		return frequency;
	}

	vr::HmdQuaternion_t convert(const Eigen::Quaterniond& q)
	{
		vr::HmdQuaternion_t result;
		result.w = q.w();
		result.x = q.x();
		result.y = q.y();
		result.z = q.z();
		return result;
	}

	vr::HmdVector3_t convert(const Eigen::Vector3d& v)
	{
		vr::HmdVector3_t result;
		result.v[0] = (float)v.x();
		result.v[1] = (float)v.y();
		result.v[2] = (float)v.z();
		return result;
	}

	Eigen::Quaterniond convert(const vr::HmdQuaternion_t& q)
	{
		return Eigen::Quaterniond(q.w, q.x, q.y, q.z);
	}

	Eigen::Vector3d convert(const vr::HmdVector3d_t& v)
	{
		return Eigen::Vector3d(v.v[0], v.v[1], v.v[2]);
	}

	Eigen::Vector3d convert(const double* arr)
	{
		return Eigen::Vector3d(arr[0], arr[1], arr[2]);
	}

	IsoTransform toIsoWorldTransform(const vr::DriverPose_t& pose)
	{
		Eigen::Quaterniond rot(pose.qWorldFromDriverRotation.w, pose.qWorldFromDriverRotation.x, pose.qWorldFromDriverRotation.y,
		                       pose.qWorldFromDriverRotation.z);
		Eigen::Vector3d trans(pose.vecWorldFromDriverTranslation[0], pose.vecWorldFromDriverTranslation[1],
		                      pose.vecWorldFromDriverTranslation[2]);

		return IsoTransform(rot, trans);
	}

	IsoTransform toIsoPose(const vr::DriverPose_t& pose)
	{
		auto worldXform = toIsoWorldTransform(pose);

		Eigen::Quaterniond rot(pose.qRotation.w, pose.qRotation.x, pose.qRotation.y, pose.qRotation.z);
		Eigen::Vector3d trans(pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2]);

		return worldXform * IsoTransform(rot, trans);
	}

	bool Finite(double v)
	{
		return std::fabs(v) <= std::numeric_limits<double>::max();
	}

	bool IsFinite(const IsoTransform& t)
	{
		return Finite(t.translation.x()) && Finite(t.translation.y()) && Finite(t.translation.z()) && Finite(t.rotation.w()) &&
		       Finite(t.rotation.x()) && Finite(t.rotation.y()) && Finite(t.rotation.z());
	}

	constexpr double kHeadLockStaleSeconds = spacecal::headlock::kPairAgeSeconds;
	constexpr double kHeadLockStatusSeconds = 0.05;
	constexpr double kHeadLockEnterMm = 6.0;
	constexpr double kHeadLockEnterDeg = 0.6;
	constexpr double kHeadLockLeaveMm = 12.0;
	constexpr double kHeadLockLeaveDeg = 1.2;
	constexpr double kHeadLockMotionLatencySeconds = 0.015;
	constexpr double kHeadLockMotionExtraMm = 18.0;
	constexpr double kHeadLockMotionExtraDeg = 3.0;
	constexpr double kHeadLockHoldLogThrottleSeconds = 10.0;
	constexpr float kHeadLockAgeCapMs = 9999.0f;

	const char* HeadLockStateName(uint8_t state)
	{
		switch (state) {
			case protocol::HeadLockOff: return "off";
			case protocol::HeadLockLocking: return "locking";
			case protocol::HeadLockLocked: return "locked";
			case protocol::HeadLockHolding: return "holding";
			case protocol::HeadLockExiting: return "exiting";
			default: return "unknown";
		}
	}

	const char* HeadLockReasonName(uint8_t reason)
	{
		switch (reason) {
			case protocol::HeadLockReasonNone: return "none";
			case protocol::HeadLockReasonTrackerLost: return "tracker_lost";
			case protocol::HeadLockReasonTrackerStale: return "tracker_stale";
			case protocol::HeadLockReasonSettling: return "settling";
			case protocol::HeadLockReasonHmdInvalid: return "hmd_invalid";
			case protocol::HeadLockReasonOriginPending: return "origin_pending";
			case protocol::HeadLockReasonTrackerQuarantine: return "tracker_quarantine";
			case protocol::HeadLockReasonOriginRecovery: return "origin_recovery";
			case protocol::HeadLockReasonPairSkew: return "pair_skew";
			case protocol::HeadLockReasonOutputLimit: return "output_limit";
			case protocol::HeadLockReasonVerifyingReturn: return "verifying_return";
			case protocol::HeadLockReasonMountUnverified: return "mount_unverified";
			case protocol::HeadLockReasonOriginUnverified: return "origin_unverified";
			default: return "unknown";
		}
	}

	bool IsCriticalHeadLockTransition(uint8_t state, uint8_t reason, bool rebaseChanged)
	{
		return rebaseChanged || state == protocol::HeadLockExiting || state == protocol::HeadLockOff ||
		       reason == protocol::HeadLockReasonOutputLimit || reason == protocol::HeadLockReasonMountUnverified ||
		       reason == protocol::HeadLockReasonOriginUnverified || reason == protocol::HeadLockReasonOriginPending ||
		       reason == protocol::HeadLockReasonOriginRecovery || reason == protocol::HeadLockReasonTrackerQuarantine;
	}

	struct HeadLockLogThrottle
	{
		std::mutex mutex;
		std::array<double, 16> lastHoldSeconds{};
		double lastOrdinarySeconds = -INFINITY;
		bool hasLastLogged = false;
		uint8_t lastLoggedState = protocol::HeadLockOff;
		uint8_t lastLoggedReason = protocol::HeadLockReasonNone;

		HeadLockLogThrottle() { lastHoldSeconds.fill(-INFINITY); }

		void Reset()
		{
			std::lock_guard lock(mutex);
			lastHoldSeconds.fill(-INFINITY);
			lastOrdinarySeconds = -INFINITY;
			hasLastLogged = false;
			lastLoggedState = protocol::HeadLockOff;
			lastLoggedReason = protocol::HeadLockReasonNone;
		}

		bool Allow(uint8_t state, uint8_t reason, bool rebaseChanged, double seconds)
		{
			std::lock_guard lock(mutex);
			if (!rebaseChanged && hasLastLogged && state == lastLoggedState && reason == lastLoggedReason) return false;
			if (state == protocol::HeadLockHolding && !rebaseChanged) {
				const size_t idx = (std::min)(static_cast<size_t>(reason), lastHoldSeconds.size() - 1);
				const double last = lastHoldSeconds[idx];
				if (seconds >= last && seconds - last < kHeadLockHoldLogThrottleSeconds) return false;
				lastHoldSeconds[idx] = seconds;
			}
			else if (!IsCriticalHeadLockTransition(state, reason, rebaseChanged) &&
			         (state == protocol::HeadLockLocked || state == protocol::HeadLockLocking) && hasLastLogged &&
			         (lastLoggedState == protocol::HeadLockLocked || lastLoggedState == protocol::HeadLockLocking)) {
				if (seconds >= lastOrdinarySeconds && seconds - lastOrdinarySeconds < 1.0) return false;
				lastOrdinarySeconds = seconds;
			}
			hasLastLogged = true;
			lastLoggedState = state;
			lastLoggedReason = reason;
			return true;
		}
	};

	HeadLockLogThrottle g_headLockLogThrottle;

	void ResetHeadLockLogThrottle()
	{
		g_headLockLogThrottle.Reset();
	}

	void LogHeadLockTransition(const protocol::HeadLockStatus& status, const spacecal::headlock::Filter& filter, bool rebaseChanged,
	                           double seconds)
	{
		if (!g_headLockLogThrottle.Allow(status.state, status.reason, rebaseChanged, seconds)) return;
		const auto write = IsCriticalHeadLockTransition(status.state, status.reason, rebaseChanged) ? LogLine : LogDiagnosticLine;
		char skew[32] = "na", lag[32] = "na";
		if (std::isfinite(filter.LastPairSkewMs())) std::snprintf(skew, sizeof skew, "%.1fms", filter.LastPairSkewMs());
		if (filter.LatencyLocked()) std::snprintf(lag, sizeof lag, "%.1fms", filter.EstimatedLagSeconds() * 1000.0);
		write("head-lock %s (%s) inn=%.1fmm/%.2fdeg delta=%.1fmm/%.2fdeg rebase=%.1fmm/%.2fdeg skew=%s lag=%s age=%.0fms rebases=%u",
		      HeadLockStateName(status.state), HeadLockReasonName(status.reason), status.innovationMm, status.innovationDeg, status.deltaMm,
		      status.deltaDeg, status.rebaseMm, status.rebaseDeg, skew, lag, status.trackerAgeMs, status.rebaseGeneration);
	}

	int64_t QpcNow()
	{
		LARGE_INTEGER value{};
		QueryPerformanceCounter(&value);
		return value.QuadPart;
	}

	double QpcSeconds(int64_t ticks)
	{
		return (double)ticks / QpcFrequency();
	}

	double CaptureOffset(const vr::DriverPose_t& pose)
	{
		return Finite(pose.poseTimeOffset) ? pose.poseTimeOffset : 0.0;
	}

	double PoseSeconds(int64_t callback, const vr::DriverPose_t& pose)
	{
		return QpcSeconds(callback) + CaptureOffset(pose);
	}

	spacecal::headlock::Pose HeadLockPose(const IsoTransform& pose)
	{
		return {{pose.rotation.w(), pose.rotation.x(), pose.rotation.y(), pose.rotation.z()},
		        {pose.translation.x(), pose.translation.y(), pose.translation.z()}};
	}

	IsoTransform AsIso(const spacecal::headlock::Pose& pose)
	{
		return {Eigen::Quaterniond(pose.q.w, pose.q.x, pose.q.y, pose.q.z), Eigen::Vector3d(pose.p.x, pose.p.y, pose.p.z)};
	}

	void ApplyHeadLockWorld(vr::DriverPose_t& pose, IsoTransform origin)
	{
		const double norm = origin.rotation.norm();
		if (!IsFinite(origin) || norm <= 1e-6) return;
		origin.rotation.coeffs() /= norm;
		pose.vecWorldFromDriverTranslation[0] = origin.translation.x();
		pose.vecWorldFromDriverTranslation[1] = origin.translation.y();
		pose.vecWorldFromDriverTranslation[2] = origin.translation.z();
		pose.qWorldFromDriverRotation = convert(origin.rotation);
	}

	void ApplyHeadLockPose(vr::DriverPose_t& pose, const spacecal::headlock::Pose& corrected)
	{
		const IsoTransform local(convert(pose.qRotation), convert(pose.vecPosition));
		const Eigen::Quaterniond inverse = local.rotation.inverse();
		ApplyHeadLockWorld(pose, AsIso(corrected) * IsoTransform(inverse, inverse * -local.translation));
	}

	bool PoseFinite(const vr::DriverPose_t& pose, bool kinematics)
	{
		for (int i = 0; i < 3; ++i) {
			if (!Finite(pose.vecPosition[i]) || !Finite(pose.vecWorldFromDriverTranslation[i])) return false;
			if (kinematics && (!Finite(pose.vecVelocity[i]) || !Finite(pose.vecAngularVelocity[i]) || !Finite(pose.vecAcceleration[i])))
				return false;
		}
		const double q[8] = {pose.qRotation.w,
		                     pose.qRotation.x,
		                     pose.qRotation.y,
		                     pose.qRotation.z,
		                     pose.qWorldFromDriverRotation.w,
		                     pose.qWorldFromDriverRotation.x,
		                     pose.qWorldFromDriverRotation.y,
		                     pose.qWorldFromDriverRotation.z};
		for (double v : q) {
			if (!Finite(v)) return false;
		}
		return true;
	}

	bool IsUsable(const protocol::SetDeviceTransform& t)
	{
		if (t.updateTranslation && !(Finite(t.translation.v[0]) && Finite(t.translation.v[1]) && Finite(t.translation.v[2]))) {
			return false;
		}
		if (t.updateRotation) {
			if (!(Finite(t.rotation.w) && Finite(t.rotation.x) && Finite(t.rotation.y) && Finite(t.rotation.z))) {
				return false;
			}
			const double norm = std::sqrt(t.rotation.w * t.rotation.w + t.rotation.x * t.rotation.x + t.rotation.y * t.rotation.y +
			                              t.rotation.z * t.rotation.z);
			if (!(norm > 1e-6)) return false;
		}
		if (t.updateScale && !(Finite(t.scale) && t.scale > 0.0)) return false;
		return true;
	}
}


ServerTrackedDeviceProvider::DeltaSize
ServerTrackedDeviceProvider::GetTransformDeltaSize(const protocol::AlignmentSpeedParams& alignmentSpeedParams, DeltaSize prior_delta,
                                                   const IsoTransform& deviceWorldPose, const IsoTransform& src,
                                                   const IsoTransform& target) const
{
	const auto src_pose = src * deviceWorldPose;
	const auto target_pose = target * deviceWorldPose;

	const double trans_delta = (src_pose.translation - target_pose.translation).norm();
	const double rot_delta = src_pose.rotation.angularDistance(target_pose.rotation);

	if (trans_delta <= alignmentSpeedParams.thr_trans_tiny && rot_delta <= alignmentSpeedParams.thr_rot_tiny) {
		return DeltaSize::TINY;
	}

	DeltaSize level = DeltaSize::TINY;
	if (trans_delta > alignmentSpeedParams.thr_trans_large || rot_delta > alignmentSpeedParams.thr_rot_large) {
		level = DeltaSize::LARGE;
	}
	else if (trans_delta > alignmentSpeedParams.thr_trans_small || rot_delta > alignmentSpeedParams.thr_rot_small) {
		level = DeltaSize::SMALL;
	}

	return std::max(prior_delta, level);
}

double ServerTrackedDeviceProvider::GetTransformRate(const protocol::AlignmentSpeedParams& alignmentSpeedParams, DeltaSize delta) const
{
	switch (delta) {
		case DeltaSize::TINY: return alignmentSpeedParams.align_speed_tiny;
		case DeltaSize::SMALL: return alignmentSpeedParams.align_speed_small;
		default: return alignmentSpeedParams.align_speed_large;
	}
}

void ServerTrackedDeviceProvider::BlendTransform(DeviceTransform& device, const IsoTransform& deviceWorldPose, int64_t now) const
{
	const double timestamp = blendClock ? blendClock() : QpcSeconds(now);
	if (!device.hasLastPoll) {
		device.lastPoll = timestamp;
		device.hasLastPoll = true;
		return;
	}
	const double rawDt = timestamp - device.lastPoll;
	device.lastPoll = timestamp;
	if (!(rawDt > 0.0) || !Finite(rawDt)) return;

	const double dt = std::min(rawDt, 0.1);
	const double rawRate = GetTransformRate(device.settings.alignment, device.currentRate);
	if (!Finite(rawRate) || !(rawRate > 0.0)) return;
	const double alpha = 1.0 - std::exp(-rawRate * dt);
	if (!(alpha > 0.0) || !Finite(alpha)) return;

	device.transform = device.transform.interpolateAround(alpha, device.targetTransform, deviceWorldPose.translation);
}

void ServerTrackedDeviceProvider::ApplyTransform(DeviceTransform& device, vr::DriverPose_t& devicePose) const
{
	auto deviceWorldTransform = toIsoWorldTransform(devicePose);
	deviceWorldTransform = device.transform * deviceWorldTransform;
	devicePose.vecWorldFromDriverTranslation[0] = deviceWorldTransform.translation(0);
	devicePose.vecWorldFromDriverTranslation[1] = deviceWorldTransform.translation(1);
	devicePose.vecWorldFromDriverTranslation[2] = deviceWorldTransform.translation(2);
	devicePose.qWorldFromDriverRotation = convert(deviceWorldTransform.rotation);
}

bool ServerTrackedDeviceProvider::SetDeviceTransform(const protocol::SetDeviceTransform& newTransform)
{
	if (newTransform.openVRID >= vr::k_unMaxTrackedDeviceCount) {
		return false;
	}

	const uint32_t id = newTransform.openVRID;
	if (!IsUsable(newTransform)) {
		if (!ipcRejectLogged[id]) {
			ipcRejectLogged[id] = true;
			LOG("ignoring a calibration for device %u with a non-finite value or a scale <= 0", id);
		}
		return false;
	}

	DesiredTransform& d = ipcDesired[id];
	d.enabled = newTransform.enabled;

	if (newTransform.updateTranslation) {
		for (int i = 0; i < 3; ++i) {
			d.translation[i] = newTransform.translation.v[i];
		}
		if (!newTransform.lerp) ++d.snapTranslationGen;
	}

	if (newTransform.updateRotation) {
		d.rotation[0] = newTransform.rotation.w;
		d.rotation[1] = newTransform.rotation.x;
		d.rotation[2] = newTransform.rotation.y;
		d.rotation[3] = newTransform.rotation.z;
		if (!newTransform.lerp) ++d.snapRotationGen;
	}

	if (newTransform.updateScale) d.scale = newTransform.scale;

	d.quash = newTransform.quash;
	d.smooth = newTransform.smooth;
	desiredLocks[id].Write(d);
	return true;
}

bool ServerTrackedDeviceProvider::HandleSetAlignmentSpeedParams(const protocol::AlignmentSpeedParams params)
{
	if (!protocol::AlignmentSpeedParamsValid(params)) {
		static std::atomic<bool> logged{false};
		if (!logged.exchange(true)) {
			LOG("%s", "ignoring alignment speed params with a non-finite or negative value");
		}
		return false;
	}
	ipcSettings.alignment = params;
	settingsLock.Write(ipcSettings);
	return true;
}

void ServerTrackedDeviceProvider::HandleSetSmoothingParams(const protocol::SmoothingParams& params)
{
	const uint8_t strength = params.strength > 100 ? 100 : params.strength;
	const bool changed = ipcSettings.smoothingStrength != strength;
	ipcSettings.smoothingStrength = strength;
	ipcSettings.filter = spacecal::ParamsFromStrength(strength);
	ipcSettings.predictionScale = spacecal::PredictionScaleFromStrength(strength);
	if (changed) ++ipcSettings.filterResetGen;
	settingsLock.Write(ipcSettings);
	if (changed) {
		LOG("smoothing strength %u%% (cutoff=%.2fHz beta=%.1fHz/mps prediction=%.2f)", (unsigned)strength, ipcSettings.filter.minCutoffHz,
		    ipcSettings.filter.beta, ipcSettings.predictionScale);
	}
}

void ServerTrackedDeviceProvider::SetFingerSmoothingConfig(const protocol::FingerSmoothingConfig& config)
{
	protocol::FingerSmoothingConfig clamped = config;
	if (clamped.strength > 100) clamped.strength = 100;
	for (auto& value : clamped.perFinger) {
		if (value > 100) value = 100;
	}
	clamped.fingerMask &= protocol::kAllFingersMask;

	clamped._pad = 0;

	const protocol::FingerSmoothingConfig previous = ipcFingerCfg;
	const bool changed = previous.strength != clamped.strength || previous.fingerMask != clamped.fingerMask ||
	                     std::memcmp(previous.perFinger, clamped.perFinger, sizeof clamped.perFinger) != 0;
	ipcFingerCfg = clamped;
	fingerCfgLock.Write(clamped);

	const uint16_t reseedBits = spacecal::skeletal::ComputeFingerSmoothingReseedBits(previous, clamped);
	spacecal::skeletal_hook::MarkFingersNeedReseed(reseedBits);

	bool anyActive = false;
	if (clamped.fingerMask != 0) {
		for (int i = 0; i < 10; ++i) {
			if ((clamped.fingerMask & (1u << i)) == 0) continue;
			const uint8_t s = clamped.perFinger[i] ? clamped.perFinger[i] : clamped.strength;
			if (s != 0) {
				anyActive = true;
				break;
			}
		}
	}
	fingerSmoothingEnabled_.store(anyActive, std::memory_order_release);
	if (changed) {
		LOG("finger smoothing strength=%u mask=0x%04x reseed=0x%04x", (unsigned)clamped.strength, (unsigned)clamped.fingerMask,
		    (unsigned)reseedBits);
	}
}

int64_t ServerTrackedDeviceProvider::HeadLockNow() const
{
	return headLockClock ? headLockClock() : QpcNow();
}

bool ServerTrackedDeviceProvider::HandleSetHeadLock(const protocol::HeadLockConfig& config)
{
	if (!protocol::HeadLockConfigValid(config)) {
		static std::atomic<bool> logged{false};
		if (!logged.exchange(true)) LOG("ignoring a head-lock request with an invalid value");
		return false;
	}

	protocol::HeadLockConfig accepted = config;
	accepted._pad = 0;
	if (ipcHeadLock.generation != 0 && std::memcmp(&accepted, &ipcHeadLock.config, sizeof accepted) == 0) return true;

	const bool wasEnabled = ipcHeadLock.config.enable != 0;
	ipcHeadLock.config = accepted;
	++ipcHeadLock.generation;
	ipcHeadLock.requestedAt = QpcSeconds(HeadLockNow());
	headLockTracker.store(accepted.enable ? accepted.trackerId : UINT32_MAX, std::memory_order_relaxed);
	headLockCfgLock.Write(ipcHeadLock);
	{
		spacecal::headlock::TraceEvent ev{};
		ev.kind = spacecal::headlock::TraceEventKind::Config;
		ev.qpcSec = ipcHeadLock.requestedAt;
		ev.cfg.enable = accepted.enable != 0;
		ev.cfg.restoreNative = accepted.restoreNative != 0;
		ev.cfg.absorbJumps = accepted.absorbJumps != 0;
		ev.cfg.trackerId = accepted.trackerId;
		ev.cfg.generation = ipcHeadLock.generation;
		ev.cfg.slewRotDegPerSec = accepted.slewRotDegPerSec;
		ev.cfg.slewPosMmPerSec = accepted.slewPosMmPerSec;
		ev.cfg.tauRotSec = accepted.tauRotSec;
		ev.cfg.tauPosSec = accepted.tauPosSec;
		ev.cfg.mount.q = spacecal::headlock::detail::Normalize(
		    {accepted.mountRotation.w, accepted.mountRotation.x, accepted.mountRotation.y, accepted.mountRotation.z});
		ev.cfg.mount.p = {accepted.mountTranslation.v[0], accepted.mountTranslation.v[1], accepted.mountTranslation.v[2]};
		ev.cfg.targetOffset = {accepted.targetOffset.v[0], accepted.targetOffset.v[1], accepted.targetOffset.v[2]};
		headLockTrace.Record(ev);
	}
	if (accepted.enable && !wasEnabled) {
		LOG("head-lock on, tracker %u gen=%u absorb=%u slew=%.1fmm/s/%.1fdeg/s tau=%.2f/%.2f", (unsigned)accepted.trackerId,
		    (unsigned)ipcHeadLock.generation, (unsigned)accepted.absorbJumps, (double)accepted.slewPosMmPerSec,
		    (double)accepted.slewRotDegPerSec, (double)accepted.tauPosSec, (double)accepted.tauRotSec);
	}
	else if (!accepted.enable && wasEnabled) {
		LOG("head-lock off gen=%u restoreNative=%u", (unsigned)ipcHeadLock.generation, (unsigned)accepted.restoreNative);
	}
	else if (!accepted.enable && accepted.restoreNative) {
		LOG("head-lock restoreNative gen=%u", (unsigned)ipcHeadLock.generation);
	}
	return true;
}

bool ServerTrackedDeviceProvider::HandleGetHeadLockStatus(protocol::HeadLockStatus& status)
{
	memset(&status, 0, sizeof status);
	return spacecal::ReadSeqlockConsistent(headLockStatusLock, status);
}

void ServerTrackedDeviceProvider::PublishHeadLockStatus(const protocol::HeadLockStatus& status, int64_t now, bool force)
{
	if (std::memcmp(&status, &headLock.published, sizeof status) == 0) return;
	if (!force && QpcSeconds(now - headLock.lastStatusQpc) < kHeadLockStatusSeconds) return;
	headLock.published = status;
	headLock.lastStatusQpc = now;
	headLockStatusLock.Write(status);
}

void ServerTrackedDeviceProvider::PublishTrackerSnapshot(const DeviceTransform& tf, uint32_t openVRID, const vr::DriverPose_t& pose,
                                                         int64_t now)
{
	TrackerSnapshot snap;
	snap.qpc = now;
	snap.poseSeconds = PoseSeconds(snap.qpc, pose);
	snap.calibrated = tf.enabled ? 1 : 0;

	bool healthy = pose.poseIsValid && pose.deviceIsConnected && pose.result == vr::TrackingResult_Running_OK && tf.enabled &&
	               PoseFinite(pose, true) && Finite(tf.scale) && spacecal::headlock::ValidPoseOffset(pose.poseTimeOffset);
	if (healthy) {
		const double scale = tf.scale;
		const IsoTransform calibration = tf.quash ? tf.targetTransform : tf.transform;
		const IsoTransform local(Eigen::Quaterniond(pose.qRotation.w, pose.qRotation.x, pose.qRotation.y, pose.qRotation.z),
		                         Eigen::Vector3d(pose.vecPosition[0] * scale, pose.vecPosition[1] * scale, pose.vecPosition[2] * scale));
		IsoTransform world = calibration * toIsoWorldTransform(pose) * local;
		const double norm = world.rotation.norm();
		healthy = IsFinite(world) && Finite(norm) && norm > 1e-6;
		if (healthy) {
			world.rotation.coeffs() /= norm;
			snap.rot[0] = world.rotation.w();
			snap.rot[1] = world.rotation.x();
			snap.rot[2] = world.rotation.y();
			snap.rot[3] = world.rotation.z();
			snap.pos[0] = world.translation.x();
			snap.pos[1] = world.translation.y();
			snap.pos[2] = world.translation.z();
		}
	}
	snap.healthy = healthy ? 1 : 0;
	trackerSnapshots[openVRID].Write(snap);
	spacecal::headlock::TraceEvent ev{};
	ev.kind = spacecal::headlock::TraceEventKind::Tracker;
	ev.qpcSec = QpcSeconds(now);
	ev.trk.deviceId = openVRID;
	ev.trk.valid = pose.poseIsValid;
	ev.trk.connected = pose.deviceIsConnected;
	ev.trk.calibrated = snap.calibrated != 0;
	ev.trk.healthy = healthy;
	ev.trk.result = static_cast<int32_t>(pose.result);
	ev.trk.poseTimeOffset = pose.poseTimeOffset;
	ev.trk.worldFromDriver = HeadLockPose(toIsoWorldTransform(pose));
	ev.trk.local = {{pose.qRotation.w, pose.qRotation.x, pose.qRotation.y, pose.qRotation.z},
	                {pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2]}};
	if (healthy) {
		ev.trk.calibratedWorld = {{snap.rot[0], snap.rot[1], snap.rot[2], snap.rot[3]}, {snap.pos[0], snap.pos[1], snap.pos[2]}};
	}
	headLockTrace.Record(ev);
}

void ServerTrackedDeviceProvider::ApplyHeadLockConfig(const HeadLockDesired& desired)
{
	namespace hl = spacecal::headlock;
	HeadLockRuntime& rt = headLock;
	const protocol::HeadLockConfig& c = desired.config;
	rt.appliedGeneration = desired.generation;

	if (!c.enable) {
		if (c.restoreNative && (rt.filter.HasBasis() || rt.filter.Pending() || rt.filter.Bridging() || rt.filter.ReleaseCarrying())) {
			rt.filter.BeginNativeExit(rt.safeCorrection, desired.requestedAt);
			rt.phase = HeadLockPhase::Exiting;
			rt.locked = false;
			rt.outputLimited = false;
			rt.exitReason = protocol::HeadLockReasonNone;
		}
		else if (rt.phase == HeadLockPhase::Off) {
			rt.outputLimited = false;
			rt.exitReason = protocol::HeadLockReasonNone;
		}
		else if (rt.phase == HeadLockPhase::On) {
			rt.outputLimited = false;
			rt.exitReason = protocol::HeadLockReasonNone;
			rt.filter.BeginExit(desired.requestedAt);
			rt.phase = rt.filter.ExitDone() ? HeadLockPhase::Off : HeadLockPhase::Exiting;
			rt.locked = false;
		}
		else if (rt.phase == HeadLockPhase::Exiting && rt.filter.ExitDone()) {
			rt.phase = HeadLockPhase::Off;
			rt.locked = false;
			rt.outputLimited = false;
			rt.exitReason = protocol::HeadLockReasonNone;
		}
		return;
	}

	hl::Params params;
	params.slewRot = (double)c.slewRotDegPerSec * hl::kDeg;
	params.slewPos = (double)c.slewPosMmPerSec * 0.001;
	params.tauRot = c.tauRotSec;
	params.tauPos = c.tauPosSec;
	params.absorb = c.absorbJumps != 0;
	params.verifyReturns = true;
	rt.filter.Configure(params);

	hl::Pose mount;
	mount.q = hl::detail::Normalize({c.mountRotation.w, c.mountRotation.x, c.mountRotation.y, c.mountRotation.z});
	mount.p = {c.mountTranslation.v[0], c.mountTranslation.v[1], c.mountTranslation.v[2]};
	const hl::Vec3 offset = {c.targetOffset.v[0], c.targetOffset.v[1], c.targetOffset.v[2]};
	const bool retarget = rt.trackerId != c.trackerId || std::memcmp(&mount, &rt.mount, sizeof mount) != 0 ||
	                      std::memcmp(&offset, &rt.offset, sizeof offset) != 0;
	rt.mount = mount;
	rt.offset = offset;
	rt.trackerId = c.trackerId;

	rt.outputLimited = false;
	rt.exitReason = protocol::HeadLockReasonNone;
	if (rt.phase == HeadLockPhase::Off) {
		rt.filter.Reset();
		rt.lockEvidenceSince = INFINITY;
		rt.locked = false;
		rt.snapshot = {};
		rt.snapshotSeen = UINT32_MAX;
		rt.carryOutwardPos = 0.0;
		rt.carryOutwardRot = 0.0;
	}
	else if (retarget) {
		rt.filter.RestartTracking();
		rt.snapshot = {};
		rt.snapshotSeen = UINT32_MAX;
	}
	rt.phase = HeadLockPhase::On;
}

protocol::PoseAdmission ServerTrackedDeviceProvider::StepHeadLock(vr::DriverPose_t& pose, const vr::DriverPose_t& native, int64_t now)
{
	namespace hl = spacecal::headlock;
	HeadLockRuntime& rt = headLock;
	headLockCfgLock.ReadIfChanged(rt.desired, rt.desiredSeen);
	if (rt.desired.generation != rt.appliedGeneration && !(rt.phase == HeadLockPhase::Exiting && rt.desired.config.enable))
		ApplyHeadLockConfig(rt.desired);
	const double seconds = QpcSeconds(now);
	const bool renderable = pose.poseIsValid && PoseFinite(pose, false);
	const bool nativeUsable = renderable && PoseFinite(native, false);
	rt.filter.AdvanceTime(seconds);
	if (rt.phase == HeadLockPhase::Exiting && rt.filter.ExitDone()) {
		rt.phase = HeadLockPhase::Off;
		rt.locked = false;
		if (!rt.desired.config.enable) {
			rt.outputLimited = false;
			rt.exitReason = protocol::HeadLockReasonNone;
		}
		else if (rt.desired.generation != rt.appliedGeneration) {
			ApplyHeadLockConfig(rt.desired);
		}
	}
	const bool hadPrevOutput = rt.filter.HaveOutput();
	const hl::Pose prevOutput = rt.filter.LastOutput();

	const auto applyBounded = [&](hl::Pose corrected, const IsoTransform* origin = nullptr, bool recoveringOrigin = false,
	                              bool carryOnly = false) {
		if (!carryOnly) {
			rt.carryOutwardPos = 0.0;
			rt.carryOutwardRot = 0.0;
		}
		if (!nativeUsable) return;
		const auto raw = HeadLockPose(toIsoPose(native));
		if (!hl::detail::Usable(raw)) return;
		const hl::Pose basis = rt.filter.Basis();
		const bool basisUsable = hl::detail::Usable(basis);
		const hl::Pose base = basisUsable ? hl::Product(basis, raw) : raw;
		const bool baseUsable = basisUsable && hl::detail::Usable(base);
		const bool havePrev = hadPrevOutput && hl::detail::Usable(prevOutput);
		const hl::Pose carried = hl::Product(rt.safeCorrection, raw);
		const bool haveCarried = havePrev && hl::detail::Usable(carried);
		const bool correctedUsable = hl::detail::Usable(corrected);
		const auto withinLimit = [](const hl::Pose& a, const hl::Pose& b) {
			return hl::Distance(a, b) <= hl::kMaxOutputMetres + 1e-9 && hl::Turn(a, b) <= hl::kMaxOutputRadians + 1e-9;
		};
		hl::Pose ref = baseUsable ? base : raw;
		if (recoveringOrigin) {
			const auto allowCarrySmooth = [&]() {
				if (!carryOnly) return true;
				if (!baseUsable || !correctedUsable) return false;
				if (withinLimit(corrected, base)) return true;
				if (!havePrev && !haveCarried) return false;
				const double dist = hl::Distance(corrected, base);
				const double ang = hl::Turn(corrected, base);
				const double baseRefDist = haveCarried ? hl::Distance(carried, base) : hl::Distance(prevOutput, base);
				const double baseRefTurn = haveCarried ? hl::Turn(carried, base) : hl::Turn(prevOutput, base);
				const double stepPos = dist > hl::kMaxOutputMetres ? (dist - baseRefDist) : 0.0;
				const double stepRot = ang > hl::kMaxOutputRadians ? (ang - baseRefTurn) : 0.0;
				const double nextOutPos = std::fmax(0.0, rt.carryOutwardPos + stepPos);
				const double nextOutRot = std::fmax(0.0, rt.carryOutwardRot + stepRot);
				if (nextOutPos > 0.050 || nextOutRot > 5.0 * hl::kDeg) return false;
				rt.carryOutwardPos = nextOutPos;
				rt.carryOutwardRot = nextOutRot;
				return true;
			};
			if (baseUsable && correctedUsable && withinLimit(corrected, base)) {
				ref = base;
			}
			else if (allowCarrySmooth()) {
				if (havePrev && correctedUsable && withinLimit(corrected, prevOutput)) {
					ref = prevOutput;
				}
				else if (haveCarried && correctedUsable && withinLimit(corrected, carried)) {
					ref = carried;
				}
				else if (havePrev) {
					ref = prevOutput;
				}
			}
		}
		const double disp = correctedUsable ? hl::Distance(corrected, ref) : INFINITY;
		const double turn = correctedUsable ? hl::Turn(corrected, ref) : INFINITY;
		const bool limited = !baseUsable || !correctedUsable || disp > hl::kMaxOutputMetres + 1e-9 || turn > hl::kMaxOutputRadians + 1e-9;
		if (limited) {
			if (!rt.outputLimited) {
				const double rawDispMm = correctedUsable ? hl::Distance(corrected, raw) * 1000.0 : INFINITY;
				const double rawTurnDeg = correctedUsable ? hl::Turn(corrected, raw) / hl::kDeg : INFINITY;
				LOG("head-lock output limit: disp=%.1fmm/%.2fdeg raw=%.1fmm/%.2fdeg rebase=%.1fmm/%.2fdeg pending=%d bridging=%d usable=%d",
				    disp * 1000.0, turn / hl::kDeg, rawDispMm, rawTurnDeg, rt.filter.RebaseMm(), rt.filter.RebaseDeg(),
				    rt.filter.Pending() ? 1 : 0, rt.filter.Bridging() ? 1 : 0, (correctedUsable && baseUsable) ? 1 : 0);
				rt.incident = spacecal::headlock::Incident::OutputLimit;
			}
			if (!correctedUsable) {
				const hl::Pose fallback = hl::Product(rt.safeCorrection, raw);
				corrected = hl::detail::Usable(fallback) ? fallback : ref;
			}
			corrected.p = hl::detail::Add(ref.p, hl::detail::Limit(hl::detail::Sub(corrected.p, ref.p), hl::kMaxOutputMetres));
			const auto turnVec = hl::detail::Log(hl::detail::Mul(corrected.q, hl::detail::Conj(ref.q)));
			corrected.q = hl::detail::Normalize(hl::detail::Mul(hl::detail::Exp(hl::detail::Limit(turnVec, hl::kMaxOutputRadians)), ref.q));
		}
		rt.safeCorrection = hl::Product(corrected, hl::Inverse(raw));
		if (limited && !rt.outputLimited) {
			rt.outputLimited = true;
			const hl::Pose poseBase = baseUsable ? hl::Product(basis, HeadLockPose(toIsoPose(pose))) : HeadLockPose(toIsoPose(pose));
			rt.filter.BeginSafetyExit(hl::Product(corrected, hl::Inverse(poseBase)), seconds, !baseUsable);
			rt.phase = HeadLockPhase::Exiting;
			rt.locked = false;
		}
		if (origin && !limited)
			ApplyHeadLockWorld(pose, *origin);
		else
			ApplyHeadLockPose(pose, corrected);
	};

	protocol::HeadLockStatus status{};
	status.configGeneration = rt.appliedGeneration;
	const auto noteBasis = [&] {
		const hl::Pose basis = rt.filter.Basis();
		status.rebaseGeneration = rt.filter.Rebases();
		status.rebaseRotation = {basis.q.w, basis.q.x, basis.q.y, basis.q.z};
		status.rebaseTranslation = {{basis.p.x, basis.p.y, basis.p.z}};
		status.rebaseMm = (float)rt.filter.RebaseMm();
		status.rebaseDeg = (float)rt.filter.RebaseDeg();
	};

	if (rt.phase == HeadLockPhase::Off && renderable && !rt.filter.Identity() && hl::detail::Usable(rt.filter.Basis())) {
		const auto origin = AsIso(rt.filter.Basis()) * toIsoWorldTransform(pose);
		applyBounded(hl::Product(rt.filter.Basis(), HeadLockPose(toIsoPose(pose))), &origin);
	}
	if (rt.phase == HeadLockPhase::Off) {
		if (rt.published.state != protocol::HeadLockOff || rt.published.configGeneration != rt.appliedGeneration) {
			const hl::Counters& counters = rt.filter.Stats();
			status.reason = rt.outputLimited ? protocol::HeadLockReasonOutputLimit : rt.exitReason;
			status.holds = counters.holds;
			status.flyawayRejects = counters.flyawayRejects;
			status.absorbedJumps = counters.absorbedJumps;
			status.trackerAgeMs = kHeadLockAgeCapMs;
			noteBasis();
			const bool stateChanged = status.state != rt.lastState || status.reason != rt.lastReason;
			const bool rebaseChanged = status.rebaseGeneration != rt.published.rebaseGeneration;
			PublishHeadLockStatus(status, now, true);
			rt.lastState = status.state;
			rt.lastReason = status.reason;
			if (stateChanged || rebaseChanged) {
				LogHeadLockTransition(status, rt.filter, rebaseChanged, seconds);
				g_headLockLogThrottle.Reset();
			}
		}
		if (rt.filter.Identity()) rt.safeCorrection = {};
		rt.carryOutwardPos = 0.0;
		rt.carryOutwardRot = 0.0;

		return (rt.outputLimited && rt.filter.HasBasis()) ? protocol::PoseAdmission::RecoveringOrigin : protocol::PoseAdmission::Ready;
	}

	const bool exiting = rt.phase == HeadLockPhase::Exiting;
	bool trackerOk = false;
	uint8_t trackerReason = protocol::HeadLockReasonNone;
	bool haveAge = false;
	double ageSeconds = 0.0;
	hl::Input in;
	in.ta = PoseSeconds(now, pose);
	in.now = seconds;

	if (!exiting) {
		trackerSnapshots[rt.trackerId].Drain(rt.snapshotSeen, [&](const TrackerSnapshot& sample) {
			rt.snapshot = sample;
			if (sample.qpc == 0 || !sample.healthy || !sample.calibrated) {
				rt.filter.ClearTrackerHistory();
			}
			else if (std::fabs(QpcSeconds(now - sample.qpc)) <= kHeadLockStaleSeconds) {
				hl::Pose sampleTracker;
				sampleTracker.q = {sample.rot[0], sample.rot[1], sample.rot[2], sample.rot[3]};
				sampleTracker.p = {sample.pos[0], sample.pos[1], sample.pos[2]};
				rt.filter.PushTracker(sample.poseSeconds, hl::ImpliedHmd(sampleTracker, rt.mount));
			}
		});
		const TrackerSnapshot& snap = rt.snapshot;
		const bool seen = rt.snapshotSeen != UINT32_MAX && snap.qpc != 0;
		if (seen) {
			haveAge = true;
			ageSeconds = QpcSeconds(now - snap.qpc);
		}
		const bool fresh = seen && std::fabs(ageSeconds) <= kHeadLockStaleSeconds;
		trackerOk = fresh && snap.healthy != 0 && snap.calibrated != 0;
		if (!trackerOk) {
			trackerReason =
			    (!seen || !snap.healthy || !snap.calibrated) ? protocol::HeadLockReasonTrackerLost : protocol::HeadLockReasonTrackerStale;
		}
		else {
			hl::Pose tracker;
			tracker.q = {snap.rot[0], snap.rot[1], snap.rot[2], snap.rot[3]};
			tracker.p = {snap.pos[0], snap.pos[1], snap.pos[2]};
			in.tracker = hl::ImpliedHmd(tracker, rt.mount);
			in.tb = snap.poseSeconds;
			in.trackerOk = true;
		}
	}

	const bool hmdOk =
	    renderable && pose.deviceIsConnected && pose.result == vr::TrackingResult_Running_OK && hl::ValidPoseOffset(pose.poseTimeOffset);
	hl::StepResult step;
	hl::Vec3 configuredOffset;
	if (hmdOk) {
		in.hmd = HeadLockPose(toIsoPose(pose));
		in.rawOrigin = HeadLockPose(toIsoWorldTransform(pose));
		const int64_t event = headLockOriginEvent.load(std::memory_order_relaxed);
		in.originEvent = event != 0 && QpcSeconds(now - event) < hl::kOriginHintSeconds;
		if (in.trackerOk) {
			const Eigen::Vector3d shift =
			    toIsoWorldTransform(pose).rotation._transformVector(Eigen::Vector3d(rt.offset.x, rt.offset.y, rt.offset.z));
			configuredOffset = hl::detail::Rotate(rt.filter.Basis().q, {shift.x(), shift.y(), shift.z()});
			in.trackerOffset = configuredOffset;
		}
		step = rt.filter.Step(in);
		if (rt.phase == HeadLockPhase::On && (step.hold == hl::Hold::MountUnverified || step.hold == hl::Hold::OriginUnverified)) {
			rt.exitReason =
			    step.hold == hl::Hold::MountUnverified ? protocol::HeadLockReasonMountUnverified : protocol::HeadLockReasonOriginUnverified;
			if (step.hold == hl::Hold::OriginUnverified && rt.filter.HasBasis())
				rt.filter.BeginNativeExit(rt.filter.Delta(), seconds);
			else
				rt.filter.BeginExit(seconds);
			rt.phase = rt.filter.ExitDone() ? HeadLockPhase::Off : HeadLockPhase::Exiting;
			rt.locked = false;
		}
		const bool activeRecovery = rt.filter.Pending() || rt.filter.Bridging() || rt.filter.SafetyExiting();
		const bool carryOnly = rt.filter.ReleaseCarrying() && !activeRecovery;
		const bool smoothRecovery = activeRecovery || carryOnly;
		const bool originHold = step.hold == hl::Hold::OriginRecovery || step.hold == hl::Hold::OriginPending;
		if (step.hold == hl::Hold::BadClock || step.hold == hl::Hold::BadHmd) {
			if (nativeUsable)
				applyBounded(hl::Product(rt.safeCorrection, HeadLockPose(toIsoPose(native))), nullptr, smoothRecovery, carryOnly);
		}
		else if (smoothRecovery || originHold) {
			applyBounded(step.out, nullptr, true, carryOnly && !originHold);
		}
		else if (!rt.filter.Identity()) {
			const auto origin = AsIso(rt.filter.Delta()) * toIsoWorldTransform(pose);
			applyBounded(step.out, &origin);
		}
		else {
			rt.safeCorrection = {};
			rt.carryOutwardPos = 0.0;
			rt.carryOutwardRot = 0.0;
		}
		if (exiting && rt.filter.ExitDone()) {
			rt.phase = HeadLockPhase::Off;
			rt.locked = false;
			if (!rt.desired.config.enable) {
				rt.outputLimited = false;
				rt.exitReason = protocol::HeadLockReasonNone;
			}
		}
	}
	else {
		rt.filter.InvalidatePair();
		if (nativeUsable) {
			rt.filter.NoteUnpairedHmd(seconds);
			const bool activeRecovery = rt.filter.Pending() || rt.filter.Bridging() || rt.filter.SafetyExiting();
			const bool carryOnly = rt.filter.ReleaseCarrying() && !activeRecovery;
			const bool recovering = activeRecovery || carryOnly;
			if (!rt.filter.Identity() || recovering)
				applyBounded(hl::Product(rt.safeCorrection, HeadLockPose(toIsoPose(native))), nullptr, recovering, carryOnly);
		}
	}

	const bool checkingOrigin = (rt.filter.VerifyingWake() && trackerOk) || rt.filter.Pending() || step.hold == hl::Hold::OriginPending;
	uint8_t reason = protocol::HeadLockReasonNone;
	uint8_t state;
	if (rt.phase == HeadLockPhase::Off) {
		state = protocol::HeadLockOff;
		reason = rt.outputLimited ? protocol::HeadLockReasonOutputLimit : rt.exitReason;
	}
	else if (rt.phase == HeadLockPhase::Exiting) {
		state = protocol::HeadLockExiting;
		reason = rt.outputLimited ? protocol::HeadLockReasonOutputLimit : rt.exitReason;
	}
	else if (!hmdOk || step.hold == hl::Hold::BadClock || step.hold == hl::Hold::BadHmd) {
		state = protocol::HeadLockHolding;
		reason = protocol::HeadLockReasonHmdInvalid;
	}
	else if (checkingOrigin || rt.filter.Quarantined() || rt.filter.Bridging() || step.hold == hl::Hold::OriginRecovery) {
		state = protocol::HeadLockHolding;
		if (checkingOrigin)
			reason = protocol::HeadLockReasonOriginPending;
		else if (rt.filter.Bridging() || step.hold == hl::Hold::OriginRecovery)
			reason = protocol::HeadLockReasonOriginRecovery;
		else
			reason = protocol::HeadLockReasonTrackerQuarantine;
		rt.locked = false;
	}
	else if (step.hold == hl::Hold::VerifyingReturn) {
		state = protocol::HeadLockHolding;
		reason = protocol::HeadLockReasonVerifyingReturn;
	}
	else if (!trackerOk || step.hold == hl::Hold::PairSkew) {
		state = protocol::HeadLockHolding;
		reason = trackerOk ? protocol::HeadLockReasonPairSkew : trackerReason;
	}
	else if (rt.filter.Settling()) {
		state = rt.locked ? protocol::HeadLockHolding : protocol::HeadLockLocking;
		reason = protocol::HeadLockReasonSettling;
	}
	else {
		const double mm = rt.filter.InnovationMm();
		const double deg = rt.filter.InnovationDeg();
		const double speedMmPerSec = rt.filter.LinearSpeedMps() * 1000.0;
		const double speedDegPerSec = rt.filter.AngularSpeedRad() / hl::kDeg;
		const double leaveMm = kHeadLockLeaveMm + std::fmin(kHeadLockMotionExtraMm, speedMmPerSec * kHeadLockMotionLatencySeconds);
		const double leaveDeg = kHeadLockLeaveDeg + std::fmin(kHeadLockMotionExtraDeg, speedDegPerSec * kHeadLockMotionLatencySeconds);
		const bool good = mm < kHeadLockEnterMm && deg < kHeadLockEnterDeg && !rt.filter.Recovering();
		const bool bad = mm > leaveMm || deg > leaveDeg || rt.filter.Recovering();
		if (rt.locked ? bad : good) {
			if (!std::isfinite(rt.lockEvidenceSince)) rt.lockEvidenceSince = seconds;
			if (seconds - rt.lockEvidenceSince >= (rt.locked ? 0.30 : 0.20)) {
				rt.locked = !rt.locked;
				rt.lockEvidenceSince = INFINITY;
			}
		}
		else {
			rt.lockEvidenceSince = INFINITY;
		}
		state = rt.locked ? protocol::HeadLockLocked : protocol::HeadLockLocking;
	}

	if (state == protocol::HeadLockHolding) rt.lockEvidenceSince = INFINITY;
	const hl::Counters& counters = rt.filter.Stats();
	status.state = state;
	if (state == protocol::HeadLockExiting) {
		const bool accepted = hmdOk && step.hold != hl::Hold::BadClock && step.hold != hl::Hold::BadHmd;
		status.exitSample = rt.published.exitSample + (accepted ? 1u : 0u);
	}
	status.reason = reason;
	status.holds = counters.holds;
	status.flyawayRejects = counters.flyawayRejects;
	status.absorbedJumps = counters.absorbedJumps;
	status.deltaMm = (float)rt.filter.DeltaMm();
	status.deltaDeg = (float)rt.filter.DeltaDeg();
	status.innovationMm = (float)rt.filter.InnovationMm();
	status.innovationDeg = (float)rt.filter.InnovationDeg();
	noteBasis();
	float ageMs = kHeadLockAgeCapMs;
	if (haveAge) ageMs = (float)std::fmin(std::fmax(ageSeconds, 0.0) * 1000.0, (double)kHeadLockAgeCapMs);
	status.trackerAgeMs = ageMs;
	const bool stateChanged = state != rt.lastState || reason != rt.lastReason;
	const bool rebaseChanged = status.rebaseGeneration != rt.published.rebaseGeneration;
	const bool force = stateChanged || rebaseChanged || status.absorbedJumps != rt.published.absorbedJumps;
	rt.lastState = state;
	rt.lastReason = reason;
	PublishHeadLockStatus(status, now, force);
	if (stateChanged || rebaseChanged) {
		LogHeadLockTransition(status, rt.filter, rebaseChanged, seconds);
		if (state == protocol::HeadLockOff) g_headLockLogThrottle.Reset();
		if (reason == protocol::HeadLockReasonOriginUnverified) {
			rt.incident = spacecal::headlock::Incident::OriginUnverified;
		}
		else if (reason == protocol::HeadLockReasonMountUnverified) {
			rt.incident = spacecal::headlock::Incident::MountUnverified;
		}
		else if (rebaseChanged && (status.rebaseMm > 100.0f || status.rebaseDeg > 10.0f)) {
			rt.incident = spacecal::headlock::Incident::LargeRebase;
		}
	}
	if (!hmdOk || step.hold == hl::Hold::BadClock || step.hold == hl::Hold::BadHmd) return protocol::PoseAdmission::Unavailable;
	if (rt.filter.VerifyingWake() || rt.filter.Pending() || rt.filter.Bridging() || rt.filter.SafetyExiting() ||
	    (rt.outputLimited && rt.filter.HasBasis()) || step.hold == hl::Hold::OriginPending || step.hold == hl::Hold::OriginUnverified ||
	    step.hold == hl::Hold::OriginRecovery)
		return protocol::PoseAdmission::RecoveringOrigin;
	return protocol::PoseAdmission::Ready;
}

void ServerTrackedDeviceProvider::RunFrame()
{
	spacecal::hook_gate::Scope gate;
	if (!gate.Open()) return;
	vr::VREvent_t event{};
	while (vr::VRDriverContext() && vr::VRServerDriverHost()->PollNextEvent(&event, sizeof event)) {
		if (event.eventType == vr::VREvent_SeatedZeroPoseReset || event.eventType == vr::VREvent_ChaperoneUniverseHasChanged) {
			const int64_t eventNow = HeadLockNow();
			headLockOriginEvent.store(eventNow, std::memory_order_relaxed);
			spacecal::headlock::TraceEvent ev{};
			ev.kind = spacecal::headlock::TraceEventKind::OriginEvent;
			ev.qpcSec = QpcSeconds(eventNow);
			headLockTrace.Record(ev);
			LOG("head-lock origin event type=%u", (unsigned)event.eventType);
		}
	}
	{
		std::unique_lock lock(poseMutexes[0], std::try_to_lock);
		if (lock.owns_lock()) {
			const int64_t now = HeadLockNow();
			if (QpcSeconds(now - headLock.lastHmdCallback) > kHeadLockStaleSeconds) {
				vr::DriverPose_t missing{};
				StepHeadLock(missing, missing, now);
			}
		}
	}
	spacecal::stick_hook::Pump();
}

void ServerTrackedDeviceProvider::HandleGetSmoothingStats(const protocol::SmoothingStatsRequest& request, protocol::SmoothingStats& stats)
{
	memset(&stats, 0, sizeof stats);
	stats.openVRID = request.openVRID;
	if (request.openVRID >= vr::k_unMaxTrackedDeviceCount) {
		return;
	}
	SmoothingStatsSnapshot& cached = lastStatsSnapshots[request.openVRID];
	SmoothingStatsSnapshot snapshot{};
	if (spacecal::ReadSeqlockConsistent(statsLocks[request.openVRID], snapshot)) {
		cached = snapshot;
	}
	else {
		snapshot = cached;
	}
	stats.active = ipcSettings.smoothingStrength > 0 && ipcDesired[request.openVRID].smooth && snapshot.filterInitialized;
	stats.lastResult = snapshot.lastResult;
	stats.reseeds = snapshot.reseeds;
	stats.rawJitterMm = std::sqrt(snapshot.rawPosJitter2) * 1000.0;
	stats.smoothJitterMm = std::sqrt(snapshot.smoothPosJitter2) * 1000.0;
}

void ServerTrackedDeviceProvider::PublishSmoothingStats(uint32_t openVRID, DeviceTransform& device)
{
	SmoothingStatsSnapshot snapshot;
	snapshot.filterInitialized = device.filter.initialized;
	snapshot.lastResult = device.lastResult;
	snapshot.reseeds = device.reseeds;
	snapshot.rawPosJitter2 = device.rawPosJitter2;
	snapshot.smoothPosJitter2 = device.smoothPosJitter2;
	const SmoothingStatsSnapshot& published = device.publishedStats;
	if (snapshot.filterInitialized == published.filterInitialized && snapshot.lastResult == published.lastResult &&
	    snapshot.reseeds == published.reseeds && snapshot.rawPosJitter2 == published.rawPosJitter2 &&
	    snapshot.smoothPosJitter2 == published.smoothPosJitter2) {
		return;
	}
	device.publishedStats = snapshot;
	statsLocks[openVRID].Write(snapshot);
}

void ServerTrackedDeviceProvider::ApplySmoothing(DeviceTransform& device, vr::DriverPose_t& devicePose, int64_t now)
{
	if (!devicePose.poseIsValid || !devicePose.deviceIsConnected || devicePose.result != vr::TrackingResult_Running_OK) {
		device.filter.initialized = false;
		return;
	}

	const double dt = device.lastPoseQpc == 0 ? 0.0 : (double)(now - device.lastPoseQpc) / QpcFrequency();
	device.lastPoseQpc = now;

	const double rawPos[3] = {devicePose.vecPosition[0], devicePose.vecPosition[1], devicePose.vecPosition[2]};
	double prevRawPos[3], prevPos[3];
	memcpy(prevRawPos, device.filter.prevRawPos, sizeof prevRawPos);
	memcpy(prevPos, device.filter.pos, sizeof prevPos);

	const auto result = spacecal::Step(device.filter, device.settings.filter, rawPos, dt);
	device.lastResult = (uint8_t)result;
	if (result == spacecal::StepResult::Jump || result == spacecal::StepResult::Gap) {
		device.reseeds++;
	}
	if (result == spacecal::StepResult::Invalid) {
		return;
	}

	if (result == spacecal::StepResult::Ok) {
		const double a = spacecal::Clamp(dt, 0.0, 1.0);
		const double dRaw = spacecal::Distance3(rawPos, prevRawPos);
		const double dSmooth = spacecal::Distance3(device.filter.pos, prevPos);
		device.rawPosJitter2 += a * (dRaw * dRaw - device.rawPosJitter2);
		device.smoothPosJitter2 += a * (dSmooth * dSmooth - device.smoothPosJitter2);
	}

	const double scale = device.settings.predictionScale;
	for (int i = 0; i < 3; ++i) {
		devicePose.vecPosition[i] = device.filter.pos[i];
		devicePose.vecVelocity[i] *= scale;
		devicePose.vecAcceleration[i] *= scale;
		devicePose.vecAngularAcceleration[i] *= scale;
	}

	const double rawRot[4] = {devicePose.qRotation.w, devicePose.qRotation.x, devicePose.qRotation.y, devicePose.qRotation.z};
	const bool reseed = result != spacecal::StepResult::Ok;
	if (spacecal::StepRotation(device.rotationFilter, device.settings.filter, rawRot, devicePose.vecAngularVelocity, dt, reseed)) {
		const double* rot = device.rotationFilter.rot;
		devicePose.qRotation = {rot[0], rot[1], rot[2], rot[3]};
		for (int i = 0; i < 3; ++i) {
			devicePose.vecAngularVelocity[i] = device.rotationFilter.angVel[i];
		}
	}
}

void ServerTrackedDeviceProvider::SyncDeviceState(uint32_t openVRID, DeviceTransform& tf)
{
	const uint32_t filterResetGen = tf.settings.filterResetGen;
	if (settingsLock.ReadIfChanged(tf.settings, tf.settingsSeen) && tf.settings.filterResetGen != filterResetGen) {
		tf.filter.initialized = false;
	}

	if (!desiredLocks[openVRID].ReadIfChanged(tf.desired, tf.desiredSeen)) return;

	const DesiredTransform& d = tf.desired;
	const bool wasEnabled = tf.enabled;
	const bool wasQuashed = tf.quash;
	tf.enabled = d.enabled;
	tf.quash = d.quash;
	tf.scale = d.scale;
	tf.targetTransform.translation = convert(d.translation);
	const Eigen::Quaterniond targetRot(d.rotation[0], d.rotation[1], d.rotation[2], d.rotation[3]);
	const double targetRotNorm = targetRot.norm();
	tf.targetTransform.rotation = (Finite(targetRotNorm) && targetRotNorm > 1e-6) ? Eigen::Quaterniond(targetRot.coeffs() / targetRotNorm)
	                                                                              : Eigen::Quaterniond::Identity();
	if (d.snapTranslationGen != tf.snapTranslationGen) {
		tf.snapTranslationGen = d.snapTranslationGen;
		tf.transform.translation = tf.targetTransform.translation;
	}
	if (d.snapRotationGen != tf.snapRotationGen) {
		tf.snapRotationGen = d.snapRotationGen;
		tf.transform.rotation = tf.targetTransform.rotation;
	}
	if ((!wasEnabled && d.enabled) || (wasQuashed && !d.quash)) {
		tf.transform = tf.targetTransform;
		tf.hasLastPoll = false;
	}
	if (tf.smooth != d.smooth) {
		tf.filter.initialized = false;
	}
	tf.smooth = d.smooth;
}

void ServerTrackedDeviceProvider::NotePoseContinuity(uint32_t openVRID, DeviceTransform& device, const vr::DriverPose_t& pose, bool hmd,
                                                     int64_t now, protocol::PoseAdmission admission)
{
	namespace hl = spacecal::headlock;
	constexpr double kTrackerOcclusionGapSeconds = 0.5;
	if (admission != protocol::PoseAdmission::Ready) {
		if (admission == protocol::PoseAdmission::RecoveringOrigin || !pose.deviceIsConnected) device.continuityInterrupted = true;
		return;
	}
	const auto origin = HeadLockPose(toIsoWorldTransform(pose));
	const hl::Pose raw{{pose.qRotation.w, pose.qRotation.x, pose.qRotation.y, pose.qRotation.z},
	                   {pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2]}};
	const double elapsed = QpcSeconds(now - device.lastReady);
	const double rawDist = hl::Distance(raw, device.lastRaw);
	const double rawTurn = hl::Turn(raw, device.lastRaw);
	const bool relocalized =
	    !hmd && (rawDist > std::max(0.075, 3.0 * elapsed) || rawTurn > std::max(8.0 * hl::kDeg, 360.0 * hl::kDeg * elapsed));
	const double gapSeconds = hmd ? hl::kGapSeconds : kTrackerOcclusionGapSeconds;
	const bool originChanged = OriginDiscontinuous(origin, device.lastOrigin);
	const bool gapExceeded = elapsed > gapSeconds;
	if (device.lastReady != 0 && (device.continuityInterrupted || gapExceeded || originChanged || relocalized)) {
		++device.continuityEpoch;
		const bool expectedGap = device.readyInterval > gapSeconds && !device.continuityInterrupted && !originChanged && !relocalized;
		if (!expectedGap && (device.lastContinuityLog == 0 || QpcSeconds(now - device.lastContinuityLog) >= 10.0)) {
			device.lastContinuityLog = now;
			LogDiagnosticLine("continuity epoch dev=%u hmd=%d epoch=%u cause=%s%s%s%s dt=%.3fs dist=%.1fmm turn=%.2fdeg",
			                  (unsigned)openVRID, hmd ? 1 : 0, (unsigned)device.continuityEpoch, device.continuityInterrupted ? "int," : "",
			                  gapExceeded ? "gap," : "", originChanged ? "origin," : "", relocalized ? "reloc" : "", elapsed,
			                  rawDist * 1000.0, rawTurn / hl::kDeg);
		}
	}
	device.continuityInterrupted = false;
	device.readyInterval = device.lastReady != 0 ? elapsed : 0.0;
	device.lastReady = now;
	device.lastOrigin = origin;
	device.lastRaw = raw;
}

bool ServerTrackedDeviceProvider::HandleDevicePoseUpdated(uint32_t openVRID, vr::DriverPose_t& pose)
{
	if (openVRID >= vr::k_unMaxTrackedDeviceCount) {
		return true;
	}

	std::lock_guard lock(poseMutexes[openVRID]);
	auto& tf = transforms[openVRID];
	SyncDeviceState(openVRID, tf);
	const DriverSettings& settings = tf.settings;

	const bool debugActive =
	    openVRID > 0 && (settings.debugTranslation[0] != 0.0 || settings.debugTranslation[1] != 0.0 ||
		                 settings.debugTranslation[2] != 0.0 || settings.debugRotation[0] != 1.0 || settings.debugRotation[1] != 0.0 ||
		                 settings.debugRotation[2] != 0.0 || settings.debugRotation[3] != 0.0);
	if (debugActive) {
		const Eigen::Vector3d dbgPos = convert(pose.vecPosition) + convert(settings.debugTranslation);
		const Eigen::Quaterniond dbgRot =
		    convert(pose.qRotation) *
		    Eigen::Quaterniond(settings.debugRotation[0], settings.debugRotation[1], settings.debugRotation[2], settings.debugRotation[3]);
		pose.qRotation = convert(dbgRot);
		pose.vecPosition[0] = dbgPos(0);
		pose.vecPosition[1] = dbgPos(1);
		pose.vecPosition[2] = dbgPos(2);
	}

	vr::DriverPose_t rawHead;
	const bool hmd = openVRID == vr::k_unTrackedDeviceIndex_Hmd;
	const int64_t now = HeadLockNow();
	if (hmd) {
		rawHead = pose;
	}
	else {
		const bool ready = pose.poseIsValid && pose.deviceIsConnected && pose.result == vr::TrackingResult_Running_OK &&
		                   PoseFinite(pose, false) && spacecal::headlock::ValidPoseOffset(pose.poseTimeOffset);
		const auto admission = ready ? protocol::PoseAdmission::Ready : protocol::PoseAdmission::Unavailable;
		NotePoseContinuity(openVRID, tf, pose, false, now, admission);
		shmem.SetPose(openVRID, pose, 0, now, admission, tf.continuityEpoch);
	}

	if (openVRID != 0 && openVRID == headLockTracker.load(std::memory_order_relaxed)) {
		PublishTrackerSnapshot(tf, openVRID, pose, now);
	}

	if (tf.smooth && settings.smoothingStrength > 0 && !tf.quash) {
		ApplySmoothing(tf, pose, now);
	}

	if (tf.quash) {
		pose.vecPosition[0] = -pose.vecWorldFromDriverTranslation[0];
		pose.vecPosition[1] = -pose.vecWorldFromDriverTranslation[1] + 9001;
		pose.vecPosition[2] = -pose.vecWorldFromDriverTranslation[2];
	}
	else if (tf.enabled) {
		for (int i = 0; i < 3; ++i) {
			pose.vecPosition[i] *= tf.scale;
			pose.vecVelocity[i] *= tf.scale;
			pose.vecAcceleration[i] *= tf.scale;
		}

		auto deviceWorldPose = toIsoPose(pose);
		tf.currentRate = GetTransformDeltaSize(settings.alignment, tf.currentRate, deviceWorldPose, tf.transform, tf.targetTransform);

		BlendTransform(tf, deviceWorldPose, now);
		if (!IsFinite(tf.transform)) {
			tf.transform = tf.targetTransform;
		}
		ApplyTransform(tf, pose);
	}

	if (hmd) {
		headLock.lastHmdCallback = now;
		const bool wasActive = headLock.phase != HeadLockPhase::Off || headLock.filter.HasBasis() || headLock.outputLimited;
		vr::DriverPose_t missing{};
		auto admission = StepHeadLock(tf.quash ? missing : pose, rawHead, now);
		if (!rawHead.poseIsValid || !rawHead.deviceIsConnected || rawHead.result != vr::TrackingResult_Running_OK || tf.quash ||
		    !PoseFinite(rawHead, false) || !spacecal::headlock::ValidPoseOffset(rawHead.poseTimeOffset))
			admission = protocol::PoseAdmission::Unavailable;
		NotePoseContinuity(openVRID, tf, rawHead, true, now, admission);
		const uint32_t generation = headLock.filter.Rebases();
		const bool traceHmd = wasActive || headLock.incident != spacecal::headlock::Incident::None ||
		                      headLock.phase != HeadLockPhase::Off || headLock.filter.HasBasis() || headLock.outputLimited;
		if (traceHmd) {
			spacecal::headlock::TraceEvent ev{};
			ev.kind = spacecal::headlock::TraceEventKind::Hmd;
			ev.qpcSec = QpcSeconds(now);
			ev.hmd.valid = rawHead.poseIsValid;
			ev.hmd.connected = rawHead.deviceIsConnected;
			ev.hmd.result = static_cast<int32_t>(rawHead.result);
			ev.hmd.poseTimeOffset = rawHead.poseTimeOffset;
			ev.hmd.worldFromDriver = HeadLockPose(toIsoWorldTransform(rawHead));
			ev.hmd.local = {{rawHead.qRotation.w, rawHead.qRotation.x, rawHead.qRotation.y, rawHead.qRotation.z},
			                {rawHead.vecPosition[0], rawHead.vecPosition[1], rawHead.vecPosition[2]}};
			ev.hmd.outputWorld = HeadLockPose(toIsoPose(pose));
			ev.hmd.state = headLock.published.state;
			ev.hmd.reason = headLock.published.reason;
			ev.hmd.admission = static_cast<uint8_t>(admission);
			ev.hmd.rebases = generation;
			ev.hmd.continuityEpoch = tf.continuityEpoch;
			ev.hmd.innMm = headLock.published.innovationMm;
			ev.hmd.innDeg = headLock.published.innovationDeg;
			ev.hmd.deltaMm = headLock.published.deltaMm;
			ev.hmd.deltaDeg = headLock.published.deltaDeg;
			ev.hmd.rebaseMm = headLock.published.rebaseMm;
			ev.hmd.rebaseDeg = headLock.published.rebaseDeg;
			headLockTrace.Record(ev, headLock.incident);
			headLock.incident = spacecal::headlock::Incident::None;
		}
		if (headLock.filter.HasBasis() && rawHead.poseIsValid && PoseFinite(rawHead, false))
			ApplyHeadLockWorld(rawHead, AsIso(headLock.filter.Basis()) * toIsoWorldTransform(rawHead));
		shmem.SetPose(openVRID, rawHead, generation, now, admission, tf.continuityEpoch);
	}

	PublishSmoothingStats(openVRID, tf);
	return true;
}

void ServerTrackedDeviceProvider::HandleApplyRandomOffset()
{
	std::random_device gen;
	std::uniform_real_distribution<double> d(-1, 1);
	auto init = Eigen::Vector3d(d(gen), d(gen), d(gen));
	auto posOffset = init * 0.25f;

	for (int i = 0; i < 3; ++i) {
		ipcSettings.debugTranslation[i] = posOffset(i);
	}
	ipcSettings.debugRotation[0] = 1.0;
	ipcSettings.debugRotation[1] = 0.0;
	ipcSettings.debugRotation[2] = 0.0;
	ipcSettings.debugRotation[3] = 0.0;
	settingsLock.Write(ipcSettings);

	std::ostringstream oss;
	oss << "Applied random offset: " << posOffset << " from init " << init << '\n';
	LOG("%s", oss.str().c_str());
}
