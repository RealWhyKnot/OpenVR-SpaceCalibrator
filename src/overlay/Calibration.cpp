#include "stdafx.h"
#include "Calibration.h"
#include "CalibrationMetrics.h"
#include "Configuration.h"
#include "IPCClient.h"
#include "CalibrationCalc.h"
#include "CalibrationMath.h"
#include "CalibrationRecording.h"
#include "DriverRequestCache.h"
#include "HeadLockObserve.h"
#include "PairingDiagnostics.h"
#include "PoseHealth.h"
#include "TrackingSystemFixups.h"
#include "VRSession.h"
#include "VRState.h"

#include <algorithm>
#include <string>
#include <vector>
#include <iostream>

#include <Eigen/Dense>
#include <GLFW/glfw3.h>

CalibrationContext CalCtx;
IPCClient Driver;
static protocol::DriverPoseShmem shmem;
static spacecal::DriverRequestCache driverState;
static spacecal::HeadLockController headLock;
static double headLockLastPoll = -1.0e9;
static const auto kAutomaticAlignment = CalibrationContext{}.alignmentSpeedParams;
static constexpr size_t kMaximumCalibrationSamples = 500;
static constexpr size_t kContinuousCalibrationSamples = 100;
static constexpr double kOneShotDeadline = 28.0;
static constexpr double kHeadLockPollSeconds = 0.25;
static spacecal::PoseCallbacks poseCallbacks[vr::k_unMaxTrackedDeviceCount];
static spacecal::PairingDiagnostics pairing;
static bool originWaitLogged = false;
static uint64_t appliedCalibrationGeneration = 0;
static void PollHeadLockStatus(double time);
static bool PushDriverSettings(const CalibrationContext& ctx);
static double lastPoseCallbackTime[vr::k_unMaxTrackedDeviceCount] = {};
static std::string observedSerials[2];
static double lastFullProfileApply = -1.0e9;
static double lastProfileSave = -1.0e9;
static double lastCalibrationStallLog = -1.0e9;
static constexpr double kFullProfileApplySeconds = 30.0;
static constexpr double kCalibrationStallLogSeconds = 5.0;
static constexpr double kSteadySkewSummarySeconds = 60.0;
static constexpr double kSteadySkewStallSeconds = 5.0;
static constexpr double kHeadLockFlapCooldownSeconds = 1.0;

struct SteadySkewStats
{
	uint32_t pairDelta = 0;
	uint32_t noReference = 0;
	uint32_t refStale = 0;
	uint32_t targetStale = 0;
	uint32_t fresh = 0;
	double worstSkewMs = 0.0;
	double windowStart = -1.0e9;
	double lastFreshTime = -1.0e9;
	bool firstLogged = false;
};
static SteadySkewStats steadySkew;
static protocol::HeadLockStatus lastHeadLockDriverStatus{};
static bool haveLastHeadLockDriverStatus = false;
static double lastOrdinaryHeadLockEvent = -1.0e9;

namespace {
	using DiagnosticKind = Metrics::DiagnosticKind;

	void SetBlocker(std::string_view message)
	{
		if (CalCtx.activeBlocker != message) CalCtx.activeBlocker.assign(message);
		Metrics::WriteDiagnosticEvent(DiagnosticKind::Blocker, message);
	}

	void NoteSelectedCallbacks(const CalibrationContext& ctx)
	{
		const int ids[] = {ctx.referenceID, ctx.targetID};
		const std::string* serials[] = {&ctx.referenceStandby.serial, &ctx.targetStandby.serial};
		const char* roles[] = {"reference", "target"};
		for (size_t i = 0; i < std::size(ids); ++i) {
			const int id = ids[i];
			if (id < 0 || id >= (int)vr::k_unMaxTrackedDeviceCount || lastPoseCallbackTime[id] == 0.0 || serials[i]->empty() ||
			    *serials[i] == observedSerials[i])
				continue;
			if (Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle,
			                                  std::string("First pose callback for ") + roles[i] + " " + *serials[i]))
				observedSerials[i] = *serials[i];
		}
	}

	CalibrationCalc calibration;
	Sample headLockPair;
	std::deque<Sample> suspectMountPairs;

	Eigen::Quaterniond NormalizeQuat(const vr::HmdQuaternion_t& q)
	{
		const Eigen::Quaterniond out(q.w, q.x, q.y, q.z);
		const double norm = out.norm();
		if (!std::isfinite(norm) || norm <= spacecal::headlock::kMinQuatNorm) return Eigen::Quaterniond::Identity();
		return out.normalized();
	}

	Pose ConvertPose(const vr::DriverPose_t& driverPose)
	{
		const Eigen::Quaterniond driverToWorldQ = NormalizeQuat(driverPose.qWorldFromDriverRotation);
		const Eigen::Vector3d driverToWorldV(driverPose.vecWorldFromDriverTranslation[0], driverPose.vecWorldFromDriverTranslation[1],
		                                     driverPose.vecWorldFromDriverTranslation[2]);
		const Eigen::Quaterniond localQ = NormalizeQuat(driverPose.qRotation);

		const Eigen::Quaterniond driverRot = (driverToWorldQ * localQ).normalized();

		const Eigen::Vector3d driverPos =
		    driverToWorldV +
		    driverToWorldQ * Eigen::Vector3d(driverPose.vecPosition[0], driverPose.vecPosition[1], driverPose.vecPosition[2]);

		Pose pose;
		pose.rot = driverRot.toRotationMatrix();
		pose.trans = driverPos;
		return pose;
	}

	void AnnotatePoseHealth(const char* role, spacecal::SampleVerdict& previous, spacecal::SampleVerdict current,
	                        const vr::DriverPose_t& pose)
	{
		if (current == previous) return;
		previous = current;
		char buf[160];
		snprintf(buf, sizeof buf, "pose health: %s %s (valid %d, connected %d, result %d)", role, spacecal::SampleVerdictName(current),
		         (int)pose.poseIsValid, (int)pose.deviceIsConnected, (int)pose.result);
		Metrics::WriteLogAnnotation(buf);
	}

	double PoseClockSeconds(int64_t ticks)
	{
		static const double frequency = [] {
			LARGE_INTEGER freq;
			QueryPerformanceFrequency(&freq);
			return static_cast<double>(freq.QuadPart);
		}();
		return ticks / frequency;
	}

	const char* PairRejectionBlocker(spacecal::PairRejection rejection)
	{
		using spacecal::PairRejection;
		switch (rejection) {
			case PairRejection::NoReference: return "No new reference pose arrived within 25 ms of the target pose.";
			case PairRejection::ReferenceStale: return "Reference pose is more than 100 ms old.";
			case PairRejection::TargetStale: return "Target pose is more than 100 ms old.";
			case PairRejection::PairDelta: return "Reference and target pose timestamps are more than 25 ms apart.";
			case PairRejection::None:
			case PairRejection::Count: break;
		}
		return "Reference and target pose timestamps are too far apart.";
	}

	const char* PairRejectionFailure(spacecal::PairRejection rejection)
	{
		using spacecal::PairRejection;
		switch (rejection) {
			case PairRejection::NoReference: return kFailureReferenceNoPairs;
			case PairRejection::ReferenceStale: return kFailureReferenceLate;
			case PairRejection::TargetStale: return kFailureTargetLate;
			case PairRejection::PairDelta: return kFailurePairTiming;
			case PairRejection::None:
			case PairRejection::Count: break;
		}
		return kFailureSamplesMismatch;
	}

	std::string FormatHeadLockTelemetry(const protocol::HeadLockStatus& status)
	{
		char buf[160];
		snprintf(buf, sizeof buf, "inn=%.1fmm/%.2fdeg delta=%.1fmm/%.2fdeg rebase=%.1fmm/%.2fdeg age=%.0fms", status.innovationMm,
		         status.innovationDeg, status.deltaMm, status.deltaDeg, status.rebaseMm, status.rebaseDeg, status.trackerAgeMs);
		return buf;
	}

	void NotePairing(const CalibrationContext& ctx, double now, spacecal::PairAvailability availability, const spacecal::PairTiming& timing)
	{
		if (ctx.state == CalibrationState::Continuous && ctx.hasAppliedCalibrationResult) {
			if (steadySkew.windowStart < -1.0e8) {
				steadySkew.windowStart = now;
				steadySkew.lastFreshTime = now;
			}
			if (availability == spacecal::PairAvailability::Fresh) {
				++steadySkew.fresh;
				steadySkew.lastFreshTime = now;
			}
			else if (availability == spacecal::PairAvailability::Skewed) {
				switch (timing.rejection) {
					case spacecal::PairRejection::PairDelta: ++steadySkew.pairDelta; break;
					case spacecal::PairRejection::NoReference: ++steadySkew.noReference; break;
					case spacecal::PairRejection::ReferenceStale: ++steadySkew.refStale; break;
					case spacecal::PairRejection::TargetStale: ++steadySkew.targetStale; break;
					case spacecal::PairRejection::None:
					case spacecal::PairRejection::Count: break;
				}
				if (std::isfinite(timing.referenceTime) && std::isfinite(timing.targetTime)) {
					steadySkew.worstSkewMs = std::max(steadySkew.worstSkewMs, std::fabs(timing.referenceTime - timing.targetTime) * 1000.0);
				}
				if (!steadySkew.firstLogged) {
					steadySkew.firstLogged = true;
					Metrics::WriteDiagnosticEvent(DiagnosticKind::Pairing, spacecal::DescribePairTiming(timing, ctx.referenceStandby.serial,
					                                                                                    ctx.targetStandby.serial));
				}
			}
			if (now - steadySkew.windowStart >= kSteadySkewSummarySeconds) {
				const uint32_t skewed = steadySkew.pairDelta + steadySkew.noReference + steadySkew.refStale + steadySkew.targetStale;
				if (skewed > 0) {
					char line[220];
					snprintf(line, sizeof line,
					         "Pair skew summary (60s): %u skewed (%u delta>25ms, %u no-ref, %u ref-stale, %u tgt-stale) / %u fresh, "
					         "worst %.1f ms",
					         skewed, steadySkew.pairDelta, steadySkew.noReference, steadySkew.refStale, steadySkew.targetStale,
					         steadySkew.fresh, steadySkew.worstSkewMs);
					Metrics::WriteDiagnosticEvent(DiagnosticKind::PairingSummary, line);
					Metrics::WriteLogAnnotation(line);
				}
				steadySkew.pairDelta = 0;
				steadySkew.noReference = 0;
				steadySkew.refStale = 0;
				steadySkew.targetStale = 0;
				steadySkew.fresh = 0;
				steadySkew.worstSkewMs = 0.0;
				steadySkew.windowStart = now;
			}
			return;
		}
		pairing.Note(now, availability, timing, ctx.referenceStandby.serial, ctx.targetStandby.serial,
		             [](std::string_view line) { return Metrics::WriteDiagnosticEvent(DiagnosticKind::Pairing, line); });
		pairing.Summarize(now, [](std::string_view line) { return Metrics::WriteDiagnosticEvent(DiagnosticKind::PairingSummary, line); });
	}

	bool CollectSample(const CalibrationContext& ctx, spacecal::PairAvailability& availability)
	{
		vr::DriverPose_t reference = ctx.devicePoses[ctx.referenceID];
		vr::DriverPose_t target = ctx.devicePoses[ctx.targetID];
		LARGE_INTEGER now;
		QueryPerformanceCounter(&now);
		const double time = PoseClockSeconds(now.QuadPart);
		const int referenceId = ctx.referenceID, targetId = ctx.targetID;
		const bool recoveringOrigin = poseCallbacks[referenceId].RecoveringOrigin() || poseCallbacks[targetId].RecoveringOrigin();
		if (recoveringOrigin) {
			SetBlocker("Waiting for the headset origin to settle (RecoveringOrigin).");
			if (!originWaitLogged) {
				CalCtx.Log("Waiting for the headset origin to settle.\n");
				originWaitLogged = true;
			}
			return false;
		}
		originWaitLogged = false;

		if (lastPoseCallbackTime[referenceId] == 0.0 || lastPoseCallbackTime[targetId] == 0.0) {
			SetBlocker(lastPoseCallbackTime[referenceId] == 0.0 ? "No pose callbacks from the reference device."
			                                                    : "No pose callbacks from the target tracker.");
			return false;
		}
		if (time - lastPoseCallbackTime[referenceId] > spacecal::kStalePoseSec ||
		    time - lastPoseCallbackTime[targetId] > spacecal::kStalePoseSec) {
			SetBlocker(time - lastPoseCallbackTime[referenceId] > spacecal::kStalePoseSec
			               ? "Reference device pose callback is older than 100 ms."
						   : "Target tracker pose callback is older than 100 ms.");
			return false;
		}

		static spacecal::SampleVerdict lastReferenceVerdict = spacecal::SampleVerdict::Use;
		static spacecal::SampleVerdict lastTargetVerdict = spacecal::SampleVerdict::Use;
		const auto referenceVerdict = reference.deviceIsConnected ? spacecal::ClassifySamplePose(reference) : spacecal::SampleVerdict::Lost;
		const auto targetVerdict = target.deviceIsConnected ? spacecal::ClassifySamplePose(target) : spacecal::SampleVerdict::Lost;
		AnnotatePoseHealth("reference", lastReferenceVerdict, referenceVerdict, reference);
		AnnotatePoseHealth("target", lastTargetVerdict, targetVerdict, target);

		if (referenceVerdict != spacecal::SampleVerdict::Use || targetVerdict != spacecal::SampleVerdict::Use) {
			SetBlocker(referenceVerdict != spacecal::SampleVerdict::Use
			               ? (reference.deviceIsConnected ? "Reference device pose is invalid." : "Reference device is disconnected.")
						   : (target.deviceIsConnected ? "Target tracker pose is invalid." : "Target tracker is disconnected."));
			return false;
		}
		if (std::fabs(reference.poseTimeOffset) > spacecal::kStalePoseSec || std::fabs(target.poseTimeOffset) > spacecal::kStalePoseSec) {
			SetBlocker(std::fabs(reference.poseTimeOffset) > spacecal::kStalePoseSec
			               ? "Reference device pose timestamp differs from its callback by over 100 ms."
						   : "Target tracker pose timestamp differs from its callback by over 100 ms.");
			return false;
		}

		spacecal::MatchedPoses pair;
		availability = poseCallbacks[referenceId].Match(poseCallbacks[targetId], time, pair);
		NotePairing(ctx, time, availability, poseCallbacks[referenceId].LastTiming());
		if (availability != spacecal::PairAvailability::Fresh) {
			using spacecal::PairAvailability;
			const bool steadyRunning = ctx.state == CalibrationState::Continuous && ctx.hasAppliedCalibrationResult &&
			                           (steadySkew.lastFreshTime < -1.0e8 || time - steadySkew.lastFreshTime < kSteadySkewStallSeconds);
			switch (availability) {
				case PairAvailability::Gap: SetBlocker("Waiting for a fresh pair of poses after a tracking gap."); break;
				case PairAvailability::Skewed: {
					const char* blocker = PairRejectionBlocker(poseCallbacks[referenceId].LastTiming().rejection);
					if (steadyRunning) {
						if (CalCtx.activeBlocker != blocker) CalCtx.activeBlocker.assign(blocker);
					}
					else {
						SetBlocker(blocker);
					}
					break;
				}
				default:
					if (steadyRunning) {
						if (CalCtx.activeBlocker != "Waiting for a new pose pair.")
							CalCtx.activeBlocker.assign("Waiting for a new pose pair.");
					}
					else {
						SetBlocker("Waiting for a new pose pair.");
					}
					break;
			}
			return false;
		}
		calibration.SetReferenceFrame(
		    {ctx.referenceID, ctx.targetID, pair.referenceEpoch, pair.targetEpoch, pair.referenceBasisGeneration, pair.targetRuntimeEpoch});
		reference = pair.reference;
		target = pair.target;

		if (CalCtx.state == CalibrationState::Continuous || CalCtx.state == CalibrationState::ContinuousStandby) {
			reference.vecPosition[0] += ctx.continuousCalibrationOffset.x();
			reference.vecPosition[1] += ctx.continuousCalibrationOffset.y();
			reference.vecPosition[2] += ctx.continuousCalibrationOffset.z();
		}

		const double targetScale = (std::isfinite(ctx.calibratedScale) && ctx.calibratedScale > 0.0) ? ctx.calibratedScale : 1.0;
		for (int i = 0; i < 3; ++i) {
			target.vecPosition[i] *= targetScale;
		}

		headLockPair = Sample(ConvertPose(reference), ConvertPose(target), glfwGetTime());
		headLockPair.angVelRad = (std::max)(pair.refAngVelRad, pair.targetAngVelRad);
		headLockPair.linVelMps = (std::max)(pair.refLinVelMps, pair.targetLinVelMps);
		if (!headLockPair.ref.rot.allFinite() || !headLockPair.ref.trans.allFinite() || !headLockPair.target.rot.allFinite() ||
		    !headLockPair.target.trans.allFinite())
			return false;
		using spacecal::headlock::PairState;
		const PairState previous = calibration.PairStatus();
		const bool accepted = calibration.PushSample(headLockPair, pair.referenceTime, pair.targetTime);
		const PairState state = calibration.PairStatus();
		if (state != previous) {
			if (state == PairState::OriginPending) Metrics::WriteLogAnnotation("Head-Lock origin change pending");
			if (state == PairState::OriginTimeout) Metrics::WriteLogAnnotation("Head-Lock origin change timed out");
			if (state == PairState::TrackerQuarantine) Metrics::WriteLogAnnotation("Tracker excursion quarantined");
			if (previous == PairState::TrackerQuarantine && state == PairState::Accept)
				Metrics::WriteLogAnnotation("Tracker excursion quarantine cleared");
		}
		if (accepted) {
			headLockPair = calibration.LastSample();
		}
		else if (state == PairState::OriginPending || state == PairState::OriginTimeout) {
			SetBlocker("Waiting for a confirmed headset origin.");
		}
		else if (state == PairState::TrackerQuarantine) {
			SetBlocker("Target tracker moved abruptly. Waiting for it to settle.");
		}
		else {
			SetBlocker("Waiting for a new pose pair.");
		}
		return accepted;
	}

	bool AssignTargets()
	{
		const auto& state = VRState::LoadCached();

		const auto& reference = CalCtx.referenceStandby;
		const auto& target = CalCtx.targetStandby;
		CalCtx.referenceID = state.FindDevice(reference.trackingSystem, reference.model, reference.serial);
		CalCtx.targetID = state.FindDevice(target.trackingSystem, target.model, target.serial);

		return CalCtx.referenceID >= 0 && CalCtx.targetID >= 0;
	}
}

static std::vector<KnownDevice> knownDevices;
static bool knownDevicesLoaded = false;
static double timeLastDeviceScan = 0.0;
static bool standbyWasActive = false;
static double lastStandbyAssign = 0.0;

struct CachedTrackingSystem
{
	vr::ETrackedDeviceClass deviceClass = vr::TrackedDeviceClass_Invalid;
	std::string trackingSystem;
};
static CachedTrackingSystem trackingSystemCache[vr::k_unMaxTrackedDeviceCount];
static double trackingSystemCacheTime = 0.0;

static void RefreshPoseHealth(CalibrationContext& ctx, double time)
{
	int highest = std::max(ctx.referenceID, ctx.targetID);
	for (int id = 0; id < (int)vr::k_unMaxTrackedDeviceCount; ++id) {
		if (lastPoseCallbackTime[id] > 0.0 || ctx.devicePoses[id].deviceIsConnected || ctx.devicePoses[id].poseIsValid) {
			highest = std::max(highest, id);
		}
	}
	if (highest < 0) return;
	const uint32_t count = std::min<uint32_t>((uint32_t)highest + 1, vr::k_unMaxTrackedDeviceCount);
	vr::TrackedDevicePose_t runtimePoses[vr::k_unMaxTrackedDeviceCount] = {};
	vr::VRSystem()->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, 0.0f, runtimePoses, count);
	for (int id = 0; id < (int)count; ++id) {
		const bool selected = id == ctx.referenceID || id == ctx.targetID;
		if (!selected && lastPoseCallbackTime[id] == 0.0 && !ctx.devicePoses[id].deviceIsConnected && !ctx.devicePoses[id].poseIsValid) {
			continue;
		}
		vr::DriverPose_t& pose = ctx.devicePoses[id];
		const vr::TrackedDevicePose_t& runtime = runtimePoses[id];
		if (id == ctx.targetID)
			poseCallbacks[id].NoteRuntimeTracking(runtime.bDeviceIsConnected && runtime.bPoseIsValid &&
			                                      runtime.eTrackingResult == vr::TrackingResult_Running_OK);
		spacecal::ApplyRuntimePoseState(pose, runtime.bDeviceIsConnected, runtime.bPoseIsValid, runtime.eTrackingResult);
		spacecal::MarkPoseIfStale(pose, lastPoseCallbackTime[id], time);
	}
}

const std::vector<KnownDevice>& GetKnownDevices()
{
	if (!knownDevicesLoaded) {
		LoadKnownDevices(knownDevices);
		knownDevicesLoaded = true;
	}
	return knownDevices;
}

static void MaintainKnownDevices(double time)
{
	if (time - timeLastDeviceScan < 10.0) return;
	timeLastDeviceScan = time;
	GetKnownDevices();

	const auto& state = VRState::LoadCached();
	bool changed = false;
	for (const auto& device : state.devices) {
		auto existing = std::find_if(knownDevices.begin(), knownDevices.end(), [&](const KnownDevice& known) {
			return known.trackingSystem == device.trackingSystem && known.serial == device.serial;
		});
		if (existing == knownDevices.end()) {
			knownDevices.push_back({device.trackingSystem, device.model, device.serial, device.deviceClass});
			changed = true;
		}
		else if (existing->model != device.model || existing->deviceClass != device.deviceClass) {
			existing->model = device.model;
			existing->deviceClass = device.deviceClass;
			changed = true;
		}
	}
	if (changed) SaveKnownDevices(knownDevices);
}

bool TryConnectDriver(std::string& error)
{
	if (!Driver.TryConnect(error)) {
		Metrics::WriteDiagnosticEvent(DiagnosticKind::Handshake, "IPC handshake failed. " + error);
		return false;
	}
	driverState.Clear();
	try {
		shmem.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);
	}
	catch (const std::runtime_error& e) {
		error = e.what();
		Metrics::WriteDiagnosticEvent(DiagnosticKind::Handshake, "IPC handshake succeeded. Pose shared memory open failed. " + error);
		Driver.Disconnect();
		return false;
	}
	try {
		if (!PushDriverSettings(CalCtx)) throw std::runtime_error("The driver rejected startup settings.");
	}
	catch (const std::runtime_error& e) {
		error = e.what();
		Metrics::WriteDiagnosticEvent(DiagnosticKind::Handshake,
		                              "IPC handshake and pose shared memory open succeeded. Startup settings push failed. " + error);
		shmem.Close();
		Driver.Disconnect();
		driverState.Clear();
		return false;
	}
	Metrics::WriteDiagnosticEvent(DiagnosticKind::Handshake, {});
	Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle, "IPC handshake succeeded, protocol " + std::to_string(protocol::Version) +
	                                                             ", driver build " + Driver.LoadedBuildId() +
	                                                             ". Pose shared memory opened. Driver acknowledged startup settings.");
	return true;
}

spacecal::HandshakeOutcome LastDriverHandshake()
{
	return Driver.LastHandshakeOutcome();
}

std::string LoadedDriverBuildId()
{
	return Driver.LoadedBuildId();
}

void DisconnectDriver()
{
	Driver.Disconnect();
	shmem.Close();
	driverState.Clear();
	headLock.DriverDisconnected(glfwGetTime());
	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
		poseCallbacks[id] = {};
		CalCtx.devicePoses[id] = {};
		lastPoseCallbackTime[id] = 0.0;
	}
	originWaitLogged = false;
	for (auto& serial : observedSerials)
		serial.clear();
	SetBlocker({});
	calibration.ResetReferenceFrame();
	headLockLastPoll = -1.0e9;
	steadySkew = {};
	lastHeadLockDriverStatus = {};
	haveLastHeadLockDriverStatus = false;
	lastOrdinaryHeadLockEvent = -1.0e9;
}

static bool SendDriverState(const protocol::Request& request)
{
	const bool accepted = driverState.SendState(request, [](const auto& req) { return Driver.SendBlocking(req); });
	if (!accepted) Metrics::WriteDiagnosticEvent(DiagnosticKind::Settings, "Driver rejected request " + std::to_string(request.type));
	return accepted;
}

void ResetAndDisableOffsets(uint32_t id)
{
	vr::HmdVector3d_t zeroV;
	zeroV.v[0] = zeroV.v[1] = zeroV.v[2] = 0;

	vr::HmdQuaternion_t zeroQ;
	zeroQ.x = 0;
	zeroQ.y = 0;
	zeroQ.z = 0;
	zeroQ.w = 1;

	protocol::Request req(protocol::RequestSetDeviceTransform);
	req.setDeviceTransform = {id, false, zeroV, zeroQ, 1.0};
	SendDriverState(req);
}

static_assert(vr::k_unTrackedDeviceIndex_Hmd == 0, "HMD index expected to be 0");

static bool PushDriverSettings(const CalibrationContext& ctx)
{
	const uint32_t tracker = ctx.targetID > 0 && ctx.targetID < (int32_t)vr::k_unMaxTrackedDeviceCount ? (uint32_t)ctx.targetID : 0;
	auto config = headLock.Config(tracker, ctx.continuousCalibrationOffset);
	if (!protocol::HeadLockConfigValid(config)) config = protocol::DefaultHeadLockConfig();
	protocol::FingerSmoothingConfig fingers{};
	fingers.strength = ctx.fingerSmoothing.strength;
	fingers.fingerMask = protocol::kAllFingersMask;
	protocol::StickSmoothingConfig sanitizedSticks = ctx.stickSmoothing;
	for (int hand = 0; hand < spacecal::stick::kHandCount; ++hand) {
		sanitizedSticks.sticks[hand].delayMs = 0;
		sanitizedSticks.sticks[hand].releaseMs = spacecal::stick_settings::kDefaultStopMs;
		sanitizedSticks.sticks[hand].strength = (uint8_t)(100 - spacecal::stick_settings::kDefaultStartPercent);
	}
	const auto sticks = spacecal::stick_settings::ForDriver(sanitizedSticks, ctx.stickOn, ctx.stickLocked);
	return spacecal::SendDriverSettings(kAutomaticAlignment, ctx.smoothingParams, fingers, sticks, config, SendDriverState);
}

static void ScanAndApplyProfileImpl(CalibrationContext& ctx, bool preferLerp = true)
{
	static std::vector<char> propBuffer;
	ctx.enabled = ctx.validProfile;
	const auto& referenceSystem =
	    ctx.hasSelectionBeforeCommit ? ctx.selectionBeforeCommit.referenceTrackingSystem : ctx.referenceTrackingSystem;
	const auto& targetSystem = ctx.hasSelectionBeforeCommit ? ctx.selectionBeforeCommit.targetTrackingSystem : ctx.targetTrackingSystem;

	const double cacheNow = glfwGetTime();
	if (cacheNow - trackingSystemCacheTime >= kFullProfileApplySeconds) {
		for (auto& entry : trackingSystemCache)
			entry = CachedTrackingSystem{};
		trackingSystemCacheTime = cacheNow;
	}
	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
		if (vr::VRSystem()->GetTrackedDeviceClass(id) == vr::TrackedDeviceClass_Invalid) trackingSystemCache[id] = CachedTrackingSystem{};
	}

	PushDriverSettings(ctx);

	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
		auto deviceClass = vr::VRSystem()->GetTrackedDeviceClass(id);
		if (deviceClass == vr::TrackedDeviceClass_Invalid) continue;

		if (!ctx.enabled) {
			ResetAndDisableOffsets(id);
			continue;
		}

		CachedTrackingSystem& cached = trackingSystemCache[id];
		if (cached.deviceClass != deviceClass || cached.trackingSystem.empty()) {
			if (propBuffer.size() < vr::k_unMaxPropertyStringSize) propBuffer.resize(vr::k_unMaxPropertyStringSize);
			vr::ETrackedPropertyError err = vr::TrackedProp_Success;
			vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, propBuffer.data(),
			                                               vr::k_unMaxPropertyStringSize, &err);

			if (err != vr::TrackedProp_Success) {
				cached = CachedTrackingSystem{};
				ResetAndDisableOffsets(id);
				continue;
			}

			std::string fixed(propBuffer.data());
			ApplyTrackingSystemFixups(id, deviceClass, fixed);
			cached.deviceClass = deviceClass;
			cached.trackingSystem = std::move(fixed);
		}

		const std::string& trackingSystem = cached.trackingSystem;

		if (id == vr::k_unTrackedDeviceIndex_Hmd) {
			if (trackingSystem != referenceSystem) {
				ctx.enabled = false;
			}

			ResetAndDisableOffsets(id);
			continue;
		}

		if (trackingSystem != targetSystem) {
			ResetAndDisableOffsets(id);
			continue;
		}

		const double scale = (std::isfinite(ctx.calibratedScale) && ctx.calibratedScale > 0.0) ? ctx.calibratedScale : 1.0;
		protocol::Request req(protocol::RequestSetDeviceTransform);
		req.setDeviceTransform = {id, true, VRTranslationVec(ctx.calibratedTranslation), VRRotationQuat(ctx.calibratedRotation), scale};
		req.setDeviceTransform.lerp = (ctx.state == CalibrationState::Continuous && preferLerp) || headLock.HandbackActive();
		req.setDeviceTransform.quash = ctx.state == CalibrationState::Continuous && id == ctx.targetID && ctx.quashTargetInContinuous;
		req.setDeviceTransform.smooth = deviceClass == vr::TrackedDeviceClass_GenericTracker ||
		                                (ctx.smoothControllers && deviceClass == vr::TrackedDeviceClass_Controller);

		SendDriverState(req);
	}

	if (ctx.enabled && ctx.chaperone.valid && ctx.chaperone.autoApply && !ctx.chaperone.geometry.empty() && vr::VRChaperoneSetup()) {
		uint32_t quadCount = 0;
		vr::VRChaperoneSetup()->GetLiveCollisionBoundsInfo(nullptr, &quadCount);

		if (quadCount != ctx.chaperone.geometry.size()) {
			ApplyChaperoneBounds();
		}
	}
}

void ScanAndApplyProfile(CalibrationContext& ctx, bool preferLerp = true)
{
	if (!vr::VRSystem() || !Driver.IsConnected()) return;
	const double now = glfwGetTime();
	if (now - lastFullProfileApply >= kFullProfileApplySeconds) {
		driverState.Clear();
		lastFullProfileApply = now;
	}
	try {
		ScanAndApplyProfileImpl(ctx, preferLerp);
	}
	catch (const std::runtime_error& e) {
		VRSessionDriverLost(glfwGetTime(), e.what());
	}
}

void ApplySmoothingSettings()
{
	ScanAndApplyProfile(CalCtx);
	SaveProfile(CalCtx);
}

bool QuerySmoothingStats(uint32_t id, protocol::SmoothingStats& stats)
{
	if (!Driver.IsConnected()) return false;
	try {
		protocol::Request req(protocol::RequestGetSmoothingStats);
		req.getSmoothingStats.openVRID = id;
		auto response = Driver.SendBlocking(req);
		if (response.type != protocol::ResponseSmoothingStats) {
			return false;
		}
		stats = response.smoothingStats;
		return true;
	}
	catch (const std::runtime_error& e) {
		VRSessionDriverLost(glfwGetTime(), e.what());
		return false;
	}
}

static void PollHeadLockStatus(double time)
{
	if (!Driver.IsConnected() || !headLock.StatusWanted()) return;
	if (time - headLockLastPoll < kHeadLockPollSeconds) return;
	headLockLastPoll = time;
	try {
		protocol::Request req(protocol::RequestGetHeadLockStatus);
		const protocol::Response response = Driver.SendBlocking(req);
		if (response.type != protocol::ResponseHeadLockStatus) return;
		const protocol::HeadLockStatus& status = response.headLockStatus;
		headLock.NoteDriverStatus(status, time);
		Metrics::NoteHeadLockStatus(status, time);
		const bool stateChanged = !haveLastHeadLockDriverStatus || status.state != lastHeadLockDriverStatus.state ||
		                          status.reason != lastHeadLockDriverStatus.reason;
		const bool rebaseChanged = haveLastHeadLockDriverStatus && status.rebaseGeneration != lastHeadLockDriverStatus.rebaseGeneration;
		if (stateChanged || rebaseChanged) {
			const auto isOrdinary = [](uint8_t s) {
				return s == protocol::HeadLockLocked || s == protocol::HeadLockLocking;
			};
			const bool ordinaryToggle = haveLastHeadLockDriverStatus && status.state != lastHeadLockDriverStatus.state &&
			                            isOrdinary(status.state) && isOrdinary(lastHeadLockDriverStatus.state);
			const bool critical = rebaseChanged || status.reason == protocol::HeadLockReasonOutputLimit ||
			                      status.reason == protocol::HeadLockReasonMountUnverified || status.state == protocol::HeadLockExiting ||
			                      (ordinaryToggle && time - lastOrdinaryHeadLockEvent >= kHeadLockFlapCooldownSeconds);
			const std::string line = std::string("Head-Lock driver ") + spacecal::HeadLockDriverStateName(status.state) + " (" +
			                         spacecal::HeadLockHoldReasonName(status.reason) + ") " + FormatHeadLockTelemetry(status);
			if (critical) {
				if (ordinaryToggle) lastOrdinaryHeadLockEvent = time;
				Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle, line);
			}
			else {
				Metrics::WriteDiagnosticEvent(DiagnosticKind::HeadLockDriver, line);
			}
		}
		lastHeadLockDriverStatus = status;
		haveLastHeadLockDriverStatus = true;
	}
	catch (const std::runtime_error& e) {
		VRSessionDriverLost(glfwGetTime(), e.what());
	}
}

static void HeadLockHandOff(CalibrationContext& ctx, const spacecal::HeadLockRelease& release)
{
	if (!release.released) return;
	const auto fallback = headLock.LastFallback();
	if (fallback == spacecal::HeadLockFallback::MountUnverified) {
		const auto evidence = FitRigidCalibration(suspectMountPairs);
		calibration.setRelativeTransformation(evidence.mount, evidence.score <= 1.0, false);
		ctx.filterMountTrusted = false;
		if (!ctx.hasSelectionBeforeCommit) SaveProfile(ctx);
		suspectMountPairs.clear();
	}
	if (release.handedBack) {
		++appliedCalibrationGeneration;
		ctx.calibratedRotation = calibration.EulerRotation();
		ctx.calibratedTranslation = calibration.Transformation().translation() * 100.0;
	}
	std::string line = std::string("head-lock released: ") + spacecal::HeadLockFallbackName(headLock.LastFallback());
	if (haveLastHeadLockDriverStatus) line += " " + FormatHeadLockTelemetry(lastHeadLockDriverStatus);
	Metrics::WriteLogAnnotation(line.c_str());
	Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle, line);
	ScanAndApplyProfile(ctx);
}

static void HeadLockStep(CalibrationContext& ctx, double time, bool havePair)
{
	const bool running =
	    spacecal::HeadLockRunning(ctx.state == CalibrationState::Continuous && ctx.hasAppliedCalibrationResult, calibration.engine);
	const auto previousPhase = headLock.Phase();
	const spacecal::HeadLockTick tick = spacecal::TickHeadLock(calibration, headLock, ctx.calibrationMode, time, running,
	                                                           havePair ? &headLockPair : nullptr, PollHeadLockStatus);
	if (previousPhase != headLock.Phase()) {
		std::string line = std::string("Head-Lock phase changed to ") + spacecal::HeadLockPhaseName(headLock.Phase());
		if (haveLastHeadLockDriverStatus) line += " " + FormatHeadLockTelemetry(lastHeadLockDriverStatus);
		Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle, line);
	}
	HeadLockHandOff(ctx, tick.release);
	if (tick.action == spacecal::HeadLockController::Action::Lock) {
		char line[160];
		snprintf(line, sizeof line, "head-lock engaged (calibration sigma %.2f deg / %.1f mm)", tick.observation.sigmaRotDeg,
		         tick.observation.sigmaPosMm);
		Metrics::WriteLogAnnotation(line);
		Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle, line);
		ScanAndApplyProfile(ctx);
	}
}

static void PrepareCalibration()
{
	SetBlocker({});
	CalCtx.hasAppliedCalibrationResult = false;
	CalCtx.calibrationSaved = false;
	CalCtx.attemptStarted = glfwGetTime();
	lastCalibrationStallLog = -1.0e9;
	steadySkew = {};
	pairing.Begin();
	suspectMountPairs.clear();
	AssignTargets();
	CalCtx.state = CalibrationState::Begin;
	CalCtx.wantedUpdateInterval = 0.0;
	CalCtx.messages.clear();
	CalCtx.failureReason.clear();
	calibration.engine = ContinuousEngine::Legacy;
	calibration.Clear();
}

void StartCalibration()
{
	Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle, "Start calibration requested.");
	PrepareCalibration();
	Metrics::WriteLogAnnotation("StartCalibration");
}

void CancelCalibration()
{
	if (CalCtx.state != CalibrationState::Begin && CalCtx.state != CalibrationState::Rotation &&
	    CalCtx.state != CalibrationState::Translation) {
		return;
	}
	CalCtx.state = CalibrationState::None;
	CalCtx.RestoreSelectionBeforeCommit();
	calibration.Clear();
	CalCtx.failureReason.clear();
	SetBlocker({});
	ScanAndApplyProfile(CalCtx);
	CalCtx.Log("Calibration cancelled\n");
}

void StartContinuousCalibration()
{
	Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle, CalCtx.calibrationMode == spacecal::CalibrationMode::HeadLock
	                                                             ? "Head-Lock calibration requested."
																 : "Continuous calibration requested.");
	PrepareCalibration();
	if (CalCtx.referenceID < 0 || CalCtx.targetID < 0) {
		CalCtx.state = CalibrationState::ContinuousStandby;
		return;
	}
	CalCtx.state = CalibrationState::Continuous;
	calibration.engine = ContinuousEngine::Filter;
	headLock.SetMode(CalCtx.calibrationMode, glfwGetTime());
	headLock.Start();
	calibration.enableStaticRecalibration = false;
	calibration.lockRelativePosition = false;
	calibration.asyncMountCheck = true;
	const bool serialMatch =
	    CalCtx.mountHeadset.MatchesIdentity(CalCtx.referenceStandby) && CalCtx.mountTracker.MatchesIdentity(CalCtx.targetStandby);
	if (CalCtx.filterMountTrusted && serialMatch) {
		calibration.setRelativeTransformation(CalCtx.filterMount, true, true);
	}
	Metrics::WriteLogAnnotation("StartContinuousCalibration");
}

void EndContinuousCalibration()
{
	headLock.Stop(glfwGetTime());
	SetBlocker({});
	CalCtx.state = CalibrationState::None;
	CalCtx.RestoreSelectionBeforeCommit();
	const auto release = spacecal::TakeHeadLockRelease(calibration, headLock);
	HeadLockHandOff(CalCtx, release);
	if (!release.released) ScanAndApplyProfile(CalCtx);
	SaveProfile(CalCtx);
	Metrics::WriteLogAnnotation("EndContinuousCalibration");
}

void SetCalibrationMode(spacecal::CalibrationMode mode)
{
	if (CalCtx.calibrationMode == mode) return;
	const char* modeEvent = mode == spacecal::CalibrationMode::HeadLock ? "Head-Lock mode selected." : "Continuous mode selected.";
	Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle, modeEvent);
	Metrics::WriteLogAnnotation(modeEvent);
	CalCtx.calibrationMode = mode;
	const bool running = CalCtx.state == CalibrationState::Continuous;
	if (running && mode == spacecal::CalibrationMode::HeadLock && calibration.engine != ContinuousEngine::Filter) {
		StartContinuousCalibration();
	}
	else {
		headLock.SetMode(mode, glfwGetTime());
		HeadLockHandOff(CalCtx, spacecal::TakeHeadLockRelease(calibration, headLock));
	}
	if (!CalCtx.hasSelectionBeforeCommit) SaveProfile(CalCtx);
}

spacecal::CalibrationMode GetCalibrationMode()
{
	return CalCtx.calibrationMode;
}

void StartHeadLock()
{
	Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle, "Start Head-Lock requested.");
	SetCalibrationMode(spacecal::CalibrationMode::HeadLock);
	if (CalCtx.state != CalibrationState::Continuous) StartContinuousCalibration();
}

void StopHeadLock()
{
	EndContinuousCalibration();
}

void RelockHeadset(bool relearn)
{
	const double now = glfwGetTime();
	const bool keepMount = !relearn && headLock.LastFallback() != spacecal::HeadLockFallback::MountUnverified &&
	                       CalCtx.filterMountTrusted && CalCtx.mountHeadset.MatchesIdentity(CalCtx.referenceStandby) &&
	                       CalCtx.mountTracker.MatchesIdentity(CalCtx.targetStandby);
	headLock.RequestRelock(now);
	HeadLockHandOff(CalCtx, spacecal::TakeHeadLockRelease(calibration, headLock));
	calibration.setRelativeTransformation(CalCtx.filterMount, keepMount, keepMount);
	if (relearn) {
		CalCtx.filterMountTrusted = false;
		if (!CalCtx.hasSelectionBeforeCommit) SaveProfile(CalCtx);
	}
}

bool ReadDetectionPair(int referenceId, int trackerId, Sample& sample, double& timestamp, uint64_t& continuity)
{
	using namespace spacecal;
	LARGE_INTEGER now;
	QueryPerformanceCounter(&now);
	MatchedPoses pair;
	if (!poseCallbacks[referenceId].MatchLatest(poseCallbacks[trackerId], PoseClockSeconds(now.QuadPart), pair)) return false;
	sample = Sample(ConvertPose(pair.reference), ConvertPose(pair.target), pair.targetTime);
	sample.angVelRad = (std::max)(pair.refAngVelRad, pair.targetAngVelRad);
	sample.linVelMps = (std::max)(pair.refLinVelMps, pair.targetLinVelMps);
	timestamp = pair.targetTime;
	continuity = (uint64_t(pair.referenceEpoch) << 32) | pair.targetEpoch;
	return true;
}

spacecal::HeadLockReport GetHeadLockReport()
{
	return headLock.Report(glfwGetTime());
}

bool ReferenceOriginRecovering()
{
	const int id = CalCtx.referenceID;
	return id >= 0 && id < (int)vr::k_unMaxTrackedDeviceCount && poseCallbacks[id].RecoveringOrigin();
}

void CalibrationTick(double time)
{
	if (!vr::VRSystem() || VRSess.state != VRConnectionState::Connected || !shmem) return;

	auto& ctx = CalCtx;
	if ((time - ctx.timeLastTick) < 0.05) return;

	ctx.timeLastTick = time;
	if (ctx.state != CalibrationState::ContinuousStandby) standbyWasActive = false;
	calrec::SyncWithLogging(calibration);
	MaintainKnownDevices(time);
	shmem.ReadNewPoses([&](const protocol::DriverPoseShmem::AugmentedPose& augmented_pose) {
		if (augmented_pose.deviceId >= 0 && augmented_pose.deviceId < vr::k_unMaxTrackedDeviceCount) {
			ctx.devicePoses[augmented_pose.deviceId] = augmented_pose.pose;
			const double callbackTime = PoseClockSeconds(augmented_pose.sample_time.QuadPart);
			poseCallbacks[augmented_pose.deviceId].Push(callbackTime, augmented_pose);
			lastPoseCallbackTime[augmented_pose.deviceId] = callbackTime;
		}
	});
	LARGE_INTEGER now;
	QueryPerformanceCounter(&now);
	NoteSelectedCallbacks(ctx);
	RefreshPoseHealth(ctx, PoseClockSeconds(now.QuadPart));
	calibration.AdvancePairTime(time);

	PollHeadLockStatus(time);

	if (ctx.state == CalibrationState::Continuous && time - ctx.timeLastAssign >= 1.0) {
		ctx.timeLastAssign = time;
		const VRState& state = VRState::LoadCached();
		const int reference =
		    state.FindDevice(ctx.referenceStandby.trackingSystem, ctx.referenceStandby.model, ctx.referenceStandby.serial);
		const int target = state.FindDevice(ctx.targetStandby.trackingSystem, ctx.targetStandby.model, ctx.targetStandby.serial);
		const auto replaced = [&](int id, int match) {
			return id != match && std::any_of(state.devices.begin(), state.devices.end(),
			                                  [id](const VRDevice& device) { return device.connected && device.id == id; });
		};
		if ((reference >= 0 && reference != ctx.referenceID) || (target >= 0 && target != ctx.targetID) ||
		    replaced(ctx.referenceID, reference) || replaced(ctx.targetID, target)) {
			headLock.Stop(time);
			HeadLockHandOff(ctx, spacecal::TakeHeadLockRelease(calibration, headLock));
			ctx.referenceID = reference;
			ctx.targetID = target;
			ctx.state = CalibrationState::ContinuousStandby;
			calibration.ResetReferenceFrame();
		}
	}

	if (ctx.state == CalibrationState::None || ctx.state == CalibrationState::ContinuousStandby ||
	    ctx.state == CalibrationState::Continuous) {
		if ((time - ctx.timeLastScan) >= 2.0) {
			ScanAndApplyProfile(ctx);
			ctx.timeLastScan = time;
		}
	}

	if (ctx.state == CalibrationState::ContinuousStandby) {
		const bool firstStandbyTick = !standbyWasActive;
		standbyWasActive = true;
		bool assigned = false;
		if (firstStandbyTick || (time - lastStandbyAssign) >= 1.0) {
			lastStandbyAssign = time;
			assigned = AssignTargets();
		}
		if (assigned) {
			standbyWasActive = false;
			StartContinuousCalibration();
		}
		else {
			ctx.wantedUpdateInterval = 0.5;
			SetBlocker(ctx.referenceID < 0 ? "Waiting for the saved reference device to connect."
			                               : "Waiting for the saved target tracker to connect.");
			HeadLockStep(ctx, time, false);
			return;
		}
	}

	if (ctx.state == CalibrationState::None) {
		if (ctx.failureReason.empty() && !ctx.activeBlocker.empty()) SetBlocker({});
		ctx.wantedUpdateInterval = 1.0;
		HeadLockStep(ctx, time, false);
		return;
	}

	if (ctx.state == CalibrationState::Editing) {
		HeadLockStep(ctx, time, false);
		ctx.wantedUpdateInterval = 0.1;

		if ((time - ctx.timeLastScan) >= 0.1) {
			ScanAndApplyProfile(ctx);
			ctx.timeLastScan = time;
		}
		return;
	}

	const bool continuous = ctx.state == CalibrationState::Continuous;
	const bool missing = ctx.referenceID < 0 || ctx.referenceID >= vr::k_unMaxTrackedDeviceCount || ctx.targetID < 0 ||
	                     ctx.targetID >= vr::k_unMaxTrackedDeviceCount;
	const bool timedOut = !continuous && time - ctx.attemptStarted >= kOneShotDeadline;
	const auto failOneShot = [](CalibrationContext& ctx, const char* reason) {
		ctx.failureReason = reason;
		ctx.state = CalibrationState::None;
		ctx.RestoreSelectionBeforeCommit();
		calibration.Clear();
		SetBlocker({});
		ScanAndApplyProfile(ctx);
	};
	if (missing || timedOut) {
		HeadLockStep(ctx, time, false);
		if (!continuous) {
			if (timedOut) Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle, pairing.AttemptLine());
			failOneShot(ctx, missing ? kFailureMissingDevice
			                         : (ctx.ReferencePoseIsValidSimple() && ctx.TargetPoseIsValidSimple()
			                                ? PairRejectionFailure(pairing.DominantRejection())
											: "Check that both devices are tracking."));
		}
		return;
	}
	if (ctx.state == CalibrationState::Begin) ctx.state = CalibrationState::Rotation;
	ctx.wantedUpdateInterval = 0.0;

	const bool driverBasisExpected = headLock.Frozen() || headLock.HandbackActive();
	calibration.SetPairPolicy(true, driverBasisExpected, driverBasisExpected);
	auto availability = spacecal::PairAvailability::Gap;
	const bool collected = CollectSample(ctx, availability);
	static bool collecting = true;
	if (availability == spacecal::PairAvailability::Gap) {
		calibration.InterruptSamples();
		if (collecting && calibration.observer) calibration.observer->OnGap();
		collecting = false;
	}
	else if (availability == spacecal::PairAvailability::Fresh) {
		collecting = true;
	}
	const auto verifying = [](const auto& report) {
		return report.driverStatusValid && report.driverState == protocol::HeadLockHolding &&
		       (report.holdReason == protocol::HeadLockReasonVerifyingReturn ||
		        report.holdReason == protocol::HeadLockReasonTrackerQuarantine);
	};
	const bool suspect = availability == spacecal::PairAvailability::Fresh && headLockPair.ref.rot.allFinite() &&
	                     headLockPair.target.rot.allFinite() &&
	                     (calibration.PairStatus() == spacecal::headlock::PairState::TrackerQuarantine || verifying(headLock.Report(time)));
	if (suspect) {
		suspectMountPairs.push_back(headLockPair);
		while (suspectMountPairs.size() > 30)
			suspectMountPairs.pop_front();
	}
	HeadLockStep(ctx, time, collected && !suspect);
	if (!collected) return;
	if (!suspect && !verifying(headLock.Report(time)) && !headLock.HandbackActive()) suspectMountPairs.clear();

	const size_t maxSamples = continuous ? kContinuousCalibrationSamples : kMaximumCalibrationSamples;
	while (calibration.SampleCount() > maxSamples)
		calibration.ShiftSample();
	bool lerp = false;
	const bool hadValidProfile = ctx.validProfile;
	const bool solved = continuous ? !suspect && !verifying(headLock.Report(time)) && calibration.ApplyAutomaticFilter(&lerp)
	                               : calibration.ComputeAutomaticOneshot();
	if (continuous) {
		ctx.Progress(static_cast<int>(calibration.SampleCount()), static_cast<int>(maxSamples));
	}
	else {
		ctx.Progress(solved ? 100 : calibration.OneShotProgressPct(), 100);
	}
	if (!solved) {
		if (!continuous) {
			if (calibration.LastRejection() == SolveRejection::LowRotation) {
				SetBlocker("Turn and tilt on another axis.");
			}
			else if (calibration.LastRejection() == SolveRejection::FailedValidation) {
				SetBlocker("Hold devices steady together, then turn and tilt.");
			}
			else if (!ctx.activeBlocker.empty()) {
				SetBlocker({});
			}
		}
		if (!ctx.hasAppliedCalibrationResult && calibration.SampleCount() >= 30 &&
		    time - lastCalibrationStallLog >= kCalibrationStallLogSeconds) {
			lastCalibrationStallLog = time;
			Eigen::AffineCompact3d trustedMount;
			const char* rejectionName = "unknown";
			switch (calibration.LastRejection()) {
				case SolveRejection::None: rejectionName = "none"; break;
				case SolveRejection::LowRotation: rejectionName = "low-rotation"; break;
				case SolveRejection::FailedValidation: rejectionName = "failed-validation"; break;
				case SolveRejection::NoisierThanCurrent: rejectionName = "noisier-than-current"; break;
			}
			char line[256];
			snprintf(line, sizeof line,
			         "Calibration pending (%s, %zu samples, filterActive=%d, trustedMount=%d, suspect=%d, verifying=%d, lastRejection=%s)",
			         continuous ? "continuous" : "oneshot", calibration.SampleCount(), calibration.FilterActive() ? 1 : 0,
			         calibration.TrustedFilterMount(trustedMount) ? 1 : 0, suspect ? 1 : 0, verifying(headLock.Report(time)) ? 1 : 0,
			         rejectionName);
			Metrics::WriteDiagnosticEvent(DiagnosticKind::Lifecycle, line);
		}
		if (!continuous && calibration.SampleCount() >= kMaximumCalibrationSamples) failOneShot(ctx, kFailureSamplesMismatch);
		return;
	}

	if (!headLock.Frozen()) {
		++appliedCalibrationGeneration;
		ctx.calibratedRotation = calibration.EulerRotation();
		ctx.calibratedTranslation = calibration.Transformation().translation() * 100.0;
	}
	ctx.refToTargetPose = calibration.RelativeTransformation();
	ctx.relativePosCalibrated = calibration.isRelativeTransformationCalibrated();
	ctx.validProfile = true;
	Eigen::AffineCompact3d trustedMount;
	if (continuous && calibration.LastApplyFromFilter() && calibration.TrustedFilterMount(trustedMount) &&
	    vr::VRSystem()->GetTrackedDeviceClass(ctx.referenceID) == vr::TrackedDeviceClass_HMD &&
	    vr::VRSystem()->GetTrackedDeviceClass(ctx.targetID) == vr::TrackedDeviceClass_GenericTracker &&
	    !ctx.referenceStandby.serial.empty() && !ctx.targetStandby.serial.empty()) {
		ctx.filterMount = trustedMount;
		ctx.filterMountTrusted = true;
		ctx.mountHeadset = ctx.referenceStandby;
		ctx.mountTracker = ctx.targetStandby;
	}

	const bool first = !ctx.hasAppliedCalibrationResult;
	ctx.KeepCommittedSelection();
	ctx.hasAppliedCalibrationResult = true;
	ctx.calibrationSaved = true;
	if (!continuous) ctx.state = CalibrationState::None;
	if (first || time - lastProfileSave >= kFullProfileApplySeconds) {
		lastProfileSave = time;
		SaveProfile(ctx);
	}
	const bool preferLerp = hadValidProfile || lerp;
	if (!headLock.Frozen() || first) ScanAndApplyProfile(ctx, preferLerp);
	SetBlocker({});
	Metrics::NoteCalibrationGenerations(appliedCalibrationGeneration, calibration.FilterBatches(), headLock.Frozen(),
	                                    static_cast<uint8_t>(calibration.PairStatus()));
	Metrics::WriteLogEntry();
	if (!continuous) calibration.Clear();
}

void LoadChaperoneBounds()
{
	if (!vr::VRChaperoneSetup()) return;
	if (!CopyLiveChaperoneBounds(*vr::VRChaperoneSetup(), CalCtx.chaperone)) {
		std::cerr << "Chaperone copy skipped: SteamVR reports no collision bounds, keeping the saved bounds\n";
	}
}

void ApplyChaperoneBounds()
{
	if (!vr::VRChaperoneSetup() || CalCtx.chaperone.geometry.empty()) return;
	vr::VRChaperoneSetup()->RevertWorkingCopy();
	vr::VRChaperoneSetup()->SetWorkingCollisionBoundsInfo(&CalCtx.chaperone.geometry[0], (uint32_t)CalCtx.chaperone.geometry.size());
	vr::VRChaperoneSetup()->SetWorkingStandingZeroPoseToRawTrackingPose(&CalCtx.chaperone.standingCenter);
	vr::VRChaperoneSetup()->SetWorkingPlayAreaSize(CalCtx.chaperone.playSpaceSize.v[0], CalCtx.chaperone.playSpaceSize.v[1]);
	vr::VRChaperoneSetup()->CommitWorkingCopy(vr::EChaperoneConfigFile_Live);
}

void DebugApplyRandomOffset()
{
	if (!Driver.IsConnected()) return;
	try {
		protocol::Request req(protocol::RequestDebugOffset);
		Driver.SendBlocking(req);
	}
	catch (const std::runtime_error& e) {
		VRSessionDriverLost(glfwGetTime(), e.what());
	}
}
