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
static constexpr double kHeadLockPollSeconds = 0.25;
static spacecal::PoseCallbacks poseCallbacks[vr::k_unMaxTrackedDeviceCount];
static bool originWaitLogged = false;
static uint64_t appliedCalibrationGeneration = 0;
static void PollHeadLockStatus(double time);
static double lastFullProfileApply = -1.0e9;
static constexpr double kFullProfileApplySeconds = 30.0;

namespace {
	CalibrationCalc calibration;
	Sample headLockPair;

	Pose ConvertPose(const vr::DriverPose_t& driverPose)
	{
		Eigen::Quaterniond driverToWorldQ(driverPose.qWorldFromDriverRotation.w, driverPose.qWorldFromDriverRotation.x,
		                                  driverPose.qWorldFromDriverRotation.y, driverPose.qWorldFromDriverRotation.z);
		Eigen::Vector3d driverToWorldV(driverPose.vecWorldFromDriverTranslation[0], driverPose.vecWorldFromDriverTranslation[1],
		                               driverPose.vecWorldFromDriverTranslation[2]);

		Eigen::Quaterniond driverRot = driverToWorldQ * Eigen::Quaterniond(driverPose.qRotation.w, driverPose.qRotation.x,
		                                                                   driverPose.qRotation.y, driverPose.qRotation.z);

		Eigen::Vector3d driverPos = driverToWorldV + driverToWorldQ * Eigen::Vector3d(driverPose.vecPosition[0], driverPose.vecPosition[1],
		                                                                              driverPose.vecPosition[2]);

		Eigen::AffineCompact3d xform = Eigen::Translation3d(driverPos) * driverRot;

		return Pose(xform);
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

	bool CollectSample(const CalibrationContext& ctx, spacecal::PairAvailability& availability)
	{
		vr::DriverPose_t reference = ctx.devicePoses[ctx.referenceID];
		vr::DriverPose_t target = ctx.devicePoses[ctx.targetID];
		const bool recoveringOrigin = poseCallbacks[ctx.referenceID].RecoveringOrigin() || poseCallbacks[ctx.targetID].RecoveringOrigin();
		if (!recoveringOrigin) originWaitLogged = false;

		static spacecal::SampleVerdict lastReferenceVerdict = spacecal::SampleVerdict::Use;
		static spacecal::SampleVerdict lastTargetVerdict = spacecal::SampleVerdict::Use;
		const spacecal::SampleVerdict referenceVerdict =
		    reference.deviceIsConnected ? spacecal::ClassifySamplePose(reference) : spacecal::SampleVerdict::Lost;
		const spacecal::SampleVerdict targetVerdict =
		    target.deviceIsConnected ? spacecal::ClassifySamplePose(target) : spacecal::SampleVerdict::Lost;
		AnnotatePoseHealth("reference", lastReferenceVerdict, referenceVerdict, reference);
		AnnotatePoseHealth("target", lastTargetVerdict, targetVerdict, target);

		bool lost = false;
		if (referenceVerdict == spacecal::SampleVerdict::Lost) {
			CalCtx.Log("Reference device is not tracking\n");
			lost = true;
		}
		if (targetVerdict == spacecal::SampleVerdict::Lost) {
			CalCtx.Log("Target device is not tracking\n");
			lost = true;
		}
		if (lost) {
			if (CalCtx.state != CalibrationState::Continuous) {
				CalCtx.Log("Aborting calibration!\n");
				CalCtx.state = CalibrationState::None;
				CalCtx.failureReason =
				    referenceVerdict == spacecal::SampleVerdict::Lost ? kFailureReferenceNotTracking : kFailureTargetNotTracking;
			}
			return false;
		}
		if (referenceVerdict != spacecal::SampleVerdict::Use || targetVerdict != spacecal::SampleVerdict::Use) return false;

		if (recoveringOrigin) {
			if (!originWaitLogged) {
				CalCtx.Log("Waiting for the headset origin to settle.\n");
				originWaitLogged = true;
			}
			return false;
		}

		LARGE_INTEGER now;
		QueryPerformanceCounter(&now);
		spacecal::MatchedPoses pair;
		availability = poseCallbacks[ctx.referenceID].Match(poseCallbacks[ctx.targetID], PoseClockSeconds(now.QuadPart), pair);
		if (availability != spacecal::PairAvailability::Fresh) return false;
		calibration.SetReferenceFrame(
		    {ctx.referenceID, ctx.targetID, pair.referenceEpoch, pair.targetEpoch, pair.referenceBasisGeneration});
		reference = pair.reference;
		target = pair.target;

		if (CalCtx.state == CalibrationState::Continuous || CalCtx.state == CalibrationState::ContinuousStandby) {
			reference.vecPosition[0] += ctx.continuousCalibrationOffset.x();
			reference.vecPosition[1] += ctx.continuousCalibrationOffset.y();
			reference.vecPosition[2] += ctx.continuousCalibrationOffset.z();
		}

		headLockPair = Sample(ConvertPose(reference), ConvertPose(target), glfwGetTime());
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
		if (accepted) headLockPair = calibration.LastSample();
		return accepted;
	}

	bool AssignTargets()
	{
		auto state = VRState::Load();

		if (CalCtx.referenceID < 0) {
			CalCtx.referenceID =
			    state.FindDevice(CalCtx.referenceStandby.trackingSystem, CalCtx.referenceStandby.model, CalCtx.referenceStandby.serial);
		}

		if (CalCtx.targetID < 0) {
			CalCtx.targetID =
			    state.FindDevice(CalCtx.targetStandby.trackingSystem, CalCtx.targetStandby.model, CalCtx.targetStandby.serial);
		}

		for (int i = 0; i < CalCtx.MAX_CONTROLLERS; i++) {
			if (i < state.devices.size() && state.devices[i].trackingSystem == CalCtx.targetTrackingSystem &&
			    state.devices[i].deviceClass == vr::TrackedDeviceClass_Controller &&
			    (state.devices[i].controllerRole == vr::TrackedControllerRole_LeftHand ||
			     state.devices[i].controllerRole == vr::TrackedControllerRole_RightHand)) {
				CalCtx.controllerIDs[i] = state.devices[i].id;
			}
			else {
				CalCtx.controllerIDs[i] = -1;
			}
		}

		return CalCtx.referenceID >= 0 && CalCtx.targetID >= 0;
	}
}

static std::vector<KnownDevice> knownDevices;
static bool knownDevicesLoaded = false;
static double timeLastDeviceScan = 0.0;
static double lastPoseCallbackTime[vr::k_unMaxTrackedDeviceCount] = {};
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
	const int highest = std::max(ctx.referenceID, ctx.targetID);
	if (highest < 0) return;
	const uint32_t count = std::min<uint32_t>((uint32_t)highest + 1, vr::k_unMaxTrackedDeviceCount);
	vr::TrackedDevicePose_t runtimePoses[vr::k_unMaxTrackedDeviceCount] = {};
	vr::VRSystem()->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, 0.0f, runtimePoses, count);
	for (const int id : {ctx.referenceID, ctx.targetID}) {
		if (id < 0 || id >= (int)vr::k_unMaxTrackedDeviceCount) continue;
		vr::DriverPose_t& pose = ctx.devicePoses[id];
		const vr::TrackedDevicePose_t& runtime = runtimePoses[id];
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

	auto state = VRState::Load();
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
		return false;
	}
	try {
		shmem.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);
	}
	catch (const std::runtime_error& e) {
		error = e.what();
		Driver.Disconnect();
		return false;
	}
	driverState.Clear();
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
	calibration.ResetReferenceFrame();
	headLockLastPoll = -1.0e9;
}

static void SendDriverState(const protocol::Request& request)
{
	if (driverState.ShouldSend(request)) Driver.SendBlocking(request);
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

static void ScanAndApplyProfileImpl(CalibrationContext& ctx)
{
	std::unique_ptr<char[]> buffer_array(new char[vr::k_unMaxPropertyStringSize]);
	char* buffer = buffer_array.get();
	ctx.enabled = ctx.validProfile;

	const double cacheNow = glfwGetTime();
	if (cacheNow - trackingSystemCacheTime >= kFullProfileApplySeconds) {
		for (auto& entry : trackingSystemCache)
			entry = CachedTrackingSystem{};
		trackingSystemCacheTime = cacheNow;
	}
	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
		if (vr::VRSystem()->GetTrackedDeviceClass(id) == vr::TrackedDeviceClass_Invalid) trackingSystemCache[id] = CachedTrackingSystem{};
	}

	protocol::Request setParamsReq(protocol::RequestSetAlignmentSpeedParams);
	setParamsReq.setAlignmentSpeedParams = ctx.alignmentSpeedParams;
	SendDriverState(setParamsReq);

	protocol::Request setSmoothingReq(protocol::RequestSetSmoothingParams);
	setSmoothingReq.setSmoothingParams = ctx.smoothingParams;
	SendDriverState(setSmoothingReq);

	protocol::Request setFingerReq(protocol::RequestSetFingerSmoothing);
	setFingerReq.setFingerSmoothing = ctx.fingerSmoothing;
	SendDriverState(setFingerReq);

	protocol::Request setStickReq(protocol::RequestSetStickSmoothing);
	setStickReq.setStickSmoothing = spacecal::stick_settings::ForDriver(ctx.stickSmoothing, ctx.stickOn, ctx.stickLocked);
	SendDriverState(setStickReq);

	protocol::Request setHeadLockReq(protocol::RequestSetHeadLock);
	const uint32_t headLockTracker = ctx.targetID > 0 && ctx.targetID < (int32_t)vr::k_unMaxTrackedDeviceCount ? (uint32_t)ctx.targetID : 0;
	setHeadLockReq.setHeadLock = headLock.Config(headLockTracker, ctx.continuousCalibrationOffset);
	if (!protocol::HeadLockConfigValid(setHeadLockReq.setHeadLock)) setHeadLockReq.setHeadLock = protocol::DefaultHeadLockConfig();
	SendDriverState(setHeadLockReq);

	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
		auto deviceClass = vr::VRSystem()->GetTrackedDeviceClass(id);
		if (deviceClass == vr::TrackedDeviceClass_Invalid) continue;

		if (!ctx.enabled) {
			ResetAndDisableOffsets(id);
			continue;
		}

		CachedTrackingSystem& cached = trackingSystemCache[id];
		if (cached.deviceClass != deviceClass || cached.trackingSystem.empty()) {
			vr::ETrackedPropertyError err = vr::TrackedProp_Success;
			vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, buffer, vr::k_unMaxPropertyStringSize,
			                                               &err);

			if (err != vr::TrackedProp_Success) {
				cached = CachedTrackingSystem{};
				ResetAndDisableOffsets(id);
				continue;
			}

			cached.deviceClass = deviceClass;
			cached.trackingSystem = buffer;
		}

		std::string trackingSystem = cached.trackingSystem;

		if (id == vr::k_unTrackedDeviceIndex_Hmd) {
			ApplyTrackingSystemFixups(id, deviceClass, trackingSystem);

			if (trackingSystem != ctx.referenceTrackingSystem) {
				ctx.enabled = false;
			}

			ResetAndDisableOffsets(id);
			continue;
		}

		ApplyTrackingSystemFixups(id, deviceClass, trackingSystem);

		if (trackingSystem != ctx.targetTrackingSystem) {
			ResetAndDisableOffsets(id);
			continue;
		}

		protocol::Request req(protocol::RequestSetDeviceTransform);
		req.setDeviceTransform = {id, true, VRTranslationVec(ctx.calibratedTranslation), VRRotationQuat(ctx.calibratedRotation),
		                          ctx.calibratedScale};
		req.setDeviceTransform.lerp = CalCtx.state == CalibrationState::Continuous || headLock.HandbackActive();
		req.setDeviceTransform.quash =
		    CalCtx.state == CalibrationState::Continuous && id == CalCtx.targetID && CalCtx.quashTargetInContinuous;
		req.setDeviceTransform.smooth = deviceClass == vr::TrackedDeviceClass_GenericTracker ||
		                                (ctx.smoothControllers && deviceClass == vr::TrackedDeviceClass_Controller);

		SendDriverState(req);
	}

	if (ctx.enabled && ctx.chaperone.valid && ctx.chaperone.autoApply && !ctx.chaperone.geometry.empty()) {
		uint32_t quadCount = 0;
		vr::VRChaperoneSetup()->GetLiveCollisionBoundsInfo(nullptr, &quadCount);

		if (quadCount != ctx.chaperone.geometry.size()) {
			ApplyChaperoneBounds();
		}
	}
}

void ScanAndApplyProfile(CalibrationContext& ctx)
{
	if (!vr::VRSystem() || !Driver.IsConnected()) return;
	const double now = glfwGetTime();
	if (now - lastFullProfileApply >= kFullProfileApplySeconds) {
		driverState.Clear();
		lastFullProfileApply = now;
	}
	try {
		ScanAndApplyProfileImpl(ctx);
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
	}
	catch (const std::runtime_error& e) {
		VRSessionDriverLost(glfwGetTime(), e.what());
	}
}

static void HeadLockHandOff(CalibrationContext& ctx, const spacecal::HeadLockRelease& release)
{
	if (!release.released) return;
	if (release.handedBack) {
		++appliedCalibrationGeneration;
		ctx.calibratedRotation = calibration.EulerRotation();
		ctx.calibratedTranslation = calibration.Transformation().translation() * 100.0;
	}
	char line[160];
	snprintf(line, sizeof line, "head-lock released: %s", spacecal::HeadLockFallbackName(headLock.LastFallback()));
	Metrics::WriteLogAnnotation(line);
	ScanAndApplyProfile(ctx);
}

static void HeadLockStep(CalibrationContext& ctx, double time, bool havePair)
{
	const bool running = spacecal::HeadLockRunning(ctx.state == CalibrationState::Continuous, calibration.engine);
	const spacecal::HeadLockTick tick = spacecal::TickHeadLock(calibration, headLock, ctx.calibrationMode, time, running,
	                                                           havePair ? &headLockPair : nullptr, PollHeadLockStatus);
	HeadLockHandOff(ctx, tick.release);
	if (tick.action == spacecal::HeadLockController::Action::Lock) {
		char line[160];
		snprintf(line, sizeof line, "head-lock engaged (calibration sigma %.2f deg / %.1f mm)", tick.observation.sigmaRotDeg,
		         tick.observation.sigmaPosMm);
		Metrics::WriteLogAnnotation(line);
		ScanAndApplyProfile(ctx);
	}
}

void StartCalibration()
{
	CalCtx.hasAppliedCalibrationResult = false;
	AssignTargets();
	CalCtx.state = CalibrationState::Begin;
	CalCtx.wantedUpdateInterval = 0.0;
	CalCtx.messages.clear();
	CalCtx.failureReason.clear();
	calibration.engine = ContinuousEngine::Legacy;
	calibration.Clear();
	Metrics::WriteLogAnnotation("StartCalibration");
}

void StartContinuousCalibration()
{
	CalCtx.hasAppliedCalibrationResult = false;
	AssignTargets();
	StartCalibration();
	CalCtx.state = CalibrationState::Continuous;
	const bool headLockWanted = CalCtx.calibrationMode == spacecal::CalibrationMode::HeadLock;
	calibration.engine = CalCtx.continuousUseFilter || headLockWanted ? ContinuousEngine::Filter : ContinuousEngine::Legacy;
	headLock.SetMode(CalCtx.calibrationMode, glfwGetTime());
	headLock.Start();
	calibration.lockRelativePosition = CalCtx.lockRelativePosition;
	calibration.asyncMountCheck = true;
	Eigen::AffineCompact3d mount;
	bool trusted = false;
	const bool calibrated = CalCtx.MountSeed(calibration.engine == ContinuousEngine::Filter, mount, trusted);
	calibration.setRelativeTransformation(mount, calibrated, trusted);
	if (CalCtx.lockRelativePosition) {
		CalCtx.Log("Relative position locked");
	}
	else {
		CalCtx.Log("Collecting initial samples...");
	}
	Metrics::WriteLogAnnotation("StartContinuousCalibration");
}

void EndContinuousCalibration()
{
	headLock.Stop(glfwGetTime());
	HeadLockHandOff(CalCtx, spacecal::TakeHeadLockRelease(calibration, headLock));
	CalCtx.state = CalibrationState::None;
	CalCtx.relativePosCalibrated = false;
	SaveProfile(CalCtx);
	Metrics::WriteLogAnnotation("EndContinuousCalibration");
}

void SetCalibrationMode(spacecal::CalibrationMode mode)
{
	if (CalCtx.calibrationMode == mode) return;
	CalCtx.calibrationMode = mode;
	const bool running = CalCtx.state == CalibrationState::Continuous;
	if (running && mode == spacecal::CalibrationMode::HeadLock && calibration.engine != ContinuousEngine::Filter) {
		StartContinuousCalibration();
	}
	else {
		headLock.SetMode(mode, glfwGetTime());
		HeadLockHandOff(CalCtx, spacecal::TakeHeadLockRelease(calibration, headLock));
	}
	SaveProfile(CalCtx);
}

spacecal::CalibrationMode GetCalibrationMode()
{
	return CalCtx.calibrationMode;
}

void StartHeadLock()
{
	SetCalibrationMode(spacecal::CalibrationMode::HeadLock);
	if (CalCtx.state != CalibrationState::Continuous) StartContinuousCalibration();
}

void StopHeadLock()
{
	EndContinuousCalibration();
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

	if (ctx.state == CalibrationState::Continuous || ctx.state == CalibrationState::ContinuousStandby) {
		ctx.ClearLogOnMessage();

		if (CalCtx.requireTriggerPressToApply && (time - ctx.timeLastAssign) > 10) {
			ctx.timeLastAssign = time;
			AssignTargets();
		}
	}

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
	RefreshPoseHealth(ctx, PoseClockSeconds(now.QuadPart));
	calibration.AdvancePairTime(time);

	PollHeadLockStatus(time);

	if (ctx.state == CalibrationState::None || ctx.state == CalibrationState::ContinuousStandby ||
	    (ctx.state == CalibrationState::Continuous && !calibration.isValid())) {
		if ((time - ctx.timeLastScan) >= 1.0) {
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
			ctx.Log("Waiting for devices...\n");
			HeadLockStep(ctx, time, false);
			return;
		}
	}

	if (ctx.state == CalibrationState::None) {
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

	bool ok = true;
	const char* reason = nullptr;
	auto fail = [&](const char* why) {
		ok = false;
		if (!reason) reason = why;
	};

	if (ctx.referenceID == -1 || ctx.referenceID >= vr::k_unMaxTrackedDeviceCount) {
		CalCtx.Log("Missing reference device\n");
		fail(kFailureMissingDevice);
	}
	if (ctx.targetID == -1 || ctx.targetID >= vr::k_unMaxTrackedDeviceCount) {
		CalCtx.Log("Missing target device\n");
		fail(kFailureMissingDevice);
	}

	if (ctx.state == CalibrationState::Begin) {
		char referenceSerial[256], targetSerial[256];
		referenceSerial[0] = targetSerial[0] = 0;
		vr::VRSystem()->GetStringTrackedDeviceProperty(ctx.referenceID, vr::Prop_SerialNumber_String, referenceSerial, 256);
		vr::VRSystem()->GetStringTrackedDeviceProperty(ctx.targetID, vr::Prop_SerialNumber_String, targetSerial, 256);

		char buf[256];
		snprintf(buf, sizeof buf, "Reference device ID: %d, serial: %s\n", ctx.referenceID, referenceSerial);
		CalCtx.Log(buf);
		snprintf(buf, sizeof buf, "Target device ID: %d, serial: %s\n", ctx.targetID, targetSerial);
		CalCtx.Log(buf);

		ScanAndApplyProfile(ctx);

		Metrics::jitterRef.Push(calibration.ReferenceJitter());
		Metrics::jitterTarget.Push(calibration.TargetJitter());

		if (!CalCtx.ReferencePoseIsValidSimple()) {
			CalCtx.Log("Reference device is not tracking\n");
			fail(kFailureReferenceNotTracking);
		}

		if (!CalCtx.TargetPoseIsValidSimple()) {
			CalCtx.Log("Target device is not tracking\n");
			fail(kFailureTargetNotTracking);
		}

		if (calibration.ReferenceJitter() > ctx.jitterThreshold) {
			CalCtx.Log("Reference device is not tracking\n");
			fail(kFailureReferenceNotTracking);
		}
		if (calibration.TargetJitter() > ctx.jitterThreshold) {
			CalCtx.Log("Target device is not tracking\n");
			fail(kFailureTargetNotTracking);
		}

		if (ok) {
			ctx.state = CalibrationState::Rotation;
			ctx.wantedUpdateInterval = 0.0;

			CalCtx.Log("Starting calibration...\n");
			HeadLockStep(ctx, time, false);
			return;
		}
	}

	if (!ok) {
		HeadLockStep(ctx, time, false);
		if (ctx.state != CalibrationState::Continuous) {
			ctx.state = CalibrationState::None;
			ctx.failureReason = reason;

			CalCtx.Log("Aborting calibration!\n");
		}
		return;
	}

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
	HeadLockStep(ctx, time, collected);
	if (!collected) {
		return;
	}

	CalCtx.Progress((int)calibration.SampleCount(), (int)CalCtx.SampleCount());

	const size_t gateSamples =
	    spacecal::HeadLockSampleGate(CalCtx.SampleCount(), CalCtx.state == CalibrationState::Continuous, CalCtx.calibrationMode);
	if (calibration.SampleCount() < gateSamples) return;
	while (calibration.SampleCount() > CalCtx.SampleCount())
		calibration.ShiftSample();

	if (CalCtx.state == CalibrationState::Continuous && CalCtx.requireTriggerPressToApply && CalCtx.hasAppliedCalibrationResult) {
		bool triggerPressed = true;
		vr::VRControllerState_t state;
		for (int i = 0; i < CalCtx.MAX_CONTROLLERS; i++) {
			if (CalCtx.controllerIDs[i] >= 0) {
				vr::VRSystem()->GetControllerState(CalCtx.controllerIDs[i], &state, sizeof(state));
				triggerPressed &=
				    state.rAxis[vr::k_eControllerAxis_TrackPad].x > 0.75f || state.rAxis[vr::k_eControllerAxis_Trigger].x > 0.75f;
				if (!triggerPressed) {
					break;
				}
			}
		}

		if (!triggerPressed) {
			CalCtx.Log("Waiting for trigger press...\n");
			CalCtx.wasWaitingForTriggers = true;
			return;
		}

		if (CalCtx.wasWaitingForTriggers) {
			CalCtx.Log("Triggers pressed, continuing calibration...\n");
			CalCtx.wasWaitingForTriggers = false;
		}
	}

	LARGE_INTEGER start_time;
	QueryPerformanceCounter(&start_time);

	bool lerp = false;
	bool solved = true;

	if (CalCtx.state == CalibrationState::Continuous) {
		CalCtx.messages.clear();
		calibration.enableStaticRecalibration = CalCtx.enableStaticRecalibration;
		calibration.lockRelativePosition = CalCtx.lockRelativePosition;
		solved = calibration.ComputeIncremental(lerp, CalCtx.continuousCalibrationThreshold, CalCtx.maxRelativeErrorThreshold,
		                                        CalCtx.ignoreOutliers);
	}
	else {
		calibration.enableStaticRecalibration = false;
		calibration.ComputeOneshot(CalCtx.ignoreOutliers);
	}

	if (calibration.isValid()) {
		if (!headLock.Frozen()) {
			if (solved) ++appliedCalibrationGeneration;
			ctx.calibratedRotation = calibration.EulerRotation();
			ctx.calibratedTranslation = calibration.Transformation().translation() * 100.0;
		}
		ctx.refToTargetPose = calibration.RelativeTransformation();
		ctx.relativePosCalibrated = calibration.isRelativeTransformationCalibrated();

		auto vrTrans = VRTranslationVec(ctx.calibratedTranslation);
		auto vrRot = VRRotationQuat(Eigen::Quaterniond(calibration.Transformation().rotation()));

		ctx.validProfile = true;
		const bool fresh = solved || !calibration.FilterActive();
		Eigen::AffineCompact3d trustedMount;
		if (calibration.TrustedFilterMount(trustedMount)) {
			ctx.filterMount = trustedMount;
			ctx.filterMountTrusted = true;
		}
		if (fresh) SaveProfile(ctx);

		ScanAndApplyProfile(ctx);

		CalCtx.hasAppliedCalibrationResult = true;

		if (fresh) CalCtx.Log("Finished calibration, profile saved\n");
	}
	else {
		CalCtx.Log("Calibration failed.\n");
		if (CalCtx.state != CalibrationState::Continuous) CalCtx.failureReason = kFailureSamplesMismatch;
	}

	LARGE_INTEGER end_time;
	QueryPerformanceCounter(&end_time);
	LARGE_INTEGER freq;
	QueryPerformanceFrequency(&freq);
	double duration = (end_time.QuadPart - start_time.QuadPart) / (double)freq.QuadPart;
	Metrics::computationTime.Push(duration * 1000.0);

	Metrics::NoteCalibrationGenerations(appliedCalibrationGeneration, calibration.FilterBatches(), headLock.Frozen(),
	                                    static_cast<uint8_t>(calibration.PairStatus()));
	Metrics::WriteLogEntry();

	if (CalCtx.state != CalibrationState::Continuous) {
		ctx.state = CalibrationState::None;
		calibration.Clear();
	}
	else {
		size_t drop_samples = CalCtx.SampleCount() / 10;
		for (int i = 0; i < drop_samples; i++) {
			calibration.ShiftSample();
		}
	}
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
