#include "TrackingData.h"
#include "CalibrationMetrics.h"
#include "Version.h"

#include <picojson.h>
#include <chrono>
#include <fstream>
#include <utility>

namespace spacecal::tracking {
	namespace {
		using Json = picojson::value;
		using Object = picojson::object;
		using Array = picojson::array;

		template <typename T> Json Number(T value)
		{
			const double number = static_cast<double>(value);
			return std::isfinite(number) ? Json(number) : Json();
		}

		template <typename T> Json Numbers(const T& values)
		{
			Array out;
			for (auto v : values)
				out.push_back(Number(v));
			return Json(std::move(out));
		}

		Json Describe(const Range& range)
		{
			if (!range.count) return Json();
			return Json(Object{{"n", Number(range.count)},
			                   {"min", Number(range.min)},
			                   {"max", Number(range.max)},
			                   {"mean", Number(range.mean)},
			                   {"sd", Number(std::sqrt(range.m2 / static_cast<double>(range.count)))}});
		}

		Json Describe(const Health& health)
		{
			constexpr const char* codes[] = {"1", "100", "101", "200", "201", "300", "other"};
			Object results;
			for (size_t i = 0; i < std::size(codes); ++i)
				if (health.results[i]) results[codes[i]] = Number(health.results[i]);
			return Json(Object{{"count", Number(health.count)},
			                   {"disconnected", Number(health.disconnected)},
			                   {"invalid", Number(health.invalid)},
			                   {"usable", Number(health.usable)},
			                   {"results", Json(std::move(results))},
			                   {"losses", Number(health.losses)},
			                   {"recoveries", Number(health.recoveries)},
			                   {"lost_ms", Number(health.lostMs)},
			                   {"longest_loss_ms", Number(health.longestLossMs)}});
		}

		Json Describe(const DeviceSummary& d)
		{
			return Json(Object{{"id", Number(d.id)},
			                   {"class", Number(d.deviceClass)},
			                   {"role", Number(d.role)},
			                   {"system", Json(d.system)},
			                   {"model", Json(d.model)},
			                   {"driver", Describe(d.driver)},
			                   {"runtime", Describe(d.runtime)},
			                   {"first_qpc", Number(d.first)},
			                   {"last_qpc", Number(d.last)},
			                   {"callback_ms", Describe(d.intervals)},
			                   {"offset_ms", Describe(d.offsets)},
			                   {"gaps", Number(d.gaps)},
			                   {"out_of_order", Number(d.outOfOrder)},
			                   {"max_callback_age_ms", Number(d.maxAgeMs)},
			                   {"bad_pose", Number(d.badPose)},
			                   {"bad_runtime_pose", Number(d.badRuntimePose)},
			                   {"bad_offset", Number(d.badOffset)},
			                   {"recovering_origin", Number(d.recovering)},
			                   {"unavailable", Number(d.unavailable)},
			                   {"basis_changes", Number(d.basisChanges)},
			                   {"epoch_changes", Number(d.epochChanges)},
			                   {"large_steps", Number(d.jumps)},
			                   {"step_mm", Describe(d.steps)},
			                   {"turn_deg", Describe(d.turns)},
			                   {"speed_m_s", Describe(d.speeds)},
			                   {"angular_speed_deg_s", Describe(d.angularSpeeds)}});
		}

		Json Describe(const Pairs& p)
		{
			Object rejected;
			for (size_t i = 1; i < p.rejections.size(); ++i)
				if (p.rejections[i]) rejected[PairRejectionName(static_cast<PairRejection>(i))] = Number(p.rejections[i]);
			return Json(Object{{"gap", Number(p.gap)},
			                   {"waiting", Number(p.waiting)},
			                   {"skewed", Number(p.skewed)},
			                   {"fresh", Number(p.fresh)},
			                   {"admitted", Number(p.admitted)},
			                   {"rejected", Json(std::move(rejected))},
			                   {"lag_locked", Number(p.locked)},
			                   {"lag_ms", Describe(p.lag)},
			                   {"raw_skew_ms", Describe(p.rawSkew)},
			                   {"residual_ms", Describe(p.residual)},
			                   {"solve_calls", Number(p.solves)},
			                   {"solved", Number(p.applied)},
			                   {"filter_solved", Number(p.filter)},
			                   {"low_rotation", Number(p.lowRotation)},
			                   {"failed_validation", Number(p.validation)},
			                   {"noisier", Number(p.noisier)}});
		}

		Json Describe(const FilterStats& f)
		{
			if (!f.batches && !f.fallbacks && !f.holds) return Json();
			return Json(Object{{"batches", Number(f.batches)},
			                   {"failed", Number(f.failed)},
			                   {"provisional", Number(f.provisional)},
			                   {"verified", Number(f.verified)},
			                   {"soft_locked", Number(f.softLocked)},
			                   {"holds", Number(f.holds)},
			                   {"legacy_fallbacks", Number(f.fallbacks)},
			                   {"restarts", Number(f.restarts)},
			                   {"mount_changes", Number(f.mountChanges)},
			                   {"mount_checks", Number(f.mountChecks)},
			                   {"mount_accepted", Number(f.accepted)},
			                   {"last_mount_rejection", f.lastRejection ? Json(std::string(f.lastRejection)) : Json()},
			                   {"noise_mm", Describe(f.noiseMm)},
			                   {"noise_deg", Describe(f.noiseDeg)},
			                   {"jump_scale", Describe(f.jumpScale)},
			                   {"mount_max_eigenvalue", Describe(f.mountEig)}});
		}

		Json Describe(const LockStats& lock)
		{
			if (!lock.polls) return Json();
			const auto& s = lock.last;
			return Json(Object{{"polls", Number(lock.polls)},
			                   {"changes", Number(lock.changes)},
			                   {"states", Numbers(lock.states)},
			                   {"reasons", Numbers(lock.reasons)},
			                   {"phase", Number(lock.phase)},
			                   {"state", Number(s.state)},
			                   {"reason", Number(s.reason)},
			                   {"holds", Number(s.holds)},
			                   {"quarantines", Number(s.flyawayRejects)},
			                   {"rebases", Number(s.rebaseGeneration)},
			                   {"rebase_mm", Number(s.rebaseMm)},
			                   {"rebase_deg", Number(s.rebaseDeg)},
			                   {"config", Number(s.configGeneration)},
			                   {"innovation_mm", Describe(lock.innovationMm)},
			                   {"innovation_deg", Describe(lock.innovationDeg)},
			                   {"correction_mm", Describe(lock.deltaMm)},
			                   {"correction_deg", Describe(lock.deltaDeg)},
			                   {"tracker_age_ms", Describe(lock.trackerAge)}});
		}

		Json Describe(const Context& context)
		{
			Object out{{"reference", Number(context.reference)},
			           {"target", Number(context.target)},
			           {"state", Number(context.state)},
			           {"mode", Number(context.mode)},
			           {"generation", Number(context.generation)},
			           {"frozen", Json(context.frozen)},
			           {"quash_target", Json(context.quashTarget)},
			           {"smoothing", Number(context.smoothing)},
			           {"smooth_controllers", Json(context.smoothControllers)}};
			if (context.validProfile) {
				const auto& q = context.rotation;
				out["profile"] = Json(Object{{"xyz", Numbers(context.translation.v)},
				                             {"wxyz", Numbers(std::array{q.w, q.x, q.y, q.z})},
				                             {"scale", Number(context.scale)}});
			}
			return Json(std::move(out));
		}

		Json Describe(const DevicePose& d)
		{
			Object out{{"id", Number(d.id)}};
			if (std::isfinite(d.callback)) {
				Object driver{{"qpc", Number(d.callback)},      {"offset_s", Number(d.offset)},    {"result", Number(d.result)},
				              {"connected", Json(d.connected)}, {"valid", Json(d.valid)},          {"epoch", Number(d.epoch)},
				              {"basis", Number(d.basis)},       {"admission", Number(d.admission)}};
				if (d.usable) {
					const auto& p = d.world.p;
					const auto& q = d.world.q;
					driver["xyz"] = Numbers(std::array{p.x, p.y, p.z});
					driver["wxyz"] = Numbers(std::array{q.w, q.x, q.y, q.z});
				}
				out["driver"] = Json(std::move(driver));
			}
			if (std::isfinite(d.runtime)) {
				const auto& r = d.runtimePose;
				Object runtime{{"qpc", Number(d.runtime)},
				               {"result", Number(r.eTrackingResult)},
				               {"connected", Json(r.bDeviceIsConnected)},
				               {"valid", Json(r.bPoseIsValid)}};
				if (r.bDeviceIsConnected && r.bPoseIsValid) {
					Array matrix;
					for (const auto& row : r.mDeviceToAbsoluteTracking.m)
						for (float v : row)
							matrix.push_back(Number(v));
					runtime["matrix"] = Json(std::move(matrix));
					runtime["velocity"] = Numbers(r.vVelocity.v);
					runtime["angular_velocity"] = Numbers(r.vAngularVelocity.v);
				}
				out["runtime"] = Json(std::move(runtime));
			}
			return Json(std::move(out));
		}

		Json Quaternion(const vr::HmdQuaternion_t& q)
		{
			return Numbers(std::array{q.w, q.x, q.y, q.z});
		}

		Json Describe(const CallbackSample& sample)
		{
			const auto& frame = sample.frame;
			const auto& p = frame.pose;
			Object out{{"qpc", Number(sample.time)},
			           {"id", Number(frame.deviceId)},
			           {"offset_s", Number(p.poseTimeOffset)},
			           {"connected", Json(p.deviceIsConnected)},
			           {"valid", Json(p.poseIsValid)},
			           {"result", Number(p.result)},
			           {"admission", Number(frame.admission)},
			           {"epoch", Number(frame.continuityEpoch)},
			           {"basis", Number(frame.referenceBasisGeneration)}};
			if (p.deviceIsConnected && p.poseIsValid) {
				out["xyz"] = Numbers(p.vecPosition);
				out["wxyz"] = Quaternion(p.qRotation);
				out["world_from_driver_xyz"] = Numbers(p.vecWorldFromDriverTranslation);
				out["world_from_driver_wxyz"] = Quaternion(p.qWorldFromDriverRotation);
				out["driver_from_head_xyz"] = Numbers(p.vecDriverFromHeadTranslation);
				out["driver_from_head_wxyz"] = Quaternion(p.qDriverFromHeadRotation);
				out["velocity"] = Numbers(p.vecVelocity);
				out["angular_velocity"] = Numbers(p.vecAngularVelocity);
				out["acceleration"] = Numbers(p.vecAcceleration);
				out["angular_acceleration"] = Numbers(p.vecAngularAcceleration);
				out["drift_in_yaw"] = Json(p.willDriftInYaw);
				out["apply_head_model"] = Json(p.shouldApplyHeadModel);
			}
			return Json(std::move(out));
		}

		std::string Serialize(const Packet& packet, uint64_t dropped)
		{
			Object out{{"kind", Json(std::string(packet.kind))},
			           {"start_qpc", Number(packet.start)},
			           {"end_qpc", Number(packet.end)},
			           {"context", Describe(packet.context)},
			           {"dropped_records", Number(dropped)}};
			if (packet.trigger.name) {
				out["trigger"] = Json(std::string(packet.trigger.name));
				out["trigger_qpc"] = Number(packet.trigger.time);
				out["device"] = Number(packet.trigger.id);
				out["callbacks_truncated"] = Json(packet.callbacksTruncated);
				Array samples;
				samples.reserve(packet.callbacks.size());
				for (const auto& sample : packet.callbacks)
					samples.push_back(Describe(sample));
				out["callbacks"] = Json(std::move(samples));
			}
			else {
				out["ticks"] = Number(packet.ticks);
				out["missed_callbacks"] = Number(packet.skipped);
				out["suppressed_triggers"] = Number(packet.suppressed);
				out["pair"] = Describe(packet.pairs);
				out["head_lock"] = Describe(packet.lock);
				out["filter"] = Describe(packet.filter);
				Array devices;
				for (const auto& d : packet.devices)
					if (d.id >= 0) devices.push_back(Describe(d));
				out["devices"] = Json(std::move(devices));
			}
			Array frames;
			for (const auto& frame : packet.frames) {
				Array poses;
				for (const auto& pose : frame.poses)
					poses.push_back(Describe(pose));
				Object item{{"qpc", Number(frame.time)}, {"context", Describe(frame.context)}, {"poses", Json(std::move(poses))}};
				frames.emplace_back(std::move(item));
			}
			out["frames"] = Json(std::move(frames));
			return Json(std::move(out)).serialize() + '\n';
		}

		std::string StartLine(const Header& header, unsigned segment)
		{
			const auto pid = GetCurrentProcessId();
			const auto id =
			    std::to_string(pid) + "-" + std::to_string(header.unixMs) + "-" + std::to_string(static_cast<uint64_t>(header.qpc * 1e6));
			return Json(Object{{"kind", Json(std::string("session"))},
			                   {"schema", Json(std::string("spacecal.tracking/1"))},
			                   {"session", Json(id)},
			                   {"segment", Number(segment)},
			                   {"pid", Number(pid)},
			                   {"app_build", Json(std::string(SPACECAL_VERSION_STRING))},
			                   {"channel", Json(std::string(SPACECAL_CHANNEL))},
			                   {"driver_build", Json(header.driverBuild)},
			                   {"protocol", Number(protocol::Version)},
			                   {"unix_ms", Number(header.unixMs)},
			                   {"qpc_s", Number(header.qpc)},
			                   {"app_s", Number(header.app)},
			                   {"metrics_s", Number(header.metrics)},
			                   {"driver_space", Json(std::string("calibration input, world from driver, metres, wxyz"))},
			                   {"runtime_space", Json(std::string("TrackingUniverseRawAndUncalibrated, row-major 3x4, m, m/s, rad/s"))}})
			           .serialize() +
			       '\n';
		}
	}

	Journal::Journal(Header header) : header_(std::move(header)), worker_(&Journal::Run, this) {}

	Journal::~Journal()
	{
		{
			std::lock_guard lock(mutex_);
			stopping_ = true;
			wake_.notify_one();
		}
		worker_.join();
	}

	void Journal::Submit(Packet&& packet)
	{
		std::lock_guard lock(mutex_);
		if (queue_.size() >= 8) {
			dropped_ += queue_.front().dropped + 1;
			queue_.pop_front();
		}
		packet.dropped = std::exchange(dropped_, 0);
		queue_.push_back(std::move(packet));
		wake_.notify_one();
	}

	void Journal::Run()
	{
		std::ofstream file;
		uint64_t bytes = 0, missed = 0;
		unsigned segment = 0;
		double retry = -INFINITY;
		const auto open = [&] {
			if (file.is_open()) file.close();
			if (!Metrics::OpenLogStream(L"spacecal_tracking", file)) return false;
			const auto line = StartLine(header_, segment++);
			file << line;
			file.flush();
			bytes = line.size();
			return file.good();
		};
		if (!open()) retry = header_.qpc + windowSeconds;
		for (;;) {
			std::unique_lock lock(mutex_);
			wake_.wait(lock, [&] { return stopping_ || !queue_.empty(); });
			if (queue_.empty()) break;
			auto packet = std::move(queue_.front());
			queue_.pop_front();
			const bool closing = stopping_;
			lock.unlock();
			missed += packet.dropped;
			if (packet.end < retry && !closing) {
				++missed;
				continue;
			}
			const auto line = Serialize(packet, missed);
			if ((!file.good() || !file.is_open() || bytes + line.size() > Metrics::kTrackingSegmentBytes) && !open()) {
				retry = packet.end + windowSeconds;
				++missed;
				continue;
			}
			file << line;
			file.flush();
			if (!file) {
				retry = packet.end + windowSeconds;
				++missed;
				continue;
			}
			missed = 0;
			bytes += line.size();
		}
	}

}
