#pragma once

#include "HeadLockFilter.h"
#include "Protocol.h"

#include <charconv>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>

namespace spacecal::headlock {

	inline constexpr std::string_view kTraceFormatHeader = "headlock-trace 1";

	enum class TraceEventKind : uint8_t
	{
		None = 0,
		Config = 1,
		OriginEvent = 2,
		Tracker = 3,
		Hmd = 4
	};

	struct TraceConfig
	{
		bool enable = false;
		bool restoreNative = false;
		bool absorbJumps = false;
		uint32_t trackerId = 0;
		uint32_t generation = 0;
		float slewRotDegPerSec = 0.0f;
		float slewPosMmPerSec = 0.0f;
		float tauRotSec = 0.0f;
		float tauPosSec = 0.0f;
		Pose mount{};
		Vec3 targetOffset{};
	};

	struct TraceTracker
	{
		uint32_t deviceId = 0;
		bool valid = false;
		bool connected = false;
		bool calibrated = false;
		bool healthy = false;
		int32_t result = 0;
		double poseTimeOffset = 0.0;
		Pose worldFromDriver{};
		Pose local{};
		Pose calibratedWorld{};
	};

	struct TraceHmd
	{
		bool valid = false;
		bool connected = false;
		int32_t result = 0;
		double poseTimeOffset = 0.0;
		Pose worldFromDriver{};
		Pose local{};
		Pose outputWorld{};
		uint8_t state = 0;
		uint8_t reason = 0;
		uint8_t admission = 0;
		uint32_t rebases = 0;
		uint32_t continuityEpoch = 0;
		float innMm = 0.0f;
		float innDeg = 0.0f;
		float deltaMm = 0.0f;
		float deltaDeg = 0.0f;
		float rebaseMm = 0.0f;
		float rebaseDeg = 0.0f;
	};

	struct TraceEvent
	{
		TraceEventKind kind = TraceEventKind::None;
		double qpcSec = 0.0;
		TraceConfig cfg{};
		TraceTracker trk{};
		TraceHmd hmd{};
	};

	namespace trace_detail {

		inline void AppendNum(std::string& out, double value)
		{
			char buf[64];
			const auto res = std::to_chars(buf, buf + sizeof buf, value);
			if (res.ec == std::errc()) {
				out.push_back(' ');
				out.append(buf, static_cast<size_t>(res.ptr - buf));
			}
			else {
				out.append(" 0");
			}
		}

		inline void AppendInt(std::string& out, long long value)
		{
			char buf[32];
			const auto res = std::to_chars(buf, buf + sizeof buf, value);
			if (res.ec == std::errc()) {
				out.push_back(' ');
				out.append(buf, static_cast<size_t>(res.ptr - buf));
			}
		}

		inline void AppendUint(std::string& out, unsigned long long value)
		{
			char buf[32];
			const auto res = std::to_chars(buf, buf + sizeof buf, value);
			if (res.ec == std::errc()) {
				out.push_back(' ');
				out.append(buf, static_cast<size_t>(res.ptr - buf));
			}
		}

		inline void AppendPose(std::string& out, const Pose& pose)
		{
			AppendNum(out, pose.q.w);
			AppendNum(out, pose.q.x);
			AppendNum(out, pose.q.y);
			AppendNum(out, pose.q.z);
			AppendNum(out, pose.p.x);
			AppendNum(out, pose.p.y);
			AppendNum(out, pose.p.z);
		}

		class TokenReader
		{
		public:
			explicit TokenReader(std::string_view line) : rest_(line) {}

			bool Word(std::string_view& out)
			{
				const size_t start = rest_.find_first_not_of(' ');
				if (start == std::string_view::npos) return false;
				rest_.remove_prefix(start);
				const size_t end = rest_.find(' ');
				out = rest_.substr(0, end);
				rest_.remove_prefix(end == std::string_view::npos ? rest_.size() : end);
				return true;
			}

			bool Double(double& out)
			{
				std::string_view w;
				if (!Word(w)) return false;
				const auto r = std::from_chars(w.data(), w.data() + w.size(), out);
				return r.ec == std::errc() && r.ptr == w.data() + w.size();
			}

			bool FiniteDouble(double& out) { return Double(out) && std::isfinite(out); }

			bool Time(double& out) { return FiniteDouble(out) && out >= 0; }

			bool Float(float& out)
			{
				double d = 0.0;
				if (!Double(d)) return false;
				out = static_cast<float>(d);
				return std::isfinite(out);
			}

			bool Flag(bool& out)
			{
				std::string_view w;
				if (!Word(w) || (w != "0" && w != "1")) return false;
				out = w == "1";
				return true;
			}

			template <typename Int> bool Integer(Int& out)
			{
				std::string_view w;
				if (!Word(w)) return false;
				const auto r = std::from_chars(w.data(), w.data() + w.size(), out);
				return r.ec == std::errc() && r.ptr == w.data() + w.size();
			}

			bool PoseVal(Pose& out)
			{
				return Double(out.q.w) && Double(out.q.x) && Double(out.q.y) && Double(out.q.z) && Double(out.p.x) && Double(out.p.y) &&
				       Double(out.p.z);
			}

			bool FinitePoseVal(Pose& out)
			{
				return FiniteDouble(out.q.w) && FiniteDouble(out.q.x) && FiniteDouble(out.q.y) && FiniteDouble(out.q.z) &&
				       FiniteDouble(out.p.x) && FiniteDouble(out.p.y) && FiniteDouble(out.p.z);
			}

			static bool PoseIsFinite(const Pose& p)
			{
				return std::isfinite(p.q.w) && std::isfinite(p.q.x) && std::isfinite(p.q.y) && std::isfinite(p.q.z) &&
				       std::isfinite(p.p.x) && std::isfinite(p.p.y) && std::isfinite(p.p.z);
			}

			bool AtEnd() const { return rest_.find_first_not_of(' ') == std::string_view::npos; }

		private:
			std::string_view rest_;
		};

	}

	inline std::string FormatTraceEvent(const TraceEvent& ev)
	{
		using namespace trace_detail;
		std::string line;
		line.reserve(320);
		switch (ev.kind) {
			case TraceEventKind::Config:
				line.append("cfg");
				AppendNum(line, ev.qpcSec);
				AppendInt(line, ev.cfg.enable ? 1 : 0);
				AppendInt(line, ev.cfg.restoreNative ? 1 : 0);
				AppendUint(line, ev.cfg.trackerId);
				AppendInt(line, ev.cfg.absorbJumps ? 1 : 0);
				AppendUint(line, ev.cfg.generation);
				AppendNum(line, ev.cfg.slewRotDegPerSec);
				AppendNum(line, ev.cfg.slewPosMmPerSec);
				AppendNum(line, ev.cfg.tauRotSec);
				AppendNum(line, ev.cfg.tauPosSec);
				AppendPose(line, ev.cfg.mount);
				AppendNum(line, ev.cfg.targetOffset.x);
				AppendNum(line, ev.cfg.targetOffset.y);
				AppendNum(line, ev.cfg.targetOffset.z);
				break;
			case TraceEventKind::OriginEvent:
				line.append("origin-event");
				AppendNum(line, ev.qpcSec);
				break;
			case TraceEventKind::Tracker:
				line.append("trk");
				AppendNum(line, ev.qpcSec);
				AppendUint(line, ev.trk.deviceId);
				AppendInt(line, ev.trk.valid ? 1 : 0);
				AppendInt(line, ev.trk.connected ? 1 : 0);
				AppendInt(line, ev.trk.calibrated ? 1 : 0);
				AppendInt(line, ev.trk.healthy ? 1 : 0);
				AppendInt(line, ev.trk.result);
				AppendNum(line, ev.trk.poseTimeOffset);
				AppendPose(line, ev.trk.worldFromDriver);
				AppendPose(line, ev.trk.local);
				AppendPose(line, ev.trk.calibratedWorld);
				break;
			case TraceEventKind::Hmd:
				line.append("hmd");
				AppendNum(line, ev.qpcSec);
				AppendInt(line, ev.hmd.valid ? 1 : 0);
				AppendInt(line, ev.hmd.connected ? 1 : 0);
				AppendInt(line, ev.hmd.result);
				AppendNum(line, ev.hmd.poseTimeOffset);
				AppendPose(line, ev.hmd.worldFromDriver);
				AppendPose(line, ev.hmd.local);
				AppendPose(line, ev.hmd.outputWorld);
				AppendUint(line, ev.hmd.state);
				AppendUint(line, ev.hmd.reason);
				AppendUint(line, ev.hmd.admission);
				AppendUint(line, ev.hmd.rebases);
				AppendUint(line, ev.hmd.continuityEpoch);
				AppendNum(line, ev.hmd.innMm);
				AppendNum(line, ev.hmd.innDeg);
				AppendNum(line, ev.hmd.deltaMm);
				AppendNum(line, ev.hmd.deltaDeg);
				AppendNum(line, ev.hmd.rebaseMm);
				AppendNum(line, ev.hmd.rebaseDeg);
				break;
			default: break;
		}
		return line;
	}

	inline bool ParseTraceEvent(std::string_view line, TraceEvent& out)
	{
		using namespace trace_detail;
		out = {};
		TokenReader r(line);
		std::string_view kind;
		if (!r.Word(kind)) return false;
		if (kind == "cfg") {
			out.kind = TraceEventKind::Config;
			return r.Time(out.qpcSec) && r.Flag(out.cfg.enable) && r.Flag(out.cfg.restoreNative) && r.Integer(out.cfg.trackerId) &&
			       r.Flag(out.cfg.absorbJumps) && r.Integer(out.cfg.generation) && r.Float(out.cfg.slewRotDegPerSec) &&
			       r.Float(out.cfg.slewPosMmPerSec) && r.Float(out.cfg.tauRotSec) && r.Float(out.cfg.tauPosSec) &&
			       r.FinitePoseVal(out.cfg.mount) && r.FiniteDouble(out.cfg.targetOffset.x) && r.FiniteDouble(out.cfg.targetOffset.y) &&
			       r.FiniteDouble(out.cfg.targetOffset.z) && r.AtEnd();
		}
		if (kind == "origin-event") {
			out.kind = TraceEventKind::OriginEvent;
			return r.Time(out.qpcSec) && r.AtEnd();
		}
		if (kind == "trk") {
			out.kind = TraceEventKind::Tracker;
			if (!r.Time(out.qpcSec) || !r.Integer(out.trk.deviceId) || !r.Flag(out.trk.valid) || !r.Flag(out.trk.connected) ||
			    !r.Flag(out.trk.calibrated) || !r.Flag(out.trk.healthy) || !r.Integer(out.trk.result) ||
			    !r.Double(out.trk.poseTimeOffset) || !r.PoseVal(out.trk.worldFromDriver) || !r.PoseVal(out.trk.local) ||
			    !r.FinitePoseVal(out.trk.calibratedWorld) || !r.AtEnd())
				return false;
			if (out.trk.healthy && (!std::isfinite(out.trk.poseTimeOffset) || !TokenReader::PoseIsFinite(out.trk.worldFromDriver) ||
			                        !TokenReader::PoseIsFinite(out.trk.local)))
				return false;
			return true;
		}
		if (kind == "hmd") {
			out.kind = TraceEventKind::Hmd;
			unsigned state = 0, reason = 0, admission = 0;
			if (!r.Time(out.qpcSec) || !r.Flag(out.hmd.valid) || !r.Flag(out.hmd.connected) || !r.Integer(out.hmd.result) ||
			    !r.Double(out.hmd.poseTimeOffset) || !r.PoseVal(out.hmd.worldFromDriver) || !r.PoseVal(out.hmd.local) ||
			    !r.PoseVal(out.hmd.outputWorld) || !r.Integer(state) || !r.Integer(reason) || !r.Integer(admission) ||
			    !r.Integer(out.hmd.rebases) || !r.Integer(out.hmd.continuityEpoch) || !r.Float(out.hmd.innMm) || !r.Float(out.hmd.innDeg) ||
			    !r.Float(out.hmd.deltaMm) || !r.Float(out.hmd.deltaDeg) || !r.Float(out.hmd.rebaseMm) || !r.Float(out.hmd.rebaseDeg) ||
			    !r.AtEnd() || state > protocol::HeadLockExiting || reason > protocol::HeadLockReasonOriginUnverified ||
			    admission > static_cast<unsigned>(protocol::PoseAdmission::Unavailable))
				return false;
			if (admission != static_cast<unsigned>(protocol::PoseAdmission::Unavailable) &&
			    (!std::isfinite(out.hmd.poseTimeOffset) || !TokenReader::PoseIsFinite(out.hmd.worldFromDriver) ||
			     !TokenReader::PoseIsFinite(out.hmd.local) || !TokenReader::PoseIsFinite(out.hmd.outputWorld)))
				return false;
			out.hmd.state = static_cast<uint8_t>(state);
			out.hmd.reason = static_cast<uint8_t>(reason);
			out.hmd.admission = static_cast<uint8_t>(admission);
			return true;
		}
		return false;
	}
}
