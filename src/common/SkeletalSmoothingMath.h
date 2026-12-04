#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>

#include <openvr_driver.h>

namespace spacecal::skeletal {

	constexpr uint32_t kFingerBoneCount = 31;
	constexpr int kFingersPerHand = 5;
	constexpr int kMotionRangeCount = 2;
	constexpr float kMaxSmoothStrength = 0.95f;
	constexpr float kReferenceRateHz = 90.0f;
	constexpr float kResetGapSeconds = 0.25f;

	inline bool IsFiniteQuat(const vr::HmdQuaternionf_t& q)
	{
		const float lenSq = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
		return std::isfinite(lenSq) && lenSq > 1e-12f;
	}

	inline bool IsFiniteBone(const vr::VRBoneTransform_t& b)
	{
		const float posSum = b.position.v[0] + b.position.v[1] + b.position.v[2] + b.position.v[3];
		return std::isfinite(posSum) && IsFiniteQuat(b.orientation);
	}

	inline vr::HmdQuaternionf_t NormalizeKnownQuat(const vr::HmdQuaternionf_t& q, float lenSq)
	{
		if (!std::isfinite(lenSq) || lenSq <= 1e-12f) return vr::HmdQuaternionf_t{1.0f, 0.0f, 0.0f, 0.0f};
		const float inv = 1.0f / std::sqrt(lenSq);
		return vr::HmdQuaternionf_t{q.w * inv, q.x * inv, q.y * inv, q.z * inv};
	}

	inline vr::HmdQuaternionf_t NormalizeQuat(const vr::HmdQuaternionf_t& q)
	{
		return NormalizeKnownQuat(q, q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
	}

	inline int MotionRangeIndex(int motionRange)
	{
		return motionRange == static_cast<int>(vr::VRSkeletalMotionRange_WithoutController) ? 1 : 0;
	}

	inline double ComputeRateHz(uint64_t count, double elapsedSec)
	{
		if (elapsedSec <= 0.0) return 0.0;
		return static_cast<double>(count) / elapsedSec;
	}

	inline float Lerpf(float a, float b, float t)
	{
		return a + (b - a) * t;
	}

	inline vr::HmdQuaternionf_t SlerpQuat(vr::HmdQuaternionf_t a, vr::HmdQuaternionf_t b, float t)
	{
		if (!std::isfinite(t)) t = 1.0f;
		if (t < 0.0f) t = 0.0f;
		if (t > 1.0f) t = 1.0f;
		const float aLenSq = a.w * a.w + a.x * a.x + a.y * a.y + a.z * a.z;
		const float bLenSq = b.w * b.w + b.x * b.x + b.y * b.y + b.z * b.z;
		const bool aOk = std::isfinite(aLenSq) && aLenSq > 1e-12f;
		const bool bOk = std::isfinite(bLenSq) && bLenSq > 1e-12f;
		if (!aOk && !bOk) return vr::HmdQuaternionf_t{1.0f, 0.0f, 0.0f, 0.0f};
		if (!aOk) return NormalizeKnownQuat(b, bLenSq);
		if (!bOk) return NormalizeKnownQuat(a, aLenSq);
		if (std::fabs(aLenSq - 1.0f) > 1e-4f) a = NormalizeKnownQuat(a, aLenSq);
		if (std::fabs(bLenSq - 1.0f) > 1e-4f) b = NormalizeKnownQuat(b, bLenSq);

		float dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
		if (dot < 0.0f) {
			b.x = -b.x;
			b.y = -b.y;
			b.z = -b.z;
			b.w = -b.w;
			dot = -dot;
		}
		if (dot > 1.0f) dot = 1.0f;

		if (dot > 0.9995f) {
			const vr::HmdQuaternionf_t r{Lerpf(a.w, b.w, t), Lerpf(a.x, b.x, t), Lerpf(a.y, b.y, t), Lerpf(a.z, b.z, t)};
			const float rLenSq = r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z;
			return std::fabs(rLenSq - 1.0f) > 1e-4f ? NormalizeKnownQuat(r, rLenSq) : r;
		}

		const float theta0 = std::acosf(dot);
		const float sinTheta0 = std::sqrt(1.0f - dot * dot);
		const float invSinTheta0 = 1.0f / sinTheta0;
		const float theta = theta0 * t;
		const float sinTheta = std::sinf(theta);
		const float s1 = std::cosf(theta) - dot * sinTheta * invSinTheta0;
		const float s2 = sinTheta * invSinTheta0;
		const vr::HmdQuaternionf_t r{s1 * a.w + s2 * b.w, s1 * a.x + s2 * b.x, s1 * a.y + s2 * b.y, s1 * a.z + s2 * b.z};
		const float rLenSq = r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z;
		return std::fabs(rLenSq - 1.0f) > 1e-4f ? NormalizeKnownQuat(r, rLenSq) : r;
	}

	inline int FingerIndexForBone(uint32_t bone)
	{
		static constexpr int8_t kBoneToFinger[kFingerBoneCount] = {
		    -1, -1, 0, 0, 0, 0, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 0, 1, 2, 3, 4,
		};
		return bone < kFingerBoneCount ? static_cast<int>(kBoneToFinger[bone]) : -1;
	}

	inline float SmoothnessToAlpha(uint8_t smoothness, float dtSeconds = 1.0f / kReferenceRateHz)
	{
		if (smoothness == 0) return 1.0f;
		if (!std::isfinite(dtSeconds) || dtSeconds <= 0.0f) return 0.0f;
		const float dt = dtSeconds > kResetGapSeconds ? kResetGapSeconds : dtSeconds;
		float s = static_cast<float>(smoothness);
		if (s > 100.0f) s = 100.0f;
		const float retention90 = (s / 100.0f) * kMaxSmoothStrength;
		const float scaledDt = dt * kReferenceRateHz;
		const float retention = std::fabs(scaledDt - 1.0f) <= 1e-5f ? retention90 : std::expf(scaledDt * std::logf(retention90));
		const float alpha = 1.0f - retention;
		return alpha < 0.0f ? 0.0f : (alpha > 1.0f ? 1.0f : alpha);
	}

	struct FingerFrameState
	{
		bool initialized = false;
		bool reseed_pending[kFingersPerHand] = {};
		vr::VRBoneTransform_t previous[kFingerBoneCount] = {};
	};

	struct FingerFrameResult
	{
		bool seeded = false;
		bool reseeded = false;
		bool appliedSmoothing = false;
		float maxPosDelta = 0.0f;
		int maxPosDeltaBone = -1;
		float minQuatDot = 1.0f;
		int minQuatDotBone = -1;
	};

	inline FingerFrameResult SmoothFingerFrame(FingerFrameState& state, const vr::VRBoneTransform_t* input, uint32_t count, int handBase,
	                                           uint16_t fingerMask, const float alphaPerFinger[kFingersPerHand],
	                                           vr::VRBoneTransform_t* output)
	{
		FingerFrameResult result{};
		if (!input || !output || !alphaPerFinger || count != kFingerBoneCount) {
			return result;
		}

		if (!state.initialized) {
			std::memcpy(state.previous, input, sizeof(state.previous));
			std::memcpy(output, input, sizeof(state.previous));
			state.initialized = true;
			result.seeded = true;
			return result;
		}

		bool reseedConsumed[kFingersPerHand] = {};
		float maxPosDeltaSq = 0.0f;

		for (uint32_t i = 0; i < kFingerBoneCount; ++i) {
			const int finger = FingerIndexForBone(i);
			const bool inMask = finger >= 0 && (((fingerMask >> (handBase + finger)) & 1u) != 0);
			if (!inMask) {
				output[i] = input[i];
				state.previous[i] = input[i];
				continue;
			}

			if (state.reseed_pending[finger]) {
				output[i] = input[i];
				state.previous[i] = input[i];
				reseedConsumed[finger] = true;
				result.reseeded = true;
				continue;
			}

			const float alpha = alphaPerFinger[finger];
			if (alpha >= 1.0f) {
				output[i] = input[i];
				state.previous[i] = input[i];
				continue;
			}

			const auto& in = input[i];
			const auto& prev = state.previous[i];
			if (!IsFiniteBone(in)) {
				output[i] = in;
				state.previous[i] = in;
				continue;
			}
			if (!IsFiniteBone(prev)) {
				output[i] = in;
				state.previous[i] = in;
				result.reseeded = true;
				continue;
			}

			vr::VRBoneTransform_t out{};
			out.position.v[0] = Lerpf(prev.position.v[0], in.position.v[0], alpha);
			out.position.v[1] = Lerpf(prev.position.v[1], in.position.v[1], alpha);
			out.position.v[2] = Lerpf(prev.position.v[2], in.position.v[2], alpha);
			out.position.v[3] = in.position.v[3];
			out.orientation = SlerpQuat(prev.orientation, in.orientation, alpha);

			const float dx = out.position.v[0] - prev.position.v[0];
			const float dy = out.position.v[1] - prev.position.v[1];
			const float dz = out.position.v[2] - prev.position.v[2];
			const float posDeltaSq = dx * dx + dy * dy + dz * dz;
			if (posDeltaSq > maxPosDeltaSq) {
				maxPosDeltaSq = posDeltaSq;
				result.maxPosDeltaBone = static_cast<int>(i);
			}

			const float qd = out.orientation.w * prev.orientation.w + out.orientation.x * prev.orientation.x +
			                 out.orientation.y * prev.orientation.y + out.orientation.z * prev.orientation.z;
			const float absQd = qd < 0.0f ? -qd : qd;
			if (absQd < result.minQuatDot) {
				result.minQuatDot = absQd;
				result.minQuatDotBone = static_cast<int>(i);
			}

			output[i] = out;
			state.previous[i] = out;
			result.appliedSmoothing = true;
		}
		if (maxPosDeltaSq > 0.0f) result.maxPosDelta = std::sqrt(maxPosDeltaSq);

		for (int f = 0; f < kFingersPerHand; ++f) {
			if (reseedConsumed[f]) state.reseed_pending[f] = false;
		}
		return result;
	}

}
