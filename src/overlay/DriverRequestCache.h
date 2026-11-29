#pragma once

#include "Protocol.h"

#include <cstdint>
#include <cstring>
#include <map>

namespace spacecal {

	inline bool SameDeviceTransform(const protocol::SetDeviceTransform& a, const protocol::SetDeviceTransform& b)
	{
		return a.openVRID == b.openVRID && a.enabled == b.enabled && a.updateTranslation == b.updateTranslation &&
		       a.updateRotation == b.updateRotation && a.updateScale == b.updateScale && a.translation.v[0] == b.translation.v[0] &&
		       a.translation.v[1] == b.translation.v[1] && a.translation.v[2] == b.translation.v[2] && a.rotation.w == b.rotation.w &&
		       a.rotation.x == b.rotation.x && a.rotation.y == b.rotation.y && a.rotation.z == b.rotation.z && a.scale == b.scale &&
		       a.lerp == b.lerp && a.quash == b.quash && a.smooth == b.smooth;
	}

	inline bool SameDriverState(const protocol::Request& a, const protocol::Request& b)
	{
		if (a.type != b.type) return false;
		switch (a.type) {
			case protocol::RequestSetDeviceTransform: return SameDeviceTransform(a.setDeviceTransform, b.setDeviceTransform);
			case protocol::RequestSetAlignmentSpeedParams:
				return std::memcmp(&a.setAlignmentSpeedParams, &b.setAlignmentSpeedParams, sizeof a.setAlignmentSpeedParams) == 0;
			case protocol::RequestSetSmoothingParams: return a.setSmoothingParams.strength == b.setSmoothingParams.strength;
			case protocol::RequestSetFingerSmoothing:
				return a.setFingerSmoothing.strength == b.setFingerSmoothing.strength &&
				       a.setFingerSmoothing.fingerMask == b.setFingerSmoothing.fingerMask &&
				       std::memcmp(a.setFingerSmoothing.perFinger, b.setFingerSmoothing.perFinger, sizeof a.setFingerSmoothing.perFinger) ==
				           0;
			case protocol::RequestSetStickSmoothing:
				return std::memcmp(&a.setStickSmoothing, &b.setStickSmoothing, sizeof a.setStickSmoothing) == 0;
			case protocol::RequestSetHeadLock: return std::memcmp(&a.setHeadLock, &b.setHeadLock, sizeof a.setHeadLock) == 0;
			default: return false;
		}
	}

	class DriverRequestCache
	{
	public:
		bool ShouldSend(const protocol::Request& request) const
		{
			const auto it = sent_.find(KeyFor(request));
			return it == sent_.end() || !SameDriverState(it->second, request);
		}

		bool Acknowledge(const protocol::Request& request, const protocol::Response& response)
		{
			if (response.type != protocol::ResponseSuccess) return false;
			sent_.insert_or_assign(KeyFor(request), request);
			return true;
		}

		template <class Send> bool SendState(const protocol::Request& request, Send&& send)
		{
			return !ShouldSend(request) || Acknowledge(request, send(request));
		}

		void Clear() { sent_.clear(); }

	private:
		static uint64_t KeyFor(const protocol::Request& request)
		{
			const uint64_t id = request.type == protocol::RequestSetDeviceTransform ? request.setDeviceTransform.openVRID : 0;
			return ((uint64_t)request.type << 32) | id;
		}

		std::map<uint64_t, protocol::Request> sent_;
	};

	template <class Send>
	bool SendDriverSettings(const protocol::AlignmentSpeedParams& alignment, const protocol::SmoothingParams& smoothing,
	                        const protocol::FingerSmoothingConfig& fingers, const protocol::StickSmoothingConfig& sticks,
	                        const protocol::HeadLockConfig& headLock, Send&& send)
	{
		protocol::Request requests[] = {
		    protocol::Request(alignment),
		    protocol::Request(protocol::RequestSetSmoothingParams),
		    protocol::Request(protocol::RequestSetFingerSmoothing),
		    protocol::Request(protocol::RequestSetStickSmoothing),
		    protocol::Request(protocol::RequestSetHeadLock),
		};
		requests[1].setSmoothingParams = smoothing;
		requests[2].setFingerSmoothing = fingers;
		requests[3].setStickSmoothing = sticks;
		requests[4].setHeadLock = headLock;
		bool accepted = true;
		for (const auto& request : requests) {
			if (!send(request)) accepted = false;
		}
		return accepted;
	}

}
