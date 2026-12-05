#include "perf_harness.h"
#include "driver_test_support.h"

#include "HookGate.h"
#include "Hooking.h"
#include "InterfaceHookInjector.h"
#include "Logging.h"
#include "Protocol.h"
#include "ServerTrackedDeviceProvider.h"
#include "SkeletalHook.h"
#include "StickHook.h"

#include <psapi.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

namespace driver_access {

	struct ProviderShmem
	{
		using type = protocol::DriverPoseShmem ServerTrackedDeviceProvider::*;
		friend type Get(ProviderShmem);
	};
	template struct Grant<ProviderShmem, &ServerTrackedDeviceProvider::shmem>;

	struct ProviderServer
	{
		using type = IPCServer ServerTrackedDeviceProvider::*;
		friend type Get(ProviderServer);
	};
	template struct Grant<ProviderServer, &ServerTrackedDeviceProvider::server>;

	struct WorkerStarter
	{
		using type = std::thread (*IPCServer::*)(IPCServer*, HANDLE, bool);
		friend type Get(WorkerStarter);
	};
	template struct Grant<WorkerStarter, &IPCServer::startWorker>;

}

namespace {

	using AugmentedPose = protocol::DriverPoseShmem::AugmentedPose;
	constexpr uint32_t kRingSlots = 64 * 1024;
	constexpr double kWriterStride = 1e9;

	ServerTrackedDeviceProvider g_provider;

	std::string UniqueName(const char* tag)
	{
		const auto timestamp = std::chrono::system_clock::now().time_since_epoch().count();
		return std::string("SpaceCalDriverRace_") + tag + "_" + std::to_string(GetCurrentProcessId()) + "_" + std::to_string(timestamp);
	}

	vr::DriverPose_t TaggedPose(int writer, uint64_t seq)
	{
		const double v = writer * kWriterStride + (double)seq;
		vr::DriverPose_t p;
		std::memset(&p, 0, sizeof p);
		p.poseIsValid = true;
		p.deviceIsConnected = true;
		p.result = vr::TrackingResult_Running_OK;
		p.poseTimeOffset = v;
		for (int i = 0; i < 3; ++i) {
			p.vecWorldFromDriverTranslation[i] = v;
			p.vecDriverFromHeadTranslation[i] = v;
			p.vecPosition[i] = v;
			p.vecVelocity[i] = v;
			p.vecAcceleration[i] = v;
			p.vecAngularVelocity[i] = v;
			p.vecAngularAcceleration[i] = v;
		}
		p.qWorldFromDriverRotation = {v, v, v, v};
		p.qDriverFromHeadRotation = {v, v, v, v};
		p.qRotation = {v, v, v, v};
		return p;
	}

	bool TagOf(const vr::DriverPose_t& p, double& v)
	{
		v = p.poseTimeOffset;
		return p.qWorldFromDriverRotation.w == v && p.vecWorldFromDriverTranslation[2] == v && p.vecPosition[0] == v &&
		       p.vecPosition[2] == v && p.vecVelocity[1] == v && p.qRotation.z == v && p.vecAngularVelocity[0] == v &&
		       p.vecAngularAcceleration[2] == v;
	}

	struct RingAudit
	{
		explicit RingAudit(uint64_t perWriter)
		{
			for (auto& s : seen)
				s.assign(perWriter, 0);
		}

		void Check(const AugmentedPose& a)
		{
			++delivered;
			double v = 0;
			if (!TagOf(a.pose, v)) {
				++torn;
				return;
			}
			const int writer = (int)(v / kWriterStride);
			const uint64_t seq = (uint64_t)(v - writer * kWriterStride);
			if (writer < 1 || writer > 2 || writer != a.deviceId || seq >= seen[writer].size()) {
				++wrongDevice;
				return;
			}
			if (any[writer] && seq <= last[writer]) ++outOfOrder;
			if (!any[writer] || seq > last[writer]) last[writer] = seq;
			any[writer] = true;
			seen[writer][seq] = 1;
		}

		uint64_t Distinct() const
		{
			uint64_t n = 0;
			for (const auto& s : seen)
				for (uint8_t b : s)
					n += b;
			return n;
		}

		uint64_t delivered = 0;
		uint64_t torn = 0;
		uint64_t wrongDevice = 0;
		uint64_t outOfOrder = 0;
		std::vector<uint8_t> seen[3];
		uint64_t last[3] = {};
		bool any[3] = {};
	};

	struct RingResult
	{
		uint64_t written = 0;
		uint64_t delivered = 0;
		uint64_t torn = 0;
		uint64_t wrongDevice = 0;
		uint64_t outOfOrder = 0;
		uint64_t lost = 0;
		double seconds = 0;
		driverlat::Stats writerTail;
	};

	template <class Write>
	RingResult RunRing(const std::string& name, int writers, uint64_t perWriter, double periodNs, bool catchUp, Write&& write)
	{
		RingResult result;
		protocol::DriverPoseShmem reader;
		reader.Open(name.c_str());
		reader.ReadNewPoses([](const AugmentedPose&) {});
		RingAudit audit(perWriter);
		std::vector<uint64_t> tail(perWriter);
		std::atomic<int> running{writers};
		std::atomic<bool> go{false};
		std::array<std::atomic<uint64_t>, 3> readThrough{};
		std::array<uint64_t, 3> written{};
		const uint64_t backlogPerWriter = kRingSlots / (4 * writers);
		const uint64_t period = (uint64_t)(periodNs * driverlat::TicksPerNs());
		std::vector<std::thread> threads;
		for (int w = 1; w <= writers; ++w) {
			threads.emplace_back([&, w] {
				while (!go.load(std::memory_order_acquire)) {}
				uint64_t next = driverlat::Ticks();
				uint64_t writable = backlogPerWriter;
				uint64_t s = 0;
				for (; s < perWriter; ++s) {
					if (s >= writable) {
						const ULONGLONG deadline = GetTickCount64() + 10000;
						while (s >= writable && GetTickCount64() < deadline) {
							writable = readThrough[w].load(std::memory_order_acquire) + backlogPerWriter;
							if (s >= writable) Sleep(1);
						}
						if (s >= writable) break;
					}
					if (period) {
						uint64_t now = __rdtsc();
						while (now < next) {
							_mm_pause();
							now = __rdtsc();
						}
						next = (catchUp ? next : now) + period;
					}
					const vr::DriverPose_t pose = TaggedPose(w, s);
					const uint64_t t0 = driverlat::Ticks();
					write(w, pose);
					if (w == 1) tail[s] = driverlat::Ticks() - t0;
				}
				written[w] = s;
				running.fetch_sub(1, std::memory_order_release);
			});
		}
		const double start = perf::QpcSeconds();
		go.store(true, std::memory_order_release);
		auto cb = [&](const AugmentedPose& a) {
			audit.Check(a);
		};
		while (running.load(std::memory_order_acquire) > 0) {
			reader.ReadNewPoses(cb);
			for (int w = 1; w <= writers; ++w) {
				const uint64_t next = audit.any[w] ? audit.last[w] + 1 : 0;
				if (next != readThrough[w].load(std::memory_order_relaxed)) readThrough[w].store(next, std::memory_order_release);
			}
		}
		for (auto& t : threads)
			t.join();
		reader.ReadNewPoses(cb);
		result.seconds = perf::QpcSeconds() - start;
		for (int w = 1; w <= writers; ++w)
			result.written += written[w];
		result.delivered = audit.delivered;
		result.torn = audit.torn;
		result.wrongDevice = audit.wrongDevice;
		result.outOfOrder = audit.outOfOrder;
		result.lost = perWriter * writers - audit.Distinct();
		result.writerTail = driverlat::Summarize(tail);
		return result;
	}

	void PrintRing(const char* label, const RingResult& r)
	{
		std::printf("RING %-44s written %9llu delivered %9llu torn %6llu wrong_dev %5llu out_of_order %6llu lost %7llu (%.2fs)\n", label,
		            (unsigned long long)r.written, (unsigned long long)r.delivered, (unsigned long long)r.torn,
		            (unsigned long long)r.wrongDevice, (unsigned long long)r.outOfOrder, (unsigned long long)r.lost, r.seconds);
		driverlat::Print(label, r.writerTail);
	}

	bool RingIntegrity(const RingResult& r)
	{
		return r.torn == 0 && r.wrongDevice == 0;
	}

	void TestRingMultiWriter()
	{
		const std::string name = UniqueName("ring");
		protocol::DriverPoseShmem writer;
		PERF_CHECK(writer.Create(name.c_str()));
		const uint64_t perWriter = 2000000;

		auto write = [&](int w, const vr::DriverPose_t& p) {
			writer.SetPose(w, p);
		};

		const auto dual = RunRing(name, 2, perWriter, 250.0, true, write);
		PrintRing("SetPose, 2 writers @4 MHz each", dual);
		perf::Budget("ring @4 MHz: torn poses, 2 writers", (double)dual.torn, 0.0, "poses");
		perf::Budget("ring @4 MHz: wrong-device poses, 2 writers", (double)dual.wrongDevice, 0.0, "poses");
		perf::Budget("ring @4 MHz: poses never delivered, 2 writers", (double)dual.lost, 0.0, "poses");

		const auto dualSlow = RunRing(name, 2, 200000, 20000.0, false, write);
		PrintRing("SetPose, 2 writers @50 kHz each", dualSlow);
		perf::Budget("ring @50 kHz: torn+wrong-device poses, 2 writers", (double)(dualSlow.torn + dualSlow.wrongDevice), 0.0, "poses");
		perf::Budget("ring @50 kHz: out-of-order poses, 2 writers", (double)dualSlow.outOfOrder, 0.0, "poses");
		perf::Budget("ring @50 kHz: poses never delivered, 2 writers", (double)dualSlow.lost, 0.0, "poses");

		const auto pose = TaggedPose(1, 7);
		const double ns = 1e9 * perf::BestSecondsPerOp(7, 200000, [&](int i) { writer.SetPose(1 + i % 8, pose); });
		perf::Report("ring write, 1 thread (ns/pose)", ns, "ns");
	}

	void TestRingReaderResumesAfterOverrun()
	{
		const std::string name = UniqueName("overrun");
		protocol::DriverPoseShmem writer, reader;
		PERF_CHECK(writer.Create(name.c_str()));
		if (!writer) return;
		reader.Open(name.c_str());
		const uint64_t total = kRingSlots + 130;
		for (uint64_t seq = 0; seq < total; ++seq)
			writer.SetPose(1, TaggedPose(1, seq));
		uint64_t expected = total - kRingSlots / 2;
		reader.ReadNewPoses([&](const AugmentedPose& sample) {
			double tag = 0;
			PERF_CHECK(TagOf(sample.pose, tag) && sample.deviceId == 1 && tag == kWriterStride + static_cast<double>(expected));
			++expected;
		});
		PERF_CHECK(expected == total);
	}

	void TestRingSnapshotSurvivesConcurrentWrap()
	{
		const std::string name = UniqueName("wrap");
		protocol::DriverPoseShmem writer, reader;
		PERF_CHECK(writer.Create(name.c_str()));
		if (!writer) return;
		reader.Open(name.c_str());
		for (uint64_t seq = 0; seq < 3; ++seq)
			writer.SetPose(1, TaggedPose(1, seq), 1);

		std::atomic<bool> reading{false}, wrapped{false};
		std::thread wrap([&] {
			reading.wait(false);
			for (uint64_t seq = 0; seq < kRingSlots; ++seq)
				writer.SetPose(2, TaggedPose(2, seq), 2);
			wrapped.store(true);
			wrapped.notify_one();
		});
		unsigned delivered = 0;
		reader.ReadNewPoses([&](const AugmentedPose& sample) {
			if (++delivered != 1) return;
			PERF_CHECK(sample.deviceId == 1 && sample.referenceBasisGeneration == 1);
			reading.store(true);
			reading.notify_one();
			wrapped.wait(false);
			double tag = 0;
			PERF_CHECK(sample.deviceId == 1 && sample.referenceBasisGeneration == 1 && TagOf(sample.pose, tag) && tag == kWriterStride);
		});
		reading.store(true);
		reading.notify_one();
		wrap.join();
		PERF_CHECK(delivered == 1);

		uint64_t expected = kRingSlots / 2;
		reader.ReadNewPoses([&](const AugmentedPose& sample) {
			double tag = 0;
			PERF_CHECK(sample.deviceId == 2 && sample.referenceBasisGeneration == 2 && TagOf(sample.pose, tag) &&
			           tag == 2 * kWriterStride + static_cast<double>(expected));
			++expected;
		});
		PERF_CHECK(expected == kRingSlots);
	}

	void TestRingHasOneWriterWhileReadersStayConnected()
	{
		const std::string name = UniqueName("writer");
		protocol::DriverPoseShmem first, second, reader;
		PERF_CHECK(first.Create(name.c_str()));
		if (!first) return;
		reader.Open(name.c_str());
		first.SetPose(1, TaggedPose(1, 0), 1);
		PERF_CHECK(!second.Create(name.c_str()));
		reader.SetPose(1, TaggedPose(1, 1), 1);
		unsigned samples = 0;
		reader.ReadNewPoses([&](const AugmentedPose&) { ++samples; });
		PERF_CHECK(samples == 1);
		first.SetPose(1, TaggedPose(1, 2), 1);
		first.Close();
		PERF_CHECK(second.Create(name.c_str()));
		second.SetPose(2, TaggedPose(2, 0), 2);
		reader.ReadNewPoses([&](const AugmentedPose& sample) {
			++samples;
			PERF_CHECK(sample.deviceId == 2 && sample.referenceBasisGeneration == 2);
		});
		PERF_CHECK(samples == 2);
	}

	void TestRingFirstLap()
	{
		const std::string name = UniqueName("lap");
		protocol::DriverPoseShmem writer;
		PERF_CHECK(writer.Create(name.c_str()));
		const auto pose = TaggedPose(1, 3);
		std::vector<uint64_t> samples(kRingSlots);

		PROCESS_MEMORY_COUNTERS_EX m0{}, m1{}, m2{};
		GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&m0, sizeof m0);
		const auto lap1 = driverlat::Measure(samples, [&](int i) { writer.SetPose(1 + i % 8, pose); });
		GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&m1, sizeof m1);
		const auto lap2 = driverlat::Measure(samples, [&](int i) { writer.SetPose(1 + i % 8, pose); });
		GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&m2, sizeof m2);

		driverlat::Print("ring write: first lap of a fresh mapping", lap1);
		driverlat::Print("ring write: second lap", lap2);
		perf::Report("ring first lap: page faults", (double)(m1.PageFaultCount - m0.PageFaultCount), "faults");
		perf::Report("ring second lap: page faults", (double)(m2.PageFaultCount - m1.PageFaultCount), "faults");
		perf::Report("ring first lap: working set growth (MiB)",
		             ((double)m1.WorkingSetSize - (double)m0.WorkingSetSize) / (1024.0 * 1024.0), "MiB");
	}

	vr::HmdQuaternion_t YawQuat(double radians)
	{
		return {std::cos(radians / 2), 0.0, std::sin(radians / 2), 0.0};
	}

	protocol::AlignmentSpeedParams OverlayDefaultAlignment()
	{
		const double deg = 3.14159265358979323846 / 180.0;
		protocol::AlignmentSpeedParams p{};
		p.thr_rot_tiny = 0.49 * deg;
		p.thr_rot_small = 0.5 * deg;
		p.thr_rot_large = 5.0 * deg;
		p.thr_trans_tiny = 0.98 / 1000.0;
		p.thr_trans_small = 1.0 / 1000.0;
		p.thr_trans_large = 20.0 / 1000.0;
		p.align_speed_tiny = 1.0;
		p.align_speed_small = 1.0;
		p.align_speed_large = 2.0;
		return p;
	}

	vr::DriverPose_t InputPose()
	{
		vr::DriverPose_t p;
		std::memset(&p, 0, sizeof p);
		p.poseIsValid = true;
		p.deviceIsConnected = true;
		p.result = vr::TrackingResult_Running_OK;
		p.qWorldFromDriverRotation = {1, 0, 0, 0};
		p.qDriverFromHeadRotation = {1, 0, 0, 0};
		p.qRotation = YawQuat(0.3);
		p.vecPosition[0] = 0.2;
		p.vecPosition[1] = 1.1;
		p.vecPosition[2] = 0.1;
		return p;
	}

	struct PoseOut
	{
		double q[4];
		double t[3];
	};

	constexpr uint32_t kRaceDevice = 5;

	PoseOut RunPose()
	{
		vr::DriverPose_t pose = InputPose();
		g_provider.HandleDevicePoseUpdated(kRaceDevice, pose);
		const auto& q = pose.qWorldFromDriverRotation;
		return {{q.w, q.x, q.y, q.z},
		        {pose.vecWorldFromDriverTranslation[0], pose.vecWorldFromDriverTranslation[1], pose.vecWorldFromDriverTranslation[2]}};
	}

	bool Near(const PoseOut& a, const PoseOut& b, double tol)
	{
		for (int i = 0; i < 4; ++i)
			if (!(std::fabs(a.q[i] - b.q[i]) <= tol)) return false;
		for (int i = 0; i < 3; ++i)
			if (!(std::fabs(a.t[i] - b.t[i]) <= tol)) return false;
		return true;
	}

	double NormError(const PoseOut& o)
	{
		return std::fabs(std::sqrt(o.q[0] * o.q[0] + o.q[1] * o.q[1] + o.q[2] * o.q[2] + o.q[3] * o.q[3]) - 1.0);
	}

	protocol::SetDeviceTransform RaceTransform(bool a)
	{
		protocol::SetDeviceTransform t(kRaceDevice, true, a ? vr::HmdVector3d_t{0.12, -0.03, 0.4} : vr::HmdVector3d_t{-0.5, 0.2, -0.3},
		                               YawQuat(a ? 0.7 : -1.2), 1.0);
		return t;
	}

	void TestTransformRace()
	{
		g_provider.HandleSetAlignmentSpeedParams(OverlayDefaultAlignment());
		const auto A = RaceTransform(true);
		const auto B = RaceTransform(false);
		g_provider.SetDeviceTransform(A);
		RunPose();
		const PoseOut outA = RunPose();
		g_provider.SetDeviceTransform(B);
		RunPose();
		const PoseOut outB = RunPose();
		g_provider.SetDeviceTransform(A);
		PERF_CHECK(Near(RunPose(), outA, 1e-9));

		std::atomic<bool> stop{false};
		std::atomic<uint64_t> gen{0};
		std::atomic<uint64_t> ack{0};
		uint64_t calls = 0, badNorm = 0, neither = 0, lostSnaps = 0;
		std::thread poseThread([&] {
			uint64_t seenGen = 0;
			int callsInGen = 0;
			while (!stop.load(std::memory_order_relaxed)) {
				const uint64_t g = gen.load(std::memory_order_acquire);
				if (g != seenGen) {
					seenGen = g;
					callsInGen = 0;
				}
				const PoseOut o = RunPose();
				++calls;
				++callsInGen;
				if (NormError(o) > 1e-9) ++badNorm;
				if (!Near(o, outA, 1e-6) && !Near(o, outB, 1e-6)) ++neither;
				if (g != 0 && callsInGen == 4) {
					if (!Near(o, (g & 1) ? outB : outA, 1e-6)) ++lostSnaps;
					ack.store(g, std::memory_order_release);
				}
			}
		});
		const int trials = 20000;
		for (int t = 1; t <= trials; ++t) {
			g_provider.SetDeviceTransform((t & 1) ? B : A);
			gen.store((uint64_t)t, std::memory_order_release);
			while (ack.load(std::memory_order_acquire) < (uint64_t)t)
				_mm_pause();
		}
		stop.store(true);
		poseThread.join();

		perf::Report("transform race: pose calls during 20k IPC snaps", (double)calls, "calls");
		perf::Report("transform race: snaps lost (4th pose after write != target)", (double)lostSnaps, "of 20000");
		perf::Report("transform race: torn blends of two calibrations", (double)neither, "poses");
		perf::Report("transform race: non-unit rotations (|q|-1 > 1e-9)", (double)badNorm, "poses");
		PERF_CHECK(neither == 0);
		PERF_CHECK(badNorm == 0);
	}

	struct TransformMailbox
	{
		std::atomic<uint32_t> seq{0};
		protocol::SetDeviceTransform cmd{0, false};

		void Publish(const protocol::SetDeviceTransform& next)
		{
			const uint32_t s = seq.load(std::memory_order_relaxed);
			seq.store(s + 1, std::memory_order_relaxed);
			std::atomic_thread_fence(std::memory_order_release);
			std::memcpy((void*)&cmd, &next, sizeof cmd);
			seq.store(s + 2, std::memory_order_release);
		}

		bool Poll(uint32_t& lastSeen, protocol::SetDeviceTransform& out) const
		{
			uint32_t s1 = seq.load(std::memory_order_acquire);
			if (s1 == lastSeen) return false;
			for (;;) {
				if ((s1 & 1) == 0) {
					std::memcpy((void*)&out, (const void*)&cmd, sizeof out);
					std::atomic_thread_fence(std::memory_order_acquire);
					const uint32_t s2 = seq.load(std::memory_order_relaxed);
					if (s1 == s2) {
						lastSeen = s1;
						return true;
					}
					s1 = s2;
				}
				else {
					_mm_pause();
					s1 = seq.load(std::memory_order_acquire);
				}
			}
		}
	};

	bool SamePayload(const protocol::SetDeviceTransform& a, const protocol::SetDeviceTransform& b)
	{
		return a.translation.v[0] == b.translation.v[0] && a.translation.v[1] == b.translation.v[1] &&
		       a.translation.v[2] == b.translation.v[2] && a.rotation.w == b.rotation.w && a.rotation.x == b.rotation.x &&
		       a.rotation.y == b.rotation.y && a.rotation.z == b.rotation.z;
	}

	void TestMailboxPrototype()
	{
		const auto A = RaceTransform(true);
		const auto B = RaceTransform(false);
		TransformMailbox box;
		box.Publish(A);
		volatile protocol::SetDeviceTransform shared = A;

		std::atomic<bool> stop{false};
		std::thread writer([&] {
			uint64_t n = 0;
			while (!stop.load(std::memory_order_relaxed)) {
				const auto& next = (n & 1) ? A : B;
				box.Publish(next);
				std::memcpy((void*)&shared, &next, sizeof next);
				++n;
			}
		});
		uint64_t tornPlain = 0, tornBox = 0, polled = 0;
		uint32_t lastSeen = 0;
		protocol::SetDeviceTransform got{0, false};
		for (int i = 0; i < 2000000; ++i) {
			protocol::SetDeviceTransform plain{0, false};
			std::memcpy(&plain, (const void*)&shared, sizeof plain);
			if (!SamePayload(plain, A) && !SamePayload(plain, B)) ++tornPlain;
			if (box.Poll(lastSeen, got)) {
				++polled;
				if (!SamePayload(got, A) && !SamePayload(got, B)) ++tornBox;
			}
		}
		stop.store(true);
		writer.join();
		perf::Report("mailbox: torn plain copies of SetDeviceTransform (of 2M)", (double)tornPlain, "copies");
		perf::Report("mailbox: torn seqlock copies (of polled)", (double)tornBox, "copies");
		perf::Report("mailbox: seqlock copies taken", (double)polled, "copies");
		PERF_CHECK(tornBox == 0);

		uint32_t idle = lastSeen;
		protocol::SetDeviceTransform sink{0, false};
		const double pollNs = 1e9 * perf::BestSecondsPerOp(7, 1000000, [&](int) { box.Poll(idle, sink); });
		perf::Report("mailbox: Poll() with no new command (ns/pose)", pollNs, "ns");
	}

	class FakeProperties : public vr::IVRProperties
	{
	public:
		__declspec(noinline) vr::ETrackedPropertyError ReadPropertyBatch(vr::PropertyContainerHandle_t, vr::PropertyRead_t* batch,
		                                                                 uint32_t count) override
		{
			for (uint32_t i = 0; i < count; ++i)
				batch[i].eError = vr::TrackedProp_UnknownProperty;
			return vr::TrackedProp_Success;
		}
		__declspec(noinline) vr::ETrackedPropertyError WritePropertyBatch(vr::PropertyContainerHandle_t, vr::PropertyWrite_t*,
		                                                                  uint32_t) override
		{
			return vr::TrackedProp_InvalidOperation;
		}
		const char* GetPropErrorNameFromEnum(vr::ETrackedPropertyError) override { return "error"; }
		vr::PropertyContainerHandle_t TrackedDeviceToPropertyContainer(vr::TrackedDeviceIndex_t) override
		{
			return vr::k_ulInvalidPropertyContainer;
		}
	};

	class FakeHost : public vr::IVRServerDriverHost
	{
	public:
		volatile uint64_t poses = 0;
		volatile double lastX = 0;

		__declspec(noinline) bool TrackedDeviceAdded(const char*, vr::ETrackedDeviceClass, vr::ITrackedDeviceServerDriver*) override
		{
			return lastX > 1e300;
		}
		__declspec(noinline) void TrackedDevicePoseUpdated(uint32_t, const vr::DriverPose_t& newPose, uint32_t) override
		{
			lastX = newPose.vecPosition[0];
			poses = poses + 1;
		}
		void VsyncEvent(double) override {}
		void VendorSpecificEvent(uint32_t, vr::EVREventType, const vr::VREvent_Data_t&, double) override {}
		bool IsExiting() override { return false; }
		bool PollNextEvent(vr::VREvent_t*, uint32_t) override { return false; }
		void GetRawTrackedDevicePoses(float, vr::TrackedDevicePose_t*, uint32_t) override {}
		void RequestRestart(const char*, const char*, const char*, const char*) override {}
		uint32_t GetFrameTimings(vr::Compositor_FrameTiming*, uint32_t) override { return 0; }
		void SetDisplayEyeToHead(uint32_t, const vr::HmdMatrix34_t&, const vr::HmdMatrix34_t&) override {}
		void SetDisplayProjectionRaw(uint32_t, const vr::HmdRect2_t&, const vr::HmdRect2_t&) override {}
		void SetRecommendedRenderTargetSize(uint32_t, uint32_t, uint32_t) override {}
	};

	class FakeContext : public vr::IVRDriverContext
	{
	public:
		FakeProperties properties;
		FakeHost host;
		std::atomic<bool> blockNextQuery{false};
		std::atomic<bool> queryBlocked{false};
		HANDLE releaseQuery = nullptr;

		__declspec(noinline) void* GetGenericInterface(const char* version, vr::EVRInitError* error) override
		{
			if (blockNextQuery.load() && blockNextQuery.exchange(false)) {
				queryBlocked.store(true);
				WaitForSingleObject(releaseQuery, 10000);
			}
			if (error) *error = vr::VRInitError_None;
			if (std::strcmp(version, vr::IVRServerDriverHost_Version) == 0) return &host;
			if (std::strcmp(version, vr::IVRProperties_Version) == 0) return &properties;
			return this;
		}
		__declspec(noinline) vr::DriverHandle_t GetDriverHandle() override { return 77; }
	};

	FakeContext g_context;
	vr::IVRDriverContext* volatile g_contextBase = &g_context;

	vr::EVRInitError InitContext()
	{
		VR_INIT_SERVER_DRIVER_CONTEXT(g_contextBase);
		return vr::VRInitError_None;
	}

	LONG WINAPI ExitOnCrash(EXCEPTION_POINTERS* info)
	{
		TerminateProcess(GetCurrentProcess(), info && info->ExceptionRecord ? info->ExceptionRecord->ExceptionCode : 0xDEAD);
		return EXCEPTION_EXECUTE_HANDLER;
	}

	void QuietCrashes()
	{
		SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
		SetUnhandledExceptionFilter(ExitOnCrash);
		_set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
	}

	int CleanupRaceChild()
	{
		QuietCrashes();
		const std::string name = UniqueName("cleanup");
		auto& shmem = g_provider.*Get(driver_access::ProviderShmem{});
		const int iterations = 100;
		uint64_t posesSeen = 0;
		std::array<double, iterations> cleanupMs{};
		for (int it = 0; it < iterations; ++it) {
			if (InitContext() != vr::VRInitError_None) return 2;
			spacecal::skeletal_hook::Init(&g_provider);
			spacecal::stick_hook::Init();
			if (!shmem.Create(name.c_str()) || !InstallHooks(g_contextBase)) return 3;
			OpenHooks(&g_provider);
			auto* host =
			    static_cast<vr::IVRServerDriverHost*>(g_contextBase->GetGenericInterface(vr::IVRServerDriverHost_Version, nullptr));
			if (!host) return 4;
			std::atomic<bool> stop{false};
			std::atomic<bool> started{false};
			std::thread poseThread([&] {
				const vr::DriverPose_t pose = InputPose();
				vr::IVRServerDriverHost* volatile target = host;
				target->TrackedDevicePoseUpdated(1, pose, sizeof pose);
				started.store(true);
				started.notify_one();
				while (!stop.load(std::memory_order_relaxed)) {
					target->TrackedDevicePoseUpdated(1, pose, sizeof pose);
				}
			});
			started.wait(false);
			const double cleanupStart = perf::QpcSeconds();
			g_provider.Cleanup();
			cleanupMs[it] = 1000.0 * (perf::QpcSeconds() - cleanupStart);
			stop.store(true);
			poseThread.join();
			posesSeen = g_context.host.poses;
		}
		std::sort(cleanupMs.begin(), cleanupMs.end());
		std::printf("cleanup race child: %d Init/Cleanup cycles, %llu poses, min %.3f ms, median %.3f ms, p95 %.3f ms, max %.3f ms\n",
		            iterations, (unsigned long long)posesSeen, cleanupMs.front(), (cleanupMs[49] + cleanupMs[50]) / 2.0, cleanupMs[94],
		            cleanupMs.back());
		return cleanupMs.back() < 5000.0 ? 0 : 5;
	}

	int LateHookInstallChild(bool closedBeforeEntry)
	{
		QuietCrashes();
		if (InitContext() != vr::VRInitError_None) return 2;
		if (!InstallHooks(g_contextBase)) return 3;
		OpenHooks(&g_provider);
		g_context.releaseQuery = CreateEventA(nullptr, TRUE, FALSE, nullptr);
		if (!g_context.releaseQuery) return 3;
		g_context.blockNextQuery.store(true);
		const uint64_t posesBefore = g_context.host.poses;
		std::atomic<vr::IVRServerDriverHost*> host{nullptr};
		if (closedBeforeEntry) spacecal::hook_gate::Close();
		std::thread late([&] {
			auto* found =
			    static_cast<vr::IVRServerDriverHost*>(g_contextBase->GetGenericInterface(vr::IVRServerDriverHost_Version, nullptr));
			host.store(found);
			if (!found) return;
			const vr::DriverPose_t pose = InputPose();
			found->TrackedDevicePoseUpdated(1, pose, sizeof pose);
		});
		const ULONGLONG deadline = GetTickCount64() + 10000;
		while (!g_context.queryBlocked.load() && GetTickCount64() < deadline)
			SwitchToThread();
		const bool blocked = g_context.queryBlocked.load();
		const bool drained = CloseAndDrainHooks() && spacecal::hook_gate::InFlight() == 0;
		const bool stillBlocked = host.load() == nullptr;
		SetEvent(g_context.releaseQuery);
		late.join();
		const uint64_t delivered = g_context.host.poses - posesBefore;
		CloseHandle(g_context.releaseQuery);
		std::printf("hook child: closed at entry=%d blocked=%d drained=%d host=%p delivered=%llu\n", (int)closedBeforeEntry,
		            (int)(blocked && stillBlocked), (int)drained, (void*)host.load(), (unsigned long long)delivered);
		return blocked && stillBlocked && drained && host.load() && delivered == 1 ? 0 : 7;
	}

	DWORD RunChild(const char* flag, DWORD timeoutMs)
	{
		char exe[MAX_PATH];
		GetModuleFileNameA(nullptr, exe, MAX_PATH);
		std::string cmd = std::string("\"") + exe + "\" " + flag;
		STARTUPINFOA si{};
		si.cb = sizeof si;
		SECURITY_ATTRIBUTES security{sizeof(SECURITY_ATTRIBUTES), nullptr, TRUE};
		HANDLE reader = nullptr, writer = nullptr;
		if (!CreatePipe(&reader, &writer, &security, 4096)) return 0xFFFFFFFF;
		SetHandleInformation(reader, HANDLE_FLAG_INHERIT, 0);
		si.dwFlags = STARTF_USESTDHANDLES;
		si.hStdInput = GetStdHandle(STD_INPUT_HANDLE);
		si.hStdOutput = writer;
		si.hStdError = writer;
		PROCESS_INFORMATION pi{};
		const BOOL started = CreateProcessA(nullptr, cmd.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi);
		CloseHandle(writer);
		DWORD code = 0xFFFFFFFE;
		if (!started)
			code = 0xFFFFFFFF;
		else if (WaitForSingleObject(pi.hProcess, timeoutMs) == WAIT_OBJECT_0)
			GetExitCodeProcess(pi.hProcess, &code);
		else
			TerminateProcess(pi.hProcess, 0xFFFFFFFD);
		char output[4096];
		DWORD available = 0, length = 0;
		while (PeekNamedPipe(reader, nullptr, 0, nullptr, &available, nullptr) && available &&
		       ReadFile(reader, output, std::min(available, static_cast<DWORD>(sizeof(output))), &length, nullptr))
			std::fwrite(output, 1, length, stdout);
		CloseHandle(reader);
		if (started) {
			CloseHandle(pi.hThread);
			CloseHandle(pi.hProcess);
		}
		return code;
	}

	void TestCleanupRace()
	{
		const DWORD code = RunChild("--cleanup-race-child", 180000);
		const bool crashed = (code & 0xF0000000) == 0xC0000000;
		std::printf("INFO cleanup race child exit code 0x%08lX%s\n", (unsigned long)code,
		            crashed ? "  <-- Cleanup() faulted with a pose update in flight" : "");
		PERF_CHECK(code == 0);
	}

	void TestLateHookInstallDuringTeardown()
	{
		for (const char* flag : {"--late-hook-child", "--closed-hook-child"}) {
			const DWORD code = RunChild(flag, 60000);
			std::printf("INFO %s exit code 0x%08lX\n", flag, (unsigned long)code);
			PERF_CHECK(code == 0);
		}
	}

	bool WriteFileOfSize(const std::string& path, size_t bytes)
	{
		FILE* f = std::fopen(path.c_str(), "wb");
		if (!f) return false;
		const std::vector<char> block(64 * 1024, 'x');
		for (size_t written = 0; written < bytes; written += block.size())
			std::fwrite(block.data(), 1, std::min(block.size(), bytes - written), f);
		std::fclose(f);
		return true;
	}

	int64_t FileSize(const std::string& path)
	{
		WIN32_FILE_ATTRIBUTE_DATA info;
		if (!GetFileAttributesExA(path.c_str(), GetFileExInfoStandard, &info)) return -1;
		return ((int64_t)info.nFileSizeHigh << 32) | info.nFileSizeLow;
	}

	void OpenAndCloseDriverLog()
	{
		OpenLogFile();
		CloseLogFile();
	}

	void TestLogRotation()
	{
		char tempDir[MAX_PATH];
		char previousDir[MAX_PATH];
		GetTempPathA(MAX_PATH, tempDir);
		GetCurrentDirectoryA(MAX_PATH, previousDir);
		const std::string dir = std::string(tempDir) + UniqueName("logrotation");
		PERF_CHECK(CreateDirectoryA(dir.c_str(), nullptr) != 0);
		PERF_CHECK(SetCurrentDirectoryA(dir.c_str()) != 0);
		const std::string logPath = dir + "\\space_calibrator_driver.log";
		const std::string oldPath = dir + "\\space_calibrator_driver.old.log";
		const int64_t cap = 8ll * 1024 * 1024;
		FILE* const savedLog = LogFile;

		PERF_CHECK(WriteFileOfSize(logPath, (size_t)cap));
		OpenAndCloseDriverLog();
		PERF_CHECK(FileSize(logPath) == cap);
		PERF_CHECK(FileSize(oldPath) == -1);

		PERF_CHECK(WriteFileOfSize(oldPath, 100));
		PERF_CHECK(WriteFileOfSize(logPath, (size_t)cap + 1));
		OpenAndCloseDriverLog();
		PERF_CHECK(FileSize(oldPath) == cap + 1);
		PERF_CHECK(FileSize(logPath) == 0);

		LogFile = savedLog;
		SetCurrentDirectoryA(previousDir);
		DeleteFileA(logPath.c_str());
		DeleteFileA(oldPath.c_str());
		PERF_CHECK(RemoveDirectoryA(dir.c_str()) != 0);
	}

	static_assert(alignof(spacecal::hook_gate::detail::Shard) == 64 && sizeof(spacecal::hook_gate::detail::Shard) == 64);
	static_assert(alignof(spacecal::hook_gate::detail::SessionEpoch) == 64 && sizeof(spacecal::hook_gate::detail::SessionEpoch) == 64);

	void TestHookGateStripedDrain()
	{
		namespace hg = spacecal::hook_gate;
		hg::Reopen();
		constexpr int kThreads = 12;
		std::atomic<bool> stop{false};
		std::atomic<int> started{0};
		std::atomic<int> openInside{0};
		std::atomic<uint64_t> enters{0};
		std::vector<unsigned> shards((size_t)kThreads, 0u);
		std::vector<std::thread> workers;
		workers.reserve((size_t)kThreads);
		for (int i = 0; i < kThreads; ++i) {
			workers.emplace_back([&, i] {
				shards[(size_t)i] = hg::detail::ShardIndex();
				started.fetch_add(1);
				while (!stop.load(std::memory_order_relaxed)) {
					hg::Scope scope;
					if (scope.Open()) {
						openInside.fetch_add(1);
						enters.fetch_add(1, std::memory_order_relaxed);
						YieldProcessor();
						openInside.fetch_sub(1);
					}
					else {
						Sleep(0);
					}
				}
			});
		}
		while (started.load() < kThreads)
			Sleep(1);
		Sleep(30);
		PERF_CHECK(enters.load() > 0);

		hg::Close();
		stop.store(true);
		PERF_CHECK(hg::Drain(2000));
		for (int i = 0; i < 20; ++i) {
			PERF_CHECK(openInside.load() == 0);
			Sleep(1);
		}
		for (auto& worker : workers)
			worker.join();
		PERF_CHECK(hg::InFlight() == 0);

		std::vector<unsigned> distinct = shards;
		std::sort(distinct.begin(), distinct.end());
		distinct.erase(std::unique(distinct.begin(), distinct.end()), distinct.end());
		PERF_CHECK(distinct.size() >= 2);
		PERF_CHECK(distinct.back() < hg::detail::kShardCount);

		{
			hg::Scope closed;
			PERF_CHECK(!closed.Open());
			PERF_CHECK(hg::InFlight() == 0);
			PERF_CHECK(hg::Drain(0));
		}
		hg::Reopen();
		{
			hg::Scope reopened;
			PERF_CHECK(reopened.Open());
			PERF_CHECK(hg::InFlight() == 1);
		}
		PERF_CHECK(hg::InFlight() == 0);
		{
			const hg::Invocation oldSession;
			hg::Close();
			hg::Reopen();
			const hg::Invocation nested;
			const hg::Scope access(nested.Session());
			PERF_CHECK(nested.Session() == oldSession.Session() && !access.Open());
		}
	}

	std::string ReadTextFile(const std::string& path)
	{
		std::ifstream in(path, std::ios::binary);
		return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
	}

	void TestLogConcurrentWritesAndClose()
	{
		char tempDir[MAX_PATH];
		char previousDir[MAX_PATH];
		GetTempPathA(MAX_PATH, tempDir);
		GetCurrentDirectoryA(MAX_PATH, previousDir);
		const std::string dir = std::string(tempDir) + UniqueName("logconcurrent");
		PERF_CHECK(CreateDirectoryA(dir.c_str(), nullptr) != 0);
		PERF_CHECK(SetCurrentDirectoryA(dir.c_str()) != 0);
		const std::string logPath = dir + "\\space_calibrator_driver.log";
		FILE* const savedLog = LogFile;

		OpenLogFile();
		constexpr int kWriters = 6;
		std::atomic<bool> stop{false};
		std::atomic<uint64_t> written{0};
		std::vector<std::thread> writers;
		writers.reserve((size_t)kWriters);
		for (int id = 0; id < kWriters; ++id) {
			writers.emplace_back([&, id] {
				uint64_t n = 0;
				while (!stop.load(std::memory_order_relaxed)) {
					LOG("writer %d line %llu payload abcdefghijklmnopqrstuvwxyz0123456789", id, (unsigned long long)n++);
					written.fetch_add(1, std::memory_order_relaxed);
					Sleep(1);
				}
			});
		}
		for (int cycle = 0; cycle < 25; ++cycle) {
			Sleep(2);
			CloseLogFile();
			OpenLogFile();
		}
		stop.store(true);
		for (auto& writer : writers)
			writer.join();
		CloseLogFile();
		PERF_CHECK(LogFile == stderr);

		const std::string text = ReadTextFile(logPath);
		size_t pos = 0;
		uint64_t whole = 0;
		bool wellFormed = true;
		while (pos < text.size()) {
			const size_t newline = text.find('\n', pos);
			if (newline == std::string::npos) {
				wellFormed = false;
				break;
			}
			const std::string line = text.substr(pos, newline - pos);
			if (line.size() < 12 || line[0] != '[' || line[9] != ']' || line.find(" writer ") == std::string::npos ||
			    line.find(" payload abcdefghijklmnopqrstuvwxyz0123456789") == std::string::npos) {
				wellFormed = false;
			}
			++whole;
			pos = newline + 1;
		}
		PERF_CHECK(wellFormed);
		PERF_CHECK(whole > 0);
		PERF_CHECK(whole <= written.load());

		LogFile = savedLog;
		SetCurrentDirectoryA(previousDir);
		DeleteFileA(logPath.c_str());
		RemoveDirectoryA(dir.c_str());
	}

	void TestLogRotatesMidSession()
	{
		char tempDir[MAX_PATH];
		char previousDir[MAX_PATH];
		GetTempPathA(MAX_PATH, tempDir);
		GetCurrentDirectoryA(MAX_PATH, previousDir);
		const std::string dir = std::string(tempDir) + UniqueName("logmidrotation");
		PERF_CHECK(CreateDirectoryA(dir.c_str(), nullptr) != 0);
		PERF_CHECK(SetCurrentDirectoryA(dir.c_str()) != 0);
		const std::string logPath = dir + "\\space_calibrator_driver.log";
		const std::string oldPath = dir + "\\space_calibrator_driver.old.log";
		const int64_t cap = 8ll * 1024 * 1024;
		FILE* const savedLog = LogFile;

		OpenLogFile();
		const std::string filler(900, 'x');
		for (int i = 0; i < 10000; ++i)
			LOG("filler %d %s", i, filler.c_str());
		Sleep(1100);
		LOG("%s", "rotation trigger");
		LOG("%s", "tail marker");
		CloseLogFile();

		PERF_CHECK(FileSize(oldPath) > cap);
		const int64_t liveSize = FileSize(logPath);
		PERF_CHECK(liveSize >= 0 && liveSize < cap);
		PERF_CHECK(ReadTextFile(logPath).find("tail marker") != std::string::npos);

		LogFile = savedLog;
		SetCurrentDirectoryA(previousDir);
		DeleteFileA(logPath.c_str());
		DeleteFileA(oldPath.c_str());
		RemoveDirectoryA(dir.c_str());
	}

	void TestGetGenericInterfaceAllocs()
	{
		PERF_CHECK(InitContext() == vr::VRInitError_None);
		PERF_CHECK(InstallHooks(g_contextBase));
		OpenHooks(&g_provider);
		PERF_CHECK(perf::InstallHeapMeter());
		g_contextBase->GetGenericInterface(vr::IVRServerDriverHost_Version, nullptr);
		const auto heap = perf::MeasureHeap([&] {
			for (int i = 0; i < 1000; ++i)
				g_contextBase->GetGenericInterface(vr::IVRServerDriverHost_Version, nullptr);
		});
		perf::Report("GetGenericInterface detour: heap allocations per 1000 calls", (double)heap.allocations, "allocs");
		PERF_CHECK(heap.allocations == 0);
		const double ns = 1e9 * perf::BestSecondsPerOp(
		                            5, 20000, [&](int) { g_contextBase->GetGenericInterface(vr::IVRServerDriverHost_Version, nullptr); });
		perf::Report("GetGenericInterface detour (ns/call)", ns, "ns");
		perf::RemoveHeapMeter();
		g_provider.Cleanup();
	}

	void TestWorkerStartupFailureCanRetry()
	{
		auto& server = g_provider.*Get(driver_access::ProviderServer{});
		auto& startWorker = server.*Get(driver_access::WorkerStarter{});
		const auto original = startWorker;
		startWorker = [](IPCServer*, HANDLE, bool) -> std::thread {
			throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
		};
		const auto failed = g_provider.Init(g_contextBase);
		startWorker = original;
		PERF_CHECK(failed == vr::VRInitError_Driver_Failed);
		if (failed == vr::VRInitError_None) g_provider.Cleanup();
		PERF_CHECK(!WaitNamedPipeA(OPENVR_SPACECALIBRATOR_PIPE_NAME, 1) && GetLastError() == ERROR_FILE_NOT_FOUND);
		protocol::DriverPoseShmem ring;
		PERF_CHECK(ring.Create(OPENVR_SPACECALIBRATOR_SHMEM_NAME));
		ring.Close();

		const auto started = g_provider.Init(g_contextBase);
		PERF_CHECK(started == vr::VRInitError_None);
		if (started != vr::VRInitError_None) return;
		PERF_CHECK(WaitNamedPipeA(OPENVR_SPACECALIBRATOR_PIPE_NAME, 50));
		ring.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);
		vr::IVRServerDriverHost* volatile host = &g_context.host;
		host->TrackedDevicePoseUpdated(1, InputPose(), sizeof(vr::DriverPose_t));
		size_t samples = 0;
		ring.ReadNewPoses([&](const auto& pose) {
			PERF_CHECK(pose.deviceId == 1);
			++samples;
		});
		PERF_CHECK(samples == 1);
		std::printf("Worker startup failure released the pipe and writer claim; retry published %zu pose(s)\n", samples);
		g_provider.Cleanup();
	}

	void TestSeqlockConcurrentStress()
	{
		struct OddSizedPayload
		{
			uint32_t a = 0x11223344u;
			uint32_t b = 0x88776655u;
			uint8_t tail[3] = {1, 2, 3};
		};
		static_assert(sizeof(OddSizedPayload) % sizeof(uint64_t) != 0);

		spacecal::Seqlock<OddSizedPayload> oddLock;
		OddSizedPayload initial{};
		initial.a = 0;
		PERF_CHECK(spacecal::ReadSeqlockConsistent(oddLock, initial));
		PERF_CHECK(initial.a == 0x11223344u && initial.b == 0x88776655u && initial.tail[0] == 1 && initial.tail[2] == 3);

		struct CoherentPayload
		{
			uint64_t words[8] = {};
			uint8_t tag = 0;
		};
		spacecal::Seqlock<CoherentPayload> lock;
		std::atomic<bool> stop{false};
		std::atomic<uint64_t> torn{0}, reads{0};
		std::thread writer([&] {
			uint64_t seq = 1;
			while (!stop.load(std::memory_order_relaxed)) {
				CoherentPayload p{};
				for (uint64_t& w : p.words)
					w = seq;
				p.tag = static_cast<uint8_t>(seq & 0xFFu);
				lock.Write(p);
				++seq;
			}
		});
		constexpr int kReaders = 4;
		std::vector<std::thread> readers;
		readers.reserve(kReaders);
		for (int r = 0; r < kReaders; ++r) {
			readers.emplace_back([&, r] {
				uint32_t seen = UINT32_MAX;
				uint64_t prev = 0;
				uint64_t localReads = 0;
				for (int i = 0; i < 250000; ++i) {
					CoherentPayload out{};
					const bool got = (r & 1) ? lock.ReadIfChanged(out, seen) : spacecal::ReadSeqlockConsistent(lock, out);
					if (!got) continue;
					++localReads;
					const uint64_t expected = out.words[0];
					bool ok = out.tag == static_cast<uint8_t>(expected & 0xFFu) && expected >= prev;
					for (uint64_t w : out.words)
						ok = ok && (w == expected);
					if (!ok) torn.fetch_add(1, std::memory_order_relaxed);
					prev = expected;
				}
				reads.fetch_add(localReads, std::memory_order_relaxed);
			});
		}
		for (auto& t : readers)
			t.join();
		stop.store(true, std::memory_order_relaxed);
		writer.join();
		PERF_CHECK(torn.load() == 0);
		PERF_CHECK(reads.load() > 0);
	}

	void TestTrackerSnapshotRingConcurrentWrap()
	{
		using Snapshot = ServerTrackedDeviceProvider::TrackerSnapshot;
		using Ring = ServerTrackedDeviceProvider::TrackerSnapshotRing;
		constexpr uint32_t kRingSize = static_cast<uint32_t>(ServerTrackedDeviceProvider::kTrackerSnapshotRingSize);

		{
			Ring ring;
			for (uint32_t seq = 1; seq <= kRingSize + 4; ++seq) {
				Snapshot snap;
				snap.qpc = static_cast<int64_t>(seq);
				snap.poseSeconds = static_cast<double>(seq) * 0.001;
				snap.pos[0] = snap.pos[1] = snap.pos[2] = static_cast<double>(seq);
				snap.healthy = 1;
				snap.calibrated = 1;
				ring.Write(snap);
			}
			uint32_t seen = UINT32_MAX;
			uint32_t count = 0;
			int64_t prevQpc = 0;
			ring.Drain(seen, [&](const Snapshot& sample) {
				++count;
				PERF_CHECK(sample.qpc > prevQpc);
				PERF_CHECK(sample.pos[0] == static_cast<double>(sample.qpc) && sample.pos[1] == sample.pos[0] &&
				           sample.pos[2] == sample.pos[0]);
				prevQpc = sample.qpc;
			});
			PERF_CHECK(count == kRingSize - 1);
			PERF_CHECK(prevQpc == static_cast<int64_t>(kRingSize + 4));
		}

		Ring ring;
		std::atomic<bool> done{false};
		constexpr uint32_t kTotalWrites = 200000;
		constexpr uint32_t kBurst = kRingSize * 2;
		std::thread writer([&] {
			for (uint32_t seq = 1; seq <= kTotalWrites; ++seq) {
				Snapshot snap;
				snap.qpc = static_cast<int64_t>(seq);
				snap.poseSeconds = static_cast<double>(seq) * 0.001;
				snap.pos[0] = snap.pos[1] = snap.pos[2] = static_cast<double>(seq);
				snap.rot[0] = 1.0;
				snap.rot[1] = snap.rot[2] = snap.rot[3] = static_cast<double>(seq) * 1e-6;
				snap.healthy = 1;
				snap.calibrated = 1;
				ring.Write(snap);
				if (seq % kBurst == 0) _mm_pause();
			}
			done.store(true, std::memory_order_release);
		});

		uint32_t seen = UINT32_MAX;
		uint64_t delivered = 0;
		uint64_t torn = 0;
		uint64_t regressed = 0;
		double lastPoseSeconds = -1.0;
		int64_t lastQpc = 0;
		const auto drain = [&] {
			ring.Drain(seen, [&](const Snapshot& sample) {
				++delivered;
				const double expected = static_cast<double>(sample.qpc);
				const double expectedRot = expected * 1e-6;
				if (sample.qpc <= 0 || sample.pos[0] != expected || sample.pos[1] != expected || sample.pos[2] != expected ||
				    sample.rot[0] != 1.0 || sample.rot[1] != expectedRot || sample.rot[2] != expectedRot || sample.rot[3] != expectedRot ||
				    sample.poseSeconds != expected * 0.001 || sample.healthy != 1 || sample.calibrated != 1) {
					++torn;
				}
				if (sample.poseSeconds < lastPoseSeconds || sample.qpc <= lastQpc) ++regressed;
				lastPoseSeconds = sample.poseSeconds;
				lastQpc = sample.qpc;
			});
		};
		while (!done.load(std::memory_order_acquire)) {
			drain();
			for (int spin = 0; spin < 32; ++spin)
				_mm_pause();
		}
		writer.join();
		drain();
		PERF_CHECK(delivered > 0);
		PERF_CHECK(torn == 0);
		PERF_CHECK(regressed == 0);
	}

	void TestIPCServerStopWithPendingClientIO()
	{
		auto localProvider = std::make_unique<ServerTrackedDeviceProvider>();
		auto& server = (*localProvider).*Get(driver_access::ProviderServer{});
		for (int cycle = 0; cycle < 20; ++cycle) {
			PERF_CHECK(server.Run());
			HANDLE client = INVALID_HANDLE_VALUE;
			const ULONGLONG deadline = GetTickCount64() + 2000;
			while (GetTickCount64() < deadline) {
				client = CreateFileA(OPENVR_SPACECALIBRATOR_PIPE_NAME, GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
				if (client != INVALID_HANDLE_VALUE) break;
				Sleep(5);
			}
			PERF_CHECK(client != INVALID_HANDLE_VALUE);
			Sleep(5);
			server.Stop();
			if (client != INVALID_HANDLE_VALUE) {
				protocol::Request req(protocol::RequestHandshake);
				protocol::Response resp{};
				DWORD bytes = 0;
				PERF_CHECK(!TransactNamedPipe(client, &req, sizeof(req), &resp, sizeof(resp), &bytes, nullptr));
				CloseHandle(client);
			}
		}
	}

}

int main(int argc, char** argv)
{
	const std::string logPath = std::string(std::getenv("TEMP") ? std::getenv("TEMP") : ".") + "\\spacecal_driver_race_tests_" +
	                            std::to_string(GetCurrentProcessId()) + ".log";
	FILE* log = std::fopen(logPath.c_str(), "w");
	LogFile = log ? log : stdout;

	int rc = 0;
	if (argc > 1 && std::strcmp(argv[1], "--cleanup-race-child") == 0) {
		rc = CleanupRaceChild();
	}
	else if (argc > 1 && std::strcmp(argv[1], "--late-hook-child") == 0) {
		rc = LateHookInstallChild(false);
	}
	else if (argc > 1 && std::strcmp(argv[1], "--closed-hook-child") == 0) {
		rc = LateHookInstallChild(true);
	}
	else {
		SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
		TestRingFirstLap();
		TestRingMultiWriter();
		TestRingReaderResumesAfterOverrun();
		TestRingSnapshotSurvivesConcurrentWrap();
		TestRingHasOneWriterWhileReadersStayConnected();
		TestTransformRace();
		TestMailboxPrototype();
		TestSeqlockConcurrentStress();
		TestTrackerSnapshotRingConcurrentWrap();
		TestIPCServerStopWithPendingClientIO();
		TestGetGenericInterfaceAllocs();
		TestWorkerStartupFailureCanRetry();
		TestLogRotation();
		TestHookGateStripedDrain();
		TestLogConcurrentWritesAndClose();
		TestLogRotatesMidSession();
		TestLateHookInstallDuringTeardown();
		TestCleanupRace();
		rc = perf::Finish("driver_race_tests");
	}

	LogFile = stdout;
	if (log) std::fclose(log);
	DeleteFileA(logPath.c_str());
	return rc;
}
