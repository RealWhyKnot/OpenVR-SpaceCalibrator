#include "driver_test_fixtures.h"
#include "Hooking.h"

#include <algorithm>
#include <array>
#include <bit>
#include <type_traits>
#include <utility>

namespace driver_test {

	namespace {

		class CollisionContext : public SessionContext
		{
		public:
			using SessionContext::SessionContext;
			void* legacyHost = nullptr;
			void* extendedInput = nullptr;

			void* GetGenericInterface(const char* version, vr::EVRInitError* error) override
			{
				if (error) *error = vr::VRInitError_None;
				if (std::strcmp(version, "IVRServerDriverHost_005") == 0) return legacyHost;
				if (std::strcmp(version, "IVRDriverInput_004") == 0) return extendedInput;
				if (std::strcmp(version, "IVRDriverInput_002") == 0) return nullptr;
				return SessionContext::GetGenericInterface(version, error);
			}
		};

		class UnqueriedHost : public PoseHost
		{
			void TrackedDevicePoseUpdated(uint32_t device, const vr::DriverPose_t& pose, uint32_t size) override
			{
				lastSize = size;
				PoseHost::TrackedDevicePoseUpdated(device, pose, size);
			}
			uint32_t lastSize = 0;
		};

		struct FoldedContext
		{
			void** table;
			CollisionContext* destination;

			__declspec(noinline) static void* Query(FoldedContext* self, const char* version, vr::EVRInitError* error)
			{
				return self->destination->CollisionContext::GetGenericInterface(version, error);
			}

			static vr::DriverHandle_t DriverHandle(FoldedContext* self) { return self->destination->GetDriverHandle(); }
		};

		template <size_t Slot> size_t UnusedMethod()
		{
			return Slot;
		}

		template <size_t... Slot> auto UnusedSlots(std::index_sequence<Slot...>)
		{
			return std::array{reinterpret_cast<void*>(&UnusedMethod<Slot>)...};
		}

		unsigned ReadPoseCount(protocol::DriverPoseShmem& ring)
		{
			unsigned count = 0;
			ring.ReadNewPoses([&](const auto&) { ++count; });
			return count;
		}

		struct FoldedSlot
		{
			using Receiver = vr::EVRInputError (*)(void*, uint64_t, uintptr_t, uint64_t);
			void** table;
			void* destination;
			Receiver receive;

			__declspec(noinline) static vr::EVRInputError Forward(FoldedSlot* self, uint64_t id, uintptr_t value, uint64_t argument)
			{
				return self->receive(self->destination, id, value, argument);
			}
		};

		struct BooleanInput
		{
			void** table;
			vr::VRInputComponentHandle_t handle = 0;
			bool value = false;
			double offset = 0.0;
			unsigned calls = 0;

			__declspec(noinline) static vr::EVRInputError UpdateBooleanComponent(BooleanInput* self, vr::VRInputComponentHandle_t handle,
			                                                                     bool value, double offset)
			{
				self->handle = handle;
				self->value = value;
				self->offset = offset;
				++self->calls;
				return vr::VRInputError_InvalidHandle;
			}
		};

		class GuardedPoseHost : public PoseHost
		{
		public:
			unsigned invalidCalls = 0;

			static vr::EVRInputError Receive(void* destination, uint64_t device, uintptr_t pose, uint64_t size)
			{
				auto* host = static_cast<GuardedPoseHost*>(destination);
				if (pose < 0x10000) {
					++host->invalidCalls;
					return vr::VRInputError_InvalidParam;
				}
				host->PoseHost::TrackedDevicePoseUpdated(static_cast<uint32_t>(device), *reinterpret_cast<const vr::DriverPose_t*>(pose),
				                                         static_cast<uint32_t>(size));
				return vr::VRInputError_None;
			}
		};

		struct BindingTestObject
		{
			void** table;
		};

		template <size_t Value> size_t BindingTestMethod(BindingTestObject*)
		{
			return Value;
		}

		template <bool FailRestore>
		size_t ForwardBindingTestMethod(spacecal::hook_gate::Epoch, size_t (*original)(BindingTestObject*), BindingTestObject* object)
		{
			return original(object);
		}

		template <size_t... Value> auto BindingTestMethods(std::index_sequence<Value...>)
		{
			return std::array{reinterpret_cast<void*>(&BindingTestMethod<Value>)...};
		}

		void** failureSlot = nullptr;
		DWORD failureProtection = 0;
		bool protectionFailed = false;

		BOOL WINAPI FailSlotProtection(LPVOID address, SIZE_T length, DWORD protection, PDWORD previous)
		{
			if (address == failureSlot && protection == failureProtection && !protectionFailed) {
				protectionFailed = true;
				SetLastError(ERROR_ACCESS_DENIED);
				return FALSE;
			}
			return VirtualProtect(address, length, protection, previous);
		}

		template <bool FailRestore> void TestBindingPoolRollback()
		{
			using namespace spacecal::method_hooks;
			constexpr auto handler = &ForwardBindingTestMethod<FailRestore>;
			constexpr auto capacity = MethodBinding<handler>::kTargetLimit;
			const auto originals = BindingTestMethods(std::make_index_sequence<capacity + 2>{});
			const auto release = [](void* address) {
				VirtualFree(address, 0, MEM_RELEASE);
			};
			std::unique_ptr<void, decltype(release)> page(
			    VirtualAlloc(nullptr, 2 * sizeof(void*), MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE), release);
			CHECK(page);
			if (!page) return;
			auto* table = static_cast<void**>(page.get());
			BindingTestObject object{table};
			std::array patches{Method<0, handler>, Method<1, handler>};
			std::array installedTable{originals.back()};
			BindingTestObject installed{installedTable.data()};
			CHECK(Install(&installed, 1, {Method<0, handler>}));
			const auto installedDetour = installedTable[0];
			failureSlot = table + 1;
			failureProtection = FailRestore ? PAGE_READONLY : PAGE_READWRITE;
			for (size_t index = 0; index <= capacity; ++index) {
				table[0] = originals.back();
				table[1] = originals[index];
				DWORD previous = 0;
				if (!VirtualProtect(table, 2 * sizeof(void*), PAGE_READONLY, &previous)) {
					CHECK(false);
					return;
				}
				protectionFailed = false;
				CHECK(!Install(&object, 2, patches, &FailSlotProtection));
				CHECK(protectionFailed);
				CHECK(table[0] == originals.back() && table[1] == originals[index]);
				MEMORY_BASIC_INFORMATION protection{};
				CHECK(VirtualQuery(table, &protection, sizeof(protection)) && protection.Protect == PAGE_READONLY);
				if (!VirtualProtect(table, 2 * sizeof(void*), PAGE_READWRITE, &previous)) {
					CHECK(false);
					return;
				}
				if (!protectionFailed) return;
			}
			failureSlot = nullptr;

			std::array<void*, capacity> successfulTable{};
			std::copy_n(originals.begin(), capacity, successfulTable.begin());
			for (size_t index = 0; index < capacity - 1; ++index) {
				BindingTestObject target{successfulTable.data() + index};
				CHECK(Install(&target, 1, {Method<0, handler>}));
				CHECK(target.table[0] != originals[index]);
				CHECK(reinterpret_cast<typename MethodBinding<handler>::Method>(target.table[0])(&target) == index);
			}
			BindingTestObject extra{&successfulTable.back()};
			CHECK(!Install(&extra, 1, {Method<0, handler>}));
			CHECK(extra.table[0] == originals[capacity - 1]);
			CHECK(installedTable[0] == installedDetour);
			CHECK(reinterpret_cast<typename MethodBinding<handler>::Method>(installedDetour)(&installed) == capacity + 1);
		}

		void TestInputTableRollback(FoldedContext& driverContext)
		{
			const auto original = UnusedSlots(std::make_index_sequence<9>{});
			constexpr size_t split = 6;
			SYSTEM_INFO system{};
			GetSystemInfo(&system);
			const size_t granularity = system.dwAllocationGranularity;
			const TestPipe mapping(CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, system.dwPageSize, nullptr),
			                       CloseHandle);
			const auto unmap = [](void* view) {
				UnmapViewOfFile(view);
			};
			std::unique_ptr<void, decltype(unmap)> writer(MapViewOfFile(mapping.get(), FILE_MAP_WRITE, 0, 0, 0), unmap);
			CHECK(writer);
			if (!writer) return;
			std::copy(original.begin() + split, original.end(), static_cast<void**>(writer.get()));

			auto* reserved = static_cast<std::byte*>(VirtualAlloc(nullptr, granularity * 2, MEM_RESERVE, PAGE_NOACCESS));
			CHECK(reserved);
			if (!reserved) return;
			auto* secondPage = reserved + granularity;
			const auto released = VirtualFree(reserved, 0, MEM_RELEASE);
			CHECK(released);
			if (!released) return;
			std::unique_ptr<void, decltype(unmap)> reader(MapViewOfFileEx(mapping.get(), FILE_MAP_READ, 0, 0, 0, secondPage), unmap);
			const auto release = [](void* address) {
				VirtualFree(address, 0, MEM_RELEASE);
			};
			std::unique_ptr<void, decltype(release)> firstPage(
			    VirtualAlloc(reserved, granularity, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE), release);
			CHECK(reader && firstPage);
			if (!reader || !firstPage) return;
			auto* table = reinterpret_cast<void**>(secondPage - split * sizeof(void*));
			std::copy_n(original.begin(), split, table);
			DWORD previous = 0;
			const auto protectedFirst = VirtualProtect(table, split * sizeof(void*), PAGE_READONLY, &previous);
			CHECK(protectedFirst);
			if (!protectedFirst) return;
			const auto writableSecond = VirtualProtect(secondPage, sizeof(void*), PAGE_READWRITE, &previous);
			CHECK(!writableSecond);
			if (writableSecond) return;

			auto& input = driverContext.destination->extendedInput;
			void* const existing = std::exchange(input, &table);
			using Query = void* (*)(FoldedContext*, const char*, vr::EVRInitError*);
			const auto query = reinterpret_cast<Query>(driverContext.table[0]);
			CHECK(query(&driverContext, "IVRDriverInput_004", nullptr) == &table);
			input = existing;
			CHECK(std::equal(original.begin(), original.end(), table));
			MEMORY_BASIC_INFORMATION protection{};
			CHECK(VirtualQuery(table, &protection, sizeof(protection)) && protection.Protect == PAGE_READONLY);
		}
		size_t ForwardNonImageTestMethod(spacecal::hook_gate::Epoch, size_t (*original)(BindingTestObject*), BindingTestObject* object)
		{
			return original(object);
		}

		void TestNonImageExecutableTargetBinds()
		{
#if defined(_M_X64)
			using namespace spacecal::method_hooks;
			const auto release = [](void* address) {
				VirtualFree(address, 0, MEM_RELEASE);
			};
			std::unique_ptr<void, decltype(release)> codePage(VirtualAlloc(nullptr, 64, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE),
			                                                  release);
			CHECK(codePage != nullptr);
			if (!codePage) return;
			const uint8_t trampoline[] = {0xB8, 0x2A, 0x00, 0x00, 0x00, 0xC3};
			std::memcpy(codePage.get(), trampoline, sizeof(trampoline));
			FlushInstructionCache(GetCurrentProcess(), codePage.get(), sizeof(trampoline));

			std::array<void*, 1> vtable{codePage.get()};
			BindingTestObject obj{vtable.data()};
			CHECK(Install(&obj, 1, {Method<0, &ForwardNonImageTestMethod>}));
			CHECK(vtable[0] != codePage.get());
			const auto fn = reinterpret_cast<size_t (*)(BindingTestObject*)>(vtable[0]);
			CHECK(fn(&obj) == 42);
#endif
		}

		void TestOptionalInterfaceHookFailureAllowsStartup(vr::IServerTrackedDeviceProvider& provider)
		{
			PoseHost primary;
			std::array<void*, 9> badInputTable{};
			int nonExecutable = 0;
			badInputTable.fill(&nonExecutable);
			struct BrokenInput
			{
				void** table;
			} brokenInput{badInputTable.data()};

			CollisionContext context(&primary);
			context.extendedInput = &brokenInput;
			const auto query = reinterpret_cast<void*>(&FoldedContext::Query);
			const auto handleMethod = reinterpret_cast<void*>(&FoldedContext::DriverHandle);
			std::array<void*, 2> contextTable{query, handleMethod};
			FoldedContext driverContext{contextTable.data(), &context};

			const auto initResult = provider.Init(reinterpret_cast<vr::IVRDriverContext*>(&driverContext));
			CHECK(initResult == vr::VRInitError_None);
			if (initResult != vr::VRInitError_None) return;

			protocol::DriverPoseShmem ring;
			ring.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);
			ReadPoseCount(ring);
			FeedPose(&primary, 0.0, false);
			CHECK(primary.poses == 1 && ReadPoseCount(ring) == 1);
			provider.Cleanup();
		}
	}

	void TestFoldedInterfaceSlots(vr::IServerTrackedDeviceProvider& provider)
	{
		static_assert(sizeof(vr::DriverPose_t) == 0x118);
		struct BooleanCall
		{
			uint64_t handle = 0;
			uintptr_t value = 0;
			uint64_t offsetBits = 0;
			unsigned count = 0;
		} call;
		const auto shared = reinterpret_cast<void*>(&FoldedSlot::Forward);
		PoseHost primary;
		GuardedPoseHost legacy;
		std::array<void*, 8> hostTable{};
		std::copy_n(InterfaceTable(&legacy), hostTable.size(), hostTable.data());
		std::array<void*, 9> inputTable = UnusedSlots(std::make_index_sequence<9>{});
		hostTable[1] = inputTable[1] = shared;
		FoldedSlot legacyHost{hostTable.data(), &legacy, &GuardedPoseHost::Receive};
		FoldedSlot extendedInput{inputTable.data(), &call, [](void* destination, uint64_t handle, uintptr_t value, uint64_t offset) {
			                         auto& received = *static_cast<BooleanCall*>(destination);
			                         received = {handle, value, offset, received.count + 1};
			                         return vr::VRInputError_InvalidHandle;
		                         }};
		CollisionContext context(&primary);
		context.extendedInput = &extendedInput;
		const auto query = reinterpret_cast<void*>(&FoldedContext::Query);
		const auto handleMethod = reinterpret_cast<void*>(&FoldedContext::DriverHandle);
		std::array<void*, 2> contextTable{query, handleMethod}, unrelatedTable{query, handleMethod};
		FoldedContext driverContext{contextTable.data(), &context};
		UnqueriedHost otherHost;
		std::array<void*, 12> otherHostTable{};
		std::copy_n(InterfaceTable(&otherHost), otherHostTable.size(), otherHostTable.data());
		InterlockedExchangePointer(reinterpret_cast<void**>(&otherHost), otherHostTable.data());
		CollisionContext otherContext(&otherHost, 3);
		FoldedContext unrelated{unrelatedTable.data(), &otherContext};
		const auto rawPoseUpdate = InterfaceTable(&otherHost)[1];
		CHECK(InterfaceTable(&legacyHost) != InterfaceTable(&extendedInput));
		CHECK(InterfaceTable(&legacyHost)[1] == InterfaceTable(&extendedInput)[1]);

		const auto result = provider.Init(reinterpret_cast<vr::IVRDriverContext*>(&driverContext));
		CHECK(result == vr::VRInitError_None);
		if (result != vr::VRInitError_None) return;
		using Query = void* (*)(FoldedContext*, const char*, vr::EVRInitError*);
		const auto driverQuery = reinterpret_cast<Query>(contextTable[0]);
		CHECK(contextTable[0] != query && unrelatedTable[0] == query);
		CHECK(InterfaceTable(&otherHost)[1] == rawPoseUpdate);
		CHECK(reinterpret_cast<Query>(unrelatedTable[0])(&unrelated, vr::IVRServerDriverHost_Version, nullptr) == &otherHost);
		CHECK(InterfaceTable(&otherHost)[1] == rawPoseUpdate);
		protocol::DriverPoseShmem ring;
		ring.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);
		protocol::Request transform(protocol::RequestSetDeviceTransform);
		transform.setDeviceTransform = protocol::SetDeviceTransform(0, true, vr::HmdVector3d_t{{2, 0, 0}});
		CHECK(Send(transform).type == protocol::ResponseSuccess);

		using BooleanUpdate = vr::EVRInputError (*)(FoldedSlot*, vr::VRInputComponentHandle_t, uintptr_t, ...);
		constexpr vr::VRInputComponentHandle_t handle = 0xfedcba9876543210;
		constexpr uint64_t offsetBits = 0x118;
		const auto updateBoolean = reinterpret_cast<BooleanUpdate>(InterfaceTable(&extendedInput)[1]);
		context.legacyHost = &legacyHost;
		CHECK(driverQuery(&driverContext, "IVRServerDriverHost_005", nullptr) == &legacyHost);
		CHECK(updateBoolean(&extendedInput, handle, uintptr_t{true}, std::bit_cast<double>(offsetBits)) == vr::VRInputError_InvalidHandle);
		CHECK(call.count == 1 && call.handle == handle && call.value == 1 && call.offsetBits == offsetBits);
		CHECK(legacy.poses == 0 && ReadPoseCount(ring) == 0);
		CHECK(InterfaceTable(&legacyHost)[1] != shared && InterfaceTable(&extendedInput)[1] == shared);

		auto booleanTable = UnusedSlots(std::make_index_sequence<9>{});
		const auto originalBoolean = &BooleanInput::UpdateBooleanComponent;
		booleanTable[1] = reinterpret_cast<void*>(originalBoolean);
		BooleanInput booleanInput{booleanTable.data()};
		context.extendedInput = &booleanInput;
		CHECK(driverQuery(&driverContext, "IVRDriverInput_004", nullptr) == &booleanInput);
		using ExactBooleanUpdate = vr::EVRInputError (*)(BooleanInput*, vr::VRInputComponentHandle_t, bool, double);
		static_assert(std::is_same_v<ExactBooleanUpdate, decltype(&BooleanInput::UpdateBooleanComponent)>);
		const auto exactBooleanUpdate = reinterpret_cast<ExactBooleanUpdate>(InterfaceTable(&booleanInput)[1]);
		constexpr double offset = -0.123456789;
		CHECK(exactBooleanUpdate == originalBoolean);
		CHECK(exactBooleanUpdate(&booleanInput, handle, true, offset) == vr::VRInputError_InvalidHandle);
		CHECK(booleanInput.calls == 1 && booleanInput.handle == handle && booleanInput.value && booleanInput.offset == offset);
		CHECK(exactBooleanUpdate(&booleanInput, handle - 1, false, -offset) == vr::VRInputError_InvalidHandle);
		CHECK(booleanInput.calls == 2 && booleanInput.handle == handle - 1 && !booleanInput.value && booleanInput.offset == -offset);
		TestInputTableRollback(driverContext);
		TestBindingPoolRollback<false>();
		TestBindingPoolRollback<true>();

		using FoldedPoseUpdate = void (*)(FoldedSlot*, uint32_t, const vr::DriverPose_t*, uint32_t);
		const auto updatePose = reinterpret_cast<FoldedPoseUpdate>(InterfaceTable(&legacyHost)[1]);
		const auto sendInvalidPoses = [&] {
			updatePose(&legacyHost, 0, nullptr, sizeof(vr::DriverPose_t));
			updatePose(&legacyHost, 0, reinterpret_cast<const vr::DriverPose_t*>(1), sizeof(vr::DriverPose_t));
			CHECK(legacy.invalidCalls == 0 && ReadPoseCount(ring) == 0);
		};
		sendInvalidPoses();
		CHECK(legacy.poses == 0);
		const auto pose = TrackingPose();
		updatePose(&legacyHost, 0, &pose, sizeof(pose));
		CHECK(legacy.poses == 1 && legacy.lastOriginX == 2.0 && ReadPoseCount(ring) == 1);
		provider.Cleanup();
		sendInvalidPoses();
		CHECK(legacy.poses == 1);

		TestNonImageExecutableTargetBinds();
		TestOptionalInterfaceHookFailureAllowsStartup(provider);
	}

}
