#include "IPCServer.h"
#include "BuildId.h"
#include "DriverBuild.h"
#include "Logging.h"
#include "ServerTrackedDeviceProvider.h"
#include "StickHook.h"

#include <sddl.h>

#include <memory>
#include <string>
#include <vector>

namespace {

	constexpr DWORD kPipeRetryBackoffMs = 500;
	constexpr DWORD kMaxPipeInstances = 32;
	std::atomic<DWORD> g_lastLoggedPipeError{0};
	thread_local bool g_inCompletionCallback = false;

	struct LocalSecurityDescriptor
	{
		PSECURITY_DESCRIPTOR value = nullptr;
		~LocalSecurityDescriptor()
		{
			if (value) LocalFree(value);
		}
		LocalSecurityDescriptor() = default;
		LocalSecurityDescriptor(const LocalSecurityDescriptor&) = delete;
		LocalSecurityDescriptor& operator=(const LocalSecurityDescriptor&) = delete;
	};

	bool BuildCurrentUserPipeSecurityDescriptor(LocalSecurityDescriptor& out, DWORD& errorOut)
	{
		errorOut = ERROR_SUCCESS;
		HANDLE token = nullptr;
		if (!OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &token)) {
			errorOut = GetLastError();
			return false;
		}
		DWORD needed = 0;
		GetTokenInformation(token, TokenUser, nullptr, 0, &needed);
		if (needed == 0) {
			errorOut = GetLastError();
			CloseHandle(token);
			return false;
		}
		std::vector<unsigned char> buffer(needed);
		const BOOL ok = GetTokenInformation(token, TokenUser, buffer.data(), needed, &needed);
		const DWORD infoErr = ok ? ERROR_SUCCESS : GetLastError();
		CloseHandle(token);
		if (!ok) {
			errorOut = infoErr;
			return false;
		}
		LPWSTR sidString = nullptr;
		if (!ConvertSidToStringSidW(reinterpret_cast<const TOKEN_USER*>(buffer.data())->User.Sid, &sidString) || !sidString) {
			errorOut = GetLastError();
			return false;
		}
		const std::wstring sddl = L"D:P(A;;GA;;;" + std::wstring(sidString) + L")";
		LocalFree(sidString);
		if (!ConvertStringSecurityDescriptorToSecurityDescriptorW(sddl.c_str(), SDDL_REVISION_1, &out.value, nullptr) || !out.value) {
			errorOut = GetLastError();
			return false;
		}
		return true;
	}

	struct CompletionCallbackScope
	{
		bool previous;
		CompletionCallbackScope() : previous(g_inCompletionCallback) { g_inCompletionCallback = true; }
		~CompletionCallbackScope() { g_inCompletionCallback = previous; }
	};

	void CloseListener(HANDLE pipe, OVERLAPPED& overlap, bool connectPending)
	{
		if (connectPending) {
			CancelIoEx(pipe, &overlap);
			DWORD transferred = 0;
			GetOverlappedResult(pipe, &overlap, &transferred, TRUE);
		}
		CloseHandle(pipe);
	}

}

void IPCServer::HandleRequest(const protocol::Request& request, protocol::Response& response)
{
	try {
		switch (request.type) {
			case protocol::RequestHandshake:
				response.type = protocol::ResponseHandshake;
				response.protocol.version = protocol::Version;
				if (spacecal::WriteHandshakeBuildId(SPACECAL_BUILD_ID, response.protocol.buildId, sizeof response.protocol.buildId)) {
					response.protocol.buildMagic = protocol::BuildIdMagic;
				}
				break;

			case protocol::RequestSetDeviceTransform:
				response.type =
				    driver->SetDeviceTransform(request.setDeviceTransform) ? protocol::ResponseSuccess : protocol::ResponseInvalid;
				break;

			case protocol::RequestDebugOffset:
				driver->HandleApplyRandomOffset();
				response.type = protocol::ResponseSuccess;
				break;

			case protocol::RequestSetAlignmentSpeedParams:
				response.type = driver->HandleSetAlignmentSpeedParams(request.setAlignmentSpeedParams) ? protocol::ResponseSuccess
				                                                                                       : protocol::ResponseInvalid;
				break;

			case protocol::RequestSetSmoothingParams:
				driver->HandleSetSmoothingParams(request.setSmoothingParams);
				response.type = protocol::ResponseSuccess;
				break;

			case protocol::RequestGetSmoothingStats:
				driver->HandleGetSmoothingStats(request.getSmoothingStats, response.smoothingStats);
				response.type = protocol::ResponseSmoothingStats;
				break;

			case protocol::RequestSetFingerSmoothing:
				driver->SetFingerSmoothingConfig(request.setFingerSmoothing);
				response.type = protocol::ResponseSuccess;
				break;

			case protocol::RequestSetStickSmoothing:
				spacecal::stick_hook::SetConfig(request.setStickSmoothing);
				response.type = protocol::ResponseSuccess;
				break;

			case protocol::RequestSetHeadLock:
				response.type = driver->HandleSetHeadLock(request.setHeadLock) ? protocol::ResponseSuccess : protocol::ResponseInvalid;
				break;

			case protocol::RequestGetHeadLockStatus:
				response.type =
				    driver->HandleGetHeadLockStatus(response.headLockStatus) ? protocol::ResponseHeadLockStatus : protocol::ResponseInvalid;
				break;

			default:
				LOG("Invalid IPC request: %d", request.type);
				response.type = protocol::ResponseInvalid;
				break;
		}
	}
	catch (...) {
		response = protocol::Response(protocol::ResponseInvalid);
		static std::atomic<bool> logged{false};
		if (!logged.exchange(true)) {
			LOG("IPC request %d threw; answering ResponseInvalid", (int)request.type);
		}
	}
}

IPCServer::~IPCServer()
{
	Stop();
}

bool IPCServer::Run()
{
	if (mainThread.joinable()) return true;
	stop = false;
	connectEvent = CreateEvent(0, TRUE, FALSE, 0);
	if (!connectEvent) {
		LOG("CreateEvent failed in Run. Error: %lu", GetLastError());
		return false;
	}
	stopEvent = CreateEvent(0, TRUE, FALSE, 0);
	if (!stopEvent) {
		LOG("CreateEvent failed in Run. Error: %lu", GetLastError());
		Stop();
		return false;
	}
	connectOverlap = {};
	connectOverlap.hEvent = connectEvent;
	HANDLE firstPipe = INVALID_HANDLE_VALUE;
	bool connectPending = false;
	if (!CreateAndConnectInstance(connectOverlap, firstPipe, connectPending, true)) {
		Stop();
		return false;
	}
	try {
		mainThread = startWorker(this, firstPipe, connectPending);
	}
	catch (...) {
		LOG("%s", "IPC server thread could not start");
		CloseListener(firstPipe, connectOverlap, connectPending);
		Stop();
		return false;
	}
	return true;
}

void IPCServer::Stop()
{
	TRACE("IPCServer::Stop()");
	if (mainThread.joinable()) {
		stop = true;
		SetEvent(stopEvent);
		mainThread.join();
	}
	if (connectEvent) CloseHandle(connectEvent);
	connectEvent = nullptr;
	if (stopEvent) CloseHandle(stopEvent);
	stopEvent = nullptr;
	TRACE("IPCServer::Stop() finished");
}

IPCServer::PipeInstance* IPCServer::CreatePipeInstance(HANDLE pipe)
{
	auto pipeInst = std::make_unique<PipeInstance>();
	pipeInst->pipe = pipe;
	pipeInst->server = this;
	pipes.insert(pipeInst.get());
	return pipeInst.release();
}

void IPCServer::ClosePipeInstance(PipeInstance* pipeInst)
{
	if (headLockOwner == pipeInst) {
		headLockOwner = nullptr;
		if (!stop) driver->HandleSetHeadLock(protocol::DefaultHeadLockConfig());
	}
	if (!g_inCompletionCallback && (CancelIoEx(pipeInst->pipe, &pipeInst->overlap) || GetLastError() == ERROR_IO_PENDING)) {
		DWORD transferred = 0;
		GetOverlappedResult(pipeInst->pipe, &pipeInst->overlap, &transferred, TRUE);
	}
	DisconnectNamedPipe(pipeInst->pipe);
	CloseHandle(pipeInst->pipe);
	pipes.erase(pipeInst);
	delete pipeInst;
}

void IPCServer::RunThread(IPCServer* _this, HANDLE nextPipe, bool connectPending)
{
	HANDLE connectEvent = _this->connectEvent;
	HANDLE stopEvent = _this->stopEvent;

	auto& connectOverlap = _this->connectOverlap;
	ULONGLONG retryAtMs = 0;

	while (!_this->stop) {
		if (nextPipe == INVALID_HANDLE_VALUE && GetTickCount64() >= retryAtMs) {
			if (!CreateAndConnectInstance(connectOverlap, nextPipe, connectPending)) {
				retryAtMs = GetTickCount64() + kPipeRetryBackoffMs;
			}
		}

		const bool waitingForClient = nextPipe != INVALID_HANDLE_VALUE;
		const HANDLE handles[2] = {stopEvent, connectEvent};
		DWORD timeout = INFINITE;
		if (!waitingForClient) {
			const ULONGLONG nowMs = GetTickCount64();
			timeout = retryAtMs > nowMs ? (DWORD)(retryAtMs - nowMs) : 0;
		}
		const DWORD wait = WaitForMultipleObjectsEx(waitingForClient ? 2 : 1, handles, FALSE, timeout, TRUE);

		if (_this->stop || wait == WAIT_OBJECT_0) {
			break;
		}
		else if (wait == WAIT_OBJECT_0 + 1) {
			if (connectPending) {
				DWORD bytesConnect;
				BOOL success = GetOverlappedResult(nextPipe, &connectOverlap, &bytesConnect, FALSE);
				if (!success) {
					const DWORD err = GetLastError();
					if (!_this->stop && err != ERROR_OPERATION_ABORTED) {
						LOG("GetOverlappedResult failed in RunThread. Error: %lu", err);
					}
					CloseListener(nextPipe, connectOverlap, connectPending);
					nextPipe = INVALID_HANDLE_VALUE;
					ResetEvent(connectEvent);
					if (_this->stop) break;
					retryAtMs = GetTickCount64() + kPipeRetryBackoffMs;
					continue;
				}
			}

			LOG("IPC client connected");

			PipeInstance* pipeInst = nullptr;
			try {
				pipeInst = _this->CreatePipeInstance(nextPipe);
			}
			catch (...) {
				LOG("%s", "IPC client dropped: out of memory for its pipe instance");
				DisconnectNamedPipe(nextPipe);
				CloseHandle(nextPipe);
			}
			nextPipe = INVALID_HANDLE_VALUE;
			ResetEvent(connectEvent);
			retryAtMs = 0;
			if (pipeInst) {
				CompletedWriteCallback(0, sizeof(protocol::Response), (LPOVERLAPPED)pipeInst);
			}
		}
		else if (wait == WAIT_IO_COMPLETION || wait == WAIT_TIMEOUT) {
			continue;
		}
		else {
			LOG("WaitForMultipleObjectsEx failed in RunThread. Error: %lu", GetLastError());
			retryAtMs = GetTickCount64() + kPipeRetryBackoffMs;
			if (nextPipe != INVALID_HANDLE_VALUE) {
				CloseListener(nextPipe, connectOverlap, connectPending);
				nextPipe = INVALID_HANDLE_VALUE;
			}
			const DWORD stopWait = WaitForSingleObject(stopEvent, kPipeRetryBackoffMs);
			if (stopWait == WAIT_OBJECT_0) break;
			if (stopWait == WAIT_FAILED) Sleep(kPipeRetryBackoffMs);
		}
	}

	if (nextPipe != INVALID_HANDLE_VALUE) {
		CloseListener(nextPipe, connectOverlap, connectPending);
	}
	while (!_this->pipes.empty()) {
		_this->ClosePipeInstance(*_this->pipes.begin());
	}
}

bool IPCServer::CreateAndConnectInstance(OVERLAPPED& overlap, HANDLE& pipe, bool& connectPending, bool first)
{
	connectPending = false;
	ResetEvent(overlap.hEvent);
	LocalSecurityDescriptor sd;
	DWORD sdError = ERROR_SUCCESS;
	if (!BuildCurrentUserPipeSecurityDescriptor(sd, sdError)) {
		if (g_lastLoggedPipeError.exchange(sdError) != sdError) {
			LOG("Failed to build named pipe security descriptor. Error: %lu", sdError);
		}
		return false;
	}
	SECURITY_ATTRIBUTES securityAttributes{};
	securityAttributes.nLength = sizeof(securityAttributes);
	securityAttributes.lpSecurityDescriptor = sd.value;
	securityAttributes.bInheritHandle = FALSE;

	const DWORD openMode = PIPE_ACCESS_DUPLEX | FILE_FLAG_OVERLAPPED | (first ? FILE_FLAG_FIRST_PIPE_INSTANCE : 0);
	const DWORD pipeMode = PIPE_TYPE_MESSAGE | PIPE_READMODE_MESSAGE | PIPE_WAIT | PIPE_REJECT_REMOTE_CLIENTS;
	pipe = CreateNamedPipe(TEXT(OPENVR_SPACECALIBRATOR_PIPE_NAME), openMode, pipeMode, kMaxPipeInstances, sizeof(protocol::Request),
	                       sizeof(protocol::Response), 1000, &securityAttributes);

	if (pipe == INVALID_HANDLE_VALUE) {
		const DWORD error = GetLastError();
		if (g_lastLoggedPipeError.exchange(error) != error) {
			LOG("CreateNamedPipe failed. Error: %lu", error);
		}
		return false;
	}

	DWORD connectError = ConnectNamedPipe(pipe, &overlap) ? ERROR_PIPE_CONNECTED : GetLastError();

	switch (connectError) {
		case ERROR_IO_PENDING:
			g_lastLoggedPipeError.store(0);
			connectPending = true;
			return true;

		case ERROR_PIPE_CONNECTED:
			if (SetEvent(overlap.hEvent)) {
				g_lastLoggedPipeError.store(0);
				return true;
			}
			connectError = GetLastError();
			break;

		default: break;
	}

	if (g_lastLoggedPipeError.exchange(connectError) != connectError) {
		LOG("ConnectNamedPipe failed. Error: %lu", connectError);
	}
	CloseHandle(pipe);
	pipe = INVALID_HANDLE_VALUE;
	ResetEvent(overlap.hEvent);
	return false;
}

void IPCServer::CompletedReadCallback(DWORD err, DWORD bytesRead, LPOVERLAPPED overlap)
{
	const CompletionCallbackScope scope;
	PipeInstance* pipeInst = (PipeInstance*)overlap;
	BOOL success = FALSE;

	if (err == 0 && bytesRead == sizeof(protocol::Request)) {
		pipeInst->response = protocol::Response(protocol::ResponseInvalid);
		if (pipeInst->request.type == protocol::RequestSetHeadLock && pipeInst->server->headLockOwner != nullptr &&
		    pipeInst->server->headLockOwner != pipeInst) {
			static std::atomic<bool> loggedHijack{false};
			if (!loggedHijack.exchange(true)) {
				LOG("%s", "Rejecting RequestSetHeadLock from non-owner IPC client");
			}
		}
		else {
			pipeInst->server->HandleRequest(pipeInst->request, pipeInst->response);
			if (pipeInst->request.type == protocol::RequestSetHeadLock && pipeInst->response.type == protocol::ResponseSuccess)
				pipeInst->server->headLockOwner = pipeInst->request.setHeadLock.enable ? pipeInst : nullptr;
		}
		success = WriteFileEx(pipeInst->pipe, &pipeInst->response, sizeof(protocol::Response), overlap,
		                      (LPOVERLAPPED_COMPLETION_ROUTINE)CompletedWriteCallback);
	}

	if (!success) {
		if (err == ERROR_BROKEN_PIPE) {
			LOG("IPC client disconnecting normally");
		}
		else {
			LOG("IPC client disconnecting due to error (via CompletedReadCallback), error: %lu, bytesRead: %lu (expected %zu)", err,
			    bytesRead, sizeof(protocol::Request));
		}
		pipeInst->server->ClosePipeInstance(pipeInst);
	}
}

void IPCServer::CompletedWriteCallback(DWORD err, DWORD bytesWritten, LPOVERLAPPED overlap)
{
	const CompletionCallbackScope scope;
	PipeInstance* pipeInst = (PipeInstance*)overlap;
	BOOL success = FALSE;

	if (err == 0 && bytesWritten == sizeof(protocol::Response)) {
		success = ReadFileEx(pipeInst->pipe, &pipeInst->request, sizeof(protocol::Request), overlap,
		                     (LPOVERLAPPED_COMPLETION_ROUTINE)CompletedReadCallback);
	}

	if (!success) {
		LOG("IPC client disconnecting due to error (via CompletedWriteCallback), error: %lu, bytesWritten: %lu", err, bytesWritten);
		pipeInst->server->ClosePipeInstance(pipeInst);
	}
}
