#include "stdafx.h"
#include "IPCClient.h"
#include "DriverBuild.h"

#include <string>

std::string WStringToString(const std::wstring& wstr)
{
	int size_needed = WideCharToMultiByte(CP_UTF8, 0, &wstr[0], (int)wstr.size(), nullptr, 0, nullptr, nullptr);
	std::string str_to(size_needed, 0);
	WideCharToMultiByte(CP_UTF8, 0, &wstr[0], (int)wstr.size(), &str_to[0], size_needed, nullptr, nullptr);
	return str_to;
}

static constexpr DWORD kPipeIoTimeoutMs = 400;
static constexpr DWORD kPipeWaitTimeoutMs = 150;

static std::string LastErrorString(DWORD lastError)
{
	LPWSTR buffer = nullptr;
	size_t size = FormatMessageW(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS, nullptr,
	                             lastError, MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT), (LPWSTR)&buffer, 0, nullptr);
	std::wstring message(buffer, size);
	LocalFree(buffer);
	return WStringToString(message);
}

IPCClient::~IPCClient()
{
	Disconnect();
}

void IPCClient::Disconnect()
{
	if (pipe && pipe != INVALID_HANDLE_VALUE) CloseHandle(pipe);
	pipe = INVALID_HANDLE_VALUE;
}

void IPCClient::Connect()
{
	LPCTSTR pipeName = TEXT(OPENVR_SPACECALIBRATOR_PIPE_NAME);

	lastOutcome = spacecal::HandshakeOutcome::Unavailable;
	loadedBuildId.clear();

	WaitNamedPipe(pipeName, kPipeWaitTimeoutMs);
	pipe = CreateFile(pipeName, GENERIC_READ | GENERIC_WRITE, 0, 0, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, 0);

	if (pipe == INVALID_HANDLE_VALUE) {
		throw std::runtime_error("Space Calibrator driver unavailable. Make sure SteamVR is running, and the Space Calibrator addon is "
		                         "enabled in SteamVR settings.");
	}

	DWORD mode = PIPE_READMODE_MESSAGE;
	if (!SetNamedPipeHandleState(pipe, &mode, 0, 0)) {
		DWORD lastError = GetLastError();
		Disconnect();
		throw std::runtime_error("Couldn't set pipe mode. Error " + std::to_string(lastError) + ": " + LastErrorString(lastError));
	}

	Send(protocol::Request(protocol::RequestHandshake));

	DWORD bytesRead = 0;
	bool moreData = false;
	protocol::Response response = ReceiveRaw(bytesRead, moreData);

	const bool wholeResponse = !moreData && bytesRead == sizeof response;

	if (!wholeResponse || response.type != protocol::ResponseHandshake || response.protocol.version != protocol::Version) {
		lastOutcome = spacecal::HandshakeOutcome::WrongGeneration;
		Disconnect();
		std::string detail = wholeResponse ? "it speaks protocol " + std::to_string(response.protocol.version)
		                                   : "it answered with " + std::to_string(bytesRead) + (moreData ? "+" : "") + " bytes where " +
		                                         std::to_string(sizeof response) + " were expected";
		throw std::runtime_error("A different version of the Space Calibrator driver is answering SteamVR. This build speaks protocol " +
		                         std::to_string(protocol::Version) + " and " + detail + ".");
	}
	lastOutcome = spacecal::HandshakeOutcome::Ok;
	loadedBuildId = spacecal::ReadHandshakeBuildId(response.protocol.buildMagic, protocol::BuildIdMagic, response.protocol.buildId,
	                                               sizeof response.protocol.buildId);
}

bool IPCClient::TryConnect(std::string& error)
{
	try {
		Connect();
		return true;
	}
	catch (const std::runtime_error& e) {
		error = e.what();
		Disconnect();
		return false;
	}
}

protocol::Response IPCClient::SendBlocking(const protocol::Request& request)
{
	Send(request);
	return Receive();
}

static DWORD RunPipeIo(HANDLE pipe, const void* writeBuffer, void* readBuffer, DWORD size, DWORD& transferred, bool& timedOut)
{
	transferred = 0;
	timedOut = false;
	OVERLAPPED overlapped = {};
	overlapped.hEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
	if (!overlapped.hEvent) return GetLastError();

	BOOL ok =
	    writeBuffer ? WriteFile(pipe, writeBuffer, size, nullptr, &overlapped) : ReadFile(pipe, readBuffer, size, nullptr, &overlapped);
	DWORD error = ok ? ERROR_SUCCESS : GetLastError();
	if (!ok && error == ERROR_IO_PENDING) {
		if (WaitForSingleObject(overlapped.hEvent, kPipeIoTimeoutMs) != WAIT_OBJECT_0) {
			timedOut = true;
			CancelIoEx(pipe, &overlapped);
			GetOverlappedResult(pipe, &overlapped, &transferred, TRUE);
			CloseHandle(overlapped.hEvent);
			return WAIT_TIMEOUT;
		}
		ok = GetOverlappedResult(pipe, &overlapped, &transferred, FALSE);
		error = ok ? ERROR_SUCCESS : GetLastError();
	}
	else {
		GetOverlappedResult(pipe, &overlapped, &transferred, FALSE);
	}
	CloseHandle(overlapped.hEvent);
	return error;
}

void IPCClient::Send(const protocol::Request& request)
{
	DWORD bytesWritten = 0;
	bool timedOut = false;
	DWORD error = RunPipeIo(pipe, &request, nullptr, sizeof request, bytesWritten, timedOut);
	if (error != ERROR_SUCCESS) {
		Disconnect();
		if (timedOut) throw std::runtime_error("The Space Calibrator driver did not accept an IPC request in time.");
		throw std::runtime_error("Error writing IPC request. Error " + std::to_string(error) + ": " + LastErrorString(error));
	}
}

protocol::Response IPCClient::ReceiveRaw(DWORD& bytesRead, bool& moreData)
{
	protocol::Response response(protocol::ResponseInvalid);
	bytesRead = 0;
	moreData = false;

	bool timedOut = false;
	DWORD error = RunPipeIo(pipe, nullptr, &response, sizeof response, bytesRead, timedOut);
	if (error != ERROR_SUCCESS) {
		if (error != ERROR_MORE_DATA) {
			Disconnect();
			if (timedOut) throw std::runtime_error("The Space Calibrator driver did not answer in time.");
			throw std::runtime_error("Error reading IPC response. Error " + std::to_string(error) + ": " + LastErrorString(error));
		}
		moreData = true;
	}

	return response;
}

protocol::Response IPCClient::Receive()
{
	DWORD bytesRead = 0;
	bool moreData = false;
	protocol::Response response = ReceiveRaw(bytesRead, moreData);

	if (moreData || bytesRead != sizeof response) {
		throw std::runtime_error("The Space Calibrator driver sent a " + std::to_string(bytesRead) + (moreData ? "+" : "") +
		                         " byte response where " + std::to_string(sizeof response) +
		                         " was expected. It is a different version than this overlay.");
	}

	return response;
}
