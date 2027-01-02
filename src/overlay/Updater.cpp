#include "stdafx.h"
#include "Updater.h"
#include "Configuration.h"
#include "Constants.h"
#include "SystemPowerShell.h"
#include "UpdateHelperScript.h"
#include "UpdateLog.h"
#include "Version.h"

#include <winhttp.h>
#include <shlobj.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>

Updater UpdaterCtx;

namespace {

	const wchar_t* const ReleasesHost = L"api.github.com";
	const wchar_t* const ReleasesPath = L"/repos/RealWhyKnot/OpenVR-SpaceCalibrator/releases?per_page=20";
	constexpr size_t kMaxHttpResponseBytes = 4 * 1024 * 1024;

	std::string Narrow(const std::wstring& wide)
	{
		if (wide.empty()) {
			return std::string();
		}
		int size = WideCharToMultiByte(CP_UTF8, 0, wide.c_str(), static_cast<int>(wide.size()), nullptr, 0, nullptr, nullptr);
		std::string out(size, '\0');
		WideCharToMultiByte(CP_UTF8, 0, wide.c_str(), static_cast<int>(wide.size()), &out[0], size, nullptr, nullptr);
		return out;
	}

	std::wstring Widen(const std::string& narrow)
	{
		if (narrow.empty()) {
			return std::wstring();
		}
		int size = MultiByteToWideChar(CP_UTF8, 0, narrow.c_str(), static_cast<int>(narrow.size()), nullptr, 0);
		std::wstring out(size, L'\0');
		MultiByteToWideChar(CP_UTF8, 0, narrow.c_str(), static_cast<int>(narrow.size()), &out[0], size);
		return out;
	}

	std::filesystem::path LocalAppDataDir()
	{
		PWSTR raw = nullptr;
		std::filesystem::path result;
		if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_LocalAppData, 0, nullptr, &raw)) && raw) {
			result = raw;
		}
		if (raw) {
			CoTaskMemFree(raw);
		}
		if (result.empty()) {
			return {};
		}
		return result / L"SpaceCalibrator";
	}

	std::filesystem::path InstallDir()
	{
		wchar_t buffer[MAX_PATH];
		DWORD length = GetModuleFileNameW(nullptr, buffer, MAX_PATH);
		return std::filesystem::path(std::wstring(buffer, length)).parent_path();
	}

	bool UpdateHelperRunning()
	{
		HANDLE mutex = OpenMutexA(SYNCHRONIZE, FALSE, spacecal::UpdateHelperMutexName);
		if (!mutex) {
			return GetLastError() == ERROR_ACCESS_DENIED;
		}
		CloseHandle(mutex);
		return true;
	}

} // namespace

std::string Updater::HttpGet(const wchar_t* host, const wchar_t* path, std::string& body, Shared& shared)
{
	struct WinHttpHandle
	{
		HINTERNET h = nullptr;
		WinHttpHandle() = default;
		explicit WinHttpHandle(HINTERNET handle) : h(handle) {}
		~WinHttpHandle()
		{
			if (h) WinHttpCloseHandle(h);
		}
		WinHttpHandle(const WinHttpHandle&) = delete;
		WinHttpHandle& operator=(const WinHttpHandle&) = delete;
	};

	const auto isCancelled = [&]() {
		return shared.cancelled.load(std::memory_order_acquire);
	};

	if (isCancelled()) return "cancelled";

	std::wstring agent =
	    L"OpenVR-SpaceCalibrator/" + std::wstring(SPACECAL_VERSION_STRING, SPACECAL_VERSION_STRING + strlen(SPACECAL_VERSION_STRING));
	WinHttpHandle session(WinHttpOpen(agent.c_str(), WINHTTP_ACCESS_TYPE_DEFAULT_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0));
	if (!session.h) {
		return "WinHttpOpen failed: " + std::to_string(GetLastError());
	}
	WinHttpSetTimeouts(session.h, 5000, 5000, 5000, 5000);
	if (isCancelled()) return "cancelled";

	WinHttpHandle connection(WinHttpConnect(session.h, host, INTERNET_DEFAULT_HTTPS_PORT, 0));
	if (!connection.h) {
		return "WinHttpConnect failed: " + std::to_string(GetLastError());
	}
	if (isCancelled()) return "cancelled";

	WinHttpHandle request(
	    WinHttpOpenRequest(connection.h, L"GET", path, nullptr, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, WINHTTP_FLAG_SECURE));
	if (!request.h) {
		return "WinHttpOpenRequest failed: " + std::to_string(GetLastError());
	}
	if (isCancelled()) return "cancelled";

	const wchar_t* headers = L"Accept: application/vnd.github+json\r\nX-GitHub-Api-Version: 2022-11-28\r\n";
	if (!WinHttpSendRequest(request.h, headers, static_cast<DWORD>(-1), WINHTTP_NO_REQUEST_DATA, 0, 0, 0)) {
		return "request failed: " + std::to_string(GetLastError());
	}
	if (isCancelled()) return "cancelled";
	if (!WinHttpReceiveResponse(request.h, nullptr)) {
		return "request failed: " + std::to_string(GetLastError());
	}
	if (isCancelled()) return "cancelled";

	DWORD status = 0;
	DWORD statusSize = sizeof(status);
	WinHttpQueryHeaders(request.h, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER, WINHTTP_HEADER_NAME_BY_INDEX, &status,
	                    &statusSize, WINHTTP_NO_HEADER_INDEX);
	if (status != 200) {
		return "http " + std::to_string(status);
	}

	for (;;) {
		if (isCancelled()) return "cancelled";
		DWORD available = 0;
		if (!WinHttpQueryDataAvailable(request.h, &available)) {
			const DWORD err = GetLastError();
			return "WinHttpQueryDataAvailable failed: " + std::to_string(err);
		}
		if (available == 0) {
			break;
		}
		if (body.size() + available > kMaxHttpResponseBytes) {
			return "response exceeded 4 MB limit";
		}
		if (isCancelled()) return "cancelled";
		std::string chunk(available, '\0');
		DWORD read = 0;
		if (!WinHttpReadData(request.h, &chunk[0], available, &read)) {
			const DWORD err = GetLastError();
			return "WinHttpReadData failed: " + std::to_string(err);
		}
		if (read == 0) {
			break;
		}
		body.append(chunk, 0, read);
	}
	return {};
}

Updater::~Updater()
{
	Shutdown();
}

void Updater::Shutdown()
{
	shared->cancelled.store(true, std::memory_order_release);
	if (!worker.joinable()) {
		return;
	}
	bool finished;
	{
		std::unique_lock<std::mutex> lock(shared->mutex);
		finished = shared->finished.wait_for(lock, std::chrono::milliseconds(500), [this] { return shared->done; });
	}
	if (finished) {
		worker.join();
	}
	else {
		std::cout << "update: exiting without waiting for the release check to finish\n";
		worker.detach();
	}
}

spacecal::UpdateChannel Updater::Channel() const
{
	return spacecal::ParseUpdateChannel(SPACECAL_CHANNEL);
}

void Updater::StartCheck(bool manualCheck)
{
	if (Channel() == spacecal::UpdateChannel::Dev) {
		std::cout << "update: check skipped on dev channel\n";
		return;
	}
	if (state == UpdateState::Checking) {
		return;
	}
	if (worker.joinable()) {
		worker.join();
	}
	manual = manualCheck;
	state = UpdateState::Checking;
	error.clear();
	std::cout << "update: checking releases for the " << spacecal::UpdateChannelName(Channel()) << " channel, current "
	          << SPACECAL_VERSION_STRING << (manual ? " (manual)\n" : "\n");
	{
		std::lock_guard<std::mutex> lock(shared->mutex);
		shared->done = false;
		shared->cancelled.store(false, std::memory_order_release);
	}
	worker = std::thread([state = shared]() {
		Result result;
		std::string body;
		result.error = HttpGet(ReleasesHost, ReleasesPath, body, *state);
		if (result.error.empty()) {
			result.error = spacecal::ParseReleasesJson(body, result.releases);
		}
		std::lock_guard<std::mutex> lock(state->mutex);
		state->pending = std::move(result);
		state->done = true;
		state->finished.notify_all();
	});
}

void Updater::Poll()
{
	if (state != UpdateState::Checking) {
		return;
	}
	std::optional<Result> result;
	{
		std::lock_guard<std::mutex> lock(shared->mutex);
		if (!shared->pending) {
			return;
		}
		result = std::move(shared->pending);
		shared->pending.reset();
	}
	if (!result->error.empty()) {
		error = result->error;
		state = UpdateState::Failed;
		std::cerr << "update: check failed: " << error << '\n';
		return;
	}
	spacecal::UpdateVersion current;
	if (!spacecal::ParseUpdateVersion(SPACECAL_VERSION_STRING, current)) {
		error = "version " SPACECAL_VERSION_STRING " is not in YYYY.M.D.N form";
		state = UpdateState::Failed;
		std::cerr << "update: " << error << '\n';
		return;
	}
	std::cout << "update: fetched " << result->releases.size() << " releases\n";
	const spacecal::GithubRelease* selected = spacecal::SelectRelease(result->releases, current, Channel());
	switch (spacecal::DecideUpdateAction(selected, manual, settings.autoInstall, settings.skippedTag)) {
		case spacecal::UpdateAction::None:
			state = UpdateState::UpToDate;
			std::cout << "update: no release newer than " << SPACECAL_VERSION_STRING << '\n';
			return;
		case spacecal::UpdateAction::Skip:
			state = UpdateState::Idle;
			std::cout << "update: " << selected->tag << " available but skipped by user\n";
			return;
		case spacecal::UpdateAction::AutoInstall:
			available = *selected;
			std::cout << "update: auto-installing " << available.tag << '\n';
			Update();
			return;
		case spacecal::UpdateAction::Prompt:
			available = *selected;
			state = UpdateState::Available;
			std::cout << "update: " << available.tag << " is newer than " << SPACECAL_VERSION_STRING << '\n';
			return;
	}
}

void Updater::LoadLastRunNote()
{
	lastRunNote.clear();
	if (UpdateHelperRunning()) {
		std::cout << "update: a helper from an earlier run is still waiting to install\n";
		return;
	}
	const std::filesystem::path base = LocalAppDataDir();
	if (base.empty()) {
		return;
	}
	std::ifstream log(base / L"update.log", std::ios::binary | std::ios::ate);
	if (!log) {
		return;
	}
	constexpr std::streamoff kMaxUpdateLogBytes = 256 * 1024;
	const std::streamoff fileSize = log.tellg();
	if (fileSize <= 0) {
		return;
	}
	const std::streamoff readBytes = std::min(fileSize, kMaxUpdateLogBytes);
	log.seekg(fileSize - readBytes, std::ios::beg);
	std::string text(static_cast<size_t>(readBytes), '\0');
	if (!log.read(text.data(), readBytes)) {
		text.resize(static_cast<size_t>(log.gcount()));
	}
	if (fileSize > kMaxUpdateLogBytes) {
		const size_t firstNewline = text.find('\n');
		if (firstNewline != std::string::npos) text.erase(0, firstNewline + 1);
	}
	const spacecal::UpdateLogSummary summary = spacecal::SummarizeUpdateLog(text);
	if (summary.lastMessage.empty()) {
		return;
	}
	spacecal::UpdateVersion installed;
	spacecal::ParseUpdateVersion(SPACECAL_VERSION_STRING, installed);
	lastRunNote = spacecal::UpdateLogNote(summary, installed);
	std::cout << "update: last helper run for " << (summary.targetTag.empty() ? "an unknown version" : summary.targetTag)
	          << " ended with: " << summary.lastMessage << "; installed " << SPACECAL_VERSION_STRING
	          << (lastRunNote.empty() ? ", no note\n" : ", showing note\n");
}

void Updater::Update()
{
	if (UpdateHelperRunning()) {
		state = UpdateState::Staged;
		std::cout << "update: a helper is already waiting to install, not starting another for " << available.tag << '\n';
		return;
	}
	std::filesystem::path base = LocalAppDataDir();
	if (base.empty()) {
		error = "could not resolve local appdata";
		state = UpdateState::Failed;
		std::cerr << "update: " << error << '\n';
		return;
	}
	std::error_code ec;
	std::filesystem::create_directories(base, ec);
	spacecal::UpdateHelperParams params;
	params.overlayPid = GetCurrentProcessId();
	params.fromVersion = SPACECAL_VERSION_STRING;
	params.tag = available.tag;
	params.appMutex = APP_MUTEX_KEY;
	params.setupUrl = available.setupUrl;
	params.shaUrl = available.setupShaUrl;
	params.setupName = spacecal::ReleaseSetupName(available.tag);
	params.stagingDir = Narrow((base / L"update").wstring());
	params.installDir = Narrow(InstallDir().wstring());
	params.logPath = Narrow((base / L"update.log").wstring());
	if (!spacecal::ValidateUpdateHelperParams(params)) {
		error = "invalid release metadata for " + available.tag;
		state = UpdateState::Failed;
		std::cerr << "update: " << error << '\n';
		return;
	}

	const std::wstring powershell = spacecal::ResolveSystemPowerShellPath();
	std::filesystem::path scriptPath = base / L"update.ps1";
	std::wstring commandLine = spacecal::BuildPowerShellFileCommandLine(powershell, scriptPath.wstring());
	if (powershell.empty() || commandLine.empty()) {
		error = "could not start the update helper: Windows PowerShell not found";
		state = UpdateState::Failed;
		std::cerr << "update: " << error << '\n';
		return;
	}
	{
		std::ofstream script(scriptPath, std::ios::binary | std::ios::trunc);
		if (!script) {
			error = "could not write " + Narrow(scriptPath.wstring());
			state = UpdateState::Failed;
			std::cerr << "update: " << error << '\n';
			return;
		}
		script << spacecal::BuildUpdateHelperScript(params);
	}

	STARTUPINFOW startup = {};
	startup.cb = sizeof(startup);
	PROCESS_INFORMATION process = {};
	std::wstring installDir = Widen(params.installDir);
	if (!CreateProcessW(powershell.c_str(), commandLine.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, installDir.c_str(),
	                    &startup, &process)) {
		error = "could not start the update helper: " + std::to_string(GetLastError());
		state = UpdateState::Failed;
		std::cerr << "update: " << error << '\n';
		return;
	}
	CloseHandle(process.hThread);
	CloseHandle(process.hProcess);
	state = UpdateState::Staged;
	std::cout << "update: helper started for " << available.tag << ", installs after SteamVR closes; log " << params.logPath << '\n';
}

void Updater::Skip()
{
	settings.skippedTag = available.tag;
	SaveUpdateSettings(settings);
	state = UpdateState::Idle;
	std::cout << "update: user skipped " << available.tag << '\n';
}

void Updater::Later()
{
	state = UpdateState::Idle;
	std::cout << "update: user deferred " << available.tag << '\n';
}

std::string Updater::StatusText() const
{
	switch (state) {
		case UpdateState::Checking: return "checking for updates...";
		case UpdateState::Available: return "update available: " + available.tag;
		case UpdateState::Staged: return "update " + available.tag + " downloads now and installs after SteamVR closes";
		case UpdateState::UpToDate: return "up to date";
		case UpdateState::Failed:
			return error.rfind("could not start", 0) == 0 || error.rfind("could not write", 0) == 0 ? "update couldn't start"
			                                                                                        : "update check failed";
		default: return std::string();
	}
}
