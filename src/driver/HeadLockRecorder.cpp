#include "HeadLockRecorder.h"
#include "Logging.h"

#include <algorithm>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <utility>

namespace spacecal::headlock {
	namespace {
		using namespace std::chrono_literals;

		const char* Name(Incident trigger)
		{
			switch (trigger) {
				case Incident::OutputLimit: return "output_limit";
				case Incident::OriginUnverified: return "origin_unverified";
				case Incident::MountUnverified: return "mount_unverified";
				case Incident::LargeRebase: return "large_rebase";
				default: return "event";
			}
		}

		static std::string UtcStamp(std::chrono::system_clock::time_point now, bool forFilename)
		{
			const auto secs = std::chrono::time_point_cast<std::chrono::seconds>(now);
			const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - secs).count();
			const std::time_t tt = std::chrono::system_clock::to_time_t(secs);
			std::tm utc{};
			gmtime_s(&utc, &tt);

			char buf[40];
			if (forFilename) {
				std::snprintf(buf, sizeof buf, "%04d-%02d-%02dT%02d-%02d-%02d.%03lld", utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday,
				              utc.tm_hour, utc.tm_min, utc.tm_sec, static_cast<long long>(ms));
			}
			else {
				std::snprintf(buf, sizeof buf, "%04d-%02d-%02dT%02d:%02d:%02d.%03lldZ", utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday,
				              utc.tm_hour, utc.tm_min, utc.tm_sec, static_cast<long long>(ms));
			}
			return buf;
		}

		static void PruneIncidents(const std::wstring& folder)
		{
			WIN32_FIND_DATAW fd{};
			const std::wstring pattern = folder + L"\\headlock_incident_*.txt";
			HANDLE h = FindFirstFileW(pattern.c_str(), &fd);
			if (h == INVALID_HANDLE_VALUE) return;
			std::vector<std::wstring> files;
			do {
				if (!(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) files.emplace_back(fd.cFileName);
			} while (FindNextFileW(h, &fd));
			FindClose(h);
			if (files.size() <= FlightRecorder::kMaxIncidentFiles) return;
			std::sort(files.begin(), files.end());
			const size_t drop = files.size() - FlightRecorder::kMaxIncidentFiles;
			for (size_t i = 0; i < drop; ++i) {
				const std::wstring full = folder + L"\\" + files[i];
				DeleteFileW(full.c_str());
			}
		}

		bool WriteIncident(const std::wstring& folder, Incident trigger, std::chrono::system_clock::time_point utc, double qpc,
		                   const std::vector<TraceEvent>& events)
		{
			std::error_code ec;
			std::filesystem::create_directories(folder, ec);
			if (ec) return false;
			const std::string stamp = UtcStamp(utc, true) + "_" + std::to_string(GetCurrentProcessId()) + "_" + Name(trigger);
			const auto path = folder + L"\\headlock_incident_" + std::wstring(stamp.begin(), stamp.end()) + L".txt";
			const auto temp = path + L".tmp";
			std::ofstream out(temp, std::ios::binary | std::ios::trunc);
			if (!out) return false;
			out.precision(17);
			out << kTraceFormatHeader << '\n'
			    << "# utc=" << UtcStamp(utc, false) << " qpc=" << qpc << " trigger=" << Name(trigger) << " events=" << events.size()
			    << '\n';
			for (const auto& event : events)
				out << FormatTraceEvent(event) << '\n';
			out.close();
			if (!out || !MoveFileExW(temp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING)) {
				DeleteFileW(temp.c_str());
				return false;
			}
			PruneIncidents(folder);
			return true;
		}

		class ContinuousTrace
		{
		public:
			void Write(const std::wstring& path, const std::vector<TraceEvent>& batch, uint64_t dropped)
			{
				using Clock = std::chrono::steady_clock;
				missing_ += dropped;
				if (batch.empty()) return;
				const auto now = Clock::now();
				for (const auto& event : batch) {
					if (event.kind == TraceEventKind::Config) config_ = event;
					if (now < retry_) {
						++missing_;
						continue;
					}
					if (!Append(path, event)) {
						++missing_;
						retry_ = now + 30s;
						if (out_.is_open()) out_.close();
						LOG("Head-Lock trace write failed, retrying in 30s");
					}
				}
				if (out_.is_open()) out_.flush();
			}

		private:
			void Line(const std::string& text)
			{
				out_ << text << '\n';
				bytes_ += text.size() + 1;
			}

			bool Append(const std::wstring& path, const TraceEvent& event)
			{
				const auto line = FormatTraceEvent(event);
				if (bytes_ + line.size() + 1 > FlightRecorder::kMaxStreamBytes) {
					if (out_.is_open()) out_.close();
					if (!MoveFileExW(path.c_str(), (path + L".old").c_str(), MOVEFILE_REPLACE_EXISTING) &&
					    GetLastError() != ERROR_FILE_NOT_FOUND)
						return false;
					bytes_ = 0;
				}
				if (!out_.is_open()) {
					std::error_code ec;
					const auto parent = std::filesystem::path(path).parent_path();
					if (!parent.empty()) std::filesystem::create_directories(parent, ec);
					out_.open(path, std::ios::binary | std::ios::trunc);
					if (!out_) return false;
					bytes_ = 0;
					Line(std::string(kTraceFormatHeader));
					if (config_.kind == TraceEventKind::Config && event.kind != TraceEventKind::Config) Line(FormatTraceEvent(config_));
				}
				if (missing_) {
					Line("# dropped=" + std::to_string(missing_));
					missing_ = 0;
				}
				Line(line);
				return out_.good();
			}

			std::ofstream out_;
			uint64_t bytes_ = 0;
			uint64_t missing_ = 0;
			TraceEvent config_{};
			std::chrono::steady_clock::time_point retry_{};
		};
	}

	void FlightRecorder::History::Push(const TraceEvent& event)
	{
		if (count == kCapacity) {
			if (ring[head].kind == TraceEventKind::Config) previousConfig = ring[head];
		}
		else
			++count;
		ring[head] = event;
		head = (head + 1) % kCapacity;
	}

	std::vector<TraceEvent> FlightRecorder::History::Snapshot() const
	{
		std::vector<TraceEvent> result;
		result.reserve(count + 1 + kTail);
		const size_t first = (head + kCapacity - count) % kCapacity;
		if (count && previousConfig.kind == TraceEventKind::Config && ring[first].kind != TraceEventKind::Config)
			result.push_back(previousConfig);
		for (size_t i = 0; i < count; ++i)
			result.push_back(ring[(first + i) % kCapacity]);
		return result;
	}

	std::vector<TraceEvent> FlightRecorder::Snapshot() const
	{
		std::lock_guard lock(mutex_);
		return history_.Snapshot();
	}

	void FlightRecorder::Configure(std::wstring folder, std::wstring streamPath)
	{
		CloseStream();
		std::lock_guard lock(mutex_);
		history_.count = history_.head = 0;
		history_.previousConfig = currentConfig_ = {};
		triggerTime_ = {};
		closing_ = false;
		folder_ = std::move(folder);
		streamPath_ = std::move(streamPath);
		if (folder_.empty() && streamPath_.empty()) return;
		tail_.reserve(kTail);
		if (!streamPath_.empty()) queue_.reserve(kCapacity);
		try {
			worker_ = std::thread(&FlightRecorder::Run, this);
		}
		catch (const std::system_error&) {
			closing_ = true;
			LOG("Head-Lock trace writer unavailable");
		}
	}

	void FlightRecorder::Record(const TraceEvent& event, Incident trigger)
	{
		std::lock_guard lock(mutex_);
		if (closing_) return;
		history_.Push(event);
		if (!streamPath_.empty()) {
			if (queue_.size() == kCapacity) {
				dropped_ += queue_.size();
				queue_.clear();
				if (currentConfig_.kind == TraceEventKind::Config && event.kind != TraceEventKind::Config) queue_.push_back(currentConfig_);
			}
			queue_.push_back(event);
			if (queue_.size() == 64 || event.kind == TraceEventKind::Config) wake_.notify_one();
		}
		if (event.kind == TraceEventKind::Config) currentConfig_ = event;
		if (incident_ != Incident::None) {
			if (tail_.size() < kTail) {
				tail_.push_back(event);
				if (tail_.size() == kTail || event.qpcSec - triggerQpc_ >= 0.5) wake_.notify_one();
			}
			return;
		}
		if (trigger == Incident::None || folder_.empty() || writing_) return;
		const auto now = Clock::now();
		if (triggerTime_ != Clock::time_point{} && now - triggerTime_ < std::chrono::milliseconds(kDumpCooldownMs)) return;
		incident_ = trigger;
		triggerTime_ = now;
		triggerUtc_ = std::chrono::system_clock::now();
		triggerQpc_ = event.qpcSec;
		std::swap(incidentHistory_, history_);
		history_.head = history_.count = 0;
		history_.previousConfig = currentConfig_;
		wake_.notify_one();
	}

	void FlightRecorder::Run()
	{
		ContinuousTrace stream;
		std::vector<TraceEvent> batch;
		if (!streamPath_.empty()) batch.reserve(kCapacity);
		std::vector<TraceEvent> post;
		post.reserve(kTail);
		std::unique_lock lock(mutex_);
		for (;;) {
			const bool ready = incident_ != Incident::None && (closing_ || Clock::now() - triggerTime_ >= 500ms || tail_.size() == kTail ||
			                                                   (!tail_.empty() && tail_.back().qpcSec - triggerQpc_ >= 0.5));
			if (ready) {
				const auto trigger = incident_;
				std::swap(tail_, post);
				incident_ = Incident::None;
				writing_ = true;
				lock.unlock();
				auto events = incidentHistory_.Snapshot();
				events.insert(events.end(), post.begin(), post.end());
				post.clear();
				if (!WriteIncident(folder_, trigger, triggerUtc_, triggerQpc_, events)) LOG("Head-Lock incident write failed");
				lock.lock();
				writing_ = false;
			}
			if (!queue_.empty()) {
				std::swap(batch, queue_);
				const auto dropped = std::exchange(dropped_, 0);
				lock.unlock();
				stream.Write(streamPath_, batch, dropped);
				batch.clear();
				lock.lock();
				continue;
			}
			if (closing_ && incident_ == Incident::None) break;
			if (incident_ != Incident::None)
				wake_.wait_until(lock, triggerTime_ + 500ms);
			else if (!streamPath_.empty())
				wake_.wait_for(lock, 250ms);
			else
				wake_.wait(lock);
		}
	}

	void FlightRecorder::CloseStream()
	{
		{
			std::lock_guard lock(mutex_);
			closing_ = true;
			wake_.notify_one();
		}
		if (worker_.joinable()) worker_.join();
	}

}
