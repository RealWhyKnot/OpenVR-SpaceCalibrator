#pragma once

#include <cctype>
#include <string>
#include <string_view>

namespace spacecal {

	struct UpdateVersion
	{
		int parts[4] = {0, 0, 0, 0};
		bool beta = false;
		bool localBuild = false;
	};

	inline bool IsAsciiHex(char c)
	{
		return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
	}

	inline bool IsSafeSetupName(std::string_view name)
	{
		constexpr std::string_view kPrefix = "OpenVR-SpaceCalibrator-Setup-";
		constexpr std::string_view kSuffix = ".exe";
		if (name.size() <= kPrefix.size() + kSuffix.size()) return false;
		if (name.rfind(kPrefix, 0) != 0) return false;
		if (name.compare(name.size() - kSuffix.size(), kSuffix.size(), kSuffix) != 0) return false;
		if (name.find("..") != std::string_view::npos) return false;
		for (char c : name) {
			const unsigned char u = static_cast<unsigned char>(c);
			if (!(std::isalnum(u) || c == '.' || c == '-' || c == '_')) return false;
		}
		return true;
	}

	inline bool EqualsAsciiIgnoreCase(std::string_view a, std::string_view b)
	{
		if (a.size() != b.size()) return false;
		for (size_t i = 0; i < a.size(); ++i) {
			if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i]))) return false;
		}
		return true;
	}

	inline bool IsValidReleaseUrlWithPrefix(std::string_view url, std::string_view requiredPathPrefix)
	{
		constexpr std::string_view kScheme = "https://";
		constexpr std::string_view kHost = "github.com";
		if (url.size() <= kScheme.size() + kHost.size() + requiredPathPrefix.size() || url.size() > 2048) return false;
		for (char c : url) {
			const unsigned char u = static_cast<unsigned char>(c);
			if (u <= 0x20 || u >= 0x7F || c == '@' || c == '?' || c == '#' || c == '\\') return false;
		}
		if (url.find("..") != std::string_view::npos) return false;
		if (!EqualsAsciiIgnoreCase(url.substr(0, kScheme.size()), kScheme)) return false;
		const std::string_view rest = url.substr(kScheme.size());
		const size_t slash = rest.find('/');
		if (slash == std::string_view::npos) return false;
		const std::string_view host = rest.substr(0, slash);
		if (!EqualsAsciiIgnoreCase(host, kHost)) return false;
		const std::string_view path = rest.substr(slash);
		if (path.size() <= requiredPathPrefix.size()) return false;
		if (!EqualsAsciiIgnoreCase(path.substr(0, requiredPathPrefix.size()), requiredPathPrefix)) return false;
		return true;
	}

	inline bool IsValidReleaseDownloadUrl(std::string_view url)
	{
		return IsValidReleaseUrlWithPrefix(url, "/realwhyknot/openvr-spacecalibrator/releases/download/");
	}

	inline bool IsValidReleaseHtmlUrl(std::string_view url)
	{
		return IsValidReleaseUrlWithPrefix(url, "/realwhyknot/openvr-spacecalibrator/releases/");
	}

	inline bool ParseUpdateVersion(const std::string& text, UpdateVersion& out)
	{
		size_t begin = 0;
		size_t end = text.size();
		while (begin < end && std::isspace(static_cast<unsigned char>(text[begin]))) {
			++begin;
		}
		while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) {
			--end;
		}
		if (begin < end && (text[begin] == 'v' || text[begin] == 'V')) {
			++begin;
		}
		std::string trimmed = text.substr(begin, end - begin);
		size_t dash = trimmed.find('-');
		std::string numeric = dash == std::string::npos ? trimmed : trimmed.substr(0, dash);
		std::string suffix = dash == std::string::npos ? std::string() : trimmed.substr(dash + 1);

		UpdateVersion parsed;
		int index = 0;
		size_t pos = 0;
		while (true) {
			size_t dot = numeric.find('.', pos);
			std::string part = numeric.substr(pos, dot == std::string::npos ? std::string::npos : dot - pos);
			if (index >= 4 || part.empty() || part.size() > 9) {
				return false;
			}
			int value = 0;
			for (char c : part) {
				if (!std::isdigit(static_cast<unsigned char>(c))) {
					return false;
				}
				value = value * 10 + (c - '0');
			}
			parsed.parts[index++] = value;
			if (dot == std::string::npos) {
				break;
			}
			pos = dot + 1;
		}
		if (index != 4) {
			return false;
		}
		if (dash != std::string::npos) {
			if (suffix.empty()) {
				return false;
			}
			std::string lowered = suffix;
			for (char& c : lowered) {
				c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
			}
			if (lowered == "beta") {
				parsed.beta = true;
			}
			else if (lowered == "dev") {
				parsed.localBuild = true;
			}
			else if (suffix.size() == 4 && IsAsciiHex(suffix[0]) && IsAsciiHex(suffix[1]) && IsAsciiHex(suffix[2]) &&
			         IsAsciiHex(suffix[3])) {
				parsed.localBuild = true;
			}
			else {
				return false;
			}
		}
		out = parsed;
		return true;
	}

	inline int CompareUpdateVersion(const UpdateVersion& a, const UpdateVersion& b)
	{
		for (int i = 0; i < 4; ++i) {
			if (a.parts[i] != b.parts[i]) {
				return a.parts[i] < b.parts[i] ? -1 : 1;
			}
		}
		if (a.beta == b.beta) {
			return 0;
		}
		return a.beta ? -1 : 1;
	}

	inline std::string FormatUpdateVersion(const UpdateVersion& v)
	{
		std::string text = std::to_string(v.parts[0]) + "." + std::to_string(v.parts[1]) + "." + std::to_string(v.parts[2]) + "." +
		                   std::to_string(v.parts[3]);
		if (v.beta) {
			text += "-beta";
		}
		return text;
	}

} // namespace spacecal
