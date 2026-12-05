#include <iostream>

#include "Calibration.h"
#include "CalibrationRecording.h"
#include "CalibrationMetrics.h"
#include "calibration_replay_score.h"

#include <algorithm>
#include <charconv>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

CalibrationContext CalCtx;

namespace {

	bool ParseSwitch(std::string_view arg, std::string_view name, std::optional<bool>& out)
	{
		if (arg.size() != name.size() + 1 || arg.substr(0, name.size()) != name) return false;
		const char value = arg.back();
		if (value != '0' && value != '1') return false;
		out = value == '1';
		return true;
	}

	bool ParseSolver(std::string_view arg, std::optional<ContinuousEngine>& out)
	{
		constexpr std::string_view prefix = "--solver=";
		if (arg.substr(0, prefix.size()) != prefix) return false;
		const std::string_view value = arg.substr(prefix.size());
		if (value == "legacy") {
			out = ContinuousEngine::Legacy;
			return true;
		}
		if (value == "filter") {
			out = ContinuousEngine::Filter;
			return true;
		}
		return false;
	}

	struct SliceSpec
	{
		size_t start = 0;
		size_t end = 0;
		std::string outPath;
	};

	bool ParseSize(std::string_view text, size_t& out)
	{
		if (text.empty()) return false;
		size_t value = 0;
		const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
		if (result.ec != std::errc() || result.ptr != text.data() + text.size()) return false;
		out = value;
		return true;
	}

	bool ParseSlice(std::string_view arg, std::optional<SliceSpec>& out)
	{
		constexpr std::string_view prefix = "--slice=";
		if (arg.size() < prefix.size() || arg.substr(0, prefix.size()) != prefix) return false;
		const std::string_view rest = arg.substr(prefix.size());
		const size_t firstColon = rest.find(':');
		if (firstColon == std::string_view::npos) return false;
		const size_t secondColon = rest.find(':', firstColon + 1);
		if (secondColon == std::string_view::npos) return false;

		SliceSpec spec;
		if (!ParseSize(rest.substr(0, firstColon), spec.start) ||
		    !ParseSize(rest.substr(firstColon + 1, secondColon - firstColon - 1), spec.end)) {
			return false;
		}
		spec.outPath = std::string(rest.substr(secondColon + 1));
		if (spec.start < 2 || spec.end < spec.start || spec.outPath.empty()) return false;
		out = std::move(spec);
		return true;
	}

	int SliceRecording(const char* inputPath, const SliceSpec& spec, const std::optional<bool>& tilt, const calrec::ReplayOptions& options)
	{
		std::ifstream in(inputPath, std::ios::binary);
		if (!in) {
			std::fprintf(stderr, "%s: can't open\n", inputPath);
			return 2;
		}

		std::stringstream prefixStream;
		std::vector<std::string> sliceLines;
		sliceLines.reserve(std::min<size_t>(spec.end - spec.start + 1, 65536));
		std::string line;
		size_t lineNumber = 0;
		while (lineNumber < spec.end && std::getline(in, line)) {
			++lineNumber;
			if (!line.empty() && line.back() == '\r') line.pop_back();
			if (lineNumber < spec.start) {
				prefixStream << line << '\n';
			}
			else {
				sliceLines.push_back(std::move(line));
			}
		}
		const bool readFailed = in.bad();
		in.close();
		if (readFailed) {
			std::fprintf(stderr, "%s: read failed\n", inputPath);
			return 2;
		}
		if (lineNumber < spec.end) {
			std::fprintf(stderr, "%s: has only %zu lines, cannot slice %zu..%zu\n", inputPath, lineNumber, spec.start, spec.end);
			return 2;
		}

		CalibrationCalc calc;
		if (tilt) calc.solveTilt = *tilt;
		calrec::ReplayOptions prefixOptions = options;
		prefixOptions.keepSamples = false;
		const calrec::ReplayReport report = calrec::Replay(prefixStream, calc, prefixOptions);
		if (!report.ok) {
			std::fprintf(stderr, "%s: prefix replay failed: %s\n", inputPath, report.error.c_str());
			return 2;
		}

		const std::filesystem::path outPath(spec.outPath);
		std::filesystem::path tempPath = outPath;
		tempPath += ".tmp";
		{
			std::ofstream out(tempPath, std::ios::binary | std::ios::trunc);
			if (!out) {
				std::fprintf(stderr, "%s: can't open for writing\n", spec.outPath.c_str());
				return 2;
			}
			calrec::Recorder recorder(out);
			recorder.Begin(calc);
			for (const std::string& sliceLine : sliceLines) {
				out << sliceLine << '\n';
			}
			out.flush();
			out.close();
			if (!out) {
				std::error_code removeErr;
				std::filesystem::remove(tempPath, removeErr);
				std::fprintf(stderr, "%s: write failed\n", spec.outPath.c_str());
				return 2;
			}
		}
		std::error_code renameErr;
		std::filesystem::rename(tempPath, outPath, renameErr);
		if (renameErr) {
			std::error_code removeErr;
			std::filesystem::remove(tempPath, removeErr);
			std::fprintf(stderr, "%s: write failed (%s)\n", spec.outPath.c_str(), renameErr.message().c_str());
			return 2;
		}

		std::printf("sliced lines %zu..%zu -> %s (preamble + %zu lines)\n", spec.start, spec.end, spec.outPath.c_str(), sliceLines.size());
		return 0;
	}

	void PrintScore(const calscore::Score& score)
	{
		std::printf("  held-out offset spread per 30 s block: median %.2f mm, p95 %.2f mm (%zu blocks)\n", score.blockMedianMm,
		            score.blockP95Mm, score.blocks);
		std::printf("  held-out rotation spread per 30 s block: median %.3f deg, p95 %.3f deg\n", score.blockMedianDeg, score.blockP95Deg);
		std::printf("  offset from the whole-run median: rms %.2f mm, p95 %.2f mm (%zu samples)\n", score.wholeRmsMm, score.wholeP95Mm,
		            score.scoredSamples);
		std::printf("  calibration moved %zu times: total %.1f mm / %.2f deg, largest %.2f mm / %.3f deg\n", score.accepted,
		            score.churnTotalMm, score.churnTotalDeg, score.churnMaxMm, score.churnMaxDeg);
		std::printf("  gap to the reference fit at the headset: median %.2f mm, p95 %.2f mm (%zu samples)\n", score.headMedianMm,
		            score.headP95Mm, score.referenceSamples);
		std::printf("  gap to the reference fit 1 m below the headset: median %.2f mm, p95 %.2f mm\n", score.lowMedianMm, score.lowP95Mm);
		std::printf("  rotation gap to the reference fit: median %.3f deg, p95 %.3f deg\n", score.rotationMedianDeg, score.rotationP95Deg);
	}

	double Middle(std::vector<double> values, double fraction)
	{
		return calscore::detail::Percentile(std::move(values), fraction);
	}

	std::vector<calref::Fit> BuildReference(const calrec::ReplayReport& report)
	{
		const std::vector<calref::Row> rows = calref::BuildRows(report.kept);
		Eigen::Matrix3d start = Eigen::Matrix3d::Identity();
		for (const calrec::ReplayedSolve& solve : report.solves) {
			if (solve.recorded.valid) {
				start = solve.recorded.transformation.linear();
				break;
			}
		}

		const calref::Fit whole = calref::FitRows(rows.data(), rows.size(), start, true);
		const calref::Fit wholeNoLatency = calref::FitRows(rows.data(), rows.size(), start, false);
		const Eigen::Matrix3d yawOnly = Eigen::AngleAxisd(whole.yawDeg * EIGEN_PI / 180.0, Eigen::Vector3d::UnitY()).toRotationMatrix();
		const calref::Fit wholeYawOnly = calref::FitRows(rows.data(), rows.size(), yawOnly, true, false);
		std::printf("  whole-run fit: yaw %.3f deg, tilt %.3f deg, target lag %.1f ms, rms %.2f mm over %zu samples\n", whole.yawDeg,
		            whole.tiltDeg, whole.latency * 1000.0, whole.rmsMm, whole.used);
		const Eigen::Vector3d refUp = whole.calibration.linear().transpose() * Eigen::Vector3d::UnitY();
		std::printf("  reference up seen from target space: x %.5f, z %.5f\n", refUp.x(), refUp.z());
		std::printf("  whole-run fit without the lag term: rms %.2f mm; with tilt forced to zero: rms %.2f mm\n", wholeNoLatency.rmsMm,
		            wholeYawOnly.rmsMm);

		std::vector<calref::Fit> fits = calref::FitWindows(rows, whole.calibration.linear(), 120.0, 30.0, true);
		std::vector<double> tilt, lag, rms;
		for (const calref::Fit& fit : fits) {
			tilt.push_back(fit.tiltDeg);
			lag.push_back(fit.latency * 1000.0);
			rms.push_back(fit.rmsMm);
		}
		std::printf("  4-minute window fits (%zu): tilt median %.3f deg (p5 %.3f, p95 %.3f), lag median %.1f ms (p5 %.1f, p95 %.1f), rms "
		            "median %.2f mm\n",
		            fits.size(), Middle(tilt, 0.5), Middle(tilt, 0.05), Middle(tilt, 0.95), Middle(lag, 0.5), Middle(lag, 0.05),
		            Middle(lag, 0.95), Middle(rms, 0.5));
		return fits;
	}

}

int main(int argc, char** argv)
{
	Metrics::enableLogs = false;
	calrec::ReplayOptions options;
	std::optional<bool> tilt;
	std::optional<SliceSpec> slice;
	bool score = false;
	double moveMm = 0.0;
	int firstFile = 1;
	for (; firstFile < argc; ++firstFile) {
		const std::string_view arg = argv[firstFile];
		if (arg == "--score") {
			score = true;
		}
		else if (arg.substr(0, 8) == "--moves=") {
			moveMm = std::atof(std::string(arg.substr(8)).c_str());
		}
		else if (!ParseSwitch(arg, "--lock=", options.lockRelative) && !ParseSwitch(arg, "--static=", options.enableStatic) &&
		         !ParseSwitch(arg, "--tilt=", tilt) && !ParseSolver(arg, options.solver) && !ParseSlice(arg, slice)) {
			break;
		}
	}
	options.keepSamples = score;
	options.guardPairs = true;

	if (firstFile >= argc || std::string_view(argv[firstFile]).substr(0, 2) == "--") {
		std::fprintf(stderr, "usage: calibration_replay_tool [--lock=0|1] [--static=0|1] [--tilt=0|1] [--solver=legacy|filter] "
		                     "[--moves=mm] [--score] [--slice=start:end:out] <spacecal_replay.*.txt>...\n");
		return 2;
	}

	if (slice) {
		if (argc - firstFile != 1) {
			std::fprintf(stderr, "error: --slice requires exactly one input recording\n");
			return 2;
		}
		return SliceRecording(argv[firstFile], *slice, tilt, options);
	}

	int status = 0;
	for (int i = firstFile; i < argc; ++i) {
		std::ifstream in(argv[i], std::ios::binary);
		if (!in) {
			std::printf("%s: can't open\n", argv[i]);
			status = 2;
			continue;
		}

		CalibrationCalc calc;
		if (tilt) calc.solveTilt = *tilt;
		const calrec::ReplayReport report = calrec::Replay(in, calc, options);

		size_t matches = 0, accepted = 0, firstMismatch = 0;
		double worstMm = 0.0, worstDeg = 0.0;
		for (const calrec::ReplayedSolve& solve : report.solves) {
			if (solve.replayed.returned) ++accepted;
			if (calrec::SameOutcome(solve.recorded, solve.replayed)) {
				++matches;
			}
			else if (firstMismatch == 0) {
				firstMismatch = solve.line;
			}
			worstMm = std::max(worstMm, calrec::TranslationGapMm(solve.recorded.transformation, solve.replayed.transformation));
			worstDeg = std::max(worstDeg, calrec::RotationGapDeg(solve.recorded.transformation, solve.replayed.transformation));
		}

		std::printf("%s: %zu samples, %zu solves (%zu accepted now), %zu match the recording, worst gap %.4f mm / %.4f deg\n", argv[i],
		            report.samples, report.solves.size(), accepted, matches, worstMm, worstDeg);
		if (firstMismatch) std::printf("  first difference on line %zu\n", firstMismatch);
		if (moveMm > 0.0) {
			Eigen::AffineCompact3d last = Eigen::AffineCompact3d::Identity();
			bool have = false;
			for (const calrec::ReplayedSolve& solve : report.solves) {
				if (!solve.replayed.returned) continue;
				if (have) {
					const double mm = calrec::TranslationGapMm(last, solve.replayed.transformation);
					const double deg = calrec::RotationGapDeg(last, solve.replayed.transformation);
					if (mm >= moveMm) {
						std::printf("  move at line %zu, %zu samples in: %.1f mm / %.3f deg\n", solve.line, solve.samplesBefore, mm, deg);
					}
				}
				last = solve.replayed.transformation;
				have = true;
			}
		}
		if (score) {
			std::vector<double> rms;
			for (const calrec::ReplayedSolve& solve : report.solves) {
				if (std::isfinite(solve.rmsMm)) rms.push_back(solve.rmsMm);
			}
			if (!rms.empty())
				std::printf("  solve RMS: median %.3f mm, p95 %.3f mm, max %.3f mm (%zu solves)\n", Middle(rms, 0.50), Middle(rms, 0.95),
				            *std::max_element(rms.begin(), rms.end()), rms.size());
			std::printf("  filter: %zu samples admitted, %zu restarts, %zu mount replacements, %zu simulated Head-Lock releases, "
			            "%zu origin rebases, %zu tracker quarantines\n",
			            report.acceptedSamples, report.filterRestarts, report.mountReplacements, report.headLockReleases,
			            report.originRebases, report.trackerQuarantines);
			const std::vector<calref::Fit> reference = BuildReference(report);
			PrintScore(calscore::ScoreReplay(report, &reference));
		}
		if (!report.ok) {
			std::printf("  stopped: %s\n", report.error.c_str());
			status = 2;
		}
		else if (matches != report.solves.size()) {
			status = std::max(status, 1);
		}
	}
	return status;
}
