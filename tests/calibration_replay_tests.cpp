#include <iostream>

#include "Calibration.h"
#include "CalibrationMetrics.h"
#include "CalibrationRecording.h"
#include "calibration_replay_score.h"
#include "calibration_scenario.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

CalibrationContext CalCtx;

namespace {

	int failures = 0;

#define CHECK(cond)                                                                                                                        \
	do {                                                                                                                                   \
		if (!(cond)) {                                                                                                                     \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);                                                                     \
			++failures;                                                                                                                    \
		}                                                                                                                                  \
	} while (0)

	constexpr size_t kWindow = 100;

	calrec::SolveOutcome Capture(const CalibrationCalc& calc, bool returned, bool lerp)
	{
		calrec::SolveOutcome outcome;
		outcome.returned = returned;
		outcome.lerp = lerp;
		outcome.valid = calc.isValid();
		outcome.relativeCalibrated = calc.isRelativeTransformationCalibrated();
		outcome.transformation = calc.Transformation();
		outcome.relative = calc.RelativeTransformation();
		return outcome;
	}

	struct Session
	{
		std::vector<calrec::SolveOutcome> outcomes;
		size_t accepted = 0;
	};

	void RunContinuous(CalibrationCalc& calc, const Scenario& s, size_t from, size_t to, Session& session)
	{
		for (size_t i = from; i < to; ++i) {
			calc.PushSample(s.samples[i]);
			if (calc.SampleCount() < kWindow) continue;
			while (calc.SampleCount() > kWindow)
				calc.ShiftSample();
			if (i % 5 != 0) continue;

			calc.lockRelativePosition = i >= 300 && i < 340;
			calc.enableStaticRecalibration = i < 360;
			bool lerp = false;
			const bool returned = calc.ComputeIncremental(lerp, 1.5, 0.005, false);
			session.outcomes.push_back(Capture(calc, returned, lerp));
			if (returned) ++session.accepted;

			if (i == 250) {
				for (size_t k = 0; k < kWindow / 10; ++k)
					calc.ShiftSample();
			}
		}
	}

	void StartContinuous(CalibrationCalc& calc)
	{
		calc.Clear();
		calc.setRelativeTransformation(Eigen::AffineCompact3d::Identity(), false);
	}

	calrec::ReplayReport ReplayText(const std::string& text, CalibrationCalc& calc, const calrec::ReplayOptions& options = {})
	{
		std::istringstream in(text);
		return calrec::Replay(in, calc, options);
	}

	size_t CountMatches(const calrec::ReplayReport& report, const Session& session)
	{
		size_t matches = 0;
		for (size_t i = 0; i < report.solves.size() && i < session.outcomes.size(); ++i) {
			const bool recorded = calrec::SameOutcome(report.solves[i].recorded, session.outcomes[i]);
			const bool replayed = calrec::SameOutcome(report.solves[i].replayed, session.outcomes[i]);
			if (recorded && replayed) {
				++matches;
			}
			else if (matches == i) {
				std::printf("  solve %zu (line %zu) differs: recorded %d, replayed %d\n", i, report.solves[i].line, (int)recorded,
				            (int)replayed);
			}
		}
		return matches;
	}

	void TestContinuousSessionReplaysExactly()
	{
		const Scenario s = MakeScenario(400, 5, 0.0005);
		CalibrationCalc live;
		std::ostringstream log;
		calrec::Recorder recorder(log);
		recorder.Begin(live);
		live.observer = &recorder;
		StartContinuous(live);
		Session session;
		RunContinuous(live, s, 0, s.samples.size(), session);
		live.observer = nullptr;

		CalibrationCalc replayed;
		const calrec::ReplayReport report = ReplayText(log.str(), replayed);
		CHECK(report.ok);
		if (!report.ok) std::printf("  %s\n", report.error.c_str());
		CHECK(report.samples == s.samples.size());
		CHECK(report.solves.size() == session.outcomes.size());
		CHECK(CountMatches(report, session) == session.outcomes.size());
		CHECK(session.accepted > 0);
		CHECK(session.accepted < session.outcomes.size());
		CHECK(replayed.SampleCount() == live.SampleCount());

		const double mm = calrec::TranslationGapMm(live.Transformation(), s.calibration);
		const double deg = calrec::RotationGapDeg(live.Transformation(), s.calibration);
		CHECK(live.isValid());
		CHECK(mm < 5.0);
		CHECK(deg < 0.5);
		std::printf("  continuous: %zu solves, %zu accepted, all replayed exactly; %.3f mm and %.4f deg from the truth\n",
		            session.outcomes.size(), session.accepted, mm, deg);
	}

	void TestRecordingStartedMidSessionReplaysExactly()
	{
		const Scenario s = MakeScenario(400, 9, 0.0005);
		CalibrationCalc live;
		StartContinuous(live);
		Session before;
		RunContinuous(live, s, 0, 220, before);
		CHECK(live.isValid());

		std::ostringstream log;
		calrec::Recorder recorder(log);
		recorder.Begin(live);
		live.observer = &recorder;
		Session after;
		RunContinuous(live, s, 220, s.samples.size(), after);
		live.observer = nullptr;

		CalibrationCalc replayed;
		const calrec::ReplayReport report = ReplayText(log.str(), replayed);
		CHECK(report.ok);
		if (!report.ok) std::printf("  %s\n", report.error.c_str());
		CHECK(report.solves.size() == after.outcomes.size());
		CHECK(CountMatches(report, after) == after.outcomes.size());
		std::printf("  mid-session: %zu solves after the snapshot, %zu accepted\n", after.outcomes.size(), after.accepted);
	}

	void TestOneshotReplaysExactly()
	{
		const Scenario s = MakeScenario(100, 21, 0.0005);
		CalibrationCalc live;
		std::ostringstream log;
		calrec::Recorder recorder(log);
		recorder.Begin(live);
		live.observer = &recorder;
		live.Clear();
		live.enableStaticRecalibration = false;
		for (const Sample& sample : s.samples)
			live.PushSample(sample);
		Session session;
		for (const bool ignoreOutliers : {false, true}) {
			const bool returned = live.ComputeOneshot(ignoreOutliers);
			session.outcomes.push_back(Capture(live, returned, false));
		}
		live.observer = nullptr;

		CalibrationCalc replayed;
		const calrec::ReplayReport report = ReplayText(log.str(), replayed);
		CHECK(report.ok);
		CHECK(report.solves.size() == 2);
		CHECK(CountMatches(report, session) == 2);
		CHECK(!report.solves.empty() && !report.solves[0].call.incremental);
		CHECK(report.solves.size() == 2 && report.solves[1].call.ignoreOutliers);
	}

	void TestCrlfRecordingReplays()
	{
		const Scenario s = MakeScenario(120, 13, 0.0005);
		CalibrationCalc live;
		std::ostringstream log;
		calrec::Recorder recorder(log);
		recorder.Begin(live);
		live.observer = &recorder;
		StartContinuous(live);
		Session session;
		RunContinuous(live, s, 0, s.samples.size(), session);
		live.observer = nullptr;

		std::string text;
		for (const char c : log.str()) {
			if (c == '\n') text += '\r';
			text += c;
		}
		CalibrationCalc replayed;
		const calrec::ReplayReport report = ReplayText(text, replayed);
		CHECK(report.ok);
		CHECK(CountMatches(report, session) == session.outcomes.size());
	}

	void TestReplayDoesNotRecordItself()
	{
		const Scenario s = MakeScenario(120, 17, 0.0005);
		CalibrationCalc live;
		std::ostringstream log;
		calrec::Recorder recorder(log);
		recorder.Begin(live);
		live.observer = &recorder;
		StartContinuous(live);
		Session session;
		RunContinuous(live, s, 0, s.samples.size(), session);
		live.observer = nullptr;

		CalibrationCalc replayed;
		std::ostringstream echo;
		calrec::Recorder echoRecorder(echo);
		replayed.observer = &echoRecorder;
		const calrec::ReplayReport report = ReplayText(log.str(), replayed);
		CHECK(report.ok);
		CHECK(echo.str().empty());
		CHECK(replayed.observer == &echoRecorder);
	}

	void TestNumbersRoundTripBitForBit()
	{
		const double values[] = {0.1,
		                         -0.0,
		                         1e-300,
		                         std::numeric_limits<double>::denorm_min(),
		                         std::numeric_limits<double>::max(),
		                         -std::numeric_limits<double>::infinity(),
		                         EIGEN_PI,
		                         -1.0 / 3.0,
		                         2.5e-310,
		                         123456789.123456789,
		                         -7e22,
		                         std::numeric_limits<double>::quiet_NaN()};
		Sample sample;
		sample.valid = true;
		sample.timestamp = 1.0 / 7.0;
		int k = 0;
		for (int r = 0; r < 3; ++r) {
			for (int c = 0; c < 3; ++c) {
				sample.ref.rot(r, c) = values[k++ % 12];
				sample.target.rot(r, c) = values[(k + 5) % 12];
			}
		}
		for (int i = 0; i < 3; ++i) {
			sample.ref.trans(i) = values[k++ % 12];
			sample.target.trans(i) = values[(k + 5) % 12];
		}

		std::ostringstream log;
		calrec::Recorder recorder(log);
		CalibrationCalc empty;
		recorder.Begin(empty);
		recorder.OnSample(sample);

		CalibrationCalc replayed;
		const calrec::ReplayReport report = ReplayText(log.str(), replayed);
		CHECK(report.ok);
		CHECK(replayed.SampleCount() == 1);
		if (replayed.SampleCount() != 1) return;

		const Sample& back = replayed.Samples().front();
		auto same = [](double a, double b) {
			return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b) || (std::isnan(a) && std::isnan(b));
		};
		bool all = same(back.timestamp, sample.timestamp) && back.valid;
		for (int r = 0; r < 3; ++r) {
			for (int c = 0; c < 3; ++c) {
				all = all && same(back.ref.rot(r, c), sample.ref.rot(r, c)) && same(back.target.rot(r, c), sample.target.rot(r, c));
			}
		}
		for (int i = 0; i < 3; ++i) {
			all = all && same(back.ref.trans(i), sample.ref.trans(i)) && same(back.target.trans(i), sample.target.trans(i));
		}
		CHECK(all);
		CHECK(std::signbit(back.ref.rot(0, 1)));
	}

	std::string ValidRecording()
	{
		const Scenario s = MakeScenario(110, 23, 0.0005);
		CalibrationCalc live;
		std::ostringstream log;
		calrec::Recorder recorder(log);
		recorder.Begin(live);
		live.observer = &recorder;
		StartContinuous(live);
		Session session;
		RunContinuous(live, s, 0, s.samples.size(), session);
		return log.str();
	}

	std::string ReplaceLine(const std::string& text, size_t number, const std::string& replacement)
	{
		std::string out;
		size_t line = 1;
		size_t start = 0;
		while (start < text.size()) {
			size_t end = text.find('\n', start);
			if (end == std::string::npos) end = text.size();
			out += line == number ? replacement : text.substr(start, end - start);
			out += '\n';
			start = end + 1;
			++line;
		}
		return out;
	}

	std::string LineOf(const std::string& text, size_t number)
	{
		std::istringstream in(text);
		std::string line;
		for (size_t i = 0; i < number && std::getline(in, line); ++i) {}
		return line;
	}

	size_t FirstLine(const std::string& text, const std::string& prefix)
	{
		std::istringstream in(text);
		std::string line;
		for (size_t n = 1; std::getline(in, line); ++n) {
			if (line.rfind(prefix, 0) == 0) return n;
		}
		return 0;
	}

	void ExpectError(const std::string& text, const std::string& prefix)
	{
		CalibrationCalc calc;
		std::ostringstream echo;
		calrec::Recorder echoRecorder(echo);
		calc.observer = &echoRecorder;
		const calrec::ReplayReport report = ReplayText(text, calc);
		CHECK(!report.ok);
		CHECK(report.error.rfind(prefix, 0) == 0);
		CHECK(calc.observer == &echoRecorder);
		if (report.ok || report.error.rfind(prefix, 0) != 0)
			std::printf("  expected an error starting '%s', got '%s'\n", prefix.c_str(), report.error.c_str());
	}

	void TestMalformedRecordingsAreRejected()
	{
		const std::string good = ValidRecording();
		CalibrationCalc check;
		CHECK(ReplayText(good, check).ok);

		ExpectError("", "empty recording");
		ExpectError(ReplaceLine(good, 1, "spacecal-replay 2"), "line 1:");
		ExpectError(ReplaceLine(good, 1, "something else"), "line 1:");

		ExpectError(ReplaceLine(good, 2, "clear 1"), "line 2:");

		const size_t sampleLine = FirstLine(good, "sample ");
		CHECK(sampleLine > 0);
		if (sampleLine > 0) {
			const std::string sample = LineOf(good, sampleLine);
			const std::string where = "line " + std::to_string(sampleLine) + ":";
			ExpectError(ReplaceLine(good, sampleLine, sample.substr(0, sample.size() / 2)), where);
			ExpectError(ReplaceLine(good, sampleLine, sample + " 1"), where);
			ExpectError(ReplaceLine(good, sampleLine, "sample 2" + sample.substr(8)), where);
			ExpectError(ReplaceLine(good, sampleLine, "sample 1 0.5x" + sample.substr(sample.find(' ', 9))), where);
			ExpectError(ReplaceLine(good, sampleLine, "teleport 1 2 3"), where);
		}

		const size_t solveLine = FirstLine(good, "solve ");
		CHECK(solveLine > 0);
		if (solveLine > 0) {
			const std::string solve = LineOf(good, solveLine);
			const std::string where = "line " + std::to_string(solveLine) + ":";
			ExpectError(ReplaceLine(good, solveLine, solve.substr(0, solve.rfind(' '))), where);
		}
	}

	void StartTrustedFilter(CalibrationCalc& calc, const Scenario& s)
	{
		calc.engine = ContinuousEngine::Filter;
		calc.Clear();
		calc.setRelativeTransformation(s.mount, true);
	}

	calrec::ReplayOptions SolverOptions(ContinuousEngine engine)
	{
		calrec::ReplayOptions options;
		options.solver = engine;
		return options;
	}

	void TestFilterSessionReplaysExactlyWithSolverFlag()
	{
		const Scenario s = MakeScenario(600, 33, 0.0005);
		CalibrationCalc live;
		std::ostringstream log;
		calrec::Recorder recorder(log);
		recorder.Begin(live);
		live.observer = &recorder;
		StartTrustedFilter(live, s);
		Session session;
		RunContinuous(live, s, 0, s.samples.size(), session);
		live.observer = nullptr;
		CHECK(session.accepted > 0);
		CHECK(live.FilterActive());

		CalibrationCalc withFilter;
		const calrec::ReplayReport filtered = ReplayText(log.str(), withFilter, SolverOptions(ContinuousEngine::Filter));
		CHECK(filtered.ok);
		if (!filtered.ok) std::printf("  %s\n", filtered.error.c_str());
		CHECK(filtered.solves.size() == session.outcomes.size());
		CHECK(CountMatches(filtered, session) == session.outcomes.size());
		CHECK(withFilter.engine == ContinuousEngine::Filter);

		CalibrationCalc withLegacy;
		const calrec::ReplayReport legacy = ReplayText(log.str(), withLegacy, SolverOptions(ContinuousEngine::Legacy));
		CHECK(legacy.ok);
		CHECK(legacy.solves.size() == session.outcomes.size());
		CHECK(withLegacy.engine == ContinuousEngine::Legacy);
		CHECK(!withLegacy.Filter().HasCalibration());

		CalibrationCalc untouched;
		const calrec::ReplayReport byDefault = ReplayText(log.str(), untouched);
		CHECK(byDefault.ok);
		CHECK(untouched.engine == ContinuousEngine::Legacy);
		std::printf("  solver flag: filter replay matched %zu of %zu solves; legacy replay of the same recording ran %zu\n",
		            CountMatches(filtered, session), session.outcomes.size(), legacy.solves.size());
	}

	void TestSolverFlagOverridesRecordedEngine()
	{
		const Scenario s = MakeScenario(400, 35, 0.0005);
		CalibrationCalc live;
		std::ostringstream log;
		calrec::Recorder recorder(log);
		recorder.Begin(live);
		live.observer = &recorder;
		StartContinuous(live);
		Session session;
		RunContinuous(live, s, 0, s.samples.size(), session);
		live.observer = nullptr;

		CalibrationCalc legacy;
		const calrec::ReplayReport legacyReport = ReplayText(log.str(), legacy, SolverOptions(ContinuousEngine::Legacy));
		CHECK(legacyReport.ok);
		CHECK(CountMatches(legacyReport, session) == session.outcomes.size());

		CalibrationCalc filter;
		const calrec::ReplayReport filterReport = ReplayText(log.str(), filter, SolverOptions(ContinuousEngine::Filter));
		CHECK(filterReport.ok);
		CHECK(filterReport.solves.size() == session.outcomes.size());
		for (const calrec::ReplayedSolve& solve : filterReport.solves)
			CHECK(solve.replayed.transformation.matrix().allFinite());
	}

	std::string RecordSession(const Scenario& s, bool trusted)
	{
		CalibrationCalc live;
		std::ostringstream log;
		calrec::Recorder recorder(log);
		recorder.Begin(live);
		live.observer = &recorder;
		if (trusted) {
			StartTrustedFilter(live, s);
		}
		else {
			StartContinuous(live);
		}
		Session session;
		RunContinuous(live, s, 0, s.samples.size(), session);
		live.observer = nullptr;
		return log.str();
	}

	void CheckOddReplay(const std::string& name, const std::string& text)
	{
		for (const ContinuousEngine engine : {ContinuousEngine::Legacy, ContinuousEngine::Filter}) {
			CalibrationCalc calc;
			const calrec::ReplayReport report = ReplayText(text, calc, SolverOptions(engine));
			CHECK(report.ok);
			if (!report.ok) std::printf("  %s: %s\n", name.c_str(), report.error.c_str());
			bool finite = calc.Transformation().matrix().allFinite() && calc.RelativeTransformation().matrix().allFinite();
			for (const calrec::ReplayedSolve& solve : report.solves)
				finite = finite && solve.replayed.transformation.matrix().allFinite() && solve.replayed.relative.matrix().allFinite();
			CHECK(finite);
			CHECK(calc.Filter().Covariance().allFinite());
			std::printf("  %s (%s): %zu samples, %zu solves, finite %d\n", name.c_str(),
			            engine == ContinuousEngine::Filter ? "filter" : "legacy", report.samples, report.solves.size(), finite ? 1 : 0);
		}
	}

	Scenario Variant(const Scenario& base, size_t count, void (*edit)(Sample&, size_t))
	{
		Scenario s = base;
		s.samples.resize(count);
		for (size_t i = 0; i < count; ++i)
			edit(s.samples[i], i);
		return s;
	}

	void TestOddReplayInputs()
	{
		const Scenario base = MakeScenario(3000, 37, 0.0005);

		const Scenario still = Variant(base, 3000, [](Sample& sample, size_t i) {
			sample =
			    Sample(Pose(Eigen::AffineCompact3d::Identity()), Pose(Eigen::AffineCompact3d::Identity()), 0.01 * static_cast<double>(i));
		});
		CheckOddReplay("still head", RecordSession(still, true));

		const Scenario zeroDt = Variant(base, 1500, [](Sample& sample, size_t) { sample.timestamp = 5.0; });
		CheckOddReplay("zero dt", RecordSession(zeroDt, true));

		const Scenario duplicates =
		    Variant(base, 1500, [](Sample& sample, size_t i) { sample.timestamp = 0.01 * static_cast<double>(i / 2); });
		CheckOddReplay("duplicate timestamps", RecordSession(duplicates, true));

		const Scenario backwards = Variant(base, 1500, [](Sample& sample, size_t i) { sample.timestamp = -0.01 * static_cast<double>(i); });
		CheckOddReplay("time running backwards", RecordSession(backwards, false));

		const Scenario huge = Variant(base, 1500, [](Sample& sample, size_t i) {
			if (i % 5 != 0) return;
			sample.ref.trans *= 1.0e6;
			sample.target.trans *= 1.0e6;
		});
		CheckOddReplay("huge translations", RecordSession(huge, true));
	}

	void TestLoggingOffAttachesNothing()
	{
		Metrics::enableLogs = false;
		CalibrationCalc calc;
		calrec::SyncWithLogging(calc);
		CHECK(calc.observer == nullptr);
	}

	void TestFilterStateNoiseFloorAndSessionConfirmedRoundTrip()
	{
		Scenario s = MakeScenario(1600, 41, 0.0028);
		std::mt19937 rotRng(42);
		std::normal_distribution<double> rotNoise(0.0, 0.28 * jointcal::kDeg);
		for (Sample& sample : s.samples) {
			sample.target.rot = jointcal::Exp(jointcal::Vec3(rotNoise(rotRng), rotNoise(rotRng), rotNoise(rotRng))) * sample.target.rot;
		}
		CalibrationCalc live;
		StartTrustedFilter(live, s);
		for (const Sample& sample : s.samples)
			live.PushSample(sample);
		const jointcal::FilterCheckpoint before = live.Filter().Checkpoint();
		CHECK(before.sessionConfirmed);
		CHECK(before.estSigR > jointcal::kNoiseFloorR * 1.3);
		CHECK(before.estSigT > jointcal::kNoiseFloorT * 1.3);

		std::ostringstream log;
		calrec::Recorder recorder(log);
		recorder.Begin(live);

		CalibrationCalc replayed;
		const calrec::ReplayReport report = ReplayText(log.str(), replayed);
		CHECK(report.ok);
		if (!report.ok) std::printf("  %s\n", report.error.c_str());
		const jointcal::FilterCheckpoint after = replayed.Filter().Checkpoint();
		CHECK(after.sessionConfirmed == before.sessionConfirmed);
		CHECK(after.estSigR == before.estSigR);
		CHECK(after.estSigT == before.estSigT);

		const size_t stateLine = FirstLine(log.str(), "filter-state ");
		CHECK(stateLine > 0);
		if (stateLine > 0) {
			std::string legacy = LineOf(log.str(), stateLine);
			for (int drop = 0; drop < 3; ++drop) {
				const size_t pos = legacy.rfind(' ');
				CHECK(pos != std::string::npos);
				if (pos != std::string::npos) legacy.resize(pos);
			}
			CalibrationCalc legacyReplayed;
			const calrec::ReplayReport legacyReport = ReplayText(ReplaceLine(log.str(), stateLine, legacy), legacyReplayed);
			CHECK(legacyReport.ok);
			const jointcal::FilterCheckpoint legacySnap = legacyReplayed.Filter().Checkpoint();
			CHECK(!legacySnap.sessionConfirmed);
			CHECK(legacySnap.estSigR == jointcal::kNoiseFloorR);
			CHECK(legacySnap.estSigT == jointcal::kNoiseFloorT);
		}
	}

	void TestQuestProReconnectBaseShiftRecovery()
	{
		const std::string path = std::string(SPACECAL_TEST_FIXTURE_DIR) + "/questpro_vd_jump2_reconnect.txt";
		std::ifstream in(path, std::ios::binary);
		CHECK(in.is_open());
		if (!in) return;

		CalibrationCalc calc;
		calrec::ReplayOptions options;
		options.keepSamples = true;
		options.guardPairs = true;
		const calrec::ReplayReport report = calrec::Replay(in, calc, options);
		CHECK(report.ok);
		if (!report.ok) {
			std::printf("  questpro reconnect: %s\n", report.error.c_str());
			return;
		}
		CHECK(report.originRebases >= 1);
		CHECK(report.filterRestarts >= 1);
		CHECK(report.mountReplacements == 0);
		CHECK(report.trackerQuarantines == 0);

		size_t gapSample = report.kept.size();
		for (size_t i = 1; i < report.kept.size(); ++i) {
			if (report.kept[i].timestamp - report.kept[i - 1].timestamp > 30.0) {
				gapSample = i;
				break;
			}
		}
		CHECK(gapSample < report.kept.size());

		size_t firstPostGap = report.solves.size();
		size_t firstRecordedHeld = report.solves.size();
		size_t recordedRecovery = report.solves.size();
		size_t firstReplayedRecovery = report.solves.size();
		size_t finiteRmsCount = 0;
		double maxAcceptedRmsMm = 0.0;
		for (size_t i = 0; i < report.solves.size(); ++i) {
			const calrec::ReplayedSolve& solve = report.solves[i];
			if (solve.replayed.returned) {
				CHECK(std::isfinite(solve.rmsMm));
				if (std::isfinite(solve.rmsMm)) {
					++finiteRmsCount;
					maxAcceptedRmsMm = std::max(maxAcceptedRmsMm, solve.rmsMm);
					CHECK(solve.rmsMm < 12.0);
				}
			}
			if (solve.samplesBefore <= gapSample) continue;
			if (firstPostGap == report.solves.size()) firstPostGap = i;
			if (firstRecordedHeld == report.solves.size() && !solve.recorded.returned) firstRecordedHeld = i;
			if (firstRecordedHeld < report.solves.size() && recordedRecovery == report.solves.size() && solve.recorded.returned) {
				recordedRecovery = i;
			}
			if (firstReplayedRecovery == report.solves.size() && solve.replayed.returned) firstReplayedRecovery = i;
		}

		CHECK(finiteRmsCount > 0);
		CHECK(firstPostGap < firstRecordedHeld);
		CHECK(firstRecordedHeld < recordedRecovery);
		CHECK(recordedRecovery < report.solves.size());
		CHECK(firstReplayedRecovery >= firstPostGap);
		CHECK(firstReplayedRecovery < recordedRecovery);

		size_t postRecoveryAccepted = 0;
		double maxPostStepMm = 0.0;
		double maxPostStepDeg = 0.0;
		double finalRmsMm = 0.0;
		if (firstReplayedRecovery < report.solves.size()) {
			Eigen::AffineCompact3d prev = report.solves[firstReplayedRecovery].replayed.transformation;
			for (size_t i = firstReplayedRecovery + 1; i < report.solves.size(); ++i) {
				const calrec::ReplayedSolve& solve = report.solves[i];
				if (!solve.replayed.returned) continue;
				++postRecoveryAccepted;
				maxPostStepMm = std::max(maxPostStepMm, calrec::TranslationGapMm(prev, solve.replayed.transformation));
				maxPostStepDeg = std::max(maxPostStepDeg, calrec::RotationGapDeg(prev, solve.replayed.transformation));
				if (std::isfinite(solve.rmsMm)) finalRmsMm = solve.rmsMm;
				prev = solve.replayed.transformation;
			}
		}
		CHECK(postRecoveryAccepted > 0);
		CHECK(maxPostStepMm < 5.0);
		CHECK(maxPostStepDeg < 0.5);
		CHECK(finalRmsMm > 0.0 && finalRmsMm < 5.0);

		const calscore::Score score = calscore::ScoreReplay(report);
		CHECK(score.accepted > 0);
		CHECK(score.scoredSamples > 0);
		CHECK(std::isfinite(score.wholeRmsMm) && score.wholeRmsMm < 60.0);

		std::printf("  questpro reconnect: %zu solves, early recovery at #%zu (recorded #%zu), max RMS %.2f mm, final RMS %.2f mm, "
		            "post-recovery step %.2f mm / %.3f deg, whole RMS %.2f mm\n",
		            report.solves.size(), firstReplayedRecovery, recordedRecovery, maxAcceptedRmsMm, finalRmsMm, maxPostStepMm,
		            maxPostStepDeg, score.wholeRmsMm);
	}

}

int main()
{
	Metrics::enableLogs = false;

	TestContinuousSessionReplaysExactly();
	TestRecordingStartedMidSessionReplaysExactly();
	TestOneshotReplaysExactly();
	TestFilterSessionReplaysExactlyWithSolverFlag();
	TestSolverFlagOverridesRecordedEngine();
	TestOddReplayInputs();
	TestCrlfRecordingReplays();
	TestReplayDoesNotRecordItself();
	TestNumbersRoundTripBitForBit();
	TestMalformedRecordingsAreRejected();
	TestLoggingOffAttachesNothing();
	TestFilterStateNoiseFloorAndSessionConfirmedRoundTrip();
	TestQuestProReconnectBaseShiftRecovery();

	if (failures) {
		std::printf("%d calibration replay check(s) failed\n", failures);
		return 1;
	}
	std::printf("calibration replay tests passed\n");
	return 0;
}
