import argparse
import csv
import filecmp
import json
import math
import os
import re
import sys
from collections import Counter
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import cast


def finite(value: object, key: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        raise ValueError(f"Expected a finite number for {key}")
    return value


@dataclass(frozen=True, slots=True)
class Record:
    fields: dict[str, object]

    @classmethod
    def parse(cls, value: object) -> "Record":
        if not isinstance(value, dict):
            raise TypeError("Expected a JSON object")
        return cls(cast(dict[str, object], value))

    def number(self, key: str) -> float:
        return finite(self.fields[key], key)

    def pose_values(self, *keys: str) -> Iterator[float | bool | None]:
        for key in keys:
            if not self.fields:
                yield None
                continue
            value = self.fields[key]
            if key in {
                "connected",
                "valid",
                "apply_head_model",
                "drift_in_yaw",
                "callbacks_truncated",
            }:
                if not isinstance(value, bool):
                    raise ValueError(f"Expected a boolean for {key}")
                yield value
            elif key == "offset_s" and value is None:
                yield None
            else:
                yield finite(value, key)

    def token(self, key: str, pattern: str) -> str:
        value = self.text(key)
        if not re.fullmatch(pattern, value):
            raise ValueError(f"Invalid {key}")
        return value

    def count(self, key: str) -> int:
        value = self.number(key)
        if value < 0 or int(value) != value:
            raise ValueError(f"Expected a nonnegative integer for {key}")
        return int(value)

    def text(self, key: str) -> str:
        value = self.fields[key]
        if not isinstance(value, str):
            raise TypeError(f"Expected text for {key}")
        return value

    def child(self, key: str) -> "Record":
        return Record.parse(self.fields.get(key, {}))

    def children(self, key: str) -> Iterator["Record"]:
        values = self.fields[key]
        if not isinstance(values, list):
            raise TypeError(f"Expected an array for {key}")
        for value in cast(list[object], values):
            yield Record.parse(value)

    def vector(self, key: str, size: int) -> list[float | None]:
        values = self.fields.get(key, [None] * size)
        if not isinstance(values, list) or len(cast(list[object], values)) != size:
            raise ValueError(f"Expected {size} numbers for {key}")
        items = cast(list[object], values)
        return [None if item is None else finite(item, key) for item in items]


@dataclass(frozen=True, slots=True)
class Segment:
    path: Path
    session: str
    index: int
    qpc: float
    unix_ms: int
    build: str

    @classmethod
    def read(cls, path: Path) -> "Segment":
        with path.open("rb") as stream:
            header = stream.readline(65536)
        if not header:
            raise ValueError(f"{path.name} is empty")
        row = Record.parse(json.loads(header))
        if row.text("kind") != "session" or row.text("schema") != "spacecal.tracking/1":
            raise ValueError(f"Unsupported tracking format in {path.name}")
        return cls(
            path,
            row.token("session", r"[0-9]+-[0-9]+-[0-9]+"),
            row.count("segment"),
            row.number("qpc_s"),
            row.count("unix_ms"),
            row.text("app_build"),
        )

    def records(self) -> Iterator[Record]:
        with self.path.open("rb") as stream:
            stream.readline(65536)
            line_number = 1
            while line := stream.readline(16 * 1024 * 1024 + 1):
                line_number += 1
                if len(line) > 16 * 1024 * 1024:
                    raise ValueError(
                        f"{self.path.name} line {line_number} exceeds the segment limit"
                    )
                if not line.endswith(b"\n"):
                    sys.stderr.write(
                        f"Ignoring an unfinished last record in {self.path.name} at line {line_number}\n"
                    )
                    break
                try:
                    record = Record.parse(json.loads(line))
                    if record.text("kind") not in {"window", "incident", "mark"}:
                        raise ValueError("Unknown record kind")
                except (KeyError, TypeError, ValueError) as exc:
                    raise ValueError(
                        f"{self.path.name} line {line_number} is invalid ({exc})"
                    ) from exc
                yield record


def segments(path: Path) -> list[Segment]:
    if path.is_file():
        return [Segment.read(path)]
    if not path.is_dir():
        raise ValueError(f"Folder or recording does not exist ({path})")
    candidates: list[Segment] = []
    for file in path.glob("spacecal_tracking.*.jsonl"):
        try:
            candidates.append(Segment.read(file))
        except (
            OSError,
            KeyError,
            TypeError,
            ValueError,
            OverflowError,
            RecursionError,
        ) as exc:
            sys.stderr.write(f"Skipping {file.name} ({exc})\n")
    if not candidates:
        raise ValueError(
            f"No tracking logs in {path}. Enable Debug logs and connect Space Calibrator to SteamVR."
        )
    latest = max(candidates, key=lambda part: part.unix_ms)
    selected = sorted(
        (part for part in candidates if part.session == latest.session),
        key=lambda part: part.index,
    )
    parts: list[Segment] = []
    for part in selected:
        if parts and parts[-1].index == part.index:
            previous = parts[-1]
            if not filecmp.cmp(previous.path, part.path, shallow=False):
                raise ValueError(
                    f"Segment {part.index} has conflicting copies in {previous.path.name} and {part.path.name}"
                )
            sys.stderr.write(f"Skipping duplicate segment {part.path.name}\n")
        else:
            parts.append(part)
    if parts[-1].index + 1 != len(parts):
        sys.stderr.write(
            "Some segments of this session are missing. Showing the available data.\n"
        )
    return parts


def quantity(count: int, label: str) -> str:
    suffix = "" if count == 1 else "es" if label.endswith(("s", "ch")) else "s"
    return f"{count} {label}{suffix}"


@dataclass(slots=True)
class Distribution:
    count: int = 0
    mean: float = 0.0
    m2: float = 0.0
    maximum: float = -math.inf

    def add(self, row: Record, key: str) -> None:
        if row.fields[key] is None:
            return
        values = row.child(key)
        added = values.count("n")
        if not added:
            raise ValueError(f"Empty distribution for {key}")
        total = self.count + added
        delta = values.number("mean") - self.mean
        spread = delta**2 * self.count * added / total
        self.m2 += added * values.number("sd") ** 2 + spread
        self.mean += delta * added / total
        self.count = total
        self.maximum = max(self.maximum, values.number("max"))

    @property
    def sd(self) -> float:
        return math.sqrt(self.m2 / self.count)


@dataclass(slots=True)
class Device:
    model: str = ""
    callbacks: int = 0
    usable: int = 0
    losses: int = 0
    runtime_polls: int = 0
    runtime_usable: int = 0
    runtime_losses: int = 0
    bad_runtime: int = 0
    gaps: int = 0
    steps: int = 0
    longest_ms: float = 0.0
    intervals: Distribution = field(default_factory=Distribution)
    offsets: Distribution = field(default_factory=Distribution)

    def add(self, row: Record) -> None:
        self.model = row.text("model") or row.text("system") or self.model
        driver = row.child("driver")
        self.callbacks += driver.count("count")
        self.usable += driver.count("usable")
        self.losses += driver.count("losses")
        runtime = row.child("runtime")
        self.runtime_polls += runtime.count("count")
        self.runtime_usable += runtime.count("usable")
        self.runtime_losses += runtime.count("losses")
        self.bad_runtime += row.count("bad_runtime_pose")
        self.gaps += row.count("gaps")
        self.steps += row.count("large_steps")
        self.longest_ms = max(self.longest_ms, driver.number("longest_loss_ms"))
        self.intervals.add(row, "callback_ms")
        self.offsets.add(row, "offset_ms")

    def timing(self) -> str:
        stats = self.intervals
        timing: list[str] = []
        if stats.count and stats.mean > 0:
            timing.append(
                f"{1000 / stats.mean:.1f} Hz, {stats.sd:.2f} ms jitter, {stats.maximum:.1f} ms max interval"
            )
        if self.offsets.count:
            timing.append(f"{self.offsets.mean:.2f} ms mean offset")
        return ", ".join(timing)


@dataclass(slots=True)
class Summary:
    devices: dict[int, Device] = field(default_factory=dict)
    pairs: Counter[str] = field(default_factory=Counter)
    filter_stats: Counter[str] = field(default_factory=Counter)
    lag: Distribution = field(default_factory=Distribution)
    residual: Distribution = field(default_factory=Distribution)
    lock_polls: int = 0
    lock_changes: int = 0
    incidents: int = 0
    missed: int = 0
    dropped: int = 0
    suppressed: int = 0
    seconds: float = 0.0
    windows: int = 0

    def add(
        self, segment: Segment, record: Record, selected: int | None, show_all: bool
    ) -> None:
        self.dropped += record.count("dropped_records")
        if record.text("kind") != "window":
            device = int(record.number("device"))
            if device in {-1, selected} or selected is None:
                self.incidents += 1
                if not show_all and self.incidents > 8:
                    return
                when = record.number("trigger_qpc") - segment.qpc
                label = f"device {device}" if device >= 0 else "session"
                clipped = (
                    "  (clipped)" if record.fields.get("callbacks_truncated") else ""
                )
                sys.stdout.write(
                    f"  +{when:8.3f} s  {label}  {record.token('trigger', '[a-z_]+')}{clipped}\n"
                )
            return
        self.windows += 1
        self.seconds += record.number("end_qpc") - record.number("start_qpc")
        self.missed += record.count("missed_callbacks")
        self.suppressed += record.count("suppressed_triggers")
        pair = record.child("pair")
        for key in ("fresh", "admitted", "skewed", "gap", "solved", "solve_calls"):
            self.pairs[key] += pair.count(key)
        self.lag.add(pair, "lag_ms")
        self.residual.add(pair, "residual_ms")
        if record.fields.get("filter") is not None:
            stats = record.child("filter")
            for key in (
                "batches",
                "verified",
                "provisional",
                "holds",
                "legacy_fallbacks",
            ):
                self.filter_stats[key] += stats.count(key)
        if record.fields.get("head_lock") is not None:
            lock = record.child("head_lock")
            self.lock_polls += lock.count("polls")
            self.lock_changes += lock.count("changes")
        for device in record.children("devices"):
            index = device.count("id")
            if selected is None or index == selected:
                self.devices.setdefault(index, Device()).add(device)

    def write(self, show_all: bool) -> None:
        if not show_all and self.incidents > 8:
            sys.stdout.write(
                f"  {quantity(self.incidents - 8, 'more clip')}. Use --events to list all.\n"
            )
        if not self.windows:
            sys.stdout.write(
                "No completed windows yet. The first summary covers up to 30 seconds.\n"
            )
            return
        sys.stdout.write(
            f"{self.seconds:.1f} s across {quantity(self.windows, 'window')}, {quantity(self.missed, 'missed callback')}, "
            f"{quantity(self.dropped, 'dropped record')}, {quantity(self.suppressed, 'additional trigger')}\n"
        )
        if not self.devices:
            sys.stdout.write("  No matching devices in the completed windows.\n")
        for index, stats in sorted(self.devices.items()):
            label = f"  Device {index} {stats.model}".rstrip()
            if stats.callbacks:
                sys.stdout.write(
                    f"{label}  {stats.usable}/{stats.callbacks} usable callbacks, "
                    f"{quantity(stats.losses, 'input loss')} (longest {stats.longest_ms:.1f} ms), "
                    f"{quantity(stats.gaps, 'gap')}, {quantity(stats.steps, 'large step')}\n"
                )
                label = "  "
            if stats.runtime_polls:
                bad = ""
                if stats.bad_runtime:
                    noun = "matrix" if stats.bad_runtime == 1 else "matrices"
                    bad = f", {stats.bad_runtime} non-finite runtime {noun}"
                sys.stdout.write(
                    f"{label}  {stats.runtime_usable}/{stats.runtime_polls} usable runtime polls, "
                    f"{quantity(stats.runtime_losses, 'runtime loss')}{bad}\n"
                )
            elif not stats.callbacks:
                sys.stdout.write(f"{label}  No pose data\n")
            if timing := stats.timing():
                sys.stdout.write(f"    {timing}\n")
        pairs = self.pairs
        if sum(pairs.values()):
            sys.stdout.write(
                f"  Calibration admitted {pairs['admitted']}/{pairs['fresh']} fresh pairs, {pairs['skewed']} skewed, "
                f"{quantity(pairs['gap'], 'gap')}, {pairs['solved']}/{pairs['solve_calls']} successful solves\n"
            )
        if self.lag.count:
            sys.stdout.write(
                f"    Mean locked lag {self.lag.mean:.2f} ms over {quantity(self.lag.count, 'pair')}\n"
            )
        if self.residual.count:
            sys.stdout.write(
                f"    Residual skew {self.residual.mean:.2f} ms mean, {self.residual.sd:.2f} ms SD\n"
            )
        solver = self.filter_stats
        if solver:
            sys.stdout.write(
                f"  Filter  {quantity(solver['batches'], 'batch')}, {solver['verified']} verified, {solver['provisional']} provisional, "
                f"{quantity(solver['holds'], 'hold')}, {quantity(solver['legacy_fallbacks'], 'fallback')}\n"
            )
        if self.lock_polls:
            sys.stdout.write(
                f"  Head-Lock  {quantity(self.lock_changes, 'state, reason or rebase change')} "
                f"in {quantity(self.lock_polls, 'poll')}\n"
            )


def pose_rows(
    segment: Segment, record: Record, selected: int | None
) -> Iterator[list[object]]:
    kind = record.text("kind")
    trigger = None if kind == "window" else record.token("trigger", "[a-z_]+")
    for frame in record.children("frames"):
        qpc = frame.number("qpc")
        utc = segment.unix_ms + (qpc - segment.qpc) * 1000
        context = frame.child("context")
        for pose in frame.children("poses"):
            device = pose.count("id")
            if selected is not None and device != selected:
                continue
            driver = pose.child("driver")
            runtime = pose.child("runtime")
            yield [
                segment.session,
                segment.index,
                kind,
                trigger,
                qpc,
                round(utc, 3),
                device,
                *context.pose_values("reference", "target", "generation"),
                *driver.pose_values("qpc", *INPUTS),
                *driver.vector("xyz", 3),
                *driver.vector("wxyz", 4),
                *runtime.pose_values("qpc", "result", "connected", "valid"),
                *runtime.vector("matrix", 12),
                *runtime.vector("velocity", 3),
                *runtime.vector("angular_velocity", 3),
            ]


AXES = {
    "xyz": ("x", "y", "z"),
    "wxyz": ("qw", "qx", "qy", "qz"),
    "velocity": ("vx", "vy", "vz"),
    "angular_velocity": ("wx", "wy", "wz"),
    "acceleration": ("ax", "ay", "az"),
    "angular_acceleration": ("alpha_x", "alpha_y", "alpha_z"),
}
VECTORS = AXES | {
    f"{transform}_{name}": tuple(f"{transform}_{column}" for column in AXES[name])
    for transform in ("world_from_driver", "driver_from_head")
    for name in ("xyz", "wxyz")
}
CLIP_HEADER = (
    "session,segment,kind,trigger,trigger_qpc,callbacks_truncated,reference,target,"
    "generation,device,qpc,unix_ms,"
)
POSE_HEADER = (
    "session,segment,kind,trigger,qpc,unix_ms,device,reference,target,generation,"
    "driver_qpc,offset_s,driver_result,driver_connected,driver_valid,admission,epoch,"
    "basis,x,y,z,qw,qx,qy,qz,runtime_qpc,runtime_result,runtime_connected,"
    "runtime_valid,m00,m01,m02,m03,m10,m11,m12,m13,m20,m21,m22,m23,vx,vy,vz,wx,wy,wz\n"
)
PAIR_AXES = "r00", "r01", "r02", "r10", "r11", "r12", "r20", "r21", "r22", "x", "y", "z"
INPUTS = "offset_s", "result", "connected", "valid", "admission", "epoch", "basis"


def export_callbacks(parts: list[Segment], selected: int | None) -> None:
    writer = csv.writer(sys.stdout, lineterminator="\n")
    flags = ("drift_in_yaw", "apply_head_model")
    vectors = (column for columns in VECTORS.values() for column in columns)
    sys.stdout.write(CLIP_HEADER)
    writer.writerow([*INPUTS, *flags, *vectors])
    for part in parts:
        for record in part.records():
            kind = record.text("kind")
            if kind == "window":
                continue
            context = record.child("context")
            prefix = [
                part.session,
                part.index,
                kind,
                record.token("trigger", "[a-z_]+"),
                record.number("trigger_qpc"),
                *record.pose_values("callbacks_truncated"),
                *context.pose_values("reference", "target", "generation"),
            ]
            for sample in record.children("callbacks"):
                device = sample.count("id")
                if selected is not None and device != selected:
                    continue
                qpc = sample.number("qpc")
                utc = part.unix_ms + (qpc - part.qpc) * 1000
                clock = [device, qpc, round(utc, 3)]
                inputs = sample.pose_values(*INPUTS)
                posed = "xyz" in sample.fields
                model = sample.pose_values(*flags) if posed else (None, None)
                motion = (
                    item
                    for key, columns in VECTORS.items()
                    for item in sample.vector(key, len(columns))
                )
                writer.writerow([*prefix, *clock, *inputs, *model, *motion])


def export_pairs(path: Path) -> None:
    if not path.is_file():
        raise ValueError("Pass one spacecal_replay.*.txt file when using --pairs")
    writer = csv.writer(sys.stdout, lineterminator="\n")
    columns = [f"{role}_{axis}" for role in ("ref", "target") for axis in PAIR_AXES]
    with path.open("rb") as stream:
        if stream.readline(128).rstrip() != b"spacecal-replay 1":
            raise ValueError("Expected a Space Calibrator replay file")
        sys.stdout.write("line,span,ref_qpc,target_qpc,valid,app_s,")
        writer.writerow([*columns, "max_angular_rad_s", "max_linear_m_s"])
        span = 0
        count = 0
        line_number = 1
        while line := stream.readline(16 * 1024 * 1024 + 1):
            line_number += 1
            if len(line) > 16 * 1024 * 1024:
                raise ValueError(f"Replay line {line_number} exceeds the record limit")
            if line.startswith((b"clear", b"gap", b"ref-frame ", b"basis ")):
                span += 1
            if not line.startswith(b"pair "):
                continue
            fields = line.split()
            if len(fields) not in (29, 31) or fields[3] not in {b"0", b"1"}:
                raise ValueError(f"Invalid pose pair on line {line_number}")
            values = [float(value) for value in fields[1:]]
            if not all(math.isfinite(value) for value in values[:28]):
                raise ValueError(f"Non-finite pose or clock on line {line_number}")
            optional = [
                value if math.isfinite(value) else None for value in values[28:]
            ]
            speeds = optional or [None, None]
            pair = [line_number, span, *values[:2], int(values[2]), *values[3:28]]
            writer.writerow([*pair, *speeds])
            count += 1
        if not count:
            raise ValueError("This replay has no timestamped pose pairs")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Read a Space Calibrator tracking log or the latest session in a folder."
    )
    logs = Path.home() / "AppData/LocalLow/SpaceCalibrator/Logs"
    folder = Path(os.getenv("SPACECAL_LOG_DIR") or logs)
    parser.add_argument(
        "path",
        nargs="?",
        type=Path,
        default=folder,
        help="Tracking log, replay file or log folder",
    )
    parser.add_argument("--device", type=int, help="Only show this OpenVR device index")
    mode = parser.add_mutually_exclusive_group()
    choices = {
        "events": "List every incident and mark in the summary",
        "callbacks": "Write driver callbacks from incidents and marks as CSV",
        "poses": "Write pose samples as CSV on stdout",
        "pairs": "Export timestamped pairs from a spacecal_replay.*.txt file",
    }
    for name, text in choices.items():
        mode.add_argument(f"--{name}", action="store_true", help=text)
    args = parser.parse_args()
    try:
        if args.pairs:
            if args.device is not None:
                parser.error("--pairs needs both devices. Remove --device.")
            export_pairs(args.path)
            return 0
        parts = segments(args.path)
        if args.callbacks:
            export_callbacks(parts, args.device)
        elif args.poses:
            writer = csv.writer(sys.stdout, lineterminator="\n")
            sys.stdout.write(POSE_HEADER)
            for part in parts:
                for record in part.records():
                    writer.writerows(pose_rows(part, record, args.device))
        else:
            sys.stdout.write(f"Session {parts[0].session}  build {parts[0].build}\n")
            summary = Summary()
            for part in parts:
                for record in part.records():
                    summary.add(part, record, args.device, args.events)
            summary.write(args.events)
    except (
        OSError,
        TypeError,
        ValueError,
        KeyError,
        OverflowError,
        RecursionError,
    ) as exc:
        sys.stderr.write(f"Could not read tracking data ({exc})\n")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
