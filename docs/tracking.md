# Tracking logs

Turn on **Settings > Diagnostics & Maintenance > Debug logs** while connected to SteamVR. Development builds keep it on. If a tracker jumps or your headset drifts, click **Mark logs**. It saves the preceding second of recent motion. Automatic captures also work while the dashboard is closed.

Open `%USERPROFILE%\AppData\LocalLow\SpaceCalibrator\Logs`. To use another folder, set `SPACECAL_LOG_DIR` to an absolute path in the environments of the overlay and SteamVR before they start.

The tracking files stay local. They contain device models, times, movement and calibration transforms. They omit device serial numbers. Review recordings before sharing them.

## Check a session

From the repository, run these commands with Python 3.10 or newer. No extra packages are needed.

```powershell
python -I scripts/tracking.py
python -I scripts/tracking.py --events
python -I scripts/tracking.py --device 5 --poses > poses.csv
python -I scripts/tracking.py --callbacks > callbacks.csv
```

The reader selects the newest session and combines its available segments. Pass a folder to read a different location, or a specific `spacecal_tracking.*.jsonl` file for one segment. The summary lists the first eight captures. Use `--events` to list them all. Replace 5 with the OpenVR index shown in your summary. Indices can change after reconnects.

| What happened | Where to look | What to check |
| --- | --- | --- |
| A tracker stuttered | Session summary | Callback rate, interval jitter, longest gap and loss counts |
| A pose jumped briefly | `--callbacks` | Input time, tracking result, rotation, translation and velocity around the event |
| A device looked wrong in SteamVR | `--poses` | Input and runtime clocks, tracking flags and coordinate systems |
| Calibration stalled | `window.pair` and `window.filter` | Rejection reasons, timing error, provisional mounts, holds and fallbacks |
| Head-Lock shifted after standby | `window.head_lock` and `headlock_incident_*.txt` | State changes, origin changes and output corrections |

### Export a calibration recording

Use `--pairs` on a `spacecal_replay.*.txt` file, including recordings from earlier builds. This example selects the newest replay in the default folder.

```powershell
$folder = "$env:USERPROFILE\AppData\LocalLow\SpaceCalibrator\Logs"
$file = Get-ChildItem $folder -Filter 'spacecal_replay.*.txt' |
    Sort-Object LastWriteTime -Descending | Select-Object -First 1
python -I scripts/tracking.py $file.FullName --pairs > pairs.csv
```

Each row is a timestamped calibration input after pairing, interpolation, scale and any reference offset. The solver can still reject it. Each pose has nine row-major rotation entries followed by XYZ translation in metres. The final two columns give the greater angular and linear speeds of the two devices when recorded.

Start a new series at each file or change of `span`. A span changes after a gap, reset or frame change. The reader skips old samples retained for solver continuity. Use the callback data to measure input rates. The interval between solver pairs depends on how often the overlay runs.

## Read the JSON Lines format

Each complete line in a `spacecal_tracking.*.jsonl` file is one JSON object. Check for `schema` equal to `spacecal.tracking/1` on the first line. When reading a live file, wait for the final newline before parsing a record. Missing measurements appear as absent fields or JSON `null` and as empty cells in CSV.

| `kind` | Contents |
| --- | --- |
| `session` | Session ID, zero-based segment, process ID, application and driver builds, channel, protocol, clock anchors and coordinate conventions |
| `window` | About 30 seconds of counters, timing, settings, per-device health and roughly one frame per second. A clean stop writes a final partial window. |
| `incident` | First trigger, device, time, up to one second of overlay frames on either side and a short burst of driver callbacks |
| `mark` | A user marker, recent frames and up to one second of preceding driver callbacks |

Sort segments by `segment` within `session`. Clips overlap regular samples and can appear before their containing window. Count totals from windows only. For a timeline, sort by device and sample time and remove duplicates from overlapping clips. Split the series at disconnects, device reassignment and changes of `epoch` or `basis`.

### Clocks and coordinates

* `qpc` and `*_qpc` use Windows performance-counter seconds. Calculate approximate Unix milliseconds as `unix_ms + 1000 * (qpc - qpc_s)` using the session header. The reader does this for pose and callback CSVs. Use QPC differences for elapsed time. The header also anchors the application clock `app_s` and metrics clock `metrics_s`.
* A callback's `qpc` is its arrival time. Add the signed `offset_s` to obtain the driver's reported pose time. Negative offsets describe older poses and positive offsets describe prediction. An overlay frame can repeat a stale callback.
* `--callbacks` exports driver-local XYZ and WXYZ, world-from-driver and driver-from-head transforms, velocity, acceleration, tracking flags and continuity IDs. Distances use metres, velocities use m/s or rad/s and accelerations use m/s² or rad/s². Drivers can leave unused values at zero. Invalid or disconnected inputs retain their flags and clocks.
* `--poses` exports saved overlay frames. `driver_qpc` identifies the latest input. Its XYZ and WXYZ include the world-from-driver transform. Non-headset input precedes Space Calibrator smoothing and offsets. The headset can already include a retained reference basis.
* `runtime_qpc` dates the separate OpenVR poll in `TrackingUniverseRawAndUncalibrated`. Its matrix is row-major 3×4 with translation in `m03`, `m13` and `m23`. Align timestamps and coordinate systems before computing differences.
* `context` records the selected reference and target, calibration generation, mode (0 continuous, 1 Head-Lock), state, smoothing, freeze and target visibility settings, and the profile when available. Frame context is sampled at the overlay tick. Clip context is the latest state at capture completion.
* `result` follows OpenVR tracking codes, including 200 for running normally, 201 for out of range and 300 for rotation only. `admission` is 0 for ready, 1 during origin recovery and 2 for unavailable. A valid pose can still fail admission.

### Counters and limits

`driver` counts input callbacks. `runtime` counts overlay polls, including connected devices that send no driver callbacks. The device list skips never-used slots. `bad_runtime_pose` counts connected poses marked valid by OpenVR that contain a non-finite matrix element. They do not count as usable. A loss is a transition from usable to unusable. A silent driver can cause a gap without reporting an invalid pose. `lost_ms` covers the current window. `longest_loss_ms` includes any earlier part of an ongoing loss.

Ranges give `n`, `min`, `mean`, `max` and population standard deviation `sd`. The reader combines intervals across windows, including pauses. Its callback rate can differ from the display refresh rate.

`pair.raw_skew_ms` is reference time minus target time before applying the lag estimate. `pair.residual_ms` subtracts the lag. `filter` counts batches and decisions. `head_lock.states` and `head_lock.reasons` count polls indexed by the [protocol enums](../src/common/Protocol.h). The latest driver counters can span several windows. Take differences within a driver session.

Automatic triggers include tracking loss, callback gaps over 100 ms, large steps, a change of basis, Head-Lock holds or rebases, and missed shared-memory inputs. A large step exceeds both 100 mm and 6 m/s, or both 15° and 720°/s, between usable inputs at most 100 ms apart. Fast intentional motion can also trigger this check.

* The selected reference, target and Head-Lock share one automatic clip every 30 seconds. All other devices share another. Devices that normally report less than ten times a second, such as base stations, do not count as gaps. `suppressed_triggers` counts further triggers. Each clip holds up to 48 overlay frames, plus up to 1,024 callbacks from the affected device, the reference and the target covering roughly 250 ms either side of the event. A mark holds up to 2,048 callbacks. Clicks within a second share a capture. `callbacks_truncated` flags a capacity limit.
* `missed_callbacks` counts unreadable or overwritten shared-memory inputs. `dropped_records` reports queued or unwritable records lost before the next successful write. The overlay writes JSON on a separate thread with an eight-record queue. A sudden shutdown can lose an unfinished window or clip.
* Tracking files rotate at 16 MiB. When opening a segment, the writer prunes older tracking files to a 256 MiB budget and a 14-day age limit. CSV metrics and calibration replays have separate limits.
* The driver independently saves up to eight `headlock_incident_*.txt` files for output limiting, an unverified origin or mount, or a large rebase. Each includes recent history and up to 256 follow-up events. For continuous diagnosis, set `SPACECAL_HEADLOCK_TRACE=1` before SteamVR starts. `headlock_trace.txt` rotates at 16 MiB with one backup. Remove the setting after the test.
