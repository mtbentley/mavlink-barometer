# MAVLink telemetry: upstream behavior checks

This document is dedicated to the public domain under [CC0 1.0 Universal](https://creativecommons.org/publicdomain/zero/1.0/). This dedication does not cover the repository’s code or third-party material.

The most consequential result for log analysis: **a clean, ten-packet log reported 95.49% packet loss**. Both readers returned every packet in order. The difference was in the reader's accounting, not the network.

These are synthetic, local tests, not flight observations. They exercise upstream software directly, without this project's encoder. They do not establish code provenance. **No match found** means a search of public upstream issues, PRs and relevant history found no exact report. It is not a claim of discovery. **Related** means a discussion or proposed change overlaps the finding; it does not necessarily fix it. No issues were filed as part of these checks.

## Reproduce

Linux, Python 3.11+, in a fresh virtual environment. Use a non-UTC timezone to expose GPX timestamp errors. The runner creates temporary logs, runs the CLI tools, and uses loopback UDP only. It prints observations rather than requiring old bugs to persist. A successful exit means the probes ran; inspect the output for discrepancies.

```sh
python3 -m venv .venv-probes
. .venv-probes/bin/activate
python -m pip install 'pymavlink==2.4.50' lxml
export MAVLINK20=1 MAVLINK_DIALECT=common TZ=America/New_York
python verify_pymavlink.py
```

Append `--c-receiver` to either probe command to include the pinned v1 C parser (Git, C compiler and executable `TMPDIR` required).

For the source comparison use the same environment, substituting the following for the final command. `--tools` selects the matching CLI directory; `PYTHONPATH` selects the library. Run from the repository root. The XML and generator are pinned independently.

```sh
work=$(mktemp -d)
git clone -q https://github.com/ArduPilot/pymavlink.git "$work/pymavlink"
git -C "$work/pymavlink" checkout -q d49cee2f182ae3e95d263ca295bb7736501d08db
git clone -q https://github.com/mavlink/mavlink.git "$work/mavlink"
git -C "$work/mavlink" checkout -q 8cd1fd9bf2d1d4cbe2e8a1db6e4f8062faef7212
export PYTHONPATH="$work"
python - "$work" <<'PY'
import sys
from pathlib import Path
from pymavlink.generator import mavgen
root = Path(sys.argv[1])
for version, folder in [('1.0', 'v10'), ('2.0', 'v20')]:
    out = root / 'pymavlink/dialects' / folder / 'common.py'
    out.parent.mkdir(parents=True, exist_ok=True)
    opts = mavgen.Opts(str(out), wire_protocol=version, language='Python3', validate=False)
    if not mavgen.mavgen(opts, [str(root / 'mavlink/message_definitions/v1.0/common.xml')]):
        raise SystemExit('generation failed')
PY
python verify_pymavlink.py --tools "$work/pymavlink/tools"
unset PYTHONPATH
```

Unless noted, results below reproduced on both [pymavlink 2.4.50](https://pypi.org/project/pymavlink/2.4.50/) with its bundled dialect and [d49cee2](https://github.com/ArduPilot/pymavlink/tree/d49cee2f182ae3e95d263ca295bb7736501d08db) with [common.xml](https://github.com/mavlink/mavlink/tree/8cd1fd9bf2d1d4cbe2e8a1db6e4f8062faef7212/message_definitions/v1.0). The two dialects contain different metadata, so a difference is not by itself evidence of a code regression.

## MAVLink 1 compatibility and payload access

**Forcing v1 output is not equivalent to using the v1 binding.** The [protocol excludes extension fields from MAVLink 1](https://mavlink.io/en/guide/define_xml_element.html#message_extensions). With the same source IDs and sequence, `pressure(1).pack(link, force_mavlink1=True)` on a v2 binding includes two extra zero bytes for the unprovided differential temperature. The [Python packer](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/generator/mavgen_python.py#L348-L360) skips v2 zero trimming without shortening the payload to the v1 base fields. No matching upstream report found.

| Common dialect | Native v1 message types tested | Longer forced v1 payloads | Byte-identical controls |
|---|---:|---:|---:|
| 2.4.50 wheel | 140 | 49 | 91 |
| Pinned source | 142 | 52 | 90 |

`--c-receiver` passes each of the following frames separately through the [official v1 C parser](https://github.com/mavlink/c_library_v1/blob/c00c1bf604246fd73cb580c990a9013d1ec51860/mavlink_helpers.h#L347-L356). These checks establish actual rejection for the pressure example, not for every type in the sweep.

| Frame | Payload bytes | Default parser | `MAVLINK_CHECK_MESSAGE_LENGTH` |
|---|---:|---|---|
| Native v1 `SCALED_PRESSURE` | 14 | Accepted | Accepted |
| Forced v1 `SCALED_PRESSURE` | 16 | Accepted | Rejected |
| Native and forced `ATTITUDE` | 28 | Accepted | Accepted |

**Decoded v2 payload accessor (fixed upstream).** For the ordinary unsigned v2 pressure frame, `get_payload()` returns 18 bytes instead of the declared 14 in 2.4.50. The extra prefix is the component ID and three message-ID bytes. The pinned source returns 14: [PR #1229](https://github.com/ArduPilot/pymavlink/pull/1229) changed the fixed six-byte offset to the actual header length. This affects the raw accessor, not the decoded pressure value.

## Log reading and recording

### A pressure filter returns the wrong reading

`pressure_filters()` writes two heartbeats, then four `SCALED_PRESSURE` readings in this order: system 42 at 990 hPa, 43 at 1010, 42 at 1010, 43 at 990. Run `mavlogdump.py --types SCALED_PRESSURE --source-system 43 --condition 'SCALED_PRESSURE.press_abs > 1000' filters.tlog`. Only the order of the two initial heartbeats changes between runs.

| First heartbeat | System 43 without condition | System 43 with condition | Python `recv_match` with condition, then select 43 |
|---|---|---|---|
| 42 | 1010, 990 | **990** | 1010 |
| 43 | 1010, 990 | 1010 | 1010 |

The [CLI](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/tools/mavlogdump.py#L252-L256) evaluates the condition against `mlog.messages`, the cache for the system selected by the first vehicle heartbeat. `--source-system` filters the output but does not select the cache. [PR #1027](https://github.com/ArduPilot/pymavlink/pull/1027) fixed this distinction in the Python reader, not the CLI. No exact CLI report found. For this single-field test, export system 43 without the condition and filter its rows afterward.

### Filtering by type can hide changes used by a condition

In a single-system log, three pressure readings (990, 1010, 990 hPa) each precede an `ATTITUDE` record (at 2, 4, 6 seconds respectively). With the same condition as above, only the middle attitude qualifies. Sequential `mavlogfile.recv_match(type='ATTITUDE', condition=...)` returns it. The indexed reader and `mavlogdump.py --types ATTITUDE` return none. This uses one fixed filter throughout, and pressure is available before the first attitude.

The [indexed reader](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavutil.py#L1657-L1705) skips later pressure updates because the [CLI requests only the output types](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/tools/mavlogdump.py#L197-L221). Asking for `--types ATTITUDE,SCALED_PRESSURE` restores the 4-second attitude; discard pressure rows afterward. No matching upstream report found.

### Copying a log changes which link delivered its packets

**No matching report found.** `copy_links()` creates 100 consecutive `SCALED_PRESSURE` records at 10 ms intervals, starting at Unix microsecond 1700000000000000. All have link ID 0. It compares the original to the output of `mavlogdump.py --quiet --output copy.tlog link0.tlog`, then runs `mavlogdump.py --link 0` on each.

| File | Link 0 | Link 3 | Records shown by `--link 0` |
|---|---:|---:|---:|
| Original | 100 | 0 | 100 |
| Copy | 72 | 28 | 72 |

All 100 MAVLink frames are byte-identical. The difference is in the eight-byte record prefixes: 28 are one microsecond smaller. For example, 1700000000140000 becomes 1700000000139999. The [reader](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavutil.py#L1470-L1482) converts integer microseconds to floating-point seconds and extracts a link ID from the original low two bits. The [exporter](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/tools/mavlogdump.py#L273-L283) multiplies back and truncates. This changes `00` to `11` on affected records. The incidence depends on timestamps; 28% is not a general loss rate.

### Reader state and recording

[`readers()`](verify_pymavlink.py) writes alternating `ATTITUDE` and `SCALED_PRESSURE` packets from one source. Sequence numbers start at zero and wrap normally. It compares the default indexed `.tlog` reader (`mavmmaplog`) with `mavlogfile` reading the same bytes sequentially. Each filter experiment opens a fresh reader.

| Finding | Observation and control | Upstream status |
|---|---|---|
| Phantom packet loss | Before the first user read, the indexed reader already counts two packets. After 10 it reports 12 received and 254 lost. After 260 it reports 262 received and 254 lost (49.22%). The sequential reader reports 10 or 260 received and zero lost. | No match found |
| Timeout ignored at EOF | After the last packet, `recv_match(blocking=True, timeout=0.05)` returns `None` on the sequential reader but the indexed reader still waits when a 500 ms watchdog interrupts it. Its [loop](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavutil.py#L1687-L1714) uses the timeout for each wait, never as a deadline. | No match found. [#1352](https://github.com/ArduPilot/pymavlink/pull/1352) concerns clock choice, not this missing deadline. |
| Future data affects conditions | `SCALED_PRESSURE.press_abs > 1000` matches `ATTITUDE` sequence 0, before the first pressure reading. Sequential reading first matches pressure at sequence 1. | No match found |
| Changing filters skips or repeats messages | Asking for attitude then pressure returns sequences 0 and 9 instead of 0 and 1. An unfiltered read followed by an attitude filter returns 0 twice instead of 0 and 2. | No match found |
| Empty UDP recording | `setup_logfile_raw()` and `setup_logfile()` produce zero bytes after three successful UDP reads, even after closing both files. The file-reader control writes 78 and 102 bytes respectively. | [Open #419](https://github.com/ArduPilot/pymavlink/issues/419) reports the timestamped case; raw logging shares the same path. |
| Local send failure counted as success | A valid loopback send delivers 26 bytes. A send to port 0 returns normally with the same one-packet, 26-byte increment, despite `sendto` on that socket returning `EINVAL` directly. Also observed separately with `ENETUNREACH` in a loopback-only namespace. This concerns local submission, not guaranteed UDP delivery. | No match found; counters may measure attempts, but the caller gets no failure indication. |

[Building the index](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavutil.py#L1593-L1606) reads the first packet of each type through the ordinary receive path. Rewinding the file does not undo those updates. The ordering problem is separate: [`skip_to_type`](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavutil.py#L1657-L1705) builds its list on the first filtered call. The [UDP override](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavutil.py#L1041-L1080) skips the base reader's logging and suppresses socket errors on write.

### Cached values disagree with received messages

`caches()` starts with a single source (system 42, component 1). The first two cases use the sequential reader, so they do not depend on fast indexing.

| Finding | Observation and control | Upstream status |
|---|---|---|
| Parameter lookup depends on how the target was selected | After heartbeat discovery, set `target_component = 1`. A `PARAM_VALUE` for `TEST_PARAM` arrives with value 12.5, yet `param('TEST_PARAM')` returns `None`. Explicitly assigning `target_system = 42` before selecting component 1 returns 12.5. Both paths display target 42:1. The [discovery path](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavutil.py#L426-L432) sets `sysid` directly, bypassing the [parameter-key update](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavutil.py#L223-L248). | No exact match found. [#107](https://github.com/ArduPilot/pymavlink/issues/107) concerns multiple sources. |
| Stale base mode | The decoded `HEARTBEAT.base_mode` is 1 but `reader.base_mode` is 0. This is the cached property, not a failure to decode the heartbeat. | Related: [#1022](https://github.com/ArduPilot/pymavlink/pull/1022) moved state updates per system; [its diff](https://github.com/ArduPilot/pymavlink/commit/fdca42a1d8a0127eba97c5816681d2beeee1dbcd) removed the heartbeat assignment. No exact report found. |
| Phantom sensor instances | The indexed reader adds `DISTANCE_SENSOR[-56]` for unsigned ID 200. For `DEBUG_FLOAT_ARRAY` IDs 513 and 514 it adds keys 1 and 2. Those spurious keys point to the first instance (7) even after all records have been read. The correct keys also exist at EOF. The sequential reader has only correct keys. | The signed-byte case was [reported in review of #1290](https://github.com/ArduPilot/pymavlink/pull/1290#issuecomment-5802462717). No matching report found for loss of the high byte of a 16-bit ID. |

The [indexer](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavutil.py#L1609-L1643) treats scalar instances as one signed byte regardless of XML type. Separately, at open it associates every initial key with the first message of that type: even `DISTANCE_SENSOR[9]` initially points at ID 7. Reading through ID 9 corrects that entry, but does not remove invented keys.

## Export and inspection tools

| Finding | Reproduction and result | Upstream status |
|---|---|---|
| CSV column shift | `mavlogdump.py --format csv --types STATUSTEXT` produces five header columns. Python's CSV reader sees five values for `pressure OK` but six for `pressure, OK`. The text is not quoted. | No match found. [#1350](https://github.com/ArduPilot/pymavlink/pull/1350) concerns the tab alias, not quoting. |
| Array columns shift ordinary battery data | The same quoting problem affects numeric lists without any user text. `--types BATTERY_STATUS --format csv` gives 15 headings and 27 values. Reading by header position gives `4000` (cell voltage) for `battery_remaining` instead of `80`. With `--csv_sep ';'` and a matching reader, the row has 15 values and reports 80. | No match found. This is another consequence of the same CSV formatter, not a separate root cause. |
| Nonstandard JSON for unknown wind | [WIND_COV](https://mavlink.io/en/messages/common.html#WIND_COV) specifies NaN for unknown wind. Both `to_json()` and `mavlogdump.py --format json` emit bare `NaN` for unknown `wind_z`, invalid under [RFC 8259 §6](https://www.rfc-editor.org/rfc/rfc8259#section-6). The zero-wind control has no nonstandard tokens. | No match found. Python's default JSON parser accepts this extension. |
| Verbose output aborts | `mavlogdump.py --verbose` exits 1 with `TypeError` for both `TRAJECTORY_REPRESENTATION_WAYPOINTS` and `TRAJECTORY_REPRESENTATION_BEZIER`. The source build also fails on `FOLLOW_TARGET` and `ESC_INFO`. Normal output succeeds for all these fixtures. | No match found |
| First sample discarded | A single `SCALED_PRESSURE` record produces no output under `--reduce-rate 10`; without the option it prints once. | [Reported; PR #1276](https://github.com/ArduPilot/pymavlink/pull/1276), related [#1033](https://github.com/ArduPilot/pymavlink/issues/1033) |
| Unknown values converted into measurements | GPX export turns `GPS_RAW_INT.vel` and `cog` of 65535 (unknown) into 655.35 m/s and 655.35°. A control of 1234 and 9000 becomes 12.34 m/s and 90°. | Related: [PR #1346](https://github.com/ArduPilot/pymavlink/pull/1346) handles unknown values but proposes writing zero for GPX. |
| False time in air | `mavflighttime.py` reports one second in air at a fixed position with three 3D fixes and speeds `[0, unknown, 0]`, versus zero seconds for `[0, 0, 0]`. | Related: [PR #1346](https://github.com/ArduPilot/pymavlink/pull/1346) proposes skipping unknown speed. |
| Valid points dropped | GPX export retains four of six input points. It drops both a 3D fix at latitude 0, longitude 30 and one at latitude 51.5, longitude 0. Neither is `(0, 0)`. | No match found |
| Incorrect fix and course | GPX output labels a 2D fix `3d`. For `GLOBAL_POSITION_INT` moving east at 5 m/s with yaw north, it writes heading 0° as course instead of 90°. | No match found |
| Local time labeled UTC | Unix second 1700000000 in New York exports as `17:13:20Z` in 2.4.50 and correctly as `22:13:20Z` in the source build. | [Fixed by #1351](https://github.com/ArduPilot/pymavlink/pull/1351) |

The [verbose formatter](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavutil.py#L2880-L2930) uses scalar angle conversion or hex formatting on lists. The probe tries one encodable fixture per message type, then runs each failing case through the actual CLI: 2 of 210 types failed on the release, 4 of 235 on the source build. Fixtures test field shapes, not physical realism. See also [CSV output](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/tools/mavlogdump.py#L321-L330) and [GPX conversion](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/tools/mavtogpx.py#L26-L113).

## What survives a round trip?

`round_trips()` checks one unsigned frame per common message type with fixed sender and sequence, ASCII text and exactly representable numeric values. The decoded dictionaries matched and repacking reproduced every byte: 140 v1 and 210 v2 types on the release, 142 v1 and 235 v2 on the pinned source. This checks field order and ordinary values, not every possible input.

- **Custom scalar `char` fails on NUL.** `arrays()` generates a validated dialect, packs `b'\0'` and decodes it successfully. Without any edits, repacking raises `struct.error: char format requires a bytes object of length 1`. The [decoder strips trailing NULs](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/generator/mavgen_python.py#L1222-L1225), leaving zero bytes for a field that needs exactly one. A printable `C` works, as does NUL in a separately generated `char[1]` dialect. No exact report found; [#452](https://github.com/ArduPilot/pymavlink/issues/452) discusses raw buffers, not scalar repacking.
- **UTF-8 `STATUSTEXT` survives direct repacking but not JSON reconstruction.** The [field specifies UTF-8](https://mavlink.io/en/messages/common.html#STATUSTEXT). For `20 °C`, the [generated ASCII decoder](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/generator/mavgen_python.py#L617-L629) replaces the two degree-sign bytes with two replacement characters. Both `.text` and `to_json()` contain `20 ��C`. Rebuilding from that text changes the frame; repacking the decoded object preserves its original bytes. ASCII `20 C` survives both paths. No exact report found; [#1238](https://github.com/ArduPilot/pymavlink/pull/1238) concerns accepting Python strings as input.

## Generated Python in everyday use

- **A punctuation change breaks import.** `enum_descriptions()` validates a custom dialect, generates a Python module, then loads it. The enum entry description `Sensor says "OK".` works. Remove just the period and the generator still prints `Generated … OK`, but loading the module raises `SyntaxError`. The final quote touches the [triple-quoted string delimiter](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/generator/mavgen_python.py#L498-L511). Related: [#1334 review](https://github.com/ArduPilot/pymavlink/pull/1334#issuecomment-6785315019) identified the collision when stripping trailing whitespace. Preserving that whitespace does not help descriptions that end directly in a quote. A final period works; check generated modules with `python -m py_compile` before distributing them.
- **Editing a status message changes the preview but not the transmitted text.** In `round_trips()`, assigning `text = 'updated'` and `severity = 4` to a decoded `STATUSTEXT` changes both in `to_dict()`. After packing and decoding, severity is 4 but text is still `original`. The [packer uses the saved raw bytes](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/generator/mavgen_python.py#L616-L632), not the public string. Constructing a fresh message with the updated bytes works. No exact report found; [#1225](https://github.com/ArduPilot/pymavlink/issues/1225) concerns constructor input types. This is a surprising API distinction, not a claim that in-place editing is documented.
- **Unchanged battery messages compare unequal.** Omit `voltages_ext` when encoding `BATTERY_STATUS` and the [generated default](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/generator/mavgen_python.py#L780-L789) is a tuple of four zeros. Decoding yields a list of four zeros. Both `==` and dictionary equality fail even though repacking produces identical bytes. Pass `[0, 0, 0, 0]` explicitly and both comparisons pass. No matching report found. This affects round-trip tests and change detection, not the readings on the wire.

## Analysis helpers and code generation

These are not failures of the underlying wire format. The helpers do not always specify the accepted message types.

| Finding | Reproduction and result | Upstream status |
|---|---|---|
| IMU units | At zero rotation, equivalent `SCALED_IMU` and `HIGHRES_IMU` inputs yield Z acceleration −9.81 vs −0.0962 and X gyro 57.296 vs 0.0573. [The helpers](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavextra.py#L750-L766) apply milli-g and milliradian scaling even to SI inputs. | No match found; `HIGHRES_IMU` support is not explicit. |
| Coordinate scale | `distance_two` gives 111.19 m for `GPS_RAW_INT` points 0.001° apart but 8,895,594 m for equivalent `GLOBAL_POSITION_INT` points. Both use degrees × 10⁷. | [Already noted in review of #1374](https://github.com/ArduPilot/pymavlink/pull/1374#issuecomment-7618933583), not the vertical-distance fix itself. |
| Undefined airspeed ratio | Calling [`airspeed_ratio`](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/mavextra.py#L670-L676) with a decoded `VFR_HUD` raises `NameError: name 'ratio' is not defined`. | No match found |
| Single-element numeric arrays | Validated custom XML with `uint16_t[1]` or `float[1]` packs a sequence, decodes a scalar and raises `TypeError` on repack. Scalar `uint16_t` and `uint16_t[2]` round-trip. [Decode logic](https://github.com/ArduPilot/pymavlink/blob/d49cee2f182ae3e95d263ca295bb7736501d08db/generator/mavgen_python.py#L1177-L1192) treats length one as scalar. | No match found; custom-dialect edge case. |

## Previously reported C SDK and QGroundControl behavior

Run `python verify_rollover.py` separately with Git, a C compiler, a C++11 compiler, network access and an executable `TMPDIR`. This runs the actual C parser and extracted, hash-checked QGC counter arithmetic, not the GUI.

- [C SDK 02611a3](https://github.com/mavlink/c_library_v2/blob/02611a3425372d1e52b6de2b51036048ea3d6ec1/mavlink_helpers.h#L1033-L1058): `mavlink_parse_char` output status reports the next expected sequence, not the last received as the [field comment](https://github.com/mavlink/c_library_v2/blob/02611a3425372d1e52b6de2b51036048ea3d6ec1/mavlink_types.h#L245-L248) suggests. `packet_rx_drop_count` reports parser errors, not missing sequence numbers. Both discussed in [#36](https://github.com/mavlink/mavlink/issues/36#issuecomment-62792161); see also [#277](https://github.com/ArduPilot/pymavlink/issues/277). Treat this as an API documentation discrepancy.
- QGC 4.4.5: receiving 254 then 0 with 255 removed counts zero losses instead of one. [Fixed in #12911](https://github.com/mavlink/qgroundcontrol/pull/12911). The newer pinned calculation counts correctly in all six cases, including clean wrap and multi-packet gaps.
