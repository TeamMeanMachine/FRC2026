---
name: analyze-wpilog
description: Analyze WPILOG log files from FRC robots using the wpilog-parser library with TypeScript.
license: MIT
---

# wpilog-parser

WPILOG is the binary log format used by logging libraries in the FRC ecosystem. The wpilog-parser library makes it easy to read and analyze the log files using TS/JS.

## Creating a project

1. Init a project using `pnpm init` or similar
2. Add `wpilog-parser` as a dependency
3. Catalog the entries in the WPILOG file before deciding what to analyze

   ```sh
   pnpm wpilog catalog ./example.wpilog
   ```

   The default output is plaintext. Use `--json`, `--jsonl`/`--ndjson`, or `--csv` when another format is more useful.

## Handling `.wpilogxz` files

AdvantageKit writes XZ-compressed `.wpilogxz` logs. Standard integrity checks like `xz -l` may report `Compressed data is corrupt` if the process exited before writing the XZ EOF trailer, even when the inner WPILOG data is intact.

Use streaming decompression instead of rejecting the file:

```python
import lzma

with open("./example.wpilogxz", "rb") as f:
    dec = lzma.LZMADecompressor()
    raw = dec.decompress(f.read())  # dec.eof may be False if the trailer is missing
```

Confirm the decompressed bytes start with `b"WPILOG"`, and check whether the final WPILOG record parsed cleanly rather than relying on `xz -l`.

If `node`/`pnpm` are not installed, you can parse the decompressed bytes directly using Python's stdlib `struct` module (or save `raw` to a `.wpilog` file if using another tool).

## Analyzing logs

Use `parseDataLog` to parse DataLog bytes. Filter by `entry.name` and narrow on `type`:

```ts
import { readFile } from 'node:fs/promises';
import { isDataRecord, parseDataLog, RecordType } from 'wpilog-parser';

const bytes = await readFile('./example.wpilog');

for (const record of parseDataLog(bytes)) {
	if (!isDataRecord(record)) continue;

	if (record.entry.name === '/Robot/Intake/Voltage' && record.type === RecordType.Double) {
		console.log(record.timestamp, record.payload);
	}
}
```

### Decoding structs

```ts
import { parseDataLog, RecordType } from 'wpilog-parser';

for (const record of parseDataLog(bytes)) {
	if (record.type === RecordType.Struct && record.entry.name === '/Robot/Localization/EstimatedPose') {
		console.log(record.timestamp, record.payload);
		// 18688018 {
		//   translation: { x: 10.289, y: 0.47 },
		//   rotation: { value: 1.5707961072652017 },
		// }
	}
}
```

Protobuf entries (types like `proto:wpi.proto.ProtobufPose2d`) are decoded the same way, as `RecordType.Protobuf` records with a `messageName` and the same field names as WPILib's structs.
Unset message fields are left out of protobuf payloads, so check for them before reading nested fields.

### Strict mode

```ts
for (const record of parseDataLog(bytes, { strict: true })) {
	// throws on orphan data records instead of skipping
}
```

### Invalid values

Parsing throws on a value that can't be decoded, such as a struct or protobuf value that doesn't match its schema. To read the rest of the log anyway, yield those values as `raw` records:

```ts
for (const record of parseDataLog(bytes, { invalidValues: 'raw' })) {
	// record.type is 'raw' for values that couldn't be decoded
}
```

## Robot state cheatsheet

When DriverStation logging is on, every WPILOG has these `boolean` entries:

| Entry            | Meaning                                                             |
| ---------------- | ------------------------------------------------------------------- |
| `/DS:enabled`    | `true` while the robot is enabled (any mode).                       |
| `/DS:autonomous` | `true` during autonomous. `false` means teleop (unless `/DS:test`). |
| `/DS:test`       | `true` during test mode.                                            |
| `/DS:estop`      | `true` if e-stopped.                                                |

The mode flags (`autonomous`, `test`) reflect what the DS _would_ run if enabled, so check `/DS:enabled` together with them. Timestamps are microseconds (`number`). They can be negative for values set before logging started, such as NetworkTables values published before the log was opened.

### AdvantageKit DriverStation entries

Direct AdvantageKit logs use `/DriverStation/*` entries instead of `/DS:*`:

| Entry                           | Meaning                                                             |
| ------------------------------- | ------------------------------------------------------------------- |
| `/DriverStation/Enabled`        | `boolean` — `true` while the robot is enabled.                      |
| `/DriverStation/RobotMode`      | `string` — e.g. `UNKNOWN`, `TELEOPERATED`, `UTILITY`.               |
| `/DriverStation/OpMode`         | `string` — active OpMode name.                                      |
| `/DriverStation/EmergencyStop`  | `boolean` — `true` if e-stopped.                                    |
| `/DriverStation/DSAttached`     | `boolean` — `true` when a Driver Station is connected.              |

AdvantageKit logs may also record initial values at timestamp `0` and offset runtime timestamps by system uptime (large microsecond values), so compute run duration from the min/max **non-zero** timestamps (or `/Timestamp`).

### Tracking enable/mode durations

```ts
import { isDataRecord, parseDataLog, RecordType } from 'wpilog-parser';

type Mode = 'auto' | 'teleop' | 'test';
function modeOf(auto: boolean, test: boolean): Mode {
	if (test) return 'test';
	if (auto) return 'auto';
	return 'teleop';
}

let enabled = false;
let auto = false;
let test = false;
let enabledSince: number | null = null;
const totals = { auto: 0, teleop: 0, test: 0 };

for (const r of parseDataLog(bytes)) {
	if (!isDataRecord(r) || r.type !== RecordType.Boolean) continue;

	const wasEnabled = enabled;
	const prevMode = modeOf(auto, test);

	if (r.entry.name === '/DS:enabled') enabled = r.payload;
	else if (r.entry.name === '/DS:autonomous') auto = r.payload;
	else if (r.entry.name === '/DS:test') test = r.payload;
	else continue;

	if (wasEnabled && (!enabled || modeOf(auto, test) !== prevMode)) {
		totals[prevMode] += r.timestamp - (enabledSince ?? r.timestamp);
		enabledSince = enabled ? r.timestamp : null;
	} else if (!wasEnabled && enabled) {
		enabledSince = r.timestamp;
	}
}

// Durations in microseconds; divide by 1e6 for seconds.
console.log(totals);
```
