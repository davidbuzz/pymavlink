# TS_v2 — Generated MAVLink Parser for JavaScript/TypeScript

A self-contained MAVLink parser (ES module) generated from the ArduPilot
dialect XML. Handles **MAVLink v1 and v2 in a single `push()` call** — no
need to instantiate two parsers for mixed-version streams.

## Files

| File | Description |
|------|-------------|
| `mavlink-generated-parser.mjs` | Generated ES module — import this in your app |
| `mavlink-generated-parser-types.json` | Field-type metadata used by `make_tests.py` |
| `make_tests.py` | Generates `conformance.test.mjs` from the C reference binaries |
| `conformance.test.mjs` | 2171 conformance tests (v1 + v2, ardupilotmega + common) |
| `../mavgen_TS_v2.py` | The mavgen plugin that produces the parser files above |

---

## Quick start

```bash
# From this directory:
node --test conformance.test.mjs
```

---

## Regenerating the parser

Run from this directory:

```bash
mavgen.py --lang=TS_v2 --wire-protocol=2.0 --no-validate \
  --output=mavlink-generated-parser.mjs \
  ../../../message_definitions/v1.0/ardupilotmega.xml
```

Or use the Makefile:

```bash
make parser
```

This produces both `mavlink-generated-parser.mjs` and `mavlink-generated-parser-types.json`.

> `mavgen_TS_v2.py` must be registered with mavgen — see **Patching mavgen.py** below.

---

## Regenerating conformance tests

The C reference binaries must be built first:

```bash
make binaries
# or manually:
cd ../C/test/posix
make -f Makefile build TESTPROTOCOL=ardupilotmega
make -f Makefile build TESTPROTOCOL=common
# Produces: testmav1.0_ardupilotmega  testmav1.0_common
#           testmav2.0_ardupilotmega  testmav2.0_common
```

Then generate and run:

```bash
make tests
make run
# or manually:
python3 make_tests.py > conformance.test.mjs
node --test conformance.test.mjs
# 2171 tests: v1 + v2, ardupilotmega + common
```

---

## Using the parser

```js
import { MavlinkV2Parser } from './mavlink-generated-parser.mjs'

const parser = new MavlinkV2Parser()

// Feed bytes from serial/UDP — v1 (0xfe) and v2 (0xfd) frames are both handled
const envelopes = parser.push(new Uint8Array(rawBytes))

for (const env of envelopes) {
  console.log(env.header)           // { systemId, componentId, sequence, version }
  console.log(env.message._msgName) // e.g. 'HEARTBEAT'
  console.log(env.message)          // all fields in snake_case
}

// Encode (defaults to v2; pass version:1 in header to encode as v1)
const frame = parser.encode({
  header: { systemId: 255, componentId: 190, sequence: 0 },  // v2
  message: { _msgName: 'HEARTBEAT', type: 6, autopilot: 8, base_mode: 0,
             custom_mode: 0, system_status: 4, mavlink_version: 3 }
})
```

### `header.version` field

| value | meaning |
|-------|---------|
| `2` (default) | MAVLink v2 frame (0xfd) |
| `1` | MAVLink v1 frame (0xfe); extension fields omitted; msgId must be ≤ 255 |

---

## Parser API

### `new MavlinkV2Parser()`

Stateful stream parser. Safe to feed fragmented byte chunks.

### `.push(chunk: Uint8Array) → Envelope[]`

Append bytes to the internal buffer and return all complete valid frames parsed.
Signed v2 frames are silently skipped (no signature verification).

### `.encode(envelope: Envelope) → Uint8Array`

Encode a message back to bytes. Produces v2 by default; set `envelope.header.version = 1` for v1.

### `Envelope` shape

```js
{
  header:  { systemId: number, componentId: number, sequence: number, version: 1|2 },
  message: { _msgName: string, ...fields },
  byteLength: number
}
```

### `uint64_t` / `int64_t` fields

Decoded and encoded as JavaScript `BigInt`. Example:

```js
env.message.time_usec  // BigInt, e.g. 1234567890123456n
```

---

## Patching mavgen.py

`mavgen_TS_v2.py` is not in the upstream pymavlink distribution. After installing
or updating pymavlink, copy the plugin and patch the installed `mavgen.py`:

```bash
# 1. Copy plugin into the venv
VENV_GEN=$(python3 -c "import pymavlink.generator.mavgen as m; import os; print(os.path.dirname(m.__file__))")
cp ../mavgen_TS_v2.py "$VENV_GEN"/

# 2. In the installed mavgen.py, add 'TS_v2' to supportedLanguages, and add the
#    dispatch branch before the 'ada' elif:
#
#    elif opts.language == 'ts_v2':
#        from . import mavgen_TS_v2
#        mavgen_TS_v2.generate(opts.output, xml)
```
