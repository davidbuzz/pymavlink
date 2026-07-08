#!/usr/bin/env python3
"""
make_tests.py — Generate conformance.test.mjs for mavlink-generated-parser.js

Runs the MAVLink C reference binaries for both v1 and v2 (ardupilotmega + common),
captures every valid unsigned frame, and emits a Node.js --test file that exercises
the generated parser against ALL message instances.

For each frame:
  1. Feeds the raw C-reference bytes into parser.push() and asserts:
       • env.message._msgName
       • env.header.systemId / componentId / sequence / version
       • every non-float scalar and array field value (float/double covered by round-trip)
  2. Re-encodes and asserts byte-exact round-trip (after trailing-zero strip for v2;
     v1 frames are compared in full).

Usage (run from this directory):
    python3 make_tests.py > conformance.test.mjs
    node --test conformance.test.mjs

Or from the pymavlink root:
    python3 generator/TS_v2/make_tests.py > generator/TS_v2/conformance.test.mjs
    node --test generator/TS_v2/conformance.test.mjs

Prerequisites:
  • C binaries built (see README.md):
      ../C/test/posix/testmav1.0_ardupilotmega
      ../C/test/posix/testmav1.0_common
      ../C/test/posix/testmav2.0_ardupilotmega
      ../C/test/posix/testmav2.0_common
  • mavlink-generated-parser.js in this directory (run mavgen_TS_v2.py)
  • mavlink-generated-parser-types.json in this directory (produced alongside the parser)
"""

import json
import re
import subprocess
import sys
from pathlib import Path

SCRIPT_DIR   = Path(__file__).resolve().parent
C_BINARY_DIR = (SCRIPT_DIR / "../C/test/posix").resolve()
TYPES_JSON   = SCRIPT_DIR / "mavlink-generated-parser-types.json"
DIALECTS     = ["ardupilotmega", "common"]
VERSIONS     = [1, 2]

# ── Load field-type metadata ──────────────────────────────────────────────────

def load_types() -> dict:
    if not TYPES_JSON.exists():
        sys.exit(f"ERROR: {TYPES_JSON} not found. Run mavgen_TS_v2.py first.")
    with open(TYPES_JSON) as f:
        return json.load(f)

# ── C binary runner ───────────────────────────────────────────────────────────

def run_binary(version: int, dialect: str) -> list[tuple[str, str]]:
    """Return list of (hex_line, sysid_line) for all unsigned frames."""
    stx = "fe" if version == 1 else "fd"
    binary = C_BINARY_DIR / f"testmav{version}.0_{dialect}"
    if not binary.exists():
        print(f"# WARNING: binary not found: {binary}", file=sys.stderr)
        return []
    result = subprocess.run(str(binary), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    lines  = result.stdout.decode("utf-8", errors="replace").split("\n")
    pairs: list[tuple[str, str]] = []
    for i, line in enumerate(lines):
        if not line.startswith(stx + " "):
            continue
        if i + 1 >= len(lines):
            continue
        next_line = lines[i + 1]
        if not next_line.startswith("sysid:"):
            continue
        hex_parts = line.strip().split()
        if len(hex_parts) < 3:
            continue
        if version == 2 and (int(hex_parts[2], 16) & 0x01):
            continue   # v2 signed frame — skip
        pairs.append((line.strip(), next_line.strip()))
    return pairs

# ── C-output body parser ──────────────────────────────────────────────────────

def parse_c_body(body: str) -> dict[str, str]:
    body = body.strip()
    if body.startswith("{"): body = body[1:]
    if body.endswith("}"):   body = body[:-1]
    body = body.strip()
    fields: dict[str, str] = {}
    i, n = 0, len(body)
    while i < n:
        while i < n and body[i] == " ": i += 1
        if i >= n: break
        name_start = i
        while i < n and body[i] != ":": i += 1
        name = body[name_start:i].strip()
        if not name or i >= n: break
        i += 1
        while i < n and body[i] == " ": i += 1
        if i < n and body[i] == "[":
            start = i
            while i < n and body[i] != "]": i += 1
            if i < n: i += 1
            value = body[start:i].strip()
        elif i < n and body[i] == "'":
            i += 1; start = i
            while i < n and body[i] != "'": i += 1
            value = body[start:i]
            if i < n: i += 1
        else:
            start = i
            while i < n:
                if body[i] == " " and i + 1 < n and body[i + 1] == " ": break
                i += 1
            value = body[start:i].strip()
        if name: fields[name] = value
    return fields


def parse_sysid_line(line: str):
    """Return (sysid, compid, seq, msgname, fields) or None."""
    m = re.match(r"sysid:(\d+) compid:(\d+) seq:(\d+) (\w+) (\{.*\})\s*$", line)
    if not m: return None
    return (int(m.group(1)), int(m.group(2)), int(m.group(3)),
            m.group(4), parse_c_body(m.group(5)))

# ── Value helpers ─────────────────────────────────────────────────────────────

def c_int(val: str) -> int:
    val = val.strip()
    if val.startswith("-0x") or val.startswith("-0X"):
        return -int(val[1:], 16)
    if val.startswith("0x") or val.startswith("0X"):
        return int(val, 16)
    return int(val)


def hex_to_js_bytes(hex_line: str) -> str:
    return ", ".join("0x" + p for p in hex_line.strip().split())

# ── Assertion generator ───────────────────────────────────────────────────────

def make_assertions(msgname: str, fields: dict[str, str], field_types: dict) -> list[str]:
    msg_types = field_types.get(msgname, {})
    lines: list[str] = []
    for fname, raw in fields.items():
        info = msg_types.get(fname)
        if info is None: continue
        ctype     = info["type"]
        array_len = info["array_length"]

        if ctype == "char" and array_len > 0:
            inner = raw.replace("\\", "\\\\").replace('"', '\\"')
            lines.append(f'  assert.strictEqual(msg.{fname}, "{inner}");')
            continue

        if ctype in ("float", "double") and array_len > 0:
            inner = raw.strip("[] ").rstrip(",").strip()
            if not inner: continue
            parts = [x.strip() for x in inner.split(",") if x.strip()]
            if ctype == "float":
                js_vals = ", ".join(f"Math.fround({p})" for p in parts)
            else:
                js_vals = ", ".join(str(float(p)) for p in parts)
            lines.append(f"  assert.deepStrictEqual(Array.from(msg.{fname}), [{js_vals}]);")
            continue

        if array_len > 0:
            inner = raw.strip("[] ").rstrip(",").strip()
            if not inner: continue
            parts = [x.strip() for x in inner.split(",") if x.strip()]
            if ctype in ("int64_t", "uint64_t"):
                js_arr = "[" + ", ".join(f"BigInt('{p.strip()}')" for p in parts) + "]"
                lines.append(f"  assert.deepStrictEqual(msg.{fname}.map(String), {js_arr}.map(String));")
            else:
                nums = [str(c_int(p)) for p in parts]
                lines.append(f"  assert.deepStrictEqual(Array.from(msg.{fname}), [{', '.join(nums)}]);")
            continue

        if ctype == "float":
            try: val = float(raw.strip())
            except (ValueError, TypeError): continue
            lines.append(f"  assert.strictEqual(msg.{fname}, Math.fround({val}));")
            continue

        if ctype == "double":
            try: val = float(raw.strip())
            except (ValueError, TypeError): continue
            lines.append(f"  assert.strictEqual(msg.{fname}, {val});")
            continue

        if ctype in ("int64_t", "uint64_t"):
            val = raw.strip()
            # C binary prints some uint64 as hex showing only lower 32 bits — skip those
            if not (val.startswith("0x") or val.startswith("0X") or val.startswith("-0x")):
                lines.append(f"  assert.strictEqual(msg.{fname}, BigInt('{val}'));")
            continue

        try: val = c_int(raw)
        except (ValueError, TypeError): continue
        lines.append(f"  assert.strictEqual(msg.{fname}, {val});")
    return lines

# ── Test emitter ──────────────────────────────────────────────────────────────

def emit_test(test_id, hex_line, sysid, compid, seq, msgname, fields, dialect, version, field_types):
    js_bytes     = hex_to_js_bytes(hex_line)
    assert_lines = make_assertions(msgname, fields, field_types)

    label = f"mavlink v{version} conformance #{test_id}: {msgname} sysid:{sysid} seq:{seq} ({dialect})"
    out: list[str] = []
    out.append(f"test('{label}', () => {{")
    out.append(f"  const ref = new Uint8Array([{js_bytes}]);")
    out.append(f"  const parser = new MavlinkV2Parser();")
    out.append(f"  const envelopes = parser.push(ref);")
    out.append(f"  assert.strictEqual(envelopes.length, 1, 'should parse exactly 1 envelope');")
    out.append(f"  const env = envelopes[0];")
    out.append(f"  const msg = env.message;")
    out.append(f"  assert.strictEqual(msg._msgName, '{msgname}');")
    out.append(f"  assert.strictEqual(env.header.systemId, {sysid});")
    out.append(f"  assert.strictEqual(env.header.componentId, {compid});")
    out.append(f"  assert.strictEqual(env.header.sequence, {seq});")
    out.append(f"  assert.strictEqual(env.header.version, {version});")
    out.extend(assert_lines)
    out.append("  // Encode round-trip must reproduce the C reference bytes.")
    out.append("  const reencoded = parser.encode(env);")
    if version == 2:
        out.append("  assert.deepStrictEqual(stripZeros(reencoded), stripZeros(ref), 'encode round-trip');")
    else:
        out.append("  assert.deepStrictEqual(reencoded, ref, 'encode round-trip');")
    out.append("});")
    out.append("")
    return "\n".join(out)

# ── File header ───────────────────────────────────────────────────────────────

FILE_HEADER = """\
// Auto-generated by make_tests.py — do not edit.
// Regenerate: python3 make_tests.py > conformance.test.mjs
//
// Tests MAVLink v1 AND v2 frames (ardupilotmega + common) against
// the generated parser in mavlink-generated-parser.js.
//
// Run: node --test conformance.test.mjs

import assert from 'node:assert/strict'
import test from 'node:test'
import { MavlinkV2Parser } from './mavlink-generated-parser.js'

function stripZeros(a) {
  let e = a.length
  while (e > 1 && a[e - 1] === 0) e--
  return a.subarray(0, e)
}
"""

# ── Main ──────────────────────────────────────────────────────────────────────

def main() -> None:
    field_types = load_types()
    print(FILE_HEADER)
    test_id = 1
    seen: set[tuple] = set()

    for version in VERSIONS:
        for dialect in DIALECTS:
            pairs = run_binary(version, dialect)
            for hex_line, sysid_line in pairs:
                parsed = parse_sysid_line(sysid_line)
                if parsed is None: continue
                sysid, compid, seq, msgname, fields = parsed
                if msgname not in field_types: continue
                key = (version, dialect, msgname, seq, sysid)
                if key in seen: continue
                seen.add(key)
                print(emit_test(test_id, hex_line, sysid, compid, seq,
                                msgname, fields, dialect, version, field_types))
                test_id += 1

    print(f"// {test_id - 1} tests generated total")


if __name__ == "__main__":
    main()
