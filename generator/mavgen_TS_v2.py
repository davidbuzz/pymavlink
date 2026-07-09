#!/usr/bin/env python3
"""
mavgen plugin: generate a self-contained TypeScript MAVLink parser for ALL
messages in a dialect, using DataView instead of jspack.

Produces a single zero-dependency .ts file that compiles with plain tsc.
Handles MAVLink v1 (0xfe) and v2 (0xfd) frames in a single push() call.

Usage:
    mavgen.py --lang=TS_v2 --wire-protocol=2.0 --no-validate \\
              --output=path/to/mavlink-parser.ts \\
              message_definitions/v1.0/ardupilotmega.xml

Output:
    <output>.ts           -- TypeScript source: enums, message interfaces,
                             parser class (MavlinkV2Parser), lookup tables.
                             Compiles with plain tsc; zero npm dependencies.
    <output>-types.json   -- companion JSON: { MSG_NAME: { field: 'c_type', ... } }
                             loaded by make_tests.py for type-aware assertions.
"""

import os
import json
import re

# ---------------------------------------------------------------------------
# Field-size map (same types as mavgen_javascript.py / mavgen_c.py)
# ---------------------------------------------------------------------------
FIELD_SIZES = {
    'float':                     4,
    'double':                    8,
    'char':                      1,
    'int8_t':                    1,
    'uint8_t':                   1,
    'uint8_t_mavlink_version':   1,
    'int16_t':                   2,
    'uint16_t':                  2,
    'int32_t':                   4,
    'uint32_t':                  4,
    'int64_t':                   8,
    'uint64_t':                  8,
}


def _fsize(f):
    base = FIELD_SIZES.get(f.type, 1)
    return base * (f.array_length if f.array_length > 0 else 1)


def _payload_len(m):
    return sum(_fsize(f) for f in m.ordered_fields)


def _base_payload_len(m):
    """Length of non-extension fields only (used for MAVLink v1 encoding)."""
    ext = getattr(m, 'extensions_start', None)
    base_fields = m.ordered_fields[:ext] if ext is not None else m.ordered_fields
    return sum(_fsize(f) for f in base_fields)


def _offsets(m):
    """Return {field_name: byte_offset} for a message's ordered (wire) fields."""
    result, off = {}, 0
    for f in m.ordered_fields:
        result[f.name] = off
        off += _fsize(f)
    return result


# ---------------------------------------------------------------------------
# TypeScript type helpers
# ---------------------------------------------------------------------------

def _to_pascal_case(name):
    """Convert SNAKE_CASE MAVLink name to PascalCase TypeScript identifier."""
    return ''.join(x.capitalize() for x in name.split('_'))


def _to_camel_case(name):
    """Convert snake_case MAVLink field name to camelCase TypeScript identifier."""
    parts = name.split('_')
    return parts[0] + ''.join(p.capitalize() for p in parts[1:])


def _apply_naming(name, style):
    """Apply the chosen field-naming style ('snake' or 'camel') to a field name."""
    return _to_camel_case(name) if style == 'camel' else name


def _ts_field_type(f, enum_ts_names):
    """Return the TypeScript type string for a message field."""
    t, n = f.type, f.array_length
    if n > 0:
        if t == 'char':
            return 'string'
        if t in ('uint8_t', 'int8_t', 'uint8_t_mavlink_version'):
            return 'Uint8Array'
        if t in ('uint64_t', 'int64_t'):
            return 'bigint[]'
        return 'number[]'
    if t in ('uint64_t', 'int64_t'):
        return 'bigint'
    if f.enum and f.enum in enum_ts_names:
        return enum_ts_names[f.enum]
    return 'number'


# ---------------------------------------------------------------------------
# DataView getter expressions (identical to JS version — pure JS syntax)
# ---------------------------------------------------------------------------

def _scalar_getter(t, off):
    return {
        'float':                   f'v.getFloat32({off}, true)',
        'double':                  f'v.getFloat64({off}, true)',
        'uint8_t':                 f'v.getUint8({off})',
        'uint8_t_mavlink_version': f'v.getUint8({off})',
        'int8_t':                  f'v.getInt8({off})',
        'uint16_t':                f'v.getUint16({off}, true)',
        'int16_t':                 f'v.getInt16({off}, true)',
        'uint32_t':                f'v.getUint32({off}, true)',
        'int32_t':                 f'v.getInt32({off}, true)',
        'uint64_t':                f'readU64(v, {off})',
        'int64_t':                 f'readI64(v, {off})',
    }.get(t, f'v.getUint8({off})')


def _decode_expr(f, off):
    t, n = f.type, f.array_length
    sz = FIELD_SIZES.get(t, 1)
    if n > 0:
        if t == 'char':
            return f'decodeStr(p, {off}, {n})'
        if t in ('uint8_t', 'int8_t', 'uint8_t_mavlink_version'):
            return f'p.slice({off}, {off + n})'
        items = [_scalar_getter(t, off + i * sz) for i in range(n)]
        return '[' + ', '.join(items) + ']'
    return _scalar_getter(t, off)


# ---------------------------------------------------------------------------
# DataView setter statements (identical to JS version)
# ---------------------------------------------------------------------------

def _scalar_setter(t, off_expr, val_expr):
    return {
        'float':                   f'v.setFloat32({off_expr}, {val_expr}, true)',
        'double':                  f'v.setFloat64({off_expr}, {val_expr}, true)',
        'uint8_t':                 f'v.setUint8({off_expr}, {val_expr})',
        'uint8_t_mavlink_version': f'v.setUint8({off_expr}, {val_expr})',
        'int8_t':                  f'v.setInt8({off_expr}, {val_expr})',
        'uint16_t':                f'v.setUint16({off_expr}, {val_expr}, true)',
        'int16_t':                 f'v.setInt16({off_expr}, {val_expr}, true)',
        'uint32_t':                f'v.setUint32({off_expr}, {val_expr}, true)',
        'int32_t':                 f'v.setInt32({off_expr}, {val_expr}, true)',
        'uint64_t':                f'writeU64(v, {off_expr}, {val_expr})',
        'int64_t':                 f'writeI64(v, {off_expr}, {val_expr})',
    }.get(t, f'v.setUint8({off_expr}, {val_expr})')


def _encode_stmts(f, off, field_style='snake'):
    """Return list of TS statement strings to encode field f at byte offset off."""
    t, n = f.type, f.array_length
    sz = FIELD_SIZES.get(t, 1)
    name = f'm.{_apply_naming(f.name, field_style)}'
    fallback = 'BigInt(0)' if t in ('uint64_t', 'int64_t') else '0'
    if n > 0:
        if t == 'char':
            return [f'  encodeStr(p, {off}, {n}, {name})']
        if t in ('uint8_t', 'int8_t', 'uint8_t_mavlink_version'):
            return [
                f'  {{ const _b = {name}; if (_b) p.set('
                f'(_b instanceof Uint8Array ? _b : new Uint8Array(_b as number[])).subarray(0, {n}), {off}) }}'
            ]
        return [
            f'  {{ const _a = ({name} as {{}}) || []; for (let _i = 0; _i < {n}; _i++) {{',
            f'    {_scalar_setter(t, f"{off} + _i * {sz}", f"(_a as number[])[_i] ?? {fallback}")}',
            f'  }} }}',
        ]
    # Enum fields need casting for DataView setters (enums are numeric, but TS
    # needs a hint; int64 enum fields cast to bigint instead of number)
    if f.enum:
        if t in ('uint64_t', 'int64_t'):
            val = f'({name} as bigint) ?? {fallback}'
        else:
            val = f'({name} as number) ?? {fallback}'
    else:
        val = f'{name} ?? {fallback}'
    return [f'  {_scalar_setter(t, str(off), val)}']


# ---------------------------------------------------------------------------
# Static template: preamble (TypeScript version)
# ---------------------------------------------------------------------------

_PREAMBLE = """\
// Auto-generated by mavgen_TS_v2.py \u2014 do NOT edit by hand.
// Regenerate:
//   mavgen.py --lang=TS_v2 --wire-protocol=2.0 --no-validate \\
//             --output=<this file> <xml>

const STX: number = 0xfd
const STX_V1: number = 0xfe
const HEADER_LEN: number = 10
const V1_HEADER_LEN: number = 6
const CHECKSUM_LEN: number = 2
const INCOMPAT_FLAG_SIGNED: number = 0x01

function x25Crc(buf: Uint8Array | number[], crc: number = 0xffff): number {
  for (const b of buf) {
    let tmp: number = (b ^ (crc & 0xff)) & 0xff
    tmp = (tmp ^ (tmp << 4)) & 0xff
    crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xffff
  }
  return crc
}

function readU64(v: DataView, off: number): bigint {
  const lo = v.getUint32(off, true)
  const hi = v.getUint32(off + 4, true)
  return (BigInt(hi) << 32n) | BigInt(lo)
}
function readI64(v: DataView, off: number): bigint {
  const lo = v.getUint32(off, true)
  const hi = v.getInt32(off + 4, true)
  return (BigInt(hi) << 32n) | BigInt(lo >>> 0)
}
function writeU64(v: DataView, off: number, val: bigint | number): void {
  const n = BigInt.asUintN(64, typeof val === 'bigint' ? val : BigInt(val))
  v.setUint32(off, Number(n & 0xffffffffn), true)
  v.setUint32(off + 4, Number(n >> 32n), true)
}
function writeI64(v: DataView, off: number, val: bigint | number): void {
  const n = BigInt.asIntN(64, typeof val === 'bigint' ? val : BigInt(val))
  v.setUint32(off, Number(BigInt.asUintN(32, n)), true)
  v.setInt32(off + 4, Number(n >> 32n), true)
}
function decodeStr(p: Uint8Array, off: number, len: number): string {
  let end = off + len
  while (end > off && p[end - 1] === 0) end--
  return new TextDecoder().decode(p.subarray(off, end))
}
function encodeStr(p: Uint8Array, off: number, len: number, s: string | undefined): void {
  const enc = new TextEncoder().encode(s ?? '')
  p.set(enc.subarray(0, Math.min(enc.length, len)), off)
}
function concatBytes(a: Uint8Array, b: Uint8Array): Uint8Array {
  const out = new Uint8Array(a.length + b.length)
  out.set(a, 0); out.set(b, a.length)
  return out
}
"""

# ---------------------------------------------------------------------------
# Static template: dual-access proxy helpers (emitted only for --field-naming=both)
# ---------------------------------------------------------------------------

_DUAL_PROXY_HELPERS = """\
// ── Dual-access helpers (snake_case stored; camelCase proxied) ──────────────
// Decoded messages store canonical snake_case fields.  A Proxy intercepts
// camelCase property reads and translates them, so both
//   msg.target_system  and  msg.targetSystem  work at runtime.
// TypeScript sees both spellings via the _WithCamelKeys<T> mapped type.
// _-prefixed fields (_msgName, _type) are NOT translated \u2014 they are real props.

function _camelToSnake(s: string): string {
  return s.replace(/([A-Z])/g, (_match, c: string) => '_' + c.toLowerCase())
}
function _dualProxy<T extends object>(obj: T): _WithCamelKeys<T> {
  return new Proxy(obj, {
    get(target, prop, receiver) {
      if (typeof prop === 'string' && !(prop in target)) {
        const snake = _camelToSnake(prop)
        if (snake in target) return (target as Record<string, unknown>)[snake]
      }
      return Reflect.get(target, prop, receiver)
    },
    has(target, prop) {
      if (prop in target) return true
      if (typeof prop === 'string') return _camelToSnake(prop) in target
      return false
    },
  }) as _WithCamelKeys<T>
}
// _-prefixed keys (discriminators like _msgName, _type) are excluded from
// camelCase aliasing since they don't follow snake_case naming conventions.
type _CamelCaseKey<S extends string> =
  S extends `${infer P}_${infer Q}${infer R}`
    ? `${P}${Uppercase<Q>}${_CamelCaseKey<R>}`
    : S
export type _WithCamelKeys<T> = T & {
  readonly [K in keyof T as K extends `_${string}` ? never : _CamelCaseKey<string & K>]: T[K]
}

"""

# ---------------------------------------------------------------------------
# Static template: parser class (TypeScript version)
# ---------------------------------------------------------------------------

_PARSER_CLASS = """\
export class MavlinkV2Parser {
  private _buf: Uint8Array = new Uint8Array(0)

  push(chunk: Uint8Array): MavlinkEnvelope[] {
    this._buf = concatBytes(this._buf, chunk)
    const envelopes: MavlinkEnvelope[] = []
    while (this._buf.length >= V1_HEADER_LEN + CHECKSUM_LEN) {
      // Find the first MAVLink STX byte (v1=0xfe or v2=0xfd)
      let stxIdx = -1, stxByte = 0
      for (let i = 0; i < this._buf.length; i++) {
        if (this._buf[i] === STX || this._buf[i] === STX_V1) {
          stxIdx = i; stxByte = this._buf[i]; break
        }
      }
      if (stxIdx === -1) { this._buf = new Uint8Array(0); break }
      if (stxIdx > 0) this._buf = this._buf.subarray(stxIdx)

      if (stxByte === STX_V1) {
        // \u2500\u2500 MAVLink v1 \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
        if (this._buf.length < V1_HEADER_LEN + CHECKSUM_LEN) break
        const payloadLen = this._buf[1]
        const frameLen = V1_HEADER_LEN + payloadLen + CHECKSUM_LEN
        if (this._buf.length < frameLen) break
        const frame = this._buf.subarray(0, frameLen)
        this._buf = this._buf.subarray(frameLen)
        const msgId = frame[5]
        const crcExtra = CRCS[msgId]
        if (crcExtra === undefined) continue
        const crc = x25Crc([crcExtra], x25Crc(frame.subarray(1, V1_HEADER_LEN + payloadLen)))
        const frameCrc = frame[V1_HEADER_LEN + payloadLen] | (frame[V1_HEADER_LEN + payloadLen + 1] << 8)
        if (crc !== frameCrc) continue
        let payload = frame.subarray(V1_HEADER_LEN, V1_HEADER_LEN + payloadLen)
        const fullLen = FULL_LENGTHS[msgId] ?? payloadLen
        if (payloadLen < fullLen) {
          const padded = new Uint8Array(fullLen)
          padded.set(payload)
          payload = padded
        }
        const message = decodePayload(msgId, payload)
        if (!message) continue
        envelopes.push({
          header: { systemId: frame[3], componentId: frame[4], sequence: frame[2], version: 1 },
          message,
          byteLength: frameLen,
        })
      } else {
        // \u2500\u2500 MAVLink v2 \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
        if (this._buf.length < HEADER_LEN + CHECKSUM_LEN) break
        const payloadLen = this._buf[1]
        const incompatFlags = this._buf[2]
        if (incompatFlags & INCOMPAT_FLAG_SIGNED) {
          const frameLen = HEADER_LEN + payloadLen + CHECKSUM_LEN + 13
          if (this._buf.length < frameLen) break
          this._buf = this._buf.subarray(frameLen)
          continue
        }
        const frameLen = HEADER_LEN + payloadLen + CHECKSUM_LEN
        if (this._buf.length < frameLen) break
        const frame = this._buf.subarray(0, frameLen)
        this._buf = this._buf.subarray(frameLen)
        const msgId = frame[7] | (frame[8] << 8) | (frame[9] << 16)
        const crcExtra = CRCS[msgId]
        if (crcExtra === undefined) continue
        const crc = x25Crc([crcExtra], x25Crc(frame.subarray(1, HEADER_LEN + payloadLen)))
        const frameCrc = frame[HEADER_LEN + payloadLen] | (frame[HEADER_LEN + payloadLen + 1] << 8)
        if (crc !== frameCrc) continue
        let payload = frame.subarray(HEADER_LEN, HEADER_LEN + payloadLen)
        const fullLen = FULL_LENGTHS[msgId] ?? payloadLen
        if (payloadLen < fullLen) {
          const padded = new Uint8Array(fullLen)
          padded.set(payload)
          payload = padded
        }
        const message = decodePayload(msgId, payload)
        if (!message) continue
        envelopes.push({
          header: { systemId: frame[5], componentId: frame[6], sequence: frame[4], version: 2 },
          message,
          byteLength: frameLen,
        })
      }
    }
    return envelopes
  }

  /** Encode as MAVLink v2 (default) or v1 when envelope.header.version === 1. */
  encode(envelope: { header?: Partial<MavlinkHeader>; message: MavlinkMessage }): Uint8Array {
    const msgId = MSG_IDS[envelope.message._msgName]
    if (msgId === undefined) throw new Error(`Unknown message: ${envelope.message._msgName}`)
    const fullPayload = encodePayload(envelope.message)
    if (envelope.header?.version === 1) {
      if (msgId > 255) throw new Error(`Message ${envelope.message._msgName} (id=${msgId}) cannot be encoded as MAVLink v1`)
      const plen = BASE_LENGTHS[msgId] ?? FULL_LENGTHS[msgId]
      const frame = new Uint8Array(V1_HEADER_LEN + plen + CHECKSUM_LEN)
      frame[0] = STX_V1; frame[1] = plen
      frame[2] = (envelope.header?.sequence ?? 0) & 0xff
      frame[3] = (envelope.header?.systemId ?? 0) & 0xff
      frame[4] = (envelope.header?.componentId ?? 0) & 0xff
      frame[5] = msgId & 0xff
      frame.set(fullPayload.subarray(0, plen), V1_HEADER_LEN)
      const crcExtra = CRCS[msgId]
      const crc = x25Crc([crcExtra], x25Crc(frame.subarray(1, V1_HEADER_LEN + plen)))
      frame[V1_HEADER_LEN + plen] = crc & 0xff
      frame[V1_HEADER_LEN + plen + 1] = (crc >> 8) & 0xff
      return frame
    }
    let plen = fullPayload.length
    while (plen > 1 && fullPayload[plen - 1] === 0) plen--
    const frame = new Uint8Array(HEADER_LEN + plen + CHECKSUM_LEN)
    frame[0] = STX; frame[1] = plen; frame[2] = 0; frame[3] = 0
    frame[4] = (envelope.header?.sequence ?? 0) & 0xff
    frame[5] = (envelope.header?.systemId ?? 0) & 0xff
    frame[6] = (envelope.header?.componentId ?? 0) & 0xff
    frame[7] = msgId & 0xff; frame[8] = (msgId >> 8) & 0xff; frame[9] = (msgId >> 16) & 0xff
    frame.set(fullPayload.subarray(0, plen), HEADER_LEN)
    const crcExtra = CRCS[msgId]
    const crc = x25Crc([crcExtra], x25Crc(frame.subarray(1, HEADER_LEN + plen)))
    frame[HEADER_LEN + plen] = crc & 0xff
    frame[HEADER_LEN + plen + 1] = (crc >> 8) & 0xff
    return frame
  }
}
"""


# ---------------------------------------------------------------------------
# Plugin entry point
# ---------------------------------------------------------------------------

def generate(basename, xml, opts=None):
    """mavgen plugin entry point -- called by mavgen.py."""
    # Normalise output extension to .ts
    for old_ext in ('.mjs', '.js'):
        if basename.endswith(old_ext):
            basename = basename[:-len(old_ext)] + '.ts'
            break
    if not basename.endswith('.ts'):
        basename += '.ts'

    # ---- Options (field naming style and discriminator) --------------------
    field_style   = getattr(opts, 'field_naming',  'snake') if opts else 'snake'
    discriminator = getattr(opts, 'discriminator', '_msgName') if opts else '_msgName'
    if not discriminator:
        discriminator = '_msgName'
    if not discriminator.startswith('_'):
        original = discriminator
        discriminator = '_' + discriminator
        print(f"Warning: discriminator '{original}' does not start with '_'; "
              f"using '{discriminator}' to avoid conflicts with MAVLink field names.")
    # Shorthand for applying the naming style to a field name.
    fn = lambda n: _apply_naming(n, field_style)  # noqa: E731
    # In 'both' mode: canonical storage is snake_case; a Proxy provides camelCase.
    is_both      = (field_style == 'both')
    switch_disc  = '_msgName' if is_both else discriminator
    encode_style = 'snake'    if is_both else field_style

    # Collect messages across all XML files (ardupilotmega includes common etc.)
    msgs, filelist = [], []
    for x in xml:
        msgs.extend(x.message)
        filelist.append(os.path.basename(x.filename))

    # Deduplicate by message id (first definition wins)
    seen_ids, unique_msgs = set(), []
    for m in msgs:
        if m.id not in seen_ids:
            seen_ids.add(m.id)
            unique_msgs.append(m)
    msgs = unique_msgs

    # Collect enums across all XML files (deduplicated by name)
    all_enums, seen_enum_names = [], set()
    for x in xml:
        for e in x.enum:
            if e.name not in seen_enum_names:
                seen_enum_names.add(e.name)
                all_enums.append(e)

    # Build enum name map: MAVLink name -> TypeScript PascalCase name
    enum_ts_names = {e.name: _to_pascal_case(e.name) for e in all_enums}

    # Build lookup tables
    crcs         = {m.id: m.crc_extra    for m in msgs}
    full_lengths = {m.id: _payload_len(m) for m in msgs}
    base_lengths = {m.id: _base_payload_len(m) for m in msgs}
    msg_ids      = {m.name.upper(): m.id  for m in msgs}

    # Field-type metadata for companion JSON
    field_types_meta = {
        m.name.upper(): {
            f.name: {'type': f.type, 'array_length': f.array_length}
            for f in m.fields
        }
        for m in msgs
    }

    print(f'Generating {basename} ({len(msgs)} messages, {len(all_enums)} enums)')

    with open(basename, 'w', encoding='utf-8') as out:
        # ---- Preamble (helper functions with TS types) ----------------------
        out.write(_PREAMBLE)
        out.write(f'// Generated from: {", ".join(filelist)}\n\n')
        if is_both:
            out.write(_DUAL_PROXY_HELPERS)

        # ---- MAVLink enums --------------------------------------------------
        out.write('// \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\n')
        out.write('// MAVLink enums\n')
        out.write('// \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\n\n')
        for e in all_enums:
            ts_name = enum_ts_names[e.name]
            out.write(f'export enum {ts_name} {{\n')
            for en in e.entry:
                if getattr(en, 'end_marker', False):
                    continue
                desc = en.description.strip().replace('\n', ' ') if en.description else ''
                comment = f'  // {desc}' if desc else ''
                out.write(f'  {en.name} = {en.value},{comment}\n')
            out.write('}\n\n')

        # ---- Message interfaces ---------------------------------------------
        out.write('// \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\n')
        out.write('// Message interfaces\n')
        out.write('// \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\n\n')
        msg_ts_iface_names = {}  # m.name -> TypeScript interface name
        for m in msgs:
            iface = _to_pascal_case(m.name) + 'Message'
            msg_ts_iface_names[m.name] = iface
            if is_both:
                # Raw interface (snake_case) + a WithCamelKeys type alias
                out.write(f'interface {iface}Raw {{\n')
                out.write(f"  readonly _msgName: '{m.name.upper()}'\n")
                out.write(f"  readonly _type: '{m.name.upper()}'\n")
                for f in m.fields:
                    ts_type = _ts_field_type(f, enum_ts_names)
                    out.write(f'  {f.name}: {ts_type}\n')
                out.write('}\n')
                out.write(f'export type {iface} = _WithCamelKeys<{iface}Raw>\n\n')
            else:
                out.write(f'export interface {iface} {{\n')
                out.write(f"  readonly {discriminator}: '{m.name.upper()}'\n")
                for f in m.fields:
                    ts_type = _ts_field_type(f, enum_ts_names)
                    out.write(f'  {fn(f.name)}: {ts_type}\n')
                out.write('}\n\n')

        # ---- Discriminated union + envelope types ---------------------------
        out.write('export type MavlinkMessage =\n')
        iface_names = list(msg_ts_iface_names.values())
        out.write('\n'.join(f'  | {n}' for n in iface_names))
        out.write('\n\n')

        out.write('export interface MavlinkHeader {\n')
        out.write('  systemId: number\n')
        out.write('  componentId: number\n')
        out.write('  sequence: number\n')
        out.write('  version: 1 | 2\n')
        out.write('}\n\n')

        out.write('export interface MavlinkEnvelope {\n')
        out.write('  header: MavlinkHeader\n')
        out.write('  message: MavlinkMessage\n')
        out.write('  byteLength: number\n')
        out.write('}\n\n')

        # ---- Lookup tables (typed) ------------------------------------------
        out.write('export const CRCS: Record<number, number> = {\n')
        for mid, crc in sorted(crcs.items()):
            out.write(f'  {mid}: {crc},\n')
        out.write('}\n\n')

        out.write('export const FULL_LENGTHS: Record<number, number> = {\n')
        for mid, ln in sorted(full_lengths.items()):
            out.write(f'  {mid}: {ln},\n')
        out.write('}\n\n')

        out.write('export const BASE_LENGTHS: Record<number, number> = {\n')
        for mid, ln in sorted(base_lengths.items()):
            out.write(f'  {mid}: {ln},\n')
        out.write('}\n\n')

        out.write('export const MSG_IDS: Record<string, number> = {\n')
        for name, mid in sorted(msg_ids.items()):
            out.write(f'  {name!r}: {mid},\n')
        out.write('}\n\n')

        # ---- Per-message decode functions (typed) ---------------------------
        for m in msgs:
            iface = msg_ts_iface_names[m.name]
            offs = _offsets(m)
            out.write(f'function decode_{m.name}(p: Uint8Array): {iface} {{\n')
            out.write('  const v = new DataView(p.buffer, p.byteOffset, p.byteLength)\n')
            if is_both:
                out.write('  return _dualProxy({\n')
                out.write(f"    _msgName: '{m.name.upper()}',\n")
                out.write(f"    _type: '{m.name.upper()}',\n")
            else:
                out.write('  return {\n')
                out.write(f"    {discriminator}: '{m.name.upper()}',\n")
            for f in m.ordered_fields:
                expr = _decode_expr(f, offs[f.name])
                # Cast to enum type when applicable
                if (f.enum and f.enum in enum_ts_names
                        and f.array_length == 0
                        and f.type not in ('uint64_t', 'int64_t')):
                    expr = f'{expr} as {enum_ts_names[f.enum]}'
                out.write(f'    {fn(f.name)}: {expr},\n')
            if is_both:
                out.write(f'  }}) as {iface}\n')
            else:
                out.write('  }\n')
            out.write('}\n\n')

        # ---- Per-message encode functions (typed) ---------------------------
        for m in msgs:
            iface = msg_ts_iface_names[m.name]
            offs = _offsets(m)
            plen = full_lengths[m.id]
            out.write(f'function encode_{m.name}(m: {iface}): Uint8Array {{\n')
            out.write(f'  const p = new Uint8Array({plen})\n')
            out.write('  const v = new DataView(p.buffer)\n')
            for f in m.ordered_fields:
                for stmt in _encode_stmts(f, offs[f.name], encode_style):
                    out.write(f'{stmt}\n')
            out.write('  return p\n')
            out.write('}\n\n')

        # ---- Dispatch functions (typed) ------------------------------------
        out.write('function decodePayload(msgId: number, p: Uint8Array): MavlinkMessage | undefined {\n')
        out.write('  switch (msgId) {\n')
        for m in msgs:
            out.write(f'    case {m.id}: return decode_{m.name}(p)\n')
        out.write('    default: return undefined\n')
        out.write('  }\n')
        out.write('}\n\n')

        out.write('function encodePayload(msg: MavlinkMessage): Uint8Array {\n')
        out.write(f'  switch (msg.{switch_disc}) {{\n')
        for m in msgs:
            out.write(f"    case '{m.name.upper()}': return encode_{m.name}(msg)\n")
        # exhaustive check — TypeScript will warn if a case is missing
        ts_error_expr = '${' + f'(_exhaustive as {{{switch_disc}: string}}).{switch_disc}' + '}'
        out.write(f'    default: {{ const _exhaustive: never = msg; throw new Error(`Unsupported: {ts_error_expr}`) }}\n')
        out.write('  }\n')
        out.write('}\n\n')

        # ---- Parser class ---------------------------------------------------
        out.write(_PARSER_CLASS.replace('_msgName', switch_disc))

        # ---- Field-type metadata export ------------------------------------
        out.write('\nexport const MSG_FIELD_TYPES: Record<string, Record<string, { type: string; array_length: number }>> = {\n')
        for name in sorted(field_types_meta):
            ftypes = field_types_meta[name]
            out.write(f'  {name!r}: {{\n')
            for fname, info in ftypes.items():
                out.write(f'    {repr(fn(fname))}: {{type: {info["type"]!r}, array_length: {info["array_length"]}}},\n')
            out.write('  },\n')
        out.write('}\n')

    print(f'Generated {basename} OK ({len(msgs)} messages, {len(all_enums)} enums)')

    # ---- Companion JSON for Python test generators -------------------------
    json_path = basename[:-3] + '-types.json'
    with open(json_path, 'w') as jf:
        json.dump(field_types_meta, jf, separators=(',', ':'))
    print(f'Generated {json_path} OK')

    # ---- Generator config JSON (read by make_tests.py) ---------------------
    config_path = basename[:-3] + '-config.json'
    with open(config_path, 'w') as cf:
        json.dump({'discriminator': discriminator, 'fieldNaming': field_style}, cf, separators=(',', ':'))
    print(f'Generated {config_path} OK')
