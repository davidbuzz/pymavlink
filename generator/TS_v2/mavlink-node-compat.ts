/**
 * node-mavlink compatibility shim for mavgen TS_v2 output.
 *
 * Drop this file alongside mavlink-generated-parser.camelCase.{ts,js}.
 * Import from it instead of from 'node-mavlink'.
 *
 * Runtimes: Node.js 18+, Deno 1.28+, modern browsers.
 *
 * Compatible with ~90% of node-mavlink's API surface:
 *   ✅  MavLinkPacketSplitter / MavLinkPacketParser  (write + on('data') + asTransformStream)
 *   ✅  MavLinkProtocolV1 / MavLinkProtocolV2
 *   ✅  REGISTRY  (msgid → message name)
 *   ✅  send()    (duck-typed byte writer: Node Writable, Deno Conn, etc.)
 *   ✅  createNodePipeline()  (lazy-loaded Transform streams for .pipe() in Node)
 *   ❌  MavLinkPacketSignature / sendSigned  (signed frames are silently skipped by parser)
 *   ❌  MavEsp8266  (UDP transport helper)
 *   ❌  registerCustomMessageMagicNumber  (CRC table is static/generated)
 *
 * Key difference from node-mavlink:
 *   Messages are ALREADY DECODED in packet.message with camelCase fields.
 *   You do NOT need to call packet.protocol.data(payload, clazz).
 *   The REGISTRY maps msgid → name string, not msgid → class constructor.
 *
 * Migration example:
 *
 *   // node-mavlink:
 *   reader.on('data', packet => {
 *     const clazz = REGISTRY[packet.header.msgid]
 *     if (clazz) {
 *       const data = packet.protocol.data(packet.payload, clazz)
 *       console.log(data.targetSystem)
 *     }
 *   })
 *
 *   // this shim:
 *   reader.on('data', packet => {
 *     const name = REGISTRY[packet.header.msgid]
 *     if (name) {
 *       console.log(packet.message.targetSystem)  // already decoded
 *     }
 *   })
 */

import {
  MavlinkV2Parser,
  MSG_IDS,
  type MavlinkMessage,
  type MavlinkEnvelope,
} from './mavlink-generated-parser.camelCase.js'

// ── Public types ──────────────────────────────────────────────────────────────

export interface MavLinkPacketHeader {
  /** System ID (= node-mavlink packet.header.sysid) */
  readonly sysid: number
  /** Component ID (= node-mavlink packet.header.compid) */
  readonly compid: number
  /** Numeric message ID (= node-mavlink packet.header.msgid) */
  readonly msgid: number
  /** Sequence number (= node-mavlink packet.header.seq) */
  readonly seq: number
  /** Protocol version (1 or 2) */
  readonly version: 1 | 2
}

export interface MavLinkPacket {
  /** MAVLink frame header */
  readonly header: MavLinkPacketHeader
  /**
   * Already-decoded message with camelCase fields.
   * Unlike node-mavlink you do NOT need to call packet.protocol.data().
   */
  readonly message: MavlinkMessage
  /** Total frame size in bytes including header and checksum */
  readonly byteLength: number
  /** Human-readable summary for debugging */
  debug(): string
}

// ── REGISTRY ──────────────────────────────────────────────────────────────────

/**
 * Maps numeric message ID → message name string.
 *
 * node-mavlink maps msgid → class constructor (used to instantiate the decoder).
 * With this shim decoding is eager — packet.message already contains the result —
 * so you only need the name for type-narrowing / dispatch.
 *
 * Merge dialects the same way as node-mavlink (spread wins last):
 *   const REGISTRY = { ...minimal.REGISTRY, ...ardupilotmega.REGISTRY }
 * Not needed here since one parser covers the full dialect, but the shape is preserved.
 */
export const REGISTRY: Record<number, string> = Object.fromEntries(
  Object.entries(MSG_IDS).map(([name, id]) => [id, name])
)

// ── Protocol version markers ──────────────────────────────────────────────────

/** Marker passed to send() to request MAVLink v1 framing. */
export class MavLinkProtocolV1 {
  readonly version = 1 as const
}

/** Marker passed to send() to request MAVLink v2 framing (default). */
export class MavLinkProtocolV2 {
  readonly version = 2 as const
}

// ── Minimal cross-platform EventEmitter ──────────────────────────────────────

class MiniEmitter {
  private readonly _map = new Map<string, Set<(...args: unknown[]) => void>>()

  on(event: string, fn: (...args: unknown[]) => void): this {
    if (!this._map.has(event)) this._map.set(event, new Set())
    this._map.get(event)!.add(fn)
    return this
  }

  off(event: string, fn: (...args: unknown[]) => void): this {
    this._map.get(event)?.delete(fn)
    return this
  }

  protected _emit(event: string, ...args: unknown[]): void {
    this._map.get(event)?.forEach(fn => fn(...args))
  }
}

// ── Packet factory ────────────────────────────────────────────────────────────

function _makePacket(env: MavlinkEnvelope): MavLinkPacket {
  const disc = (env.message as unknown as Record<string, unknown>)['_type']
    ?? (env.message as unknown as Record<string, unknown>)['_msgName']
  const msgid = typeof disc === 'string' ? (MSG_IDS[disc] ?? -1) : -1
  return {
    header: {
      sysid:   env.header.systemId,
      compid:  env.header.componentId,
      msgid,
      seq:     env.header.sequence,
      version: env.header.version,
    },
    message:    env.message,
    byteLength: env.byteLength,
    debug() {
      return `[MAVLink v${env.header.version} msgid=${msgid} sys=${env.header.systemId} comp=${env.header.componentId}]`
    },
  }
}

// ── Core parser ───────────────────────────────────────────────────────────────

/**
 * Cross-platform MAVLink frame parser — replacement for node-mavlink's
 * MavLinkPacketSplitter + MavLinkPacketParser pipeline.
 *
 * --- Universal usage (Node.js, Deno, browser) ---
 *
 *   const parser = new MavLinkPacketParser()
 *   parser.on('data', (packet: MavLinkPacket) => {
 *     console.log(REGISTRY[packet.header.msgid], packet.message)
 *   })
 *
 *   // Node.js: forward bytes from any readable
 *   port.on('data', chunk => parser.write(chunk))
 *
 *   // Deno / async-iterable source:
 *   for await (const chunk of conn.readable) parser.write(chunk)
 *
 * --- Web Streams (Node 18+, Deno, browser) ---
 *
 *   const { readable, writable } = parser.asTransformStream()
 *   byteReadable.pipeTo(writable)
 *   for await (const packet of readable) console.log(packet)
 *
 * --- Node.js .pipe() compat ---
 *
 *   const { splitter, parser: nodeParser } = await createNodePipeline()
 *   port.pipe(splitter)        // splitter is a passthrough Transform
 *   nodeParser.on('data', packet => { ... })
 */
export class MavLinkPacketParser extends MiniEmitter {
  private readonly _inner = new MavlinkV2Parser()

  /** Push raw bytes in. Synchronously emits 'data' for each complete frame. */
  write(chunk: Uint8Array | ArrayBufferLike): void {
    const bytes = chunk instanceof Uint8Array
      ? chunk
      : new Uint8Array(chunk as ArrayBuffer)
    for (const env of this._inner.push(bytes)) {
      this._emit('data', _makePacket(env))
    }
  }

  /** Type-safe on('data') overload. */
  on(event: 'data',  listener: (packet: MavLinkPacket) => void): this
  on(event: 'error', listener: (err: Error) => void): this
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  on(event: string,  listener: (...args: any[]) => void): this {
    return super.on(event, listener)
  }

  /** Type-safe off('data') overload. */
  off(event: 'data',  listener: (packet: MavLinkPacket) => void): this
  off(event: 'error', listener: (err: Error) => void): this
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  off(event: string,  listener: (...args: any[]) => void): this {
    return super.off(event, listener)
  }

  /**
   * Returns a WHATWG TransformStream<Uint8Array, MavLinkPacket>.
   * Available as a global in Node.js 18+, Deno 1.28+, and all modern browsers.
   *
   * Note: this stream has its own independent parser state — it does NOT share
   * the write() buffer of this MavLinkPacketParser instance.
   */
  asTransformStream(): TransformStream<Uint8Array, MavLinkPacket> {
    const inner = new MavlinkV2Parser()
    return new TransformStream<Uint8Array, MavLinkPacket>({
      transform(chunk, controller) {
        const bytes = chunk instanceof Uint8Array ? chunk : new Uint8Array(chunk)
        for (const env of inner.push(bytes)) controller.enqueue(_makePacket(env))
      },
    })
  }
}

/**
 * Alias — in node-mavlink the Splitter is a separate pipe stage that splits the
 * byte stream into frame-sized chunks before the Parser decodes them.
 * Our parser handles framing internally, so Splitter is a transparent alias.
 *
 * For full .pipe() compat in Node.js use createNodePipeline() instead.
 */
export { MavLinkPacketParser as MavLinkPacketSplitter }

// ── send() ────────────────────────────────────────────────────────────────────

/** Anything that can accept raw bytes — Node.js Writable, Deno conn, etc. */
type WriterLike =
  | { write(data: Uint8Array): void }
  | { write(data: Uint8Array): Promise<void> }

// Module-level encoder instance — encode() is stateless (doesn't use _buf).
const _encoder = new MavlinkV2Parser()

/**
 * Encode and write a MAVLink message to any byte sink.
 *
 * Compatible with node-mavlink's send(stream, msg, protocol) signature
 * with these differences:
 *   - `writer` is duck-typed: any object with .write(Uint8Array) works
 *     (Node.js Writable, Deno serial/TCP, custom byte sink, etc.)
 *   - `msg` is a MavlinkMessage (our decoded format), not a MavLinkData class
 *   - `header` is an optional partial header (systemId, componentId, sequence)
 *
 * @example
 *   send(port, { _type: 'PARAM_REQUEST_LIST', targetSystem: 1, targetComponent: 1 })
 */
export function send(
  writer: WriterLike,
  msg: MavlinkMessage,
  header?: { systemId?: number; componentId?: number; sequence?: number },
  protocol: MavLinkProtocolV1 | MavLinkProtocolV2 = new MavLinkProtocolV2(),
): void {
  const bytes = _encoder.encode({
    header: {
      systemId:    header?.systemId    ?? 0,
      componentId: header?.componentId ?? 0,
      sequence:    header?.sequence    ?? 0,
      version:     protocol.version,
    },
    message: msg,
  })
  writer.write(bytes)
}

// ── Node.js .pipe() helper (lazy-loaded — safe to import in Deno/browser) ────

/**
 * Creates a pair of Node.js Transform streams compatible with node-mavlink's
 * .pipe() pipeline pattern:
 *
 *   const { splitter, parser } = await createNodePipeline()
 *   port.pipe(splitter)
 *   parser.on('data', (packet: MavLinkPacket) => { ... })
 *
 * The splitter is a passthrough Transform (framing is done inside the parser).
 * Dynamically imports 'node:stream' — do NOT call this in Deno or browsers.
 */
export async function createNodePipeline(): Promise<{
  splitter: { pipe<T>(dest: T): T; write(chunk: unknown): boolean }
  parser: {
    on(event: 'data',  cb: (p: MavLinkPacket) => void): unknown
    on(event: 'error', cb: (e: Error) => void):         unknown
    on(event: string,  cb: (...a: unknown[]) => void):  unknown
  }
}> {
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  const nodeStream: string = 'node:stream'
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  const { Transform } = await import(/* @vite-ignore */ nodeStream) as any
  const inner = new MavlinkV2Parser()

  // Splitter: passthrough (our parser handles frame boundaries internally)
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  const splitter = new Transform({
    transform(chunk: unknown, _enc: unknown, cb: (err?: Error | null, data?: unknown) => void) { cb(null, chunk) },
  })

  // Parser: decodes frames and emits MavLinkPacket objects
  // eslint-disable-next-line @typescript-eslint/no-explicit-any
  const parser = new Transform({
    readableObjectMode: true,
    transform(chunk: { buffer: ArrayBuffer; byteOffset: number; byteLength: number }, _enc: unknown, cb: () => void) {
      const bytes = new Uint8Array(chunk.buffer, chunk.byteOffset, chunk.byteLength)
      for (const env of inner.push(bytes)) this.push(_makePacket(env))
      cb()
    },
  })

  splitter.pipe(parser)
  return { splitter, parser }
}
