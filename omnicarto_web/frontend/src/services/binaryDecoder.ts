/**
 * Zero-copy Little-Endian SoA binary frame decoder matching `omnicarto_web/backend/app/binary_protocol.py`.
 *
 * 24-byte Header (Little-Endian):
 *   [0..3]   Magic        : ASCII "OC3D" (0x4F, 0x43, 0x33, 0x44)
 *   [4..5]   Version      : uint16 = 1
 *   [6..7]   MsgType      : uint16 (1=CURRENT_SCAN, 2=GLOBAL_MAP, 3=PRIOR_MAP, 4=TRAJECTORY, 5=GT_TRAJECTORY)
 *   [8..15]  TimestampNs  : int64
 *   [16..19] PointCount N : uint32
 *   [20..23] Flags        : uint32 (bit0: has_intensity, bit1: has_sensor_id, bit2: is_delta)
 *
 * SoA Payload:
 *   xyz       : Float32Array(3 * N)   [12 * N bytes]
 *   intensity : Float32Array(N)       [ 4 * N bytes, if bit0=1]
 *   sensorId  : Uint8Array(N)         [ 1 * N bytes, if bit1=1]
 */

export const HEADER_SIZE = 24;
export const PROTOCOL_VERSION = 1;

export const FLAG_HAS_INTENSITY = 1 << 0;
export const FLAG_HAS_SENSOR_ID = 1 << 1;
export const FLAG_IS_DELTA = 1 << 2;

export enum BinaryMsgType {
  CURRENT_SCAN = 1,
  GLOBAL_MAP = 2,
  PRIOR_MAP = 3,
  TRAJECTORY = 4,
  GT_TRAJECTORY = 5,
}

export interface DecodedBinaryFrame {
  msgType: BinaryMsgType;
  timestampNs: bigint;
  pointCount: number;
  flags: number;
  hasIntensity: boolean;
  hasSensorId: boolean;
  isDelta: boolean;
  /** Zero-copy Float32Array view of length `3 * pointCount` */
  xyz: Float32Array;
  /** Optional zero-copy Float32Array view of length `pointCount` */
  intensity: Float32Array | null;
  /** Optional zero-copy Uint8Array view of length `pointCount` */
  sensorId: Uint8Array | null;
}

export function decodeBinaryFrame(buffer: ArrayBuffer): DecodedBinaryFrame {
  if (buffer.byteLength < HEADER_SIZE) {
    throw new Error(
      `Binary frame too short: ${buffer.byteLength} < ${HEADER_SIZE} bytes`,
    );
  }

  const view = new DataView(buffer);
  // Check ASCII "OC3D"
  if (
    view.getUint8(0) !== 0x4f ||
    view.getUint8(1) !== 0x43 ||
    view.getUint8(2) !== 0x33 ||
    view.getUint8(3) !== 0x44
  ) {
    throw new Error("Invalid binary frame magic (expected 'OC3D')");
  }

  const version = view.getUint16(4, true);
  if (version !== PROTOCOL_VERSION) {
    throw new Error(
      `Unsupported binary protocol version ${version} (expected ${PROTOCOL_VERSION})`,
    );
  }

  const rawMsgType = view.getUint16(6, true);
  if (
    rawMsgType < BinaryMsgType.CURRENT_SCAN ||
    rawMsgType > BinaryMsgType.GT_TRAJECTORY
  ) {
    throw new Error(`Unknown BinaryMsgType: ${rawMsgType}`);
  }
  const msgType = rawMsgType as BinaryMsgType;
  const timestampNs = view.getBigInt64(8, true);
  const pointCount = view.getUint32(16, true);
  const flags = view.getUint32(20, true);

  const hasIntensity = (flags & FLAG_HAS_INTENSITY) !== 0;
  const hasSensorId = (flags & FLAG_HAS_SENSOR_ID) !== 0;
  const isDelta = (flags & FLAG_IS_DELTA) !== 0;

  const xyzBytes = 12 * pointCount;
  const intBytes = hasIntensity ? 4 * pointCount : 0;
  const sidBytes = hasSensorId ? pointCount : 0;
  const expectedLen = HEADER_SIZE + xyzBytes + intBytes + sidBytes;

  if (buffer.byteLength !== expectedLen) {
    throw new Error(
      `Binary frame byte length mismatch: got ${buffer.byteLength}, expected ${expectedLen} (N=${pointCount}, flags=0x${flags.toString(16)})`,
    );
  }

  // Zero-copy typed array views directly onto the incoming ArrayBuffer (24 is 4-byte aligned!)
  let offset = HEADER_SIZE;
  const xyz = new Float32Array(buffer, offset, 3 * pointCount);
  offset += xyzBytes;

  let intensity: Float32Array | null = null;
  if (hasIntensity) {
    intensity = new Float32Array(buffer, offset, pointCount);
    offset += intBytes;
  }

  let sensorId: Uint8Array | null = null;
  if (hasSensorId) {
    sensorId = new Uint8Array(buffer, offset, pointCount);
  }

  return {
    msgType,
    timestampNs,
    pointCount,
    flags,
    hasIntensity,
    hasSensorId,
    isDelta,
    xyz,
    intensity,
    sensorId,
  };
}

/**
 * Little-Endian SoA encoder helper used by unit tests and mock utilities.
 */
export function encodeBinaryFrame(params: {
  msgType: BinaryMsgType;
  timestampNs: bigint;
  xyz: Float32Array;
  intensity?: Float32Array | null;
  sensorId?: Uint8Array | null;
  isDelta?: boolean;
}): ArrayBuffer {
  const n = Math.floor(params.xyz.length / 3);
  if (params.xyz.length !== 3 * n) {
    throw new Error("xyz Float32Array length must be a multiple of 3");
  }
  const hasInt = params.intensity != null;
  const hasSid = params.sensorId != null;
  if (hasInt && params.intensity!.length !== n) {
    throw new Error("intensity length mismatch");
  }
  if (hasSid && params.sensorId!.length !== n) {
    throw new Error("sensorId length mismatch");
  }

  let flags = 0;
  if (hasInt) flags |= FLAG_HAS_INTENSITY;
  if (hasSid) flags |= FLAG_HAS_SENSOR_ID;
  if (params.isDelta) flags |= FLAG_IS_DELTA;

  const totalBytes =
    HEADER_SIZE + 12 * n + (hasInt ? 4 * n : 0) + (hasSid ? n : 0);
  const buf = new ArrayBuffer(totalBytes);
  const view = new DataView(buf);

  view.setUint8(0, 0x4f); // 'O'
  view.setUint8(1, 0x43); // 'C'
  view.setUint8(2, 0x33); // '3'
  view.setUint8(3, 0x44); // 'D'
  view.setUint16(4, PROTOCOL_VERSION, true);
  view.setUint16(6, params.msgType, true);
  view.setBigInt64(8, params.timestampNs, true);
  view.setUint32(16, n, true);
  view.setUint32(20, flags, true);

  let offset = HEADER_SIZE;
  new Float32Array(buf, offset, 3 * n).set(params.xyz);
  offset += 12 * n;

  if (hasInt) {
    new Float32Array(buf, offset, n).set(params.intensity!);
    offset += 4 * n;
  }
  if (hasSid) {
    new Uint8Array(buf, offset, n).set(params.sensorId!);
  }
  return buf;
}
