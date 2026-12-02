import { describe, expect, it } from "vitest";
import {
  BinaryMsgType,
  decodeBinaryFrame,
  encodeBinaryFrame,
  HEADER_SIZE,
} from "./binaryDecoder";

describe("SoA binaryDecoder", () => {
  it("decodes an empty 0-point frame cleanly", () => {
    const buf = encodeBinaryFrame({
      msgType: BinaryMsgType.CURRENT_SCAN,
      timestampNs: 1_796_100_000_000_000_000n,
      xyz: new Float32Array(0),
      intensity: new Float32Array(0),
      sensorId: new Uint8Array(0),
    });

    expect(buf.byteLength).toBe(HEADER_SIZE);
    const frame = decodeBinaryFrame(buf);
    expect(frame.msgType).toBe(BinaryMsgType.CURRENT_SCAN);
    expect(frame.timestampNs).toBe(1_796_100_000_000_000_000n);
    expect(frame.pointCount).toBe(0);
    expect(frame.hasIntensity).toBe(true);
    expect(frame.hasSensorId).toBe(true);
    expect(frame.xyz.length).toBe(0);
  });

  it("performs zero-copy bit-exact decoding with multi-LiDAR sensor_id and intensity", () => {
    const n = 25_000;
    const xyz = new Float32Array(n * 3);
    const intensity = new Float32Array(n);
    const sensorId = new Uint8Array(n);
    for (let i = 0; i < n; i++) {
      xyz[i * 3] = i * 0.01 - 10.0;
      xyz[i * 3 + 1] = Math.sin(i * 0.001) * 5.0;
      xyz[i * 3 + 2] = (i % 16) * 0.25;
      intensity[i] = (i * 7) % 256;
      sensorId[i] = i % 4;
    }

    const buf = encodeBinaryFrame({
      msgType: BinaryMsgType.CURRENT_SCAN,
      timestampNs: 1_796_100_123_456_789_012n,
      xyz,
      intensity,
      sensorId,
      isDelta: true,
    });

    expect(buf.byteLength).toBe(HEADER_SIZE + 12 * n + 4 * n + n);

    const decoded = decodeBinaryFrame(buf);
    expect(decoded.pointCount).toBe(n);
    expect(decoded.isDelta).toBe(true);
    // Verify strict zero-copy views directly onto the incoming ArrayBuffer
    expect(decoded.xyz.buffer).toBe(buf);
    expect(decoded.xyz.byteOffset).toBe(HEADER_SIZE);
    expect(decoded.intensity?.buffer).toBe(buf);
    expect(decoded.intensity?.byteOffset).toBe(HEADER_SIZE + 12 * n);
    expect(decoded.sensorId?.buffer).toBe(buf);
    expect(decoded.sensorId?.byteOffset).toBe(HEADER_SIZE + 16 * n);

    expect(decoded.xyz[0]).toBeCloseTo(-10.0, 5);
    expect(decoded.xyz[(n - 1) * 3 + 2]).toBeCloseTo(((n - 1) % 16) * 0.25, 5);
    expect(decoded.intensity![123]).toBe((123 * 7) % 256);
    expect(decoded.sensorId![0]).toBe(0);
    expect(decoded.sensorId![1]).toBe(1);
    expect(decoded.sensorId![2]).toBe(2);
    expect(decoded.sensorId![3]).toBe(3);
  });

  it("decodes xyz-only trajectory frame without optional channels", () => {
    const xyz = new Float32Array([1.5, -2.5, 3.0, 4.5, 5.5, 6.0]);
    const buf = encodeBinaryFrame({
      msgType: BinaryMsgType.TRAJECTORY,
      timestampNs: 42n,
      xyz,
    });
    const frame = decodeBinaryFrame(buf);
    expect(frame.msgType).toBe(BinaryMsgType.TRAJECTORY);
    expect(frame.pointCount).toBe(2);
    expect(frame.hasIntensity).toBe(false);
    expect(frame.hasSensorId).toBe(false);
    expect(frame.intensity).toBeNull();
    expect(frame.sensorId).toBeNull();
    expect(Array.from(frame.xyz)).toEqual([1.5, -2.5, 3.0, 4.5, 5.5, 6.0]);
  });

  it("rejects invalid magic, wrong version, and truncated payload", () => {
    const valid = encodeBinaryFrame({
      msgType: BinaryMsgType.GLOBAL_MAP,
      timestampNs: 1n,
      xyz: new Float32Array([1, 2, 3]),
    });

    const badMagic = valid.slice(0);
    new Uint8Array(badMagic)[0] = 0x58; // 'X'
    expect(() => decodeBinaryFrame(badMagic)).toThrow(/magic/i);

    const badVer = valid.slice(0);
    new DataView(badVer).setUint16(4, 99, true);
    expect(() => decodeBinaryFrame(badVer)).toThrow(/version/i);

    const truncated = valid.slice(0, valid.byteLength - 4);
    expect(() => decodeBinaryFrame(truncated)).toThrow(/length mismatch/i);
  });
});
