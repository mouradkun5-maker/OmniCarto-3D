import type { LifecycleState, LifecycleTransition } from "../types/studio";

export interface EulerDeg {
  roll: number;
  pitch: number;
  yaw: number;
}

export const RAD2DEG = 180.0 / Math.PI;
export const DEG2RAD = Math.PI / 180.0;

/**
 * Convert a unit quaternion (x, y, z, w) into intrinsic ZYX Euler angles (degrees)
 * strictly for human-readable HUD display.
 */
export function quaternionToEulerDeg(
  qx: number,
  qy: number,
  qz: number,
  qw: number,
): EulerDeg {
  const norm = Math.hypot(qx, qy, qz, qw);
  const inv = norm > 1e-12 ? 1.0 / norm : 1.0;
  const x = qx * inv;
  const y = qy * inv;
  const z = qz * inv;
  const w = qw * inv;

  const sinrCosp = 2.0 * (w * x + y * z);
  const cosrCosp = 1.0 - 2.0 * (x * x + y * y);
  const roll = Math.atan2(sinrCosp, cosrCosp) * RAD2DEG;

  const sinp = Math.max(-1.0, Math.min(1.0, 2.0 * (w * y - z * x)));
  const pitch = Math.asin(sinp) * RAD2DEG;

  const sinyCosp = 2.0 * (w * z + x * y);
  const cosyCosp = 1.0 - 2.0 * (y * y + z * z);
  const yaw = Math.atan2(sinyCosp, cosyCosp) * RAD2DEG;

  return { roll, pitch, yaw };
}

/**
 * Construct a pure-yaw planar rotation quaternion (around +Z) from yaw in radians.
 */
export function yawToQuaternion(yawRad: number): {
  qx: number;
  qy: number;
  qz: number;
  qw: number;
} {
  const half = 0.5 * yawRad;
  return {
    qx: 0.0,
    qy: 0.0,
    qz: Math.sin(half),
    qw: Math.cos(half),
  };
}

export function normalizeAngleRad(rad: number): number {
  let a = rad % (2.0 * Math.PI);
  if (a > Math.PI) a -= 2.0 * Math.PI;
  if (a <= -Math.PI) a += 2.0 * Math.PI;
  return a;
}

/**
 * ROS 2 Lifecycle valid transition table for smart button enabling/highlighting.
 */
export function getAllowedLifecycleTransitions(
  state: LifecycleState,
): Set<LifecycleTransition> {
  switch (state) {
    case "unconfigured":
      return new Set<LifecycleTransition>(["configure"]);
    case "inactive":
      return new Set<LifecycleTransition>(["activate", "cleanup"]);
    case "active":
      return new Set<LifecycleTransition>(["deactivate"]);
    default:
      return new Set<LifecycleTransition>();
  }
}

export function getRecommendedNextTransition(
  state: LifecycleState,
): LifecycleTransition | null {
  switch (state) {
    case "unconfigured":
      return "configure";
    case "inactive":
      return "activate";
    case "active":
      return "deactivate";
    default:
      return null;
  }
}

/**
 * Multi-LiDAR high-contrast RGB palette (0..1 floats) for instant extrinsic alignment checks:
 *   0: Cyan (#22D3EE), 1: Amber (#F59E0B), 2: Fuchsia (#E879F9), 3: Neon Green (#4ADE80)
 */
export const SENSOR_PALETTE_RGB: ReadonlyArray<readonly [number, number, number]> = [
  [0.133, 0.827, 0.933], // sensor_id 0 - Cyan
  [0.961, 0.620, 0.043], // sensor_id 1 - Amber
  [0.910, 0.475, 0.976], // sensor_id 2 - Fuchsia
  [0.290, 0.871, 0.502], // sensor_id 3 - Neon Green
  [0.380, 0.647, 0.980], // sensor_id 4 - Sky Blue
  [0.984, 0.443, 0.522], // sensor_id 5 - Rose
];

/**
 * Fast polynomial Turbo-inspired rainbow colormap mapping t in [0, 1] into outRgb[offset..offset+2].
 * Zero heap allocations for hot-path Float32Array color filling.
 */
export function writeTurboColor(
  tRaw: number,
  outRgb: Float32Array,
  offset: number,
): void {
  const t = tRaw < 0 ? 0 : tRaw > 1 ? 1 : tRaw;
  const r = Math.min(1, Math.max(0, 1.5 - Math.abs(4 * t - 3)));
  const g = Math.min(1, Math.max(0, 1.5 - Math.abs(4 * t - 2)));
  const b = Math.min(1, Math.max(0, 1.5 - Math.abs(4 * t - 1)));
  outRgb[offset] = r;
  outRgb[offset + 1] = g;
  outRgb[offset + 2] = b;
}

export function computePercentile(values: number[], p: number): number {
  if (values.length === 0) return 0;
  const sorted = [...values].sort((a, b) => a - b);
  const idx = Math.min(
    sorted.length - 1,
    Math.max(0, Math.floor((p / 100) * (sorted.length - 1))),
  );
  return sorted[idx];
}
