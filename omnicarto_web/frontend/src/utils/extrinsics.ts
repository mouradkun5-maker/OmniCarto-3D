import { DEG2RAD } from "./math";

export interface QuatWXYZ {
  w: number;
  x: number;
  y: number;
  z: number;
}

export interface RigidPose {
  rotation: QuatWXYZ;
  translation: [number, number, number];
}

export interface ExtrinsicDelta6DoF {
  dx: number; // meters in base_link
  dy: number;
  dz: number;
  drollDeg: number; // degrees in base_link (intrinsic ZYX: Rz(dyaw)*Ry(dpitch)*Rx(droll))
  dpitchDeg: number;
  dyawDeg: number;
}

export function normalizeQuat(q: QuatWXYZ): QuatWXYZ {
  const n = Math.hypot(q.w, q.x, q.y, q.z);
  if (n < 1e-12) {
    return { w: 1, x: 0, y: 0, z: 0 };
  }
  const sign = q.w < 0 ? -1 / n : 1 / n;
  return {
    w: q.w * sign,
    x: q.x * sign,
    y: q.y * sign,
    z: q.z * sign,
  };
}

export function quatMultiply(a: QuatWXYZ, b: QuatWXYZ): QuatWXYZ {
  return normalizeQuat({
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  });
}

export function quatConjugate(q: QuatWXYZ): QuatWXYZ {
  const u = normalizeQuat(q);
  return { w: u.w, x: -u.x, y: -u.y, z: -u.z };
}

export function quatRotateVec(
  q: QuatWXYZ,
  v: readonly [number, number, number],
): [number, number, number] {
  const u = normalizeQuat(q);
  // v' = v + 2 * q_vec x (q_vec x v + q_w * v)
  const tx = 2 * (u.y * v[2] - u.z * v[1]);
  const ty = 2 * (u.z * v[0] - u.x * v[2]);
  const tz = 2 * (u.x * v[1] - u.y * v[0]);
  return [
    v[0] + u.w * tx + (u.y * tz - u.z * ty),
    v[1] + u.w * ty + (u.z * tx - u.x * tz),
    v[2] + u.w * tz + (u.x * ty - u.y * tx),
  ];
}

export function poseMultiply(a: RigidPose, b: RigidPose): RigidPose {
  const rot = quatMultiply(a.rotation, b.rotation);
  const rb = quatRotateVec(a.rotation, b.translation);
  return {
    rotation: rot,
    translation: [
      a.translation[0] + rb[0],
      a.translation[1] + rb[1],
      a.translation[2] + rb[2],
    ],
  };
}

export function poseInverse(p: RigidPose): RigidPose {
  const rInv = quatConjugate(p.rotation);
  const tRot = quatRotateVec(rInv, p.translation);
  return {
    rotation: rInv,
    translation: [-tRot[0], -tRot[1], -tRot[2]],
  };
}

/**
 * Build small incremental rotation quaternion R = Rz(dyaw) * Ry(dpitch) * Rx(droll).
 */
export function deltaEulerDegToQuat(
  drollDeg: number,
  dpitchDeg: number,
  dyawDeg: number,
): QuatWXYZ {
  const hr = 0.5 * drollDeg * DEG2RAD;
  const hp = 0.5 * dpitchDeg * DEG2RAD;
  const hy = 0.5 * dyawDeg * DEG2RAD;
  const cr = Math.cos(hr);
  const sr = Math.sin(hr);
  const cp = Math.cos(hp);
  const sp = Math.sin(hp);
  const cy = Math.cos(hy);
  const sy = Math.sin(hy);

  return normalizeQuat({
    w: cr * cp * cy + sr * sp * sy,
    x: sr * cp * cy - cr * sp * sy,
    y: cr * sp * cy + sr * cp * sy,
    z: cr * cp * sy - sr * sp * cy,
  });
}

export function deltaToRigidPose(delta: ExtrinsicDelta6DoF): RigidPose {
  return {
    rotation: deltaEulerDegToQuat(
      delta.drollDeg,
      delta.dpitchDeg,
      delta.dyawDeg,
    ),
    translation: [delta.dx, delta.dy, delta.dz],
  };
}

export const IDENTITY_POSE: RigidPose = {
  rotation: { w: 1, x: 0, y: 0, z: 0 },
  translation: [0, 0, 0],
};

/**
 * Exact SE(3) rigid-body extrinsic write-back composition:
 *   T_imu_lidar_new = (T_base_imu)^(-1) * DeltaT_base * T_base_imu * T_imu_lidar_old
 *
 * Guarantees that applying `DeltaT_base` on the left to points already expressed in `base_link`
 * yields the exact same world/base geometry as transforming raw LiDAR points by `T_base_imu * T_imu_lidar_new`.
 */
export function composeExtrinsicUpdate(
  T_imu_lidar_old: RigidPose,
  deltaBase: ExtrinsicDelta6DoF,
  T_base_imu: RigidPose = IDENTITY_POSE,
): RigidPose {
  const dT_base = deltaToRigidPose(deltaBase);
  const T_imu_base = poseInverse(T_base_imu);
  const dT_imu = poseMultiply(poseMultiply(T_imu_base, dT_base), T_base_imu);
  return poseMultiply(dT_imu, T_imu_lidar_old);
}

/**
 * Convert quaternion to a 9-element row-major 3x3 rotation matrix for zero-GC point loops.
 */
export function quatToRotMat3(q: QuatWXYZ): [
  number, number, number,
  number, number, number,
  number, number, number,
] {
  const u = normalizeQuat(q);
  const { w, x, y, z } = u;
  const xx = x * x;
  const yy = y * y;
  const zz = z * z;
  const xy = x * y;
  const xz = x * z;
  const yz = y * z;
  const wx = w * x;
  const wy = w * y;
  const wz = w * z;

  return [
    1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy),
    2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx),
    2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy),
  ];
}
