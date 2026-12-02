import { describe, expect, it } from "vitest";
import {
  composeExtrinsicUpdate,
  deltaEulerDegToQuat,
  deltaToRigidPose,
  poseMultiply,
  quatRotateVec,
  type ExtrinsicDelta6DoF,
  type RigidPose,
} from "./extrinsics";

function applyPose(pose: RigidPose, p: readonly [number, number, number]): [number, number, number] {
  const r = quatRotateVec(pose.rotation, p);
  return [
    r[0] + pose.translation[0],
    r[1] + pose.translation[1],
    r[2] + pose.translation[2],
  ];
}

describe("SE(3) rigid-body extrinsic composition", () => {
  it("matches left-multiplied base_link delta on an obliquely mounted vertical LiDAR (NTU VIRAL os1_vert)", () => {
    // Official NTU VIRAL vertical Ouster: R = [[-1,0,0],[0,0,1],[0,1,0]], t = [-0.55, 0.03, 0.05]
    const T_imu_lidar_old: RigidPose = {
      rotation: { w: 0, x: 0, y: Math.SQRT1_2, z: Math.SQRT1_2 },
      translation: [-0.55, 0.03, 0.05],
    };

    // Non-trivial T_base_imu (tilted & offset IMU relative to vehicle base_link)
    const T_base_imu: RigidPose = {
      rotation: deltaEulerDegToQuat(5.0, -3.5, 12.0),
      translation: [0.32, -0.08, 0.45],
    };

    const deltaBase: ExtrinsicDelta6DoF = {
      dx: 0.015,
      dy: -0.022,
      dz: 0.008,
      drollDeg: 1.25,
      dpitchDeg: -0.85,
      dyawDeg: 2.4,
    };

    const T_imu_lidar_new = composeExtrinsicUpdate(
      T_imu_lidar_old,
      deltaBase,
      T_base_imu,
    );

    // Quaternion must be strictly unit-normalized
    const q = T_imu_lidar_new.rotation;
    expect(Math.hypot(q.w, q.x, q.y, q.z)).toBeCloseTo(1.0, 12);

    // Physical equivalence check across arbitrary raw LiDAR points:
    //   Method A (3D preview): DeltaT_base * (T_base_imu * T_imu_lidar_old * p_lidar)
    //   Method B (written YAML): T_base_imu * T_imu_lidar_new * p_lidar
    const dT_base = deltaToRigidPose(deltaBase);
    const T_base_lidar_old = poseMultiply(T_base_imu, T_imu_lidar_old);
    const T_base_lidar_new = poseMultiply(T_base_imu, T_imu_lidar_new);

    const testPoints: [number, number, number][] = [
      [0, 0, 0],
      [12.3, -4.5, 1.8],
      [-7.1, 9.4, -2.2],
      [3.0, 0.0, 15.6],
    ];

    for (const pLidar of testPoints) {
      const pBaseOld = applyPose(T_base_lidar_old, pLidar);
      const pPreview = applyPose(dT_base, pBaseOld);
      const pWritten = applyPose(T_base_lidar_new, pLidar);

      expect(pWritten[0]).toBeCloseTo(pPreview[0], 10);
      expect(pWritten[1]).toBeCloseTo(pPreview[1], 10);
      expect(pWritten[2]).toBeCloseTo(pPreview[2], 10);
    }
  });

  it("is identity-preserving when delta is zero", () => {
    const orig: RigidPose = {
      rotation: deltaEulerDegToQuat(15, -20, 45),
      translation: [0.1, -0.2, 0.3],
    };
    const zero: ExtrinsicDelta6DoF = {
      dx: 0,
      dy: 0,
      dz: 0,
      drollDeg: 0,
      dpitchDeg: 0,
      dyawDeg: 0,
    };
    const next = composeExtrinsicUpdate(orig, zero);
    expect(next.translation[0]).toBeCloseTo(orig.translation[0], 12);
    expect(next.translation[1]).toBeCloseTo(orig.translation[1], 12);
    expect(next.translation[2]).toBeCloseTo(orig.translation[2], 12);
    expect(next.rotation.w).toBeCloseTo(orig.rotation.w, 12);
    expect(next.rotation.x).toBeCloseTo(orig.rotation.x, 12);
    expect(next.rotation.y).toBeCloseTo(orig.rotation.y, 12);
    expect(next.rotation.z).toBeCloseTo(orig.rotation.z, 12);
  });
});
