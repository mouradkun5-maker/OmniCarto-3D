import { describe, expect, it } from "vitest";
import {
  computePercentile,
  DEG2RAD,
  getAllowedLifecycleTransitions,
  getRecommendedNextTransition,
  quaternionToEulerDeg,
  writeTurboColor,
  yawToQuaternion,
} from "./math";

describe("math & lifecycle state machine utilities", () => {
  it("converts yaw <-> quaternion accurately across all quadrants", () => {
    for (const deg of [0, 45, 90, -90, 135, -170]) {
      const q = yawToQuaternion(deg * DEG2RAD);
      const euler = quaternionToEulerDeg(q.qx, q.qy, q.qz, q.qw);
      expect(euler.roll).toBeCloseTo(0, 4);
      expect(euler.pitch).toBeCloseTo(0, 4);
      expect(euler.yaw).toBeCloseTo(deg, 4);
    }
  });

  it("enforces valid ROS 2 Lifecycle transitions and recommended next step", () => {
    expect(Array.from(getAllowedLifecycleTransitions("unconfigured"))).toEqual([
      "configure",
    ]);
    expect(getRecommendedNextTransition("unconfigured")).toBe("configure");

    const inactive = getAllowedLifecycleTransitions("inactive");
    expect(inactive.has("activate")).toBe(true);
    expect(inactive.has("cleanup")).toBe(true);
    expect(inactive.has("deactivate")).toBe(false);
    expect(getRecommendedNextTransition("inactive")).toBe("activate");

    const active = getAllowedLifecycleTransitions("active");
    expect(active.has("deactivate")).toBe(true);
    expect(active.has("cleanup")).toBe(false);
    expect(getRecommendedNextTransition("active")).toBe("deactivate");

    expect(getAllowedLifecycleTransitions("offline").size).toBe(0);
    expect(getRecommendedNextTransition("offline")).toBeNull();
  });

  it("writes clamped Turbo colormap values and computes P95 latency", () => {
    const rgb = new Float32Array(6);
    writeTurboColor(-0.5, rgb, 0);
    writeTurboColor(1.5, rgb, 3);
    for (let i = 0; i < 6; i++) {
      expect(rgb[i]).toBeGreaterThanOrEqual(0);
      expect(rgb[i]).toBeLessThanOrEqual(1);
    }

    const samples = Array.from({ length: 100 }, (_, i) => i + 1);
    expect(computePercentile(samples, 95)).toBe(95);
    expect(computePercentile([], 95)).toBe(0);
  });
});
