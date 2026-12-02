import React from "react";
import {
  Activity,
  AlertTriangle,
  Cpu,
  Radio,
  Satellite,
  ShieldAlert,
} from "lucide-react";
import { useStudioStore } from "../store/useStudioStore";
import type { HealthState } from "../types/studio";
import { quaternionToEulerDeg } from "../utils/math";

const DEGEN_THRESHOLD = 80.0;
const DEGEN_AXIS_LABELS = ["Rx", "Ry", "Rz", "Tx", "Ty", "Tz"] as const;

function healthBadgeStyle(state: HealthState): {
  bg: string;
  text: string;
  ring: string;
} {
  switch (state) {
    case "TRACKING":
      return {
        bg: "bg-emerald-500/15",
        text: "text-emerald-400",
        ring: "border-emerald-500/40",
      };
    case "DEGRADED":
    case "RELOCATING":
      return {
        bg: "bg-amber-500/15",
        text: "text-amber-400",
        ring: "border-amber-500/40",
      };
    case "LOST":
      return {
        bg: "bg-red-500/15",
        text: "text-red-400",
        ring: "border-red-500/50",
      };
    default:
      return {
        bg: "bg-slate-700/30",
        text: "text-slate-400",
        ring: "border-slate-600/40",
      };
  }
}

function rtkBadgeStyle(fixType: string): string {
  switch (fixType.toUpperCase()) {
    case "FIX":
      return "bg-emerald-500/20 text-emerald-300 border-emerald-500/40";
    case "FLOAT":
      return "bg-amber-500/20 text-amber-300 border-amber-500/40";
    case "SINGLE":
      return "bg-sky-500/20 text-sky-300 border-sky-500/40";
    default:
      return "bg-slate-800 text-slate-400 border-slate-700";
  }
}

export const TelemetryPanel: React.FC = () => {
  const telemetry = useStudioStore((s) => s.telemetry);
  const telemetryHz = useStudioStore((s) => s.telemetryHz);
  const pipelineP95Ms = useStudioStore((s) => s.pipelineP95Ms);

  const healthState: HealthState = telemetry?.health_state ?? "UNINITIALIZED";
  const badge = healthBadgeStyle(healthState);

  const pose = telemetry?.pose ?? {
    x: 0,
    y: 0,
    z: 0,
    qx: 0,
    qy: 0,
    qz: 0,
    qw: 1,
  };
  const euler = quaternionToEulerDeg(pose.qx, pose.qy, pose.qz, pose.qw);

  const eigenvalues = telemetry?.degeneracy.eigenvalues ?? [0, 0, 0, 0, 0, 0];
  const isDegenerate = telemetry?.degeneracy.is_degenerate ?? false;
  const maxEigScale = Math.max(400, ...eigenvalues);
  const threshPct = Math.min(100, (DEGEN_THRESHOLD / maxEigScale) * 100);

  const timings = telemetry?.timings ?? {
    slicer_ms: 0,
    deskew_ms: 0,
    ieskf_ms: 0,
  };
  const totalMs = Math.max(
    0.01,
    timings.slicer_ms + timings.deskew_ms + timings.ieskf_ms,
  );
  const slicerPct = (timings.slicer_ms / totalMs) * 100;
  const deskewPct = (timings.deskew_ms / totalMs) * 100;
  const ieskfPct = (timings.ieskf_ms / totalMs) * 100;

  return (
    <aside className="flex h-full w-80 shrink-0 flex-col gap-3 overflow-y-auto border-l border-[#1E293B] bg-[#0B1017] p-3">
      {/* 1. Primary Localization Health & Pose Card */}
      <section className="rounded-lg border border-[#1E293B] bg-[#111822] p-3">
        <div className="mb-2.5 flex items-center justify-between">
          <div className="flex items-center gap-1.5 text-xs font-semibold uppercase tracking-wider text-slate-400">
            <Activity className="h-3.5 w-3.5 text-sky-400" />
            <span>定位健康状态</span>
          </div>
          <span className="tabular-mono text-xs text-slate-400">
            {telemetryHz.toFixed(1)} Hz
          </span>
        </div>

        <div
          className={`mb-3 flex items-center justify-between rounded-md border px-3 py-2 ${badge.bg} ${badge.ring}`}
        >
          <span className={`text-sm font-bold tracking-wider ${badge.text}`}>
            {healthState}
          </span>
          {isDegenerate && (
            <span className="flex items-center gap-1 text-[11px] font-medium text-red-400">
              <AlertTriangle className="h-3.5 w-3.5" />
              几何退化
            </span>
          )}
        </div>

        <div className="tabular-mono grid grid-cols-3 gap-1.5 text-[11px]">
          {[
            ["X (m)", pose.x.toFixed(3)],
            ["Y (m)", pose.y.toFixed(3)],
            ["Z (m)", pose.z.toFixed(3)],
            ["Roll (°)", euler.roll.toFixed(2)],
            ["Pitch (°)", euler.pitch.toFixed(2)],
            ["Yaw (°)", euler.yaw.toFixed(2)],
          ].map(([label, val]) => (
            <div
              key={label}
              className="rounded border border-[#1E293B]/80 bg-[#090D12] px-2 py-1.5"
            >
              <div className="text-[10px] text-slate-500">{label}</div>
              <div className="font-semibold text-slate-100">{val}</div>
            </div>
          ))}
        </div>
      </section>

      {/* 2. 6-Axis Geometric Degeneracy Spectrum */}
      <section className="rounded-lg border border-[#1E293B] bg-[#111822] p-3">
        <div className="mb-2 flex items-center justify-between">
          <div className="flex items-center gap-1.5 text-xs font-semibold uppercase tracking-wider text-slate-400">
            <ShieldAlert className="h-3.5 w-3.5 text-amber-400" />
            <span>6 轴几何退化谱 (λ)</span>
          </div>
          <span className="tabular-mono text-[11px] text-slate-400">
            阈值 {DEGEN_THRESHOLD.toFixed(0)}
          </span>
        </div>

        <div className="relative space-y-1.5">
          {/* Dashed threshold marker */}
          <div
            style={{ left: `calc(28px + (100% - 76px) * ${threshPct / 100})` }}
            className="pointer-events-none absolute bottom-0 top-0 z-10 border-l border-dashed border-red-400/70"
          />
          {DEGEN_AXIS_LABELS.map((axis, idx) => {
            const val = eigenvalues[idx] ?? 0;
            const low = val > 0 && val < DEGEN_THRESHOLD;
            const pct = Math.min(100, (val / maxEigScale) * 100);
            return (
              <div key={axis} className="flex items-center gap-2 text-[11px]">
                <span className="tabular-mono w-5 text-slate-400">{axis}</span>
                <div className="h-2.5 flex-1 overflow-hidden rounded-sm bg-[#090D12]">
                  <div
                    style={{ width: `${pct}%` }}
                    className={`h-full transition-all duration-150 ${
                      low ? "bg-red-500" : "bg-sky-400/80"
                    }`}
                  />
                </div>
                <span
                  className={`tabular-mono w-10 text-right ${
                    low ? "font-bold text-red-400" : "text-slate-300"
                  }`}
                >
                  {val.toFixed(0)}
                </span>
              </div>
            );
          })}
        </div>
      </section>

      {/* 3. Multi-LiDAR Channel Health */}
      <section className="rounded-lg border border-[#1E293B] bg-[#111822] p-3">
        <div className="mb-2 flex items-center justify-between">
          <div className="flex items-center gap-1.5 text-xs font-semibold uppercase tracking-wider text-slate-400">
            <Radio className="h-3.5 w-3.5 text-emerald-400" />
            <span>多雷达通道健康</span>
          </div>
          <span className="tabular-mono text-[11px] text-slate-400">
            {telemetry?.lidars.length ?? 0} 路
          </span>
        </div>

        {telemetry && telemetry.lidars.length > 0 ? (
          <div className="space-y-1.5">
            {telemetry.lidars.map((ch) => {
              const online = ch.status.toUpperCase() === "ONLINE";
              return (
                <div
                  key={ch.sensor_id}
                  className={`flex items-center justify-between rounded border px-2.5 py-1.5 text-xs ${
                    online
                      ? "border-[#1E293B] bg-[#090D12]"
                      : "border-red-500/50 bg-red-950/30"
                  }`}
                >
                  <div className="flex items-center gap-2">
                    <span
                      className={`h-2 w-2 rounded-full ${
                        online ? "bg-emerald-400" : "animate-pulse bg-red-500"
                      }`}
                    />
                    <span className="font-semibold text-slate-200">
                      LiDAR #{ch.sensor_id}
                    </span>
                  </div>
                  <div className="tabular-mono flex items-center gap-2 text-[11px] text-slate-400">
                    <span className="text-slate-200">{ch.hz.toFixed(1)}Hz</span>
                    <span>{ch.points}pts</span>
                    <span className="text-sky-300">t_d {ch.t_d_ms.toFixed(1)}ms</span>
                  </div>
                </div>
              );
            })}
          </div>
        ) : (
          <div className="rounded border border-dashed border-[#1E293B] py-3 text-center text-xs text-slate-500">
            等待雷达通道遥测...
          </div>
        )}
      </section>

      {/* 4. Auxiliary Constraints (RTK + Wheel Slip) */}
      <section className="rounded-lg border border-[#1E293B] bg-[#111822] p-3">
        <div className="mb-2 flex items-center justify-between">
          <div className="flex items-center gap-1.5 text-xs font-semibold uppercase tracking-wider text-slate-400">
            <Satellite className="h-3.5 w-3.5 text-sky-400" />
            <span>RTK 与辅助约束</span>
          </div>
          <span
            className={`rounded border px-1.5 py-0.5 text-[10px] font-bold ${rtkBadgeStyle(
              telemetry?.rtk.fix_type ?? "NONE",
            )}`}
          >
            {telemetry?.rtk.fix_type ?? "NONE"}
          </span>
        </div>

        <div className="tabular-mono grid grid-cols-2 gap-1.5 text-[11px]">
          <div className="rounded border border-[#1E293B] bg-[#090D12] px-2 py-1.5">
            <div className="text-[10px] text-slate-500">卫星数 / HDOP</div>
            <div className="text-slate-100">
              {telemetry?.rtk.satellites ?? 0} sats ·{" "}
              {(telemetry?.rtk.hdop ?? 99).toFixed(2)}
            </div>
          </div>
          <div className="rounded border border-[#1E293B] bg-[#090D12] px-2 py-1.5">
            <div className="text-[10px] text-slate-500">ENU 对齐</div>
            <div className="flex items-center gap-1.5">
              <span
                className={`h-2 w-2 rounded-full ${
                  telemetry?.rtk.enu_aligned ? "bg-emerald-400" : "bg-slate-600"
                }`}
              />
              <span className="text-slate-100">
                {telemetry?.rtk.enu_aligned ? "ALIGNED" : "PENDING"}
              </span>
            </div>
          </div>
          <div className="col-span-2 flex items-center justify-between rounded border border-[#1E293B] bg-[#090D12] px-2 py-1.5">
            <span className="text-slate-400">轮速打滑 χ² 剔除累计</span>
            <span className="font-semibold text-amber-300">
              {telemetry?.wheel_slip_rejections ?? 0} 次
            </span>
          </div>
        </div>
      </section>

      {/* 5. Pipeline Stage Latency Breakdown */}
      <section className="rounded-lg border border-[#1E293B] bg-[#111822] p-3">
        <div className="mb-2 flex items-center justify-between">
          <div className="flex items-center gap-1.5 text-xs font-semibold uppercase tracking-wider text-slate-400">
            <Cpu className="h-3.5 w-3.5 text-sky-400" />
            <span>前端流水线耗时</span>
          </div>
          <span className="tabular-mono text-[11px] text-slate-300">
            P95: <strong className="text-emerald-400">{pipelineP95Ms.toFixed(1)} ms</strong>
          </span>
        </div>

        <div className="mb-2 flex h-2.5 w-full overflow-hidden rounded bg-[#090D12]">
          <div style={{ width: `${slicerPct}%` }} className="bg-sky-400" title="Slicer" />
          <div style={{ width: `${deskewPct}%` }} className="bg-amber-400" title="Deskew" />
          <div style={{ width: `${ieskfPct}%` }} className="bg-emerald-400" title="IESKF" />
        </div>

        <div className="tabular-mono grid grid-cols-3 gap-1 text-[11px]">
          <div className="flex items-center gap-1 text-slate-300">
            <span className="h-2 w-2 rounded-sm bg-sky-400" />
            <span>Slicer {timings.slicer_ms.toFixed(1)}</span>
          </div>
          <div className="flex items-center gap-1 text-slate-300">
            <span className="h-2 w-2 rounded-sm bg-amber-400" />
            <span>Deskew {timings.deskew_ms.toFixed(1)}</span>
          </div>
          <div className="flex items-center gap-1 text-slate-300">
            <span className="h-2 w-2 rounded-sm bg-emerald-400" />
            <span>IESKF {timings.ieskf_ms.toFixed(1)}</span>
          </div>
        </div>
      </section>
    </aside>
  );
};
