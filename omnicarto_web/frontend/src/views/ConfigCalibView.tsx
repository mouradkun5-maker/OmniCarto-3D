import React, { useEffect, useRef, useState } from "react";
import {
  AlertCircle,
  Box,
  Camera,
  CheckCircle2,
  Code2,
  Loader2,
  RotateCcw,
  Save,
  Sliders,
} from "lucide-react";
import {
  PointCloudScene,
  type Box3Bounds,
} from "../engine/PointCloudScene";
import {
  apiClient,
  type ConfigFileItem,
  type ConfigValidationResult,
} from "../services/apiClient";
import { BinaryMsgType } from "../services/binaryDecoder";
import { useStudioStore } from "../store/useStudioStore";
import {
  composeExtrinsicUpdate,
  IDENTITY_POSE,
  type ExtrinsicDelta6DoF,
  type RigidPose,
} from "../utils/extrinsics";

interface ConfigCalibViewProps {
  getLiveScanSnapshot: () => {
    xyz: Float32Array;
    intensity: Float32Array | null;
    sensorId: Uint8Array | null;
    pointCount: number;
  } | null;
}

interface ParsedLidarInfo {
  index: number;
  sensor_id: number;
  name: string;
  pose: RigidPose;
}

const ZERO_DELTA: ExtrinsicDelta6DoF = {
  dx: 0,
  dy: 0,
  dz: 0,
  drollDeg: 0,
  dpitchDeg: 0,
  dyawDeg: 0,
};

/** Generate a synthetic 2-wall + robot-body dual-LiDAR sample frame for OFFLINE calibration preview. */
function makeSampleDualLidarFrame(): {
  xyz: Float32Array;
  intensity: Float32Array;
  sensorId: Uint8Array;
  pointCount: number;
} {
  const pts: number[] = [];
  const ints: number[] = [];
  const sids: number[] = [];

  // Two crisp perpendicular walls at x = 6m and y = 5m observed by L0 and slightly misaligned L1
  for (let s = 0; s < 2; s++) {
    const yawErr = s === 1 ? 0.035 : 0.0;
    const dxErr = s === 1 ? 0.08 : 0.0;
    const c = Math.cos(yawErr);
    const sn = Math.sin(yawErr);

    for (let i = 0; i < 600; i++) {
      const u = -6.0 + (i / 600) * 12.0;
      const z = -0.3 + ((i % 16) / 15) * 3.0;
      const wx = 6.0;
      const wy = u;
      pts.push(c * wx - sn * wy + dxErr, sn * wx + c * wy, z);
      ints.push(s === 0 ? 150 : 210);
      sids.push(s);
    }
    for (let i = 0; i < 600; i++) {
      const u = -6.0 + (i / 600) * 12.0;
      const z = -0.3 + ((i % 16) / 15) * 3.0;
      const wx = u;
      const wy = 5.0;
      pts.push(c * wx - sn * wy + dxErr, sn * wx + c * wy, z);
      ints.push(s === 0 ? 150 : 210);
      sids.push(s);
    }
  }
  // Self-occlusion chassis returns near origin
  for (let i = 0; i < 200; i++) {
    const a = (i / 200) * Math.PI * 2;
    pts.push(0.45 * Math.cos(a), 0.3 * Math.sin(a), 0.1 * Math.sin(3 * a));
    ints.push(255);
    sids.push(0);
  }

  return {
    xyz: new Float32Array(pts),
    intensity: new Float32Array(ints),
    sensorId: new Uint8Array(sids),
    pointCount: sids.length,
  };
}

function extractLidarsFromStructured(
  structured: Record<string, unknown> | null,
): ParsedLidarInfo[] {
  const sensors = structured?.sensors as Record<string, unknown> | undefined;
  const lidars = sensors?.lidars;
  if (!Array.isArray(lidars)) return [];

  return lidars.map((item, idx) => {
    const obj = (item ?? {}) as Record<string, unknown>;
    const ext = (obj.extrinsic ?? {}) as Record<string, unknown>;
    const rot = (ext.rotation ?? {}) as Record<string, unknown>;
    const tr = Array.isArray(ext.translation) ? ext.translation : [0, 0, 0];
    return {
      index: idx,
      sensor_id: Number(obj.sensor_id ?? idx),
      name: String(obj.name ?? `lidar_${idx}`),
      pose: {
        rotation: {
          w: Number(rot.w ?? 1),
          x: Number(rot.x ?? 0),
          y: Number(rot.y ?? 0),
          z: Number(rot.z ?? 0),
        },
        translation: [Number(tr[0] ?? 0), Number(tr[1] ?? 0), Number(tr[2] ?? 0)],
      },
    };
  });
}

function updateYamlScalarKey(yamlText: string, key: string, newVal: string): string {
  const re = new RegExp(`(^\\s*${key}:\\s*)([^#\\n]+)`, "m");
  if (re.test(yamlText)) {
    return yamlText.replace(re, `$1${newVal} `);
  }
  return yamlText;
}

/**
 * Update the N-th LiDAR's `rotation: {w,x,y,z}` and `translation: [x,y,z]` in raw YAML
 * while preserving all comments and formatting around the file.
 */
function writeLidarExtrinsicToYaml(
  yamlText: string,
  lidarIndex: number,
  newPose: RigidPose,
): string {
  const q = newPose.rotation;
  const t = newPose.translation;
  const rotStr = `{w: ${q.w.toFixed(6)}, x: ${q.x.toFixed(6)}, y: ${q.y.toFixed(6)}, z: ${q.z.toFixed(6)}}`;
  const transStr = `[${t[0].toFixed(4)}, ${t[1].toFixed(4)}, ${t[2].toFixed(4)}]`;

  let rotSeen = 0;
  let out = yamlText.replace(/(^\s*rotation:\s*)(\{[^\n]+\})/gm, (full, p1) => {
    if (rotSeen++ === lidarIndex) {
      return `${p1}${rotStr}`;
    }
    return full;
  });

  let transSeen = 0;
  out = out.replace(/(^\s*translation:\s*)(\[[^\n]+\])/gm, (full, p1) => {
    if (transSeen++ === lidarIndex) {
      return `${p1}${transStr}`;
    }
    return full;
  });
  return out;
}

export const ConfigCalibView: React.FC<ConfigCalibViewProps> = ({
  getLiveScanSnapshot,
}) => {
  const pushToast = useStudioStore((s) => s.pushToast);

  const [configs, setConfigs] = useState<ConfigFileItem[]>([]);
  const [selectedPath, setSelectedPath] = useState<string>("");
  const [rawYaml, setRawYaml] = useState<string>("");
  const [structured, setStructured] = useState<Record<string, unknown> | null>(null);
  const [editorTab, setEditorTab] = useState<"form" | "yaml">("form");
  const [validation, setValidation] = useState<ConfigValidationResult | null>(null);
  const [validating, setValidating] = useState(false);
  const [saving, setSaving] = useState(false);

  // 3D Calibration Studio state
  const canvasRef = useRef<HTMLDivElement | null>(null);
  const sceneRef = useRef<PointCloudScene | null>(null);
  const [frozenPoints, setFrozenPoints] = useState(0);
  const [showOccBox, setShowOccBox] = useState(true);
  const [occBox, setOccBox] = useState<Box3Bounds>({
    minX: -0.6,
    minY: -0.45,
    minZ: -0.3,
    maxX: 0.6,
    maxY: 0.45,
    maxZ: 0.3,
  });
  const [targetLidarIdx, setTargetLidarIdx] = useState(0);
  const [delta, setDelta] = useState<ExtrinsicDelta6DoF>(ZERO_DELTA);

  const lidars = extractLidarsFromStructured(structured);
  const activeLidar = lidars[targetLidarIdx] ?? lidars[0] ?? null;

  // Load config file list
  useEffect(() => {
    apiClient
      .listConfigs()
      .then((res) => {
        setConfigs(res.configs);
        if (res.configs.length > 0) {
          const pref =
            res.configs.find((c) => c.name.includes("ntu_viral")) ?? res.configs[0];
          setSelectedPath(pref.path);
        }
      })
      .catch(() => undefined);
  }, []);

  // Read selected YAML
  useEffect(() => {
    if (!selectedPath) return;
    apiClient
      .readConfig(selectedPath)
      .then((res) => {
        setRawYaml(res.raw_yaml);
        setStructured(res.structured);
        setDelta(ZERO_DELTA);
        const parsed = extractLidarsFromStructured(res.structured);
        setTargetLidarIdx(parsed.length > 1 ? 1 : 0);
      })
      .catch((err) => {
        pushToast({
          level: "error",
          title: "读取配置失败",
          detail: err instanceof Error ? err.message : String(err),
        });
      });
  }, [selectedPath, pushToast]);

  // 400ms debounced real-time C++ validation via `config_validator_cli`
  useEffect(() => {
    if (!rawYaml.trim()) return;
    setValidating(true);
    const timer = window.setTimeout(() => {
      apiClient
        .validateConfig(rawYaml)
        .then((res) => setValidation(res))
        .catch(() => setValidation(null))
        .finally(() => setValidating(false));
    }, 400);
    return () => window.clearTimeout(timer);
  }, [rawYaml]);

  // Mount dedicated Three.js calibration canvas
  useEffect(() => {
    const el = canvasRef.current;
    if (!el) return;
    const engine = new PointCloudScene(el);
    engine.applyLayers({
      showGlobalMap: false,
      globalMapColorMode: "elevation",
      showPriorMap: false,
      showCurrentScan: true,
      currentScanColorMode: "sensor_id",
      showTrajectory: false,
      showGroundTruth: false,
      showTfAxes: true,
      showDegeneracyVector: false,
      showGrid: true,
      pointSize: 3.0,
    });
    sceneRef.current = engine;

    // Seed with sample dual-LiDAR frame immediately so viewport is live on open
    const sample = makeSampleDualLidarFrame();
    engine.ingestBinaryFrame({
      msgType: BinaryMsgType.CURRENT_SCAN,
      timestampNs: BigInt(Date.now()) * 1_000_000n,
      pointCount: sample.pointCount,
      flags: 3,
      hasIntensity: true,
      hasSensorId: true,
      isDelta: false,
      xyz: sample.xyz,
      intensity: sample.intensity,
      sensorId: sample.sensorId,
    });
    setFrozenPoints(sample.pointCount);

    return () => {
      sceneRef.current = null;
      engine.dispose();
    };
  }, []);

  // Push occlusion box & 6-DoF delta to Three.js GPU buffers live
  useEffect(() => {
    sceneRef.current?.setOcclusionBox(showOccBox ? occBox : null);
  }, [showOccBox, occBox]);

  useEffect(() => {
    const sid = activeLidar ? activeLidar.sensor_id : 1;
    sceneRef.current?.setCalibrationDelta(sid, delta);
  }, [activeLidar, delta]);

  const handleFreezeFrame = () => {
    const live = getLiveScanSnapshot();
    const frame = live ?? makeSampleDualLidarFrame();
    sceneRef.current?.ingestBinaryFrame({
      msgType: BinaryMsgType.CURRENT_SCAN,
      timestampNs: BigInt(Date.now()) * 1_000_000n,
      pointCount: frame.pointCount,
      flags: (frame.intensity ? 1 : 0) | (frame.sensorId ? 2 : 0),
      hasIntensity: frame.intensity !== null,
      hasSensorId: frame.sensorId !== null,
      isDelta: false,
      xyz: frame.xyz,
      intensity: frame.intensity,
      sensorId: frame.sensorId,
    });
    setFrozenPoints(frame.pointCount);
    pushToast({
      level: "info",
      title: live ? "已冻结实时多雷达点云帧" : "离线模式：已加载双雷达墙面标定样本帧",
      detail: `${frame.pointCount.toLocaleString()} 点`,
    });
  };

  const handleWriteBackExtrinsic = () => {
    if (!activeLidar) return;
    const composed = composeExtrinsicUpdate(activeLidar.pose, delta, IDENTITY_POSE);
    const updatedYaml = writeLidarExtrinsicToYaml(rawYaml, activeLidar.index, composed);
    setRawYaml(updatedYaml);
    // Refresh structured view in memory
    setDelta(ZERO_DELTA);
    pushToast({
      level: "success",
      title: `已将 LiDAR #${activeLidar.sensor_id} 刚体微调写回 YAML`,
      detail: `t=[${composed.translation.map((v) => v.toFixed(4)).join(", ")}]，等待 C++ 校验后可保存`,
    });
  };

  const handleSaveConfig = async () => {
    if (!selectedPath || !validation?.valid) return;
    setSaving(true);
    try {
      const res = await apiClient.saveConfig(selectedPath, rawYaml);
      pushToast({
        level: "success",
        title: "配置已通过 C++ 校验并原子落盘",
        detail: res.backup_path ? `已自动备份旧版: ${res.backup_path}` : res.path,
      });
      const reloaded = await apiClient.readConfig(selectedPath);
      setStructured(reloaded.structured);
    } catch (err) {
      pushToast({
        level: "error",
        title: "保存配置失败",
        detail: err instanceof Error ? err.message : String(err),
      });
    } finally {
      setSaving(false);
    }
  };

  const hasFieldError = (prefix: string): boolean =>
    Boolean(validation?.errors.some((e) => e.field.startsWith(prefix)));

  return (
    <div className="flex h-full w-full overflow-hidden bg-[#090D12]">
      {/* Left Pane: Dual-Mode Config Editor & Real-Time C++ Validation */}
      <div className="flex h-full w-[480px] shrink-0 flex-col border-r border-[#1E293B] bg-[#0B1017]">
        {/* Header Bar */}
        <div className="space-y-2 border-b border-[#1E293B] bg-[#111822] p-3">
          <div className="flex items-center justify-between gap-2">
            <select
              value={selectedPath}
              onChange={(e) => setSelectedPath(e.target.value)}
              className="tabular-mono min-w-0 flex-1 rounded border border-[#1E293B] bg-[#090D12] px-2.5 py-1.5 text-xs text-slate-100 focus:border-sky-500 focus:outline-none"
            >
              {configs.map((c) => (
                <option key={c.path} value={c.path}>
                  {c.rel_path}
                </option>
              ))}
            </select>

            <button
              disabled={!validation?.valid || saving || validating}
              onClick={handleSaveConfig}
              className="flex items-center gap-1.5 rounded bg-emerald-600 px-3 py-1.5 text-xs font-semibold text-white hover:bg-emerald-500 disabled:cursor-not-allowed disabled:opacity-40"
            >
              {saving ? (
                <Loader2 className="h-3.5 w-3.5 animate-spin" />
              ) : (
                <Save className="h-3.5 w-3.5" />
              )}
              <span>原子保存</span>
            </button>
          </div>

          <div className="flex items-center justify-between">
            <div className="flex rounded border border-[#1E293B] bg-[#090D12] p-0.5 text-xs">
              <button
                onClick={() => setEditorTab("form")}
                className={`flex items-center gap-1 rounded px-2.5 py-1 ${
                  editorTab === "form"
                    ? "bg-sky-500/20 text-sky-300"
                    : "text-slate-400 hover:text-slate-200"
                }`}
              >
                <Sliders className="h-3.5 w-3.5" />
                常用表单
              </button>
              <button
                onClick={() => setEditorTab("yaml")}
                className={`flex items-center gap-1 rounded px-2.5 py-1 ${
                  editorTab === "yaml"
                    ? "bg-sky-500/20 text-sky-300"
                    : "text-slate-400 hover:text-slate-200"
                }`}
              >
                <Code2 className="h-3.5 w-3.5" />
                高级 YAML 源码
              </button>
            </div>

            {validating ? (
              <span className="flex items-center gap-1 text-[11px] text-slate-400">
                <Loader2 className="h-3 w-3 animate-spin" />
                C++ 校验中...
              </span>
            ) : validation?.valid ? (
              <span className="flex items-center gap-1 rounded border border-emerald-500/40 bg-emerald-500/15 px-2 py-0.5 text-[11px] font-semibold text-emerald-300">
                <CheckCircle2 className="h-3.5 w-3.5" />
                C++ 校验通过
              </span>
            ) : (
              <span className="flex items-center gap-1 rounded border border-red-500/50 bg-red-500/15 px-2 py-0.5 text-[11px] font-semibold text-red-300">
                <AlertCircle className="h-3.5 w-3.5" />
                校验失败 ({validation?.errors.length ?? 0})
              </span>
            )}
          </div>

          {/* C++ Validation Error Banner */}
          {validation && !validation.valid && validation.errors.length > 0 && (
            <div className="max-h-28 space-y-1 overflow-y-auto rounded border border-red-500/40 bg-red-950/30 p-2 text-[11px] text-red-200">
              {validation.errors.map((err, i) => (
                <div key={i} className="tabular-mono">
                  <strong className="text-red-400">{err.field}</strong>: {err.message}
                </div>
              ))}
            </div>
          )}
        </div>

        {/* Editor Body */}
        <div className="min-h-0 flex-1 overflow-y-auto p-3">
          {editorTab === "yaml" ? (
            <textarea
              value={rawYaml}
              onChange={(e) => setRawYaml(e.target.value)}
              spellCheck={false}
              className="tabular-mono h-full min-h-[420px] w-full resize-none rounded-lg border border-[#1E293B] bg-[#090D12] p-3 text-xs leading-relaxed text-slate-100 focus:border-sky-500 focus:outline-none"
            />
          ) : (
            <div className="space-y-3 text-xs">
              {/* IMU Group */}
              <div
                className={`rounded-lg border p-3 ${
                  hasFieldError("sensors.imu")
                    ? "border-red-500/60 bg-red-950/15"
                    : "border-[#1E293B] bg-[#111822]"
                }`}
              >
                <div className="mb-2 font-bold text-slate-200">IMU 参数</div>
                <div className="grid grid-cols-2 gap-2">
                  <div>
                    <label className="mb-1 block text-[11px] text-slate-400">
                      采样率 rate_hz
                    </label>
                    <input
                      type="number"
                      defaultValue={String(validation?.summary?.imu_rate_hz ?? 100)}
                      onBlur={(e) =>
                        setRawYaml((y) => updateYamlScalarKey(y, "rate_hz", e.target.value))
                      }
                      className="tabular-mono w-full rounded border border-[#1E293B] bg-[#090D12] px-2 py-1 text-slate-100"
                    />
                  </div>
                  <div className="flex flex-col justify-end gap-1.5">
                    <label className="flex cursor-pointer items-center gap-1.5 text-[11px] text-slate-300">
                      <input
                        type="checkbox"
                        checked={Boolean(validation?.summary?.imu_invert_accel)}
                        onChange={(e) =>
                          setRawYaml((y) =>
                            updateYamlScalarKey(y, "invert_accel", String(e.target.checked)),
                          )
                        }
                        className="accent-sky-400"
                      />
                      invert_accel (比力取反)
                    </label>
                    <label className="flex cursor-pointer items-center gap-1.5 text-[11px] text-slate-300">
                      <input
                        type="checkbox"
                        checked={Boolean(validation?.summary?.imu_acc_unit_is_g)}
                        onChange={(e) =>
                          setRawYaml((y) =>
                            updateYamlScalarKey(
                              y,
                              "imu_acc_unit_is_g",
                              String(e.target.checked),
                            ),
                          )
                        }
                        className="accent-sky-400"
                      />
                      imu_acc_unit_is_g (g 单位)
                    </label>
                  </div>
                </div>
              </div>

              {/* Frontend Core Thresholds */}
              <div
                className={`rounded-lg border p-3 ${
                  hasFieldError("algorithm.frontend")
                    ? "border-red-500/60 bg-red-950/15"
                    : "border-[#1E293B] bg-[#111822]"
                }`}
              >
                <div className="mb-2 font-bold text-slate-200">前端与约束开关</div>
                <div className="grid grid-cols-2 gap-2">
                  <div>
                    <label className="mb-1 block text-[11px] text-slate-400">
                      切片周期 slice_period_sec
                    </label>
                    <input
                      type="number"
                      step="0.01"
                      defaultValue={String(validation?.summary?.slice_period_sec ?? 0.1)}
                      onBlur={(e) =>
                        setRawYaml((y) =>
                          updateYamlScalarKey(y, "slice_period_sec", e.target.value),
                        )
                      }
                      className="tabular-mono w-full rounded border border-[#1E293B] bg-[#090D12] px-2 py-1 text-slate-100"
                    />
                  </div>
                  <div className="flex flex-col justify-end gap-1.5">
                    <label className="flex cursor-pointer items-center gap-1.5 text-[11px] text-slate-300">
                      <input
                        type="checkbox"
                        checked={Boolean(validation?.summary?.nhc_enabled)}
                        onChange={(e) =>
                          setRawYaml((y) =>
                            updateYamlScalarKey(
                              y,
                              "enable_non_holonomic_constraint",
                              String(e.target.checked),
                            ),
                          )
                        }
                        className="accent-sky-400"
                      />
                      非完整约束 (NHC)
                    </label>
                    <label className="flex cursor-pointer items-center gap-1.5 text-[11px] text-slate-300">
                      <input
                        type="checkbox"
                        checked={Boolean(validation?.summary?.loop_closure_enabled)}
                        onChange={(e) =>
                          setRawYaml((y) =>
                            updateYamlScalarKey(
                              y,
                              "enable_loop_closure",
                              String(e.target.checked),
                            ),
                          )
                        }
                        className="accent-sky-400"
                      />
                      后端回环检测
                    </label>
                  </div>
                </div>
              </div>

              {/* LiDAR Extrinsic Summary */}
              <div
                className={`rounded-lg border p-3 ${
                  hasFieldError("sensors.lidars")
                    ? "border-red-500/60 bg-red-950/15"
                    : "border-[#1E293B] bg-[#111822]"
                }`}
              >
                <div className="mb-2 flex items-center justify-between">
                  <span className="font-bold text-slate-200">
                    已配置雷达列表 ({lidars.length})
                  </span>
                  <span className="text-[11px] text-slate-400">右侧可 3D 实时微调</span>
                </div>
                <div className="space-y-1.5">
                  {lidars.map((l) => (
                    <div
                      key={l.index}
                      className={`tabular-mono rounded border p-2 text-[11px] ${
                        hasFieldError(`sensors.lidars[${l.index}]`)
                          ? "border-red-500 bg-red-950/30"
                          : "border-[#1E293B] bg-[#090D12]"
                      }`}
                    >
                      <div className="font-semibold text-sky-300">
                        #{l.sensor_id} — {l.name}
                      </div>
                      <div className="mt-0.5 text-slate-400">
                        t: [{l.pose.translation.map((v) => v.toFixed(3)).join(", ")}]
                      </div>
                      <div className="text-slate-500">
                        q(wxyz): ({l.pose.rotation.w.toFixed(4)}, {l.pose.rotation.x.toFixed(4)},{" "}
                        {l.pose.rotation.y.toFixed(4)}, {l.pose.rotation.z.toFixed(4)})
                      </div>
                    </div>
                  ))}
                </div>
              </div>
            </div>
          )}
        </div>
      </div>

      {/* Center: 3D Calibration Canvas */}
      <div className="relative min-w-0 flex-1">
        <div ref={canvasRef} className="h-full w-full" />
        <div className="absolute left-3 top-3 flex items-center gap-2">
          <button
            onClick={handleFreezeFrame}
            className="flex items-center gap-1.5 rounded-md border border-sky-500/50 bg-[#111822]/90 px-3 py-1.5 text-xs font-semibold text-sky-300 shadow-lg backdrop-blur hover:bg-sky-500/20"
          >
            <Camera className="h-3.5 w-3.5" />
            <span>冻结当前多雷达帧</span>
          </button>
          <span className="tabular-mono rounded-md border border-[#1E293B] bg-[#111822]/90 px-2.5 py-1.5 text-[11px] text-slate-300">
            标定帧: {frozenPoints.toLocaleString()} 点（L0 青 / L1 琥珀 / 遮挡盒 红）
          </span>
        </div>
      </div>

      {/* Right Pane: 6-DoF Extrinsic Tuner + Self-Occlusion Box */}
      <aside className="flex h-full w-80 shrink-0 flex-col gap-3 overflow-y-auto border-l border-[#1E293B] bg-[#0B1017] p-3 text-xs">
        {/* 6-DoF Extrinsic Alignment Sliders */}
        <section className="rounded-lg border border-[#1E293B] bg-[#111822] p-3">
          <div className="mb-2 flex items-center justify-between">
            <span className="font-bold text-slate-100">多雷达 6-DoF 外参微调</span>
            <button
              onClick={() => setDelta(ZERO_DELTA)}
              className="flex items-center gap-1 text-[11px] text-slate-400 hover:text-slate-200"
            >
              <RotateCcw className="h-3 w-3" />
              归零
            </button>
          </div>

          {lidars.length > 0 && (
            <select
              value={targetLidarIdx}
              onChange={(e) => {
                setTargetLidarIdx(Number(e.target.value));
                setDelta(ZERO_DELTA);
              }}
              className="tabular-mono mb-2.5 w-full rounded border border-[#1E293B] bg-[#090D12] px-2 py-1 text-slate-100"
            >
              {lidars.map((l) => (
                <option key={l.index} value={l.index}>
                  调整 LiDAR #{l.sensor_id} ({l.name})
                </option>
              ))}
            </select>
          )}

          <div className="space-y-2">
            {(
              [
                ["dx", "ΔX (m)", -0.5, 0.5, 0.001, 3],
                ["dy", "ΔY (m)", -0.5, 0.5, 0.001, 3],
                ["dz", "ΔZ (m)", -0.5, 0.5, 0.001, 3],
                ["drollDeg", "ΔRoll (°)", -10, 10, 0.05, 2],
                ["dpitchDeg", "ΔPitch (°)", -10, 10, 0.05, 2],
                ["dyawDeg", "ΔYaw (°)", -10, 10, 0.05, 2],
              ] as const
            ).map(([key, label, lo, hi, step, digits]) => (
              <div key={key}>
                <div className="mb-0.5 flex justify-between text-[11px]">
                  <span className="text-slate-400">{label}</span>
                  <span className="tabular-mono text-amber-300">
                    {delta[key] >= 0 ? "+" : ""}
                    {delta[key].toFixed(digits)}
                  </span>
                </div>
                <input
                  type="range"
                  min={lo}
                  max={hi}
                  step={step}
                  value={delta[key]}
                  onChange={(e) =>
                    setDelta((prev) => ({ ...prev, [key]: parseFloat(e.target.value) }))
                  }
                  className="w-full accent-amber-400"
                />
              </div>
            ))}
          </div>

          <button
            disabled={!activeLidar}
            onClick={handleWriteBackExtrinsic}
            className="mt-3 w-full rounded bg-amber-500 px-3 py-1.5 font-bold text-slate-950 hover:bg-amber-400 disabled:opacity-40"
          >
            按 SE(3) 刚体合成写回配置
          </button>
        </section>

        {/* Self-Occlusion Box Tuner */}
        <section className="rounded-lg border border-[#1E293B] bg-[#111822] p-3">
          <div className="mb-2 flex items-center justify-between">
            <div className="flex items-center gap-1.5 font-bold text-slate-100">
              <Box className="h-4 w-4 text-red-400" />
              <span>自遮挡盒 (self_occlusion_box)</span>
            </div>
            <input
              type="checkbox"
              checked={showOccBox}
              onChange={(e) => setShowOccBox(e.target.checked)}
              className="accent-red-500"
            />
          </div>

          <div className="space-y-2">
            {(
              [
                ["minX", "Min X", -2.0, 0.0],
                ["maxX", "Max X", 0.0, 2.0],
                ["minY", "Min Y", -2.0, 0.0],
                ["maxY", "Max Y", 0.0, 2.0],
                ["minZ", "Min Z", -1.5, 0.5],
                ["maxZ", "Max Z", 0.0, 2.5],
              ] as const
            ).map(([key, label, lo, hi]) => (
              <div key={key}>
                <div className="mb-0.5 flex justify-between text-[11px]">
                  <span className="text-slate-400">{label} (m)</span>
                  <span className="tabular-mono text-red-300">{occBox[key].toFixed(2)}</span>
                </div>
                <input
                  type="range"
                  min={lo}
                  max={hi}
                  step={0.05}
                  value={occBox[key]}
                  onChange={(e) =>
                    setOccBox((prev) => ({ ...prev, [key]: parseFloat(e.target.value) }))
                  }
                  className="w-full accent-red-500"
                />
              </div>
            ))}
          </div>
        </section>
      </aside>
    </div>
  );
};
