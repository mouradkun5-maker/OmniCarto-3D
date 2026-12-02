import React, { useEffect, useRef, useState } from "react";
import {
  AlertTriangle,
  BarChart3,
  CheckCircle2,
  ChevronDown,
  ChevronUp,
  Download,
  FolderOpen,
  Map as MapIcon,
  Play,
  Stethoscope,
  StopCircle,
  Terminal,
  Wrench,
} from "lucide-react";
import { FileBrowserModal } from "../components/FileBrowserModal";
import {
  apiClient,
  type ConfigFileItem,
  type JobSummary,
} from "../services/apiClient";
import { useStudioStore } from "../store/useStudioStore";

interface InspectTopic {
  topic: string;
  type: string;
  count: number;
  duration_sec: number;
  rate_hz: number;
}

interface ParsedMetricRow {
  label: string;
  rmse: string;
  mean: string;
  p95: string;
  max: string;
}

function parseReportMetrics(md: string): ParsedMetricRow[] {
  const rows: ParsedMetricRow[] = [];
  for (const line of md.split("\n")) {
    const trimmed = line.trim();
    if (!trimmed.startsWith("|")) continue;
    const cols = trimmed
      .split("|")
      .map((c) => c.replace(/\*\*/g, "").trim())
      .filter(Boolean);
    if (cols.length >= 6 && (cols[0].includes("APE") || cols[0].includes("RPE"))) {
      rows.push({
        label: cols[0],
        rmse: cols[1],
        mean: cols[2],
        p95: cols[4],
        max: cols[5],
      });
    }
  }
  return rows;
}

function patchYamlText(raw: string, patches: Record<string, unknown>): string {
  let out = raw;
  for (const [keyPath, val] of Object.entries(patches)) {
    const leaf = keyPath.split(".").pop() ?? "";
    const formatted = typeof val === "string" ? `"${val}"` : String(val);
    const re = new RegExp(`(^\\s*${leaf}:\\s*)([^#\\n]+)`, "m");
    if (re.test(out)) {
      out = out.replace(re, `$1${formatted} `);
    }
  }
  return out;
}

export const OfflineWorkbenchView: React.FC = () => {
  const pushToast = useStudioStore((s) => s.pushToast);
  const setActiveTab = useStudioStore((s) => s.setActiveTab);

  // Step 1: Bag & Inspect
  const [bagPath, setBagPath] = useState("dataset/parking1_ros2_db3");
  const [configPath, setConfigPath] = useState("config/datasets/m2dgr_plus.yaml");
  const [configs, setConfigs] = useState<ConfigFileItem[]>([]);
  const [inspectJob, setInspectJob] = useState<JobSummary | null>(null);
  const [inspectLogs, setInspectLogs] = useState<string[]>([]);

  // Step 2: Offline Run
  const [runMode, setRunMode] = useState<"mapping" | "localization">("mapping");
  const [inputOmap, setInputOmap] = useState("");
  const [gtTumPath, setGtTumPath] = useState("");
  const [exportMcap, setExportMcap] = useState(true);
  const [outputDir, setOutputDir] = useState("output/studio_run");
  const [runJob, setRunJob] = useState<JobSummary | null>(null);
  const [runLogs, setRunLogs] = useState<string[]>([]);
  const [showTerminal, setShowTerminal] = useState(true);

  // Step 3: Evaluate
  const [evalJob, setEvalJob] = useState<JobSummary | null>(null);

  // Browser modal state
  const [browseTarget, setBrowseTarget] = useState<
    null | "bag" | "gt" | "input_omap"
  >(null);

  const wsListRef = useRef<WebSocket[]>([]);

  useEffect(() => {
    apiClient
      .listConfigs()
      .then((res) => {
        setConfigs(res.configs);
        if (res.configs.length > 0 && !configPath) {
          setConfigPath(res.configs[0].path);
        }
      })
      .catch(() => undefined);

    return () => {
      for (const ws of wsListRef.current) {
        ws.close();
      }
      wsListRef.current = [];
    };
  }, []);

  const attachJobStream = (
    jobId: string,
    onUpdate: (job: JobSummary) => void,
    onLog: (line: string) => void,
    onDone?: (job: JobSummary) => void,
  ) => {
    const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
    const ws = new WebSocket(`${proto}//${window.location.host}/ws/jobs/${jobId}`);
    wsListRef.current.push(ws);

    ws.onmessage = (ev) => {
      try {
        const msg = JSON.parse(String(ev.data));
        if (msg.type === "snapshot" && msg.job) {
          onUpdate(msg.job);
          if (Array.isArray(msg.job.logs)) {
            msg.job.logs.forEach((l: string) => onLog(l));
          }
          if (["SUCCEEDED", "FAILED", "CANCELLED"].includes(msg.job.status)) {
            onDone?.(msg.job);
          }
        } else if (msg.type === "log") {
          if (msg.line) onLog(msg.line);
          onUpdate({
            job_id: jobId,
            job_type: "",
            status: "RUNNING",
            created_at: Date.now() / 1000,
            progress_pct: msg.progress_pct ?? 0,
            realtime_factor: msg.realtime_factor ?? null,
            processed_frames: msg.processed_frames ?? 0,
            loops_closed: msg.loops_closed ?? 0,
            result: {},
          });
        } else if (msg.type === "done" && msg.job) {
          onUpdate(msg.job);
          onDone?.(msg.job);
          ws.close();
        }
      } catch {
        // ignore
      }
    };
  };

  const handleStartInspect = async () => {
    setInspectLogs([]);
    try {
      const job = await apiClient.startInspectJob(bagPath);
      setInspectJob(job);
      attachJobStream(
        job.job_id,
        (j) => setInspectJob((prev) => ({ ...(prev ?? j), ...j })),
        (line) => setInspectLogs((prev) => [...prev.slice(-300), line]),
        (doneJob) => {
          if (doneJob.status === "SUCCEEDED") {
            pushToast({ level: "success", title: "数据体检完成" });
          } else if (doneJob.status === "FAILED") {
            pushToast({
              level: "error",
              title: "数据体检失败",
              detail: doneJob.error ?? undefined,
            });
          }
        },
      );
    } catch (err) {
      pushToast({
        level: "error",
        title: "启动体检失败",
        detail: err instanceof Error ? err.message : String(err),
      });
    }
  };

  const suggestedPatches =
    (inspectJob?.result?.suggested_patches as Record<string, unknown> | undefined) ?? {};
  const inspectWarnings = (inspectJob?.result?.warnings as string[] | undefined) ?? [];
  const inspectTopics = (inspectJob?.result?.topics as InspectTopic[] | undefined) ?? [];

  const handleApplySmartPatches = async () => {
    if (!configPath || Object.keys(suggestedPatches).length === 0) return;
    try {
      const readRes = await apiClient.readConfig(configPath);
      const patched = patchYamlText(readRes.raw_yaml, suggestedPatches);
      const saveRes = await apiClient.saveConfig(readRes.path, patched);
      pushToast({
        level: "success",
        title: "已一键应用体检修复补丁",
        detail: `保存至 ${saveRes.path}（原文件已备份为 .bak）`,
      });
    } catch (err) {
      pushToast({
        level: "error",
        title: "自动应用补丁失败",
        detail: err instanceof Error ? err.message : String(err),
      });
    }
  };

  const handleStartOfflineRun = async () => {
    setRunLogs([]);
    setEvalJob(null);
    const baseOut = outputDir.replace(/\/+$/, "");
    const outOmap = `${baseOut}/result.omap`;
    const outTum = `${baseOut}/trajectory.tum`;
    const outStats = `${baseOut}/stats.json`;
    const outMcap = exportMcap ? `${baseOut}/viz.mcap` : "";

    try {
      const job = await apiClient.startOfflineRunJob({
        bag_path: bagPath,
        config_path: configPath,
        mode: runMode,
        input_omap: runMode === "localization" ? inputOmap : "",
        output_omap: runMode === "mapping" ? outOmap : "",
        output_tum: outTum,
        export_viz_mcap: outMcap,
        output_stats_json: outStats,
      });
      setRunJob(job);
      attachJobStream(
        job.job_id,
        (j) => setRunJob((prev) => ({ ...(prev ?? j), ...j })),
        (line) => setRunLogs((prev) => [...prev.slice(-400), line]),
        async (doneJob) => {
          if (doneJob.status === "SUCCEEDED") {
            pushToast({ level: "success", title: "离线全速跑包完成，正在生成评测报告..." });
            try {
              const evJob = await apiClient.startEvaluateJob({
                est_tum: outTum,
                gt_tum: gtTumPath.trim(),
                stats_json: outStats,
                out_dir: `${baseOut}/eval`,
              });
              setEvalJob(evJob);
              attachJobStream(
                evJob.job_id,
                (ej) => setEvalJob((prev) => ({ ...(prev ?? ej), ...ej })),
                () => undefined,
                (edone) => {
                  if (edone.status === "SUCCEEDED") {
                    pushToast({ level: "success", title: "评测报告与图表已生成" });
                  }
                },
              );
            } catch (e) {
              pushToast({
                level: "warning",
                title: "自动评测未能启动",
                detail: e instanceof Error ? e.message : String(e),
              });
            }
          } else if (doneJob.status === "CANCELLED") {
            pushToast({ level: "warning", title: "离线任务已中止" });
          } else {
            pushToast({
              level: "error",
              title: "离线跑包失败",
              detail: doneJob.error ?? undefined,
            });
          }
        },
      );
    } catch (err) {
      pushToast({
        level: "error",
        title: "启动离线跑包失败",
        detail: err instanceof Error ? err.message : String(err),
      });
    }
  };

  const handleCancelRun = async () => {
    if (!runJob) return;
    try {
      const res = await apiClient.cancelJob(runJob.job_id);
      setRunJob((prev) => ({ ...(prev ?? res), ...res }));
    } catch (err) {
      pushToast({
        level: "error",
        title: "取消任务失败",
        detail: err instanceof Error ? err.message : String(err),
      });
    }
  };

  const reportMd = String(evalJob?.result?.report_md ?? "");
  const metricRows = parseReportMetrics(reportMd);
  const evalImages =
    (evalJob?.result?.images as { name: string; path: string; url: string }[] | undefined) ?? [];
  const runArtifacts =
    (runJob?.result?.artifacts as Record<string, string> | undefined) ?? {};

  return (
    <div className="flex h-full w-full flex-col overflow-y-auto bg-[#090D12] p-5">
      <div className="mx-auto flex w-full max-w-6xl flex-col gap-5">
        <div className="flex items-center justify-between">
          <div>
            <h1 className="text-lg font-bold text-slate-100">
              Offline Workbench — 离线体检与全速跑包工作台
            </h1>
            <p className="text-xs text-slate-400">
              三步流水线：传感器接入体检 → `offline_runner` 全速建图/定位 → APE/RPE 自动评测与产物回看
            </p>
          </div>
        </div>

        {/* STEP 1: Bag Selection & Health Check */}
        <section className="rounded-xl border border-[#1E293B] bg-[#111822] p-4">
          <div className="mb-3 flex items-center justify-between">
            <div className="flex items-center gap-2">
              <span className="flex h-6 w-6 items-center justify-center rounded-full bg-sky-500/20 text-xs font-bold text-sky-300">
                1
              </span>
              <h2 className="text-sm font-bold text-slate-100">
                数据包选择与传感器一键体检
              </h2>
            </div>
            {inspectJob && (
              <span className="tabular-mono rounded border border-[#1E293B] bg-[#090D12] px-2 py-0.5 text-[11px] text-slate-300">
                状态: {inspectJob.status}
              </span>
            )}
          </div>

          <div className="grid grid-cols-12 gap-3 text-xs">
            <div className="col-span-6">
              <label className="mb-1 block text-slate-400">
                ROS 1 `.bag` / ROS 2 `.db3` / `.mcap` 路径
              </label>
              <div className="flex gap-1.5">
                <input
                  value={bagPath}
                  onChange={(e) => setBagPath(e.target.value)}
                  className="tabular-mono flex-1 rounded border border-[#1E293B] bg-[#090D12] px-2.5 py-1.5 text-slate-100 focus:border-sky-500 focus:outline-none"
                />
                <button
                  onClick={() => setBrowseTarget("bag")}
                  className="flex items-center gap-1 rounded border border-[#1E293B] bg-[#16202E] px-2.5 py-1.5 text-slate-200 hover:bg-slate-700"
                >
                  <FolderOpen className="h-3.5 w-3.5 text-amber-400" />
                  浏览
                </button>
              </div>
            </div>

            <div className="col-span-4">
              <label className="mb-1 block text-slate-400">目标 YAML 配置</label>
              <select
                value={configPath}
                onChange={(e) => setConfigPath(e.target.value)}
                className="tabular-mono w-full rounded border border-[#1E293B] bg-[#090D12] px-2.5 py-1.5 text-slate-100 focus:border-sky-500 focus:outline-none"
              >
                <option value={configPath}>{configPath}</option>
                {configs
                  .filter((c) => c.path !== configPath)
                  .map((c) => (
                    <option key={c.path} value={c.path}>
                      {c.rel_path}
                    </option>
                  ))}
              </select>
            </div>

            <div className="col-span-2 flex items-end">
              <button
                disabled={inspectJob?.status === "RUNNING"}
                onClick={handleStartInspect}
                className="flex w-full items-center justify-center gap-1.5 rounded bg-sky-600 px-3 py-1.5 font-semibold text-white hover:bg-sky-500 disabled:opacity-50"
              >
                <Stethoscope className="h-3.5 w-3.5" />
                体检与转换
              </button>
            </div>
          </div>

          {/* Warnings & One-Click Smart Fix Banner */}
          {(inspectWarnings.length > 0 || Object.keys(suggestedPatches).length > 0) && (
            <div className="mt-3 rounded-lg border border-amber-500/40 bg-amber-950/25 p-3 text-xs">
              <div className="flex items-center justify-between">
                <div className="flex items-center gap-2 font-semibold text-amber-300">
                  <AlertTriangle className="h-4 w-4" />
                  <span>体检检出传感器约定告警（共 {inspectWarnings.length} 条）</span>
                </div>
                {Object.keys(suggestedPatches).length > 0 && (
                  <button
                    onClick={handleApplySmartPatches}
                    className="flex items-center gap-1.5 rounded bg-amber-500 px-3 py-1 text-xs font-bold text-slate-950 hover:bg-amber-400"
                  >
                    <Wrench className="h-3.5 w-3.5" />
                    一键应用修复到配置
                  </button>
                )}
              </div>
              <ul className="tabular-mono mt-2 space-y-1 text-[11px] text-amber-200/90">
                {inspectWarnings.map((w, idx) => (
                  <li key={idx}>• {w}</li>
                ))}
              </ul>
            </div>
          )}

          {/* Topic Inventory Table */}
          {inspectTopics.length > 0 && (
            <div className="mt-3 overflow-hidden rounded-lg border border-[#1E293B]">
              <table className="w-full text-left text-xs">
                <thead className="bg-[#0B1017] text-[11px] uppercase text-slate-400">
                  <tr>
                    <th className="px-3 py-2">Topic</th>
                    <th className="px-3 py-2">Message Type</th>
                    <th className="px-3 py-2 text-right">Count</th>
                    <th className="px-3 py-2 text-right">Duration (s)</th>
                    <th className="px-3 py-2 text-right">Rate (Hz)</th>
                  </tr>
                </thead>
                <tbody className="tabular-mono divide-y divide-[#1E293B] bg-[#090D12]">
                  {inspectTopics.map((t) => (
                    <tr key={t.topic} className="hover:bg-[#16202E]/50">
                      <td className="px-3 py-1.5 text-sky-300">{t.topic}</td>
                      <td className="px-3 py-1.5 text-slate-400">{t.type}</td>
                      <td className="px-3 py-1.5 text-right text-slate-200">{t.count}</td>
                      <td className="px-3 py-1.5 text-right text-slate-300">
                        {t.duration_sec.toFixed(2)}
                      </td>
                      <td className="px-3 py-1.5 text-right font-semibold text-emerald-400">
                        {t.rate_hz.toFixed(2)}
                      </td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          )}

          {inspectLogs.length > 0 && inspectTopics.length === 0 && (
            <pre className="tabular-mono mt-3 max-h-40 overflow-auto rounded border border-[#1E293B] bg-[#090D12] p-2.5 text-[11px] text-slate-300">
              {inspectLogs.join("\n")}
            </pre>
          )}
        </section>

        {/* STEP 2: Full-Speed Offline Runner */}
        <section className="rounded-xl border border-[#1E293B] bg-[#111822] p-4">
          <div className="mb-3 flex items-center justify-between">
            <div className="flex items-center gap-2">
              <span className="flex h-6 w-6 items-center justify-center rounded-full bg-emerald-500/20 text-xs font-bold text-emerald-300">
                2
              </span>
              <h2 className="text-sm font-bold text-slate-100">
                全速离线建图 / 纯定位执行监控
              </h2>
            </div>
            <div className="flex items-center gap-2">
              {runJob?.status === "RUNNING" ? (
                <button
                  onClick={handleCancelRun}
                  className="flex items-center gap-1.5 rounded bg-red-600 px-3 py-1.5 text-xs font-semibold text-white hover:bg-red-500"
                >
                  <StopCircle className="h-3.5 w-3.5" />
                  中止任务
                </button>
              ) : (
                <button
                  onClick={handleStartOfflineRun}
                  className="flex items-center gap-1.5 rounded bg-emerald-600 px-3.5 py-1.5 text-xs font-semibold text-white hover:bg-emerald-500"
                >
                  <Play className="h-3.5 w-3.5" />
                  启动全速跑包
                </button>
              )}
            </div>
          </div>

          <div className="grid grid-cols-12 gap-3 text-xs">
            <div className="col-span-2">
              <label className="mb-1 block text-slate-400">运行模式</label>
              <select
                value={runMode}
                onChange={(e) => setRunMode(e.target.value as "mapping" | "localization")}
                className="w-full rounded border border-[#1E293B] bg-[#090D12] px-2.5 py-1.5 text-slate-100"
              >
                <option value="mapping">mapping</option>
                <option value="localization">localization</option>
              </select>
            </div>

            <div className="col-span-4">
              <label className="mb-1 block text-slate-400">输出目录（白名单内）</label>
              <input
                value={outputDir}
                onChange={(e) => setOutputDir(e.target.value)}
                className="tabular-mono w-full rounded border border-[#1E293B] bg-[#090D12] px-2.5 py-1.5 text-slate-100"
              />
            </div>

            <div className="col-span-4">
              <label className="mb-1 block text-slate-400">可选真值 TUM 文件</label>
              <div className="flex gap-1.5">
                <input
                  value={gtTumPath}
                  onChange={(e) => setGtTumPath(e.target.value)}
                  placeholder="留空则做无真值轨迹评估"
                  className="tabular-mono flex-1 rounded border border-[#1E293B] bg-[#090D12] px-2.5 py-1.5 text-slate-100"
                />
                <button
                  onClick={() => setBrowseTarget("gt")}
                  className="rounded border border-[#1E293B] bg-[#16202E] px-2 py-1.5 text-slate-300 hover:bg-slate-700"
                >
                  选
                </button>
              </div>
            </div>

            <div className="col-span-2 flex items-end pb-1">
              <label className="flex cursor-pointer items-center gap-1.5 text-slate-300">
                <input
                  type="checkbox"
                  checked={exportMcap}
                  onChange={(e) => setExportMcap(e.target.checked)}
                  className="accent-emerald-400"
                />
                <span>导出 Foxglove MCAP</span>
              </label>
            </div>

            {runMode === "localization" && (
              <div className="col-span-12">
                <label className="mb-1 block text-slate-400">先验 `.omap` 路径</label>
                <div className="flex gap-1.5">
                  <input
                    value={inputOmap}
                    onChange={(e) => setInputOmap(e.target.value)}
                    className="tabular-mono flex-1 rounded border border-[#1E293B] bg-[#090D12] px-2.5 py-1.5 text-slate-100"
                  />
                  <button
                    onClick={() => setBrowseTarget("input_omap")}
                    className="rounded border border-[#1E293B] bg-[#16202E] px-2.5 py-1.5 text-slate-300"
                  >
                    浏览
                  </button>
                </div>
              </div>
            )}
          </div>

          {runJob && (
            <div className="mt-4 space-y-2.5">
              <div className="tabular-mono flex items-center justify-between text-xs">
                <div className="flex items-center gap-3">
                  <span className="font-semibold text-sky-300">{runJob.status}</span>
                  <span>
                    进度: <strong>{runJob.progress_pct.toFixed(1)}%</strong>
                  </span>
                  {runJob.realtime_factor != null && (
                    <span className="text-emerald-400">
                      {runJob.realtime_factor.toFixed(1)}x realtime
                    </span>
                  )}
                  <span>帧数: {runJob.processed_frames}</span>
                  <span>回环: {runJob.loops_closed}</span>
                </div>
                <button
                  onClick={() => setShowTerminal((v) => !v)}
                  className="flex items-center gap-1 text-slate-400 hover:text-slate-200"
                >
                  <Terminal className="h-3.5 w-3.5" />
                  <span>{showTerminal ? "折叠日志" : "展开日志"}</span>
                  {showTerminal ? (
                    <ChevronUp className="h-3.5 w-3.5" />
                  ) : (
                    <ChevronDown className="h-3.5 w-3.5" />
                  )}
                </button>
              </div>

              <div className="h-2 w-full overflow-hidden rounded-full bg-[#090D12]">
                <div
                  style={{ width: `${runJob.progress_pct}%` }}
                  className={`h-full transition-all duration-200 ${
                    runJob.status === "FAILED" || runJob.status === "CANCELLED"
                      ? "bg-red-500"
                      : "bg-emerald-500"
                  }`}
                />
              </div>

              {showTerminal && runLogs.length > 0 && (
                <pre className="tabular-mono max-h-48 overflow-auto rounded-lg border border-[#1E293B] bg-[#090D12] p-3 text-[11px] text-slate-300">
                  {runLogs.join("\n")}
                </pre>
              )}
            </div>
          )}
        </section>

        {/* STEP 3: Evaluation Report & Quick Actions */}
        <section className="rounded-xl border border-[#1E293B] bg-[#111822] p-4">
          <div className="mb-3 flex items-center justify-between">
            <div className="flex items-center gap-2">
              <span className="flex h-6 w-6 items-center justify-center rounded-full bg-amber-500/20 text-xs font-bold text-amber-300">
                3
              </span>
              <h2 className="text-sm font-bold text-slate-100">
                评测报告与产物一键回看
              </h2>
            </div>

            <div className="flex items-center gap-2">
              {runArtifacts.output_omap && (
                <button
                  onClick={() => setActiveTab("maps")}
                  className="flex items-center gap-1.5 rounded border border-sky-500/40 bg-sky-500/15 px-3 py-1.5 text-xs font-medium text-sky-300 hover:bg-sky-500/25"
                >
                  <MapIcon className="h-3.5 w-3.5" />
                  在 Map Studio 预览 .omap
                </button>
              )}
              {runArtifacts.export_viz_mcap && (
                <a
                  href={`/api/fs/file?path=${encodeURIComponent(runArtifacts.export_viz_mcap)}`}
                  className="flex items-center gap-1.5 rounded border border-emerald-500/40 bg-emerald-500/15 px-3 py-1.5 text-xs font-medium text-emerald-300 hover:bg-emerald-500/25"
                >
                  <Download className="h-3.5 w-3.5" />
                  下载 Foxglove .mcap
                </a>
              )}
            </div>
          </div>

          {!evalJob ? (
            <div className="rounded-lg border border-dashed border-[#1E293B] py-8 text-center text-xs text-slate-500">
              <BarChart3 className="mx-auto mb-2 h-6 w-6 text-slate-600" />
              完成 Step 2 离线跑包后将自动生成 APE / RPE 指标卡片与精度图表
            </div>
          ) : (
            <div className="space-y-4">
              {metricRows.length > 0 && (
                <div className="grid grid-cols-3 gap-3">
                  {metricRows.map((m) => (
                    <div
                      key={m.label}
                      className="rounded-lg border border-[#1E293B] bg-[#090D12] p-3"
                    >
                      <div className="mb-1 flex items-center justify-between text-xs text-slate-400">
                        <span>{m.label}</span>
                        <CheckCircle2 className="h-3.5 w-3.5 text-emerald-400" />
                      </div>
                      <div className="tabular-mono text-xl font-bold text-emerald-400">
                        {m.rmse}
                      </div>
                      <div className="tabular-mono mt-1 flex gap-3 text-[11px] text-slate-400">
                        <span>Mean: {m.mean}</span>
                        <span>P95: {m.p95}</span>
                        <span>Max: {m.max}</span>
                      </div>
                    </div>
                  ))}
                </div>
              )}

              {evalImages.length > 0 && (
                <div className="grid grid-cols-2 gap-3">
                  {evalImages.map((img) => (
                    <div
                      key={img.name}
                      className="overflow-hidden rounded-lg border border-[#1E293B] bg-[#090D12]"
                    >
                      <div className="border-b border-[#1E293B] px-3 py-1.5 text-[11px] font-medium text-slate-300">
                        {img.name}
                      </div>
                      <img
                        src={img.url}
                        alt={img.name}
                        className="w-full object-contain"
                      />
                    </div>
                  ))}
                </div>
              )}

              {reportMd && (
                <pre className="tabular-mono max-h-56 overflow-auto rounded-lg border border-[#1E293B] bg-[#090D12] p-3 text-[11px] text-slate-300">
                  {reportMd}
                </pre>
              )}
            </div>
          )}
        </section>
      </div>

      <FileBrowserModal
        open={browseTarget !== null}
        title={
          browseTarget === "bag"
            ? "选择数据包目录或 .bag/.mcap 文件"
            : browseTarget === "gt"
              ? "选择真值 TUM 文件"
              : "选择先验 .omap 地图"
        }
        allowDirectories={browseTarget === "bag"}
        filterExts={
          browseTarget === "gt"
            ? [".tum", ".txt"]
            : browseTarget === "input_omap"
              ? [".omap"]
              : [".bag", ".mcap", ".db3"]
        }
        onSelect={(p) => {
          if (browseTarget === "bag") setBagPath(p);
          else if (browseTarget === "gt") setGtTumPath(p);
          else if (browseTarget === "input_omap") setInputOmap(p);
        }}
        onClose={() => setBrowseTarget(null)}
      />
    </div>
  );
};
