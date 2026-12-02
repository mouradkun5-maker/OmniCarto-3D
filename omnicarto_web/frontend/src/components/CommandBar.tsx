import React, { useState } from "react";
import {
  ArrowLeftRight,
  CheckCircle2,
  Loader2,
  Play,
  Power,
  RefreshCw,
  Save,
  Settings2,
  Square,
  Wifi,
  WifiOff,
} from "lucide-react";
import { useStudioStore } from "../store/useStudioStore";
import type { LifecycleState, LifecycleTransition, SlamMode } from "../types/studio";
import {
  getAllowedLifecycleTransitions,
  getRecommendedNextTransition,
} from "../utils/math";

const LIFECYCLE_BUTTONS: {
  id: LifecycleTransition;
  label: string;
  icon: React.ComponentType<{ className?: string }>;
  dangerous?: boolean;
}[] = [
  { id: "configure", label: "Configure", icon: Settings2 },
  { id: "activate", label: "Activate", icon: Play },
  { id: "deactivate", label: "Deactivate", icon: Square },
  { id: "cleanup", label: "Cleanup", icon: Power, dangerous: true },
];

export const CommandBar: React.FC = () => {
  const systemStatus = useStudioStore((s) => s.systemStatus);
  const wsState = useStudioStore((s) => s.wsState);
  const busyAction = useStudioStore((s) => s.busyAction);
  const mapsList = useStudioStore((s) => s.mapsList);
  const runLifecycle = useStudioStore((s) => s.runLifecycle);
  const runSwitchMode = useStudioStore((s) => s.runSwitchMode);
  const runSaveMap = useStudioStore((s) => s.runSaveMap);
  const refreshMaps = useStudioStore((s) => s.refreshMaps);

  const [showSaveModal, setShowSaveModal] = useState(false);
  const [omapPath, setOmapPath] = useState("output/omnicarto_map.omap");
  const [exportPcd, setExportPcd] = useState(true);
  const [pcdPath, setPcdPath] = useState("output/omnicarto_map.pcd");
  const [runFinalBa, setRunFinalBa] = useState(true);

  const [showModeModal, setShowModeModal] = useState(false);
  const [targetMode, setTargetMode] = useState<SlamMode>("PURE_LOCALIZATION");
  const [selectedMapPath, setSelectedMapPath] = useState("");

  const [confirmCleanup, setConfirmCleanup] = useState(false);

  const mode = systemStatus?.mode ?? "OFFLINE";
  const lifecycleState: LifecycleState = systemStatus?.lifecycle_state ?? "offline";
  const slamMode: SlamMode = systemStatus?.slam_mode ?? "IDLE";
  const allowed = getAllowedLifecycleTransitions(lifecycleState);
  const recommended = getRecommendedNextTransition(lifecycleState);

  const modeBadge =
    mode === "LIVE_ROS2"
      ? { label: "LIVE ROS2", cls: "border-emerald-500/40 bg-emerald-500/15 text-emerald-300" }
      : mode === "MOCK"
        ? { label: "MOCK SIM", cls: "border-amber-500/40 bg-amber-500/15 text-amber-300" }
        : { label: "OFFLINE", cls: "border-slate-600 bg-slate-800 text-slate-400" };

  const handleLifecycleClick = (transition: LifecycleTransition) => {
    if (transition === "cleanup") {
      setConfirmCleanup(true);
      return;
    }
    void runLifecycle(transition);
  };

  const openModeModal = () => {
    const next: SlamMode = slamMode === "MAPPING" ? "PURE_LOCALIZATION" : "MAPPING";
    setTargetMode(next);
    void refreshMaps();
    setShowModeModal(true);
  };

  const handleConfirmSwitchMode = async () => {
    await runSwitchMode(targetMode, targetMode === "PURE_LOCALIZATION" ? selectedMapPath : "");
    setShowModeModal(false);
  };

  const handleConfirmSaveMap = async () => {
    await runSaveMap(omapPath, exportPcd ? pcdPath : "", runFinalBa);
    setShowSaveModal(false);
  };

  return (
    <>
      <header className="flex h-12 shrink-0 items-center justify-between border-b border-[#1E293B] bg-[#111822] px-4">
        {/* Left: Brand + Runtime Mode + WS LED */}
        <div className="flex items-center gap-3">
          <div className="flex items-center gap-2">
            <div className="flex h-6 w-6 items-center justify-center rounded bg-sky-500/20 text-xs font-black text-sky-400 ring-1 ring-sky-500/40">
              OC
            </div>
            <span className="text-sm font-bold tracking-tight text-slate-100">
              OmniCarto Studio
            </span>
          </div>

          <span className={`rounded border px-2 py-0.5 text-[11px] font-bold ${modeBadge.cls}`}>
            {modeBadge.label}
          </span>

          <div className="flex items-center gap-1.5 text-xs text-slate-400">
            {wsState === "connected" ? (
              <>
                <Wifi className="h-3.5 w-3.5 text-emerald-400" />
                <span className="text-emerald-400">WS Live</span>
              </>
            ) : wsState === "reconnecting" ? (
              <>
                <RefreshCw className="h-3.5 w-3.5 animate-spin text-amber-400" />
                <span className="text-amber-400">重连中...</span>
              </>
            ) : (
              <>
                <WifiOff className="h-3.5 w-3.5 text-slate-500" />
                <span>WS 离线</span>
              </>
            )}
          </div>
        </div>

        {/* Center: Lifecycle State Machine Controls */}
        <div className="flex items-center gap-1.5 rounded-md border border-[#1E293B] bg-[#090D12] p-1">
          <span className="tabular-mono px-2 text-[11px] uppercase text-slate-400">
            Node: <strong className="text-slate-200">{lifecycleState}</strong>
          </span>
          {LIFECYCLE_BUTTONS.map(({ id, label, icon: Icon }) => {
            const isAllowed = allowed.has(id);
            const isRec = recommended === id;
            const isLoading = busyAction === `lifecycle:${id}`;
            return (
              <button
                key={id}
                disabled={!isAllowed || busyAction !== null}
                onClick={() => handleLifecycleClick(id)}
                className={`flex items-center gap-1 rounded px-2.5 py-1 text-xs font-medium transition ${
                  isRec && isAllowed
                    ? "bg-sky-500/25 text-sky-200 ring-1 ring-sky-400/60 hover:bg-sky-500/35"
                    : isAllowed
                      ? "bg-[#16202E] text-slate-200 hover:bg-slate-700"
                      : "cursor-not-allowed text-slate-600"
                }`}
              >
                {isLoading ? (
                  <Loader2 className="h-3.5 w-3.5 animate-spin" />
                ) : (
                  <Icon className="h-3.5 w-3.5" />
                )}
                <span>{label}</span>
              </button>
            );
          })}
        </div>

        {/* Right: Mode Switch + Save Map */}
        <div className="flex items-center gap-2">
          <button
            disabled={mode === "OFFLINE" || busyAction !== null}
            onClick={openModeModal}
            className="flex items-center gap-1.5 rounded-md border border-[#1E293B] bg-[#16202E] px-3 py-1.5 text-xs font-medium text-slate-200 transition hover:border-sky-500/40 hover:text-sky-200 disabled:cursor-not-allowed disabled:opacity-40"
          >
            <ArrowLeftRight className="h-3.5 w-3.5 text-sky-400" />
            <span>{slamMode}</span>
          </button>

          <button
            disabled={mode === "OFFLINE" || busyAction !== null}
            onClick={() => setShowSaveModal(true)}
            className="flex items-center gap-1.5 rounded-md bg-emerald-600 px-3 py-1.5 text-xs font-semibold text-white transition hover:bg-emerald-500 disabled:cursor-not-allowed disabled:opacity-40"
          >
            <Save className="h-3.5 w-3.5" />
            <span>Save Map</span>
          </button>
        </div>
      </header>

      {/* Cleanup Secondary Confirm Dialog */}
      {confirmCleanup && (
        <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/60 backdrop-blur-sm">
          <div className="w-96 rounded-lg border border-red-500/40 bg-[#111822] p-5 shadow-2xl">
            <h3 className="mb-1.5 text-sm font-bold text-red-400">
              确认执行 Lifecycle Cleanup？
            </h3>
            <p className="mb-4 text-xs text-slate-400">
              Cleanup 将重置当前 SLAM 节点内存地图与前端状态（回到 unconfigured），未保存的地图将会丢失。
            </p>
            <div className="flex justify-end gap-2">
              <button
                onClick={() => setConfirmCleanup(false)}
                className="rounded border border-[#1E293B] px-3 py-1.5 text-xs text-slate-300 hover:bg-slate-800"
              >
                取消
              </button>
              <button
                onClick={() => {
                  setConfirmCleanup(false);
                  void runLifecycle("cleanup");
                }}
                className="rounded bg-red-600 px-3 py-1.5 text-xs font-semibold text-white hover:bg-red-500"
              >
                确认 Cleanup
              </button>
            </div>
          </div>
        </div>
      )}

      {/* Switch Mode Modal */}
      {showModeModal && (
        <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/60 backdrop-blur-sm">
          <div className="w-[440px] rounded-lg border border-[#1E293B] bg-[#111822] p-5 shadow-2xl">
            <h3 className="mb-3 text-sm font-bold text-slate-100">
              切换 SLAM 运行模式
            </h3>
            <div className="mb-3 grid grid-cols-2 gap-2">
              {(["MAPPING", "PURE_LOCALIZATION"] as SlamMode[]).map((m) => (
                <button
                  key={m}
                  onClick={() => setTargetMode(m)}
                  className={`rounded-md border px-3 py-2 text-xs font-semibold ${
                    targetMode === m
                      ? "border-sky-500 bg-sky-500/20 text-sky-200"
                      : "border-[#1E293B] bg-[#090D12] text-slate-400"
                  }`}
                >
                  {m}
                </button>
              ))}
            </div>

            {targetMode === "PURE_LOCALIZATION" && (
              <div className="mb-4 space-y-2">
                <label className="block text-xs text-slate-400">
                  先验地图路径 (`.omap`)
                </label>
                <input
                  value={selectedMapPath}
                  onChange={(e) => setSelectedMapPath(e.target.value)}
                  placeholder="dataset/tnp_01/tnp_01_dual_lidar.omap"
                  className="tabular-mono w-full rounded border border-[#1E293B] bg-[#090D12] px-2.5 py-1.5 text-xs text-slate-100 focus:border-sky-500 focus:outline-none"
                />
                {mapsList.length > 0 && (
                  <div className="max-h-28 space-y-1 overflow-y-auto rounded border border-[#1E293B] bg-[#090D12] p-1.5">
                    {mapsList.map((mp) => (
                      <button
                        key={mp.map_id}
                        onClick={() => setSelectedMapPath(mp.path)}
                        className="flex w-full items-center justify-between rounded px-2 py-1 text-left text-[11px] text-slate-300 hover:bg-slate-800"
                      >
                        <span className="truncate font-medium">{mp.name}</span>
                        <span className="tabular-mono text-slate-500">
                          {(mp.size_bytes / 1048576).toFixed(1)} MB
                        </span>
                      </button>
                    ))}
                  </div>
                )}
              </div>
            )}

            <div className="flex justify-end gap-2">
              <button
                onClick={() => setShowModeModal(false)}
                className="rounded border border-[#1E293B] px-3 py-1.5 text-xs text-slate-300 hover:bg-slate-800"
              >
                取消
              </button>
              <button
                onClick={handleConfirmSwitchMode}
                className="flex items-center gap-1 rounded bg-sky-600 px-3.5 py-1.5 text-xs font-semibold text-white hover:bg-sky-500"
              >
                <CheckCircle2 className="h-3.5 w-3.5" />
                确认切换
              </button>
            </div>
          </div>
        </div>
      )}

      {/* Save Map Modal */}
      {showSaveModal && (
        <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/60 backdrop-blur-sm">
          <div className="w-[440px] rounded-lg border border-[#1E293B] bg-[#111822] p-5 shadow-2xl">
            <h3 className="mb-3 text-sm font-bold text-slate-100">
              保存当前建图成果
            </h3>
            <div className="space-y-3 text-xs">
              <div>
                <label className="mb-1 block text-slate-400">`.omap` 保存路径</label>
                <input
                  value={omapPath}
                  onChange={(e) => setOmapPath(e.target.value)}
                  className="tabular-mono w-full rounded border border-[#1E293B] bg-[#090D12] px-2.5 py-1.5 text-slate-100 focus:border-emerald-500 focus:outline-none"
                />
              </div>

              <label className="flex cursor-pointer items-center gap-2 text-slate-300">
                <input
                  type="checkbox"
                  checked={runFinalBa}
                  onChange={(e) => setRunFinalBa(e.target.checked)}
                  className="accent-emerald-500"
                />
                <span>保存前执行全局后端最终优化 (Run Final BA)</span>
              </label>

              <label className="flex cursor-pointer items-center gap-2 text-slate-300">
                <input
                  type="checkbox"
                  checked={exportPcd}
                  onChange={(e) => setExportPcd(e.target.checked)}
                  className="accent-emerald-500"
                />
                <span>同时导出着色点云 (`.pcd` / `.ply`)</span>
              </label>

              {exportPcd && (
                <div>
                  <label className="mb-1 block text-slate-400">点云导出路径</label>
                  <input
                    value={pcdPath}
                    onChange={(e) => setPcdPath(e.target.value)}
                    className="tabular-mono w-full rounded border border-[#1E293B] bg-[#090D12] px-2.5 py-1.5 text-slate-100 focus:border-emerald-500 focus:outline-none"
                  />
                </div>
              )}
            </div>

            <div className="mt-4 flex justify-end gap-2">
              <button
                onClick={() => setShowSaveModal(false)}
                className="rounded border border-[#1E293B] px-3 py-1.5 text-xs text-slate-300 hover:bg-slate-800"
              >
                取消
              </button>
              <button
                onClick={handleConfirmSaveMap}
                className="rounded bg-emerald-600 px-3.5 py-1.5 text-xs font-semibold text-white hover:bg-emerald-500"
              >
                保存地图
              </button>
            </div>
          </div>
        </div>
      )}
    </>
  );
};
