import React, { useEffect, useRef, useState } from "react";
import {
  Compass,
  Crosshair,
  Eye,
  Grid3X3,
  Layers,
  LocateFixed,
  Navigation,
  RotateCcw,
  Sparkles,
} from "lucide-react";
import {
  PointCloudScene,
  type RenderStats,
} from "../engine/PointCloudScene";
import { useStudioStore } from "../store/useStudioStore";
import type {
  CameraMode,
  CurrentScanColorMode,
  GlobalMapColorMode,
} from "../types/studio";
import { RAD2DEG } from "../utils/math";

interface Viewport3DProps {
  onSceneReady: (scene: PointCloudScene | null) => void;
}

export const Viewport3D: React.FC<Viewport3DProps> = ({ onSceneReady }) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const sceneRef = useRef<PointCloudScene | null>(null);

  const layers = useStudioStore((s) => s.layers);
  const updateLayers = useStudioStore((s) => s.updateLayers);
  const cameraMode = useStudioStore((s) => s.cameraMode);
  const setCameraMode = useStudioStore((s) => s.setCameraMode);
  const relocPickActive = useStudioStore((s) => s.relocPickActive);
  const setRelocPickActive = useStudioStore((s) => s.setRelocPickActive);
  const pendingReloc = useStudioStore((s) => s.pendingRelocSelection);
  const setPendingReloc = useStudioStore((s) => s.setPendingRelocSelection);
  const runRelocalization = useStudioStore((s) => s.runRelocalization);
  const busyAction = useStudioStore((s) => s.busyAction);
  const telemetry = useStudioStore((s) => s.telemetry);

  const [showLayerMenu, setShowLayerMenu] = useState(false);
  const [relocZInput, setRelocZInput] = useState<string>("");
  const [stats, setStats] = useState<RenderStats>({
    fps: 0,
    renderedPoints: 0,
    scanPoints: 0,
    globalMapPoints: 0,
    priorMapPoints: 0,
  });
  const [dragPreview, setDragPreview] = useState<{
    x: number;
    y: number;
    yawDeg: number;
  } | null>(null);

  useEffect(() => {
    const el = containerRef.current;
    if (!el) return;

    const engine = new PointCloudScene(el, {
      onStats: (nextStats) => setStats(nextStats),
      onRelocPreview: (preview) => setDragPreview(preview),
      onRelocConfirmReady: (sel) => setPendingReloc(sel),
    });
    sceneRef.current = engine;
    onSceneReady(engine);
    (window as unknown as Record<string, unknown>).__OMNICARTO_DEBUG__ = {
      getStats: () => engine.getDebugStats(),
    };

    return () => {
      delete (window as unknown as Record<string, unknown>).__OMNICARTO_DEBUG__;
      onSceneReady(null);
      sceneRef.current = null;
      engine.dispose();
    };
  }, [onSceneReady, setPendingReloc]);

  useEffect(() => {
    sceneRef.current?.applyLayers(layers);
  }, [layers]);

  useEffect(() => {
    sceneRef.current?.setCameraMode(cameraMode);
  }, [cameraMode]);

  useEffect(() => {
    sceneRef.current?.setRelocPickActive(relocPickActive);
    if (!relocPickActive) {
      setRelocZInput("");
      sceneRef.current?.setRelocPlaneZ(null);
    }
  }, [relocPickActive]);

  useEffect(() => {
    if (telemetry) {
      sceneRef.current?.updateTelemetry(telemetry);
    }
  }, [telemetry]);

  const handleCameraClick = (mode: CameraMode) => {
    setCameraMode(mode);
    sceneRef.current?.setCameraMode(mode);
  };

  const handleConfirmManualReloc = async () => {
    if (!pendingReloc) return;
    await runRelocalization({
      x: pendingReloc.x,
      y: pendingReloc.y,
      z: pendingReloc.z,
      yaw: pendingReloc.yawRad,
    });
    sceneRef.current?.clearRelocOverlay();
  };

  const handleCancelManualReloc = () => {
    setPendingReloc(null);
    sceneRef.current?.clearRelocOverlay();
  };

  return (
    <div className="relative h-full w-full overflow-hidden bg-[#090D12]">
      {/* Imperative Three.js Canvas Mount */}
      <div ref={containerRef} className="h-full w-full" />

      {/* Top-Left Floating Camera & Relocalization Toolbar */}
      <div className="pointer-events-auto absolute left-3 top-3 flex flex-wrap items-center gap-1.5">
        <div className="flex items-center rounded-md border border-[#1E293B] bg-[#111822]/90 p-1 backdrop-blur">
          {(
            [
              { id: "follow", label: "Follow Car", icon: Navigation },
              { id: "topdown", label: "Top-Down 2D", icon: Compass },
              { id: "orbit", label: "Free Orbit", icon: Eye },
            ] as const
          ).map(({ id, label, icon: Icon }) => (
            <button
              key={id}
              onClick={() => handleCameraClick(id)}
              className={`flex items-center gap-1.5 rounded px-2.5 py-1 text-xs font-medium transition ${
                cameraMode === id
                  ? "bg-sky-500/20 text-sky-300 ring-1 ring-sky-500/40"
                  : "text-slate-400 hover:bg-slate-800 hover:text-slate-200"
              }`}
            >
              <Icon className="h-3.5 w-3.5" />
              <span>{label}</span>
            </button>
          ))}
          <button
            onClick={() => {
              setCameraMode("orbit");
              sceneRef.current?.resetView();
            }}
            title="Reset View"
            className="ml-0.5 flex items-center gap-1 rounded px-2 py-1 text-xs text-slate-400 hover:bg-slate-800 hover:text-slate-200"
          >
            <RotateCcw className="h-3.5 w-3.5" />
            <span>Reset</span>
          </button>
        </div>

        {/* Relocalization Tools */}
        <div className="flex items-center gap-1 rounded-md border border-[#1E293B] bg-[#111822]/90 p-1 backdrop-blur">
          <button
            onClick={() => setRelocPickActive(!relocPickActive)}
            className={`flex items-center gap-1.5 rounded px-2.5 py-1 text-xs font-medium transition ${
              relocPickActive
                ? "bg-emerald-500/25 text-emerald-300 ring-1 ring-emerald-400/60"
                : "text-slate-300 hover:bg-slate-800"
            }`}
          >
            <Crosshair className="h-3.5 w-3.5" />
            <span>{relocPickActive ? "拖拽定姿中 (ESC退出)" : "点选重定位"}</span>
          </button>
          {relocPickActive && (
            <label className="flex items-center gap-1 rounded bg-[#090D12] px-2 py-0.5 text-[11px] text-slate-400">
              <span>拾取Z(m):</span>
              <input
                type="number"
                step="0.2"
                placeholder={(telemetry?.pose.z ?? 0).toFixed(1)}
                value={relocZInput}
                onChange={(e) => {
                  setRelocZInput(e.target.value);
                  const v = parseFloat(e.target.value);
                  sceneRef.current?.setRelocPlaneZ(Number.isFinite(v) ? v : null);
                }}
                className="tabular-mono w-14 rounded border border-[#1E293B] bg-[#111822] px-1 py-0.5 text-slate-100 focus:border-emerald-500 focus:outline-none"
              />
            </label>
          )}
          <button
            disabled={busyAction === "reloc"}
            onClick={() => runRelocalization()}
            className="flex items-center gap-1.5 rounded px-2.5 py-1 text-xs font-medium text-amber-300 transition hover:bg-amber-500/15 disabled:opacity-50"
          >
            <Sparkles className="h-3.5 w-3.5" />
            <span>自动四级重定位</span>
          </button>
        </div>

        {/* Layers Popover Trigger */}
        <div className="relative">
          <button
            onClick={() => setShowLayerMenu((v) => !v)}
            className={`flex items-center gap-1.5 rounded-md border border-[#1E293B] bg-[#111822]/90 px-2.5 py-2 text-xs font-medium backdrop-blur transition ${
              showLayerMenu ? "text-sky-300 ring-1 ring-sky-500/40" : "text-slate-300 hover:bg-slate-800"
            }`}
          >
            <Layers className="h-3.5 w-3.5" />
            <span>图层与着色</span>
          </button>

          {showLayerMenu && (
            <div className="absolute left-0 top-10 z-30 w-72 rounded-lg border border-[#1E293B] bg-[#111822]/95 p-3 shadow-2xl backdrop-blur">
              <div className="mb-2 flex items-center justify-between border-b border-[#1E293B] pb-1.5">
                <span className="text-xs font-semibold uppercase tracking-wider text-slate-300">
                  3D 图层控制
                </span>
                <button
                  onClick={() => updateLayers({ showGrid: !layers.showGrid })}
                  className={`flex items-center gap-1 rounded px-1.5 py-0.5 text-[11px] ${
                    layers.showGrid
                      ? "bg-sky-500/20 text-sky-300"
                      : "text-slate-500 hover:text-slate-300"
                  }`}
                >
                  <Grid3X3 className="h-3 w-3" />
                  网格
                </button>
              </div>

              <div className="space-y-2.5 text-xs">
                {/* Global Map */}
                <div className="space-y-1">
                  <label className="flex cursor-pointer items-center justify-between">
                    <span className="text-slate-200">Global Map</span>
                    <input
                      type="checkbox"
                      checked={layers.showGlobalMap}
                      onChange={(e) => updateLayers({ showGlobalMap: e.target.checked })}
                      className="accent-sky-400"
                    />
                  </label>
                  <div className="grid grid-cols-3 gap-1">
                    {(
                      [
                        { id: "elevation", label: "高程彩虹" },
                        { id: "intensity", label: "反射强度" },
                        { id: "solid", label: "纯色" },
                      ] as { id: GlobalMapColorMode; label: string }[]
                    ).map((m) => (
                      <button
                        key={m.id}
                        onClick={() => updateLayers({ globalMapColorMode: m.id })}
                        className={`rounded px-1.5 py-1 text-[11px] ${
                          layers.globalMapColorMode === m.id
                            ? "bg-sky-500/25 text-sky-300"
                            : "bg-[#090D12] text-slate-400 hover:text-slate-200"
                        }`}
                      >
                        {m.label}
                      </button>
                    ))}
                  </div>
                </div>

                {/* Current Scan */}
                <div className="space-y-1">
                  <label className="flex cursor-pointer items-center justify-between">
                    <span className="text-slate-200">Current Scan</span>
                    <input
                      type="checkbox"
                      checked={layers.showCurrentScan}
                      onChange={(e) => updateLayers({ showCurrentScan: e.target.checked })}
                      className="accent-emerald-400"
                    />
                  </label>
                  <div className="grid grid-cols-2 gap-1">
                    {(
                      [
                        { id: "sensor_id", label: "按 sensor_id 分色" },
                        { id: "cyan", label: "青绿高亮" },
                      ] as { id: CurrentScanColorMode; label: string }[]
                    ).map((m) => (
                      <button
                        key={m.id}
                        onClick={() => updateLayers({ currentScanColorMode: m.id })}
                        className={`rounded px-1.5 py-1 text-[11px] ${
                          layers.currentScanColorMode === m.id
                            ? "bg-emerald-500/25 text-emerald-300"
                            : "bg-[#090D12] text-slate-400 hover:text-slate-200"
                        }`}
                      >
                        {m.label}
                      </button>
                    ))}
                  </div>
                </div>

                {/* Toggle checkboxes */}
                <div className="grid grid-cols-2 gap-x-3 gap-y-1.5 border-t border-[#1E293B] pt-2">
                  {(
                    [
                      ["showPriorMap", "Prior Map (#64748B)"],
                      ["showTrajectory", "Trajectory (青)"],
                      ["showGroundTruth", "Ground Truth (黄)"],
                      ["showTfAxes", "TF Axes"],
                      ["showDegeneracyVector", "Degeneracy 箭头"],
                    ] as const
                  ).map(([key, label]) => (
                    <label
                      key={key}
                      className="flex cursor-pointer items-center gap-1.5 text-[11px] text-slate-300"
                    >
                      <input
                        type="checkbox"
                        checked={layers[key]}
                        onChange={(e) => updateLayers({ [key]: e.target.checked })}
                        className="accent-sky-400"
                      />
                      <span className="truncate">{label}</span>
                    </label>
                  ))}
                </div>

                {/* Point Size Slider */}
                <div className="border-t border-[#1E293B] pt-2">
                  <div className="mb-1 flex justify-between text-[11px] text-slate-400">
                    <span>点大小 (Point Size)</span>
                    <span className="tabular-mono text-slate-200">
                      {layers.pointSize.toFixed(1)} px
                    </span>
                  </div>
                  <input
                    type="range"
                    min={1.0}
                    max={5.0}
                    step={0.2}
                    value={layers.pointSize}
                    onChange={(e) => updateLayers({ pointSize: parseFloat(e.target.value) })}
                    className="w-full accent-sky-400"
                  />
                </div>
              </div>
            </div>
          )}
        </div>
      </div>

      {/* Live Drag Relocalization Floating Readout */}
      {relocPickActive && dragPreview && (
        <div className="pointer-events-none absolute left-1/2 top-14 -translate-x-1/2 rounded-md border border-emerald-500/50 bg-[#111822]/95 px-3 py-1.5 text-xs shadow-xl">
          <span className="mr-2 font-semibold text-emerald-400">先验位姿预览</span>
          <span className="tabular-mono text-slate-100">
            X: {dragPreview.x.toFixed(2)}m &nbsp; Y: {dragPreview.y.toFixed(2)}m &nbsp; Yaw:{" "}
            {dragPreview.yawDeg.toFixed(1)}°
          </span>
        </div>
      )}

      {/* Confirm Popover after Releasing Drag */}
      {pendingReloc && (
        <div
          style={{
            left: Math.min(Math.max(16, pendingReloc.screenX + 12), 520),
            top: Math.min(Math.max(64, pendingReloc.screenY - 24), 420),
          }}
          className="absolute z-30 w-64 rounded-lg border border-emerald-500/50 bg-[#111822]/95 p-3 shadow-2xl backdrop-blur"
        >
          <div className="mb-1.5 flex items-center gap-1.5 text-xs font-semibold text-emerald-300">
            <LocateFixed className="h-3.5 w-3.5" />
            <span>下发手动重定位先验</span>
          </div>
          <div className="tabular-mono mb-3 grid grid-cols-3 gap-1 rounded bg-[#090D12] p-2 text-[11px] text-slate-200">
            <div>X: {pendingReloc.x.toFixed(2)}</div>
            <div>Y: {pendingReloc.y.toFixed(2)}</div>
            <div>Yaw: {(pendingReloc.yawRad * RAD2DEG).toFixed(1)}°</div>
          </div>
          <div className="flex justify-end gap-2">
            <button
              onClick={handleCancelManualReloc}
              className="rounded border border-[#1E293B] px-2.5 py-1 text-xs text-slate-400 hover:bg-slate-800 hover:text-slate-200"
            >
              取消
            </button>
            <button
              disabled={busyAction === "reloc"}
              onClick={handleConfirmManualReloc}
              className="rounded bg-emerald-600 px-3 py-1 text-xs font-medium text-white hover:bg-emerald-500 disabled:opacity-50"
            >
              确认重定位
            </button>
          </div>
        </div>
      )}

      {/* Bottom-Left FPS, Point Count & Multi-LiDAR Color Legend */}
      <div className="pointer-events-none absolute bottom-3 left-3 flex flex-wrap items-center gap-2">
        <div className="tabular-mono flex items-center gap-3 rounded-md border border-[#1E293B] bg-[#111822]/85 px-3 py-1.5 text-[11px] text-slate-300 backdrop-blur">
          <span>
            FPS: <strong className="text-emerald-400">{stats.fps.toFixed(0)}</strong>
          </span>
          <span className="text-slate-600">|</span>
          <span>
            Points: <strong className="text-sky-300">{stats.renderedPoints.toLocaleString()}</strong>
          </span>
          <span className="text-slate-600">|</span>
          <span>
            Scan: <strong className="text-slate-100">{stats.scanPoints.toLocaleString()}</strong>
          </span>
        </div>

        {layers.showCurrentScan && layers.currentScanColorMode === "sensor_id" && (
          <div className="flex items-center gap-2 rounded-md border border-[#1E293B] bg-[#111822]/85 px-2.5 py-1.5 text-[11px] text-slate-300 backdrop-blur">
            <span className="flex items-center gap-1">
              <span className="h-2 w-2 rounded-full bg-[#22D3EE]" /> L0
            </span>
            <span className="flex items-center gap-1">
              <span className="h-2 w-2 rounded-full bg-[#F59E0B]" /> L1
            </span>
            <span className="flex items-center gap-1">
              <span className="h-2 w-2 rounded-full bg-[#E879F9]" /> L2
            </span>
            <span className="flex items-center gap-1">
              <span className="h-2 w-2 rounded-full bg-[#4ADE80]" /> L3
            </span>
          </div>
        )}
      </div>
    </div>
  );
};
