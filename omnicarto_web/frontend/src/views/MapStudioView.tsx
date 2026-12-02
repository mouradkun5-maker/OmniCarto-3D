import React, { useEffect, useRef, useState } from "react";
import {
  Crop,
  Download,
  Globe2,
  Loader2,
  Map as MapIcon,
  RefreshCw,
} from "lucide-react";
import {
  PointCloudScene,
  type Box3Bounds,
} from "../engine/PointCloudScene";
import { apiClient, type MapDetailItem } from "../services/apiClient";
import { BinaryMsgType, decodeBinaryFrame } from "../services/binaryDecoder";
import { useStudioStore } from "../store/useStudioStore";

export const MapStudioView: React.FC = () => {
  const pushToast = useStudioStore((s) => s.pushToast);

  const canvasMountRef = useRef<HTMLDivElement | null>(null);
  const sceneRef = useRef<PointCloudScene | null>(null);

  const [maps, setMaps] = useState<MapDetailItem[]>([]);
  const [loadingList, setLoadingList] = useState(false);
  const [selectedId, setSelectedId] = useState<string | null>(null);
  const [loadingPreview, setLoadingPreview] = useState(false);
  const [previewPts, setPreviewPts] = useState(0);

  // Interactive 3D Crop Box state
  const [cropEnabled, setCropEnabled] = useState(false);
  const [mapBounds, setMapBounds] = useState<Box3Bounds>({
    minX: -30,
    minY: -30,
    minZ: -5,
    maxX: 30,
    maxY: 30,
    maxZ: 15,
  });
  const [cropBox, setCropBox] = useState<Box3Bounds>({
    minX: -20,
    minY: -20,
    minZ: -2,
    maxX: 20,
    maxY: 20,
    maxZ: 10,
  });
  const [cropOutPath, setCropOutPath] = useState("output/cropped_map.omap");
  const [cropping, setCropping] = useState(false);

  // Export PCD/PLY state
  const [exportColor, setExportColor] = useState<"elevation" | "intensity">("elevation");
  const [exportVoxel, setExportVoxel] = useState(0.2);
  const [exportFormat, setExportFormat] = useState<"pcd" | "ply">("pcd");
  const [exporting, setExporting] = useState(false);
  const [lastDownloadUrl, setLastDownloadUrl] = useState<string | null>(null);

  const selectedMap = maps.find((m) => m.map_id === selectedId) ?? null;

  const refreshMapList = async () => {
    setLoadingList(true);
    try {
      const res = await apiClient.listMaps();
      setMaps(res.maps);
      if (res.maps.length > 0 && !selectedId) {
        setSelectedId(res.maps[0].map_id);
      }
    } catch (err) {
      pushToast({
        level: "error",
        title: "加载地图列表失败",
        detail: err instanceof Error ? err.message : String(err),
      });
    } finally {
      setLoadingList(false);
    }
  };

  useEffect(() => {
    const el = canvasMountRef.current;
    if (!el) return;
    const engine = new PointCloudScene(el);
    engine.applyLayers({
      showGlobalMap: true,
      globalMapColorMode: "elevation",
      showPriorMap: false,
      showCurrentScan: false,
      currentScanColorMode: "cyan",
      showTrajectory: false,
      showGroundTruth: false,
      showTfAxes: true,
      showDegeneracyVector: false,
      showGrid: true,
      pointSize: 2.2,
    });
    sceneRef.current = engine;
    void refreshMapList();

    return () => {
      sceneRef.current = null;
      engine.dispose();
    };
  }, []);

  // Load binary SoA preview when selected map changes
  useEffect(() => {
    if (!selectedId) return;
    let cancelled = false;
    setLoadingPreview(true);
    setLastDownloadUrl(null);

    apiClient
      .previewMapBinary(selectedId, 0.4)
      .then((buf) => {
        if (cancelled) return;
        const decoded = decodeBinaryFrame(buf);
        // Feed into `globalMap` slot so elevation rainbow & crop-box highlighting apply seamlessly!
        sceneRef.current?.ingestBinaryFrame({
          ...decoded,
          msgType: BinaryMsgType.GLOBAL_MAP,
        });
        setPreviewPts(decoded.pointCount);
        const bounds = sceneRef.current?.getGlobalMapBounds();
        if (bounds) {
          const padded: Box3Bounds = {
            minX: Math.floor(bounds.minX - 1),
            minY: Math.floor(bounds.minY - 1),
            minZ: Math.floor(bounds.minZ - 1),
            maxX: Math.ceil(bounds.maxX + 1),
            maxY: Math.ceil(bounds.maxY + 1),
            maxZ: Math.ceil(bounds.maxZ + 1),
          };
          setMapBounds(padded);
          setCropBox(padded);
          sceneRef.current?.focusOnBounds(padded);
        }
      })
      .catch((err) => {
        if (!cancelled) {
          pushToast({
            level: "error",
            title: "地图 3D 预览加载失败",
            detail: err instanceof Error ? err.message : String(err),
          });
        }
      })
      .finally(() => {
        if (!cancelled) setLoadingPreview(false);
      });

    return () => {
      cancelled = true;
    };
  }, [selectedId, pushToast]);

  // Update 3D crop box wireframe & point highlighting in real time
  useEffect(() => {
    sceneRef.current?.setCropBox(cropEnabled ? cropBox : null);
  }, [cropEnabled, cropBox]);

  const handleRunCrop = async () => {
    if (!selectedMap) return;
    setCropping(true);
    try {
      const res = await apiClient.cropMap(selectedMap.map_id, {
        output_path: cropOutPath,
        min_bound: [cropBox.minX, cropBox.minY, cropBox.minZ],
        max_bound: [cropBox.maxX, cropBox.maxY, cropBox.maxZ],
      });
      pushToast({
        level: "success",
        title: "地图裁剪成功",
        detail: `已另存至 ${res.map.path} (${(res.map.total_points ?? 0).toLocaleString()} 点)`,
      });
      await refreshMapList();
      setSelectedId(res.map.map_id);
      setCropEnabled(false);
    } catch (err) {
      pushToast({
        level: "error",
        title: "地图裁剪失败",
        detail: err instanceof Error ? err.message : String(err),
      });
    } finally {
      setCropping(false);
    }
  };

  const handleRunExport = async () => {
    if (!selectedMap) return;
    setExporting(true);
    const stem = selectedMap.name.replace(/\.omap$/i, "");
    const outPath = `output/${stem}_${exportColor}.${exportFormat}`;
    try {
      const res = await apiClient.exportMap(selectedMap.map_id, {
        output_path: outPath,
        color_mode: exportColor,
        voxel_leaf_m: exportVoxel,
        binary: true,
      });
      setLastDownloadUrl(res.download_url);
      pushToast({
        level: "success",
        title: `已导出 ${exportFormat.toUpperCase()} 点云`,
        detail: `${res.path} (${(res.size_bytes / 1048576).toFixed(2)} MB)`,
      });
    } catch (err) {
      pushToast({
        level: "error",
        title: "导出点云失败",
        detail: err instanceof Error ? err.message : String(err),
      });
    } finally {
      setExporting(false);
    }
  };

  return (
    <div className="flex h-full w-full overflow-hidden bg-[#090D12]">
      {/* Left: .omap Map Repository List */}
      <aside className="flex h-full w-80 shrink-0 flex-col border-r border-[#1E293B] bg-[#0B1017]">
        <div className="flex items-center justify-between border-b border-[#1E293B] px-4 py-3">
          <div className="flex items-center gap-2 text-sm font-bold text-slate-100">
            <MapIcon className="h-4 w-4 text-sky-400" />
            <span>.omap 地图库 ({maps.length})</span>
          </div>
          <button
            onClick={() => void refreshMapList()}
            className="rounded border border-[#1E293B] p-1.5 text-slate-400 hover:bg-slate-800 hover:text-slate-100"
          >
            <RefreshCw className={`h-3.5 w-3.5 ${loadingList ? "animate-spin" : ""}`} />
          </button>
        </div>

        <div className="min-h-0 flex-1 space-y-2 overflow-y-auto p-3">
          {maps.length === 0 ? (
            <div className="rounded-lg border border-dashed border-[#1E293B] py-10 text-center text-xs text-slate-500">
              白名单目录下暂无 `.omap` 地图文件
            </div>
          ) : (
            maps.map((m) => {
              const active = m.map_id === selectedId;
              return (
                <button
                  key={m.map_id}
                  onClick={() => setSelectedId(m.map_id)}
                  className={`w-full rounded-lg border p-3 text-left transition ${
                    active
                      ? "border-sky-500/60 bg-sky-500/10"
                      : "border-[#1E293B] bg-[#111822] hover:border-slate-600"
                  }`}
                >
                  <div className="flex items-center justify-between">
                    <span className="truncate text-xs font-bold text-slate-100">
                      {m.name}
                    </span>
                    <span className="tabular-mono rounded bg-[#090D12] px-1.5 py-0.5 text-[10px] text-sky-300">
                      v{m.format_version ?? 1}
                    </span>
                  </div>
                  <div className="tabular-mono mt-1.5 grid grid-cols-2 gap-1 text-[11px] text-slate-400">
                    <span>子图/关键帧: {m.submaps ?? 0}/{m.keyframes ?? 0}</span>
                    <span>点数: {(m.total_points ?? 0).toLocaleString()}</span>
                    <span>地标: {(m.landmarks_6d ?? 0) + (m.landmarks_3d ?? 0)}</span>
                    <span>大小: {(m.size_bytes / 1048576).toFixed(2)} MB</span>
                  </div>
                  {m.has_geo_anchor && m.geo_anchor_lla && (
                    <div className="tabular-mono mt-1.5 flex items-center gap-1 text-[10px] text-emerald-400">
                      <Globe2 className="h-3 w-3" />
                      <span>
                        WGS84: {m.geo_anchor_lla.lat_deg.toFixed(5)},{" "}
                        {m.geo_anchor_lla.lon_deg.toFixed(5)}
                      </span>
                    </div>
                  )}
                </button>
              );
            })
          )}
        </div>
      </aside>

      {/* Center: 3D Map Preview Canvas */}
      <div className="relative min-w-0 flex-1">
        <div ref={canvasMountRef} className="h-full w-full" />

        {loadingPreview && (
          <div className="absolute inset-0 flex items-center justify-center bg-[#090D12]/60 backdrop-blur-xs">
            <div className="flex items-center gap-2 rounded-lg border border-[#1E293B] bg-[#111822] px-4 py-2.5 text-xs text-sky-300 shadow-xl">
              <Loader2 className="h-4 w-4 animate-spin" />
              <span>正在流式加载 SoA 先验点云...</span>
            </div>
          </div>
        )}

        <div className="tabular-mono pointer-events-none absolute bottom-3 left-3 rounded-md border border-[#1E293B] bg-[#111822]/90 px-3 py-1.5 text-[11px] text-slate-300">
          预览点数: <strong className="text-sky-300">{previewPts.toLocaleString()}</strong>
          {cropEnabled && (
            <span className="ml-3 text-amber-300">裁剪预览开启（暗红色区域将被裁除）</span>
          )}
        </div>
      </div>

      {/* Right: Interactive 3D Crop Box & Export Tools */}
      <aside className="flex h-full w-80 shrink-0 flex-col gap-3 overflow-y-auto border-l border-[#1E293B] bg-[#0B1017] p-3 text-xs">
        {/* Crop Tool Card */}
        <section className="rounded-lg border border-[#1E293B] bg-[#111822] p-3">
          <div className="mb-2.5 flex items-center justify-between">
            <div className="flex items-center gap-1.5 font-bold text-slate-100">
              <Crop className="h-4 w-4 text-sky-400" />
              <span>3D 包围盒裁剪工具</span>
            </div>
            <label className="flex cursor-pointer items-center gap-1.5 text-[11px] text-slate-300">
              <input
                type="checkbox"
                checked={cropEnabled}
                onChange={(e) => setCropEnabled(e.target.checked)}
                className="accent-sky-400"
              />
              显示裁剪盒
            </label>
          </div>

          <div className="space-y-2">
            {(
              [
                ["minX", "Min X (m)", mapBounds.minX, mapBounds.maxX],
                ["maxX", "Max X (m)", mapBounds.minX, mapBounds.maxX],
                ["minY", "Min Y (m)", mapBounds.minY, mapBounds.maxY],
                ["maxY", "Max Y (m)", mapBounds.minY, mapBounds.maxY],
                ["minZ", "Min Z (m)", mapBounds.minZ, mapBounds.maxZ],
                ["maxZ", "Max Z (m)", mapBounds.minZ, mapBounds.maxZ],
              ] as const
            ).map(([key, label, lo, hi]) => (
              <div key={key}>
                <div className="mb-0.5 flex justify-between text-[11px]">
                  <span className="text-slate-400">{label}</span>
                  <span className="tabular-mono text-slate-200">
                    {cropBox[key].toFixed(1)}
                  </span>
                </div>
                <input
                  type="range"
                  min={lo}
                  max={hi}
                  step={0.5}
                  value={cropBox[key]}
                  onChange={(e) => {
                    setCropEnabled(true);
                    setCropBox((prev) => ({
                      ...prev,
                      [key]: parseFloat(e.target.value),
                    }));
                  }}
                  className="w-full accent-sky-400"
                />
              </div>
            ))}

            <div className="pt-1">
              <label className="mb-1 block text-[11px] text-slate-400">
                另存裁剪地图路径
              </label>
              <input
                value={cropOutPath}
                onChange={(e) => setCropOutPath(e.target.value)}
                className="tabular-mono w-full rounded border border-[#1E293B] bg-[#090D12] px-2 py-1 text-slate-100"
              />
            </div>

            <button
              disabled={!selectedMap || cropping}
              onClick={handleRunCrop}
              className="mt-1 flex w-full items-center justify-center gap-1.5 rounded bg-sky-600 px-3 py-1.5 font-semibold text-white hover:bg-sky-500 disabled:opacity-40"
            >
              {cropping ? (
                <Loader2 className="h-3.5 w-3.5 animate-spin" />
              ) : (
                <Crop className="h-3.5 w-3.5" />
              )}
              <span>执行裁剪并另存 .omap</span>
            </button>
          </div>
        </section>

        {/* Export PCD / PLY Card */}
        <section className="rounded-lg border border-[#1E293B] bg-[#111822] p-3">
          <div className="mb-2.5 flex items-center gap-1.5 font-bold text-slate-100">
            <Download className="h-4 w-4 text-emerald-400" />
            <span>一键导出着色点云</span>
          </div>

          <div className="space-y-2.5">
            <div className="grid grid-cols-2 gap-1.5">
              {(["elevation", "intensity"] as const).map((mode) => (
                <button
                  key={mode}
                  onClick={() => setExportColor(mode)}
                  className={`rounded border py-1 text-[11px] font-medium ${
                    exportColor === mode
                      ? "border-emerald-500/50 bg-emerald-500/20 text-emerald-300"
                      : "border-[#1E293B] bg-[#090D12] text-slate-400"
                  }`}
                >
                  {mode === "elevation" ? "高程彩虹" : "反射强度"}
                </button>
              ))}
            </div>

            <div className="grid grid-cols-2 gap-1.5">
              {(["pcd", "ply"] as const).map((fmt) => (
                <button
                  key={fmt}
                  onClick={() => setExportFormat(fmt)}
                  className={`rounded border py-1 text-[11px] font-medium uppercase ${
                    exportFormat === fmt
                      ? "border-sky-500/50 bg-sky-500/20 text-sky-300"
                      : "border-[#1E293B] bg-[#090D12] text-slate-400"
                  }`}
                >
                  .{fmt}
                </button>
              ))}
            </div>

            <div>
              <div className="mb-0.5 flex justify-between text-[11px]">
                <span className="text-slate-400">体素降采样分辨率 (m)</span>
                <span className="tabular-mono text-slate-200">
                  {exportVoxel.toFixed(2)} m
                </span>
              </div>
              <input
                type="range"
                min={0}
                max={1.0}
                step={0.05}
                value={exportVoxel}
                onChange={(e) => setExportVoxel(parseFloat(e.target.value))}
                className="w-full accent-emerald-400"
              />
            </div>

            <button
              disabled={!selectedMap || exporting}
              onClick={handleRunExport}
              className="flex w-full items-center justify-center gap-1.5 rounded bg-emerald-600 px-3 py-1.5 font-semibold text-white hover:bg-emerald-500 disabled:opacity-40"
            >
              {exporting ? (
                <Loader2 className="h-3.5 w-3.5 animate-spin" />
              ) : (
                <Download className="h-3.5 w-3.5" />
              )}
              <span>生成 .{exportFormat.toUpperCase()} 文件</span>
            </button>

            {lastDownloadUrl && (
              <a
                href={lastDownloadUrl}
                download
                className="flex w-full items-center justify-center gap-1.5 rounded border border-emerald-500/50 bg-emerald-500/15 py-1.5 font-semibold text-emerald-300 hover:bg-emerald-500/25"
              >
                <Download className="h-3.5 w-3.5" />
                点击浏览器直接下载
              </a>
            )}
          </div>
        </section>
      </aside>
    </div>
  );
};
