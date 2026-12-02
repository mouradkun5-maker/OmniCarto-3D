import { create } from "zustand";
import { apiClient } from "../services/apiClient";
import type { WsConnectionState } from "../services/telemetryWs";
import type {
  CameraMode,
  LayerSettings,
  LifecycleTransition,
  MapSummaryItem,
  RelocDragSelection,
  SlamMode,
  SystemStatus,
  TelemetrySnapshot,
  ToastItem,
  WorkspaceTab,
} from "../types/studio";
import { computePercentile } from "../utils/math";

const TIMING_WINDOW = 100;

interface StudioStore {
  activeTab: WorkspaceTab;
  systemStatus: SystemStatus | null;
  wsState: WsConnectionState;
  telemetry: TelemetrySnapshot | null;
  telemetryHz: number;
  lastTelemetryArrivalMs: number;
  timingHistoryMs: number[];
  pipelineP95Ms: number;
  mapsList: MapSummaryItem[];
  layers: LayerSettings;
  cameraMode: CameraMode;
  relocPickActive: boolean;
  pendingRelocSelection: RelocDragSelection | null;
  busyAction: string | null;
  toasts: ToastItem[];

  setActiveTab: (tab: WorkspaceTab) => void;
  setWsState: (state: WsConnectionState) => void;
  ingestTelemetry: (snapshot: TelemetrySnapshot) => void;
  updateLayers: (patch: Partial<LayerSettings>) => void;
  setCameraMode: (mode: CameraMode) => void;
  setRelocPickActive: (active: boolean) => void;
  setPendingRelocSelection: (sel: RelocDragSelection | null) => void;

  pushToast: (toast: Omit<ToastItem, "id">) => void;
  dismissToast: (id: string) => void;

  refreshSystemStatus: () => Promise<void>;
  refreshMaps: () => Promise<void>;
  runLifecycle: (transition: LifecycleTransition) => Promise<void>;
  runSwitchMode: (targetMode: SlamMode, mapPath?: string) => Promise<void>;
  runSaveMap: (omapPath: string, pcdPath?: string, runFinalBa?: boolean) => Promise<void>;
  runRelocalization: (prior?: { x: number; y: number; z: number; yaw: number }) => Promise<void>;
}

export const useStudioStore = create<StudioStore>((set, get) => ({
  activeTab: "live",
  systemStatus: null,
  wsState: "disconnected",
  telemetry: null,
  telemetryHz: 0,
  lastTelemetryArrivalMs: 0,
  timingHistoryMs: [],
  pipelineP95Ms: 0,
  mapsList: [],
  layers: {
    showGlobalMap: true,
    globalMapColorMode: "elevation",
    showPriorMap: true,
    showCurrentScan: true,
    currentScanColorMode: "sensor_id",
    showTrajectory: true,
    showGroundTruth: true,
    showTfAxes: true,
    showDegeneracyVector: true,
    showGrid: true,
    pointSize: 2.2,
  },
  cameraMode: "orbit",
  relocPickActive: false,
  pendingRelocSelection: null,
  busyAction: null,
  toasts: [],

  setActiveTab: (tab) => set({ activeTab: tab }),
  setWsState: (wsState) => set({ wsState }),

  ingestTelemetry: (snapshot) => {
    const now = performance.now();
    const prev = get().lastTelemetryArrivalMs;
    const instHz = prev > 0 && now > prev ? 1000.0 / (now - prev) : 0;
    const smoothedHz =
      get().telemetryHz === 0
        ? instHz
        : get().telemetryHz * 0.8 + instHz * 0.2;

    const totalMs =
      snapshot.timings.slicer_ms +
      snapshot.timings.deskew_ms +
      snapshot.timings.ieskf_ms;
    const history = get().timingHistoryMs;
    const nextHist =
      history.length >= TIMING_WINDOW
        ? [...history.slice(1), totalMs]
        : [...history, totalMs];
    const p95 = computePercentile(nextHist, 95);

    set({
      telemetry: snapshot,
      telemetryHz: Math.min(100, smoothedHz),
      lastTelemetryArrivalMs: now,
      timingHistoryMs: nextHist,
      pipelineP95Ms: p95,
    });
  },

  updateLayers: (patch) =>
    set((s) => ({ layers: { ...s.layers, ...patch } })),

  setCameraMode: (cameraMode) => set({ cameraMode }),

  setRelocPickActive: (active) =>
    set({
      relocPickActive: active,
      pendingRelocSelection: active ? get().pendingRelocSelection : null,
    }),

  setPendingRelocSelection: (pendingRelocSelection) =>
    set({ pendingRelocSelection }),

  pushToast: (toast) => {
    const id = `${Date.now()}-${Math.random().toString(36).slice(2, 7)}`;
    set((s) => ({ toasts: [...s.toasts.slice(-4), { ...toast, id }] }));
    window.setTimeout(() => get().dismissToast(id), 4500);
  },

  dismissToast: (id) =>
    set((s) => ({ toasts: s.toasts.filter((t) => t.id !== id) })),

  refreshSystemStatus: async () => {
    try {
      const status = await apiClient.getSystemStatus();
      set({ systemStatus: status });
    } catch {
      // keep previous status if backend temporarily unreachable
    }
  },

  refreshMaps: async () => {
    try {
      const res = await apiClient.listMaps();
      set({ mapsList: res.maps });
    } catch {
      // ignore
    }
  },

  runLifecycle: async (transition) => {
    set({ busyAction: `lifecycle:${transition}` });
    try {
      const res = await apiClient.lifecycleTransition(transition);
      get().pushToast({
        level: "success",
        title: `Lifecycle: ${transition.toUpperCase()}`,
        detail: `Node state -> ${res.lifecycle_state}`,
      });
      await get().refreshSystemStatus();
    } catch (err) {
      get().pushToast({
        level: "error",
        title: `Lifecycle '${transition}' 失败`,
        detail: err instanceof Error ? err.message : String(err),
      });
    } finally {
      set({ busyAction: null });
    }
  },

  runSwitchMode: async (targetMode, mapPath) => {
    set({ busyAction: "switch_mode" });
    try {
      const res = await apiClient.switchMode({
        target_mode: targetMode,
        map_path: mapPath ?? "",
      });
      get().pushToast({
        level: "success",
        title: `已切换模式: ${res.slam_mode}`,
        detail: res.message,
      });
      await get().refreshSystemStatus();
    } catch (err) {
      get().pushToast({
        level: "error",
        title: "模式切换失败",
        detail: err instanceof Error ? err.message : String(err),
      });
    } finally {
      set({ busyAction: null });
    }
  },

  runSaveMap: async (omapPath, pcdPath, runFinalBa = true) => {
    set({ busyAction: "save_map" });
    try {
      const res = await apiClient.saveMap({
        omap_path: omapPath,
        pcd_path: pcdPath ?? "",
        run_final_ba: runFinalBa,
      });
      get().pushToast({
        level: "success",
        title: "地图保存成功",
        detail: res.message,
      });
      await get().refreshMaps();
    } catch (err) {
      get().pushToast({
        level: "error",
        title: "地图保存失败",
        detail: err instanceof Error ? err.message : String(err),
      });
    } finally {
      set({ busyAction: null });
    }
  },

  runRelocalization: async (prior) => {
    set({ busyAction: "reloc" });
    try {
      const res = await apiClient.triggerRelocalization(
        prior ? { initial_pose: prior } : {},
      );
      get().pushToast({
        level: "success",
        title: prior ? "手动先验重定位已下发" : "自动四级全局重定位已触发",
        detail: res.message,
      });
      set({ relocPickActive: false, pendingRelocSelection: null });
    } catch (err) {
      get().pushToast({
        level: "error",
        title: "重定位下发失败",
        detail: err instanceof Error ? err.message : String(err),
      });
    } finally {
      set({ busyAction: null });
    }
  },
}));
