import React, { useCallback, useEffect, useRef } from "react";
import {
  Activity,
  FolderKanban,
  Map as MapIcon,
  Sliders,
} from "lucide-react";
import { CommandBar } from "./components/CommandBar";
import { TelemetryPanel } from "./components/TelemetryPanel";
import { ToastContainer } from "./components/ToastContainer";
import { Viewport3D } from "./components/Viewport3D";
import type { PointCloudScene } from "./engine/PointCloudScene";
import { TelemetryWsClient } from "./services/telemetryWs";
import { useStudioStore } from "./store/useStudioStore";
import type { WorkspaceTab } from "./types/studio";
import { ConfigCalibView } from "./views/ConfigCalibView";
import { MapStudioView } from "./views/MapStudioView";
import { OfflineWorkbenchView } from "./views/OfflineWorkbenchView";

const NAV_ITEMS: {
  id: WorkspaceTab;
  label: string;
  subtitle: string;
  icon: React.ComponentType<{ className?: string }>;
}[] = [
  { id: "live", label: "Live Ops", subtitle: "实时 3D 运维", icon: Activity },
  {
    id: "offline",
    label: "Offline Workbench",
    subtitle: "数据体检与跑包",
    icon: FolderKanban,
  },
  { id: "maps", label: "Map Studio", subtitle: ".omap 地图库", icon: MapIcon },
  {
    id: "config",
    label: "Config & Calib",
    subtitle: "配置校验与标定",
    icon: Sliders,
  },
];

export const App: React.FC = () => {
  const activeTab = useStudioStore((s) => s.activeTab);
  const setActiveTab = useStudioStore((s) => s.setActiveTab);
  const setWsState = useStudioStore((s) => s.setWsState);
  const ingestTelemetry = useStudioStore((s) => s.ingestTelemetry);
  const refreshSystemStatus = useStudioStore((s) => s.refreshSystemStatus);
  const setRelocPickActive = useStudioStore((s) => s.setRelocPickActive);

  // Imperative reference to Three.js engine so binary WS frames bypass React rendering
  const sceneRef = useRef<PointCloudScene | null>(null);
  const handleSceneReady = useCallback((scene: PointCloudScene | null) => {
    sceneRef.current = scene;
  }, []);

  const getLiveScanSnapshot = useCallback(() => {
    return sceneRef.current?.getLatestScanCopy() ?? null;
  }, []);
  useEffect(() => {
    void refreshSystemStatus();
    const timer = window.setInterval(() => {
      void refreshSystemStatus();
    }, 3000);
    return () => window.clearInterval(timer);
  }, [refreshSystemStatus]);

  // Persistent `/ws/telemetry` connection across workspace tab switches
  useEffect(() => {
    const client = new TelemetryWsClient({
      onBinaryFrame: (frame) => {
        sceneRef.current?.ingestBinaryFrame(frame);
      },
      onTelemetry: (snap) => {
        ingestTelemetry(snap);
      },
      onStateChange: (state) => {
        setWsState(state);
      },
    });
    client.connect();
    return () => client.dispose();
  }, [ingestTelemetry, setWsState]);

  // ESC exits relocalization pick mode
  useEffect(() => {
    const onKeyDown = (ev: KeyboardEvent) => {
      if (ev.key === "Escape") {
        setRelocPickActive(false);
      }
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [setRelocPickActive]);

  return (
    <div className="flex h-screen w-screen flex-col overflow-hidden bg-[#090D12] text-slate-100">
      <CommandBar />

      <div className="flex min-h-0 flex-1 overflow-hidden">
        {/* Left Compact Workspace Navigation Rail */}
        <nav className="flex w-16 shrink-0 flex-col items-center gap-1.5 border-r border-[#1E293B] bg-[#0D131C] py-3">
          {NAV_ITEMS.map(({ id, label, subtitle, icon: Icon }) => {
            const active = activeTab === id;
            return (
              <button
                key={id}
                title={`${label} — ${subtitle}`}
                onClick={() => setActiveTab(id)}
                className={`group relative flex h-12 w-12 flex-col items-center justify-center rounded-lg transition ${
                  active
                    ? "bg-sky-500/20 text-sky-300 ring-1 ring-sky-500/40"
                    : "text-slate-500 hover:bg-[#16202E] hover:text-slate-200"
                }`}
              >
                <Icon className="h-5 w-5" />
                <span className="mt-0.5 text-[9px] font-medium">
                  {label.split(" ")[0]}
                </span>
              </button>
            );
          })}
        </nav>

        {/* Main Workspace Content (keep Live Ops mounted to preserve WebGL & buffers) */}
        <main className="relative flex min-w-0 flex-1 overflow-hidden">
          <div
            className={`flex h-full w-full ${
              activeTab === "live" ? "" : "hidden"
            }`}
          >
            <div className="min-w-0 flex-1">
              <Viewport3D onSceneReady={handleSceneReady} />
            </div>
            <TelemetryPanel />
          </div>

          {activeTab === "offline" && <OfflineWorkbenchView />}

          {activeTab === "maps" && <MapStudioView />}

          {activeTab === "config" && (
            <ConfigCalibView getLiveScanSnapshot={getLiveScanSnapshot} />
          )}
        </main>
      </div>

      <ToastContainer />
    </div>
  );
};

export default App;
