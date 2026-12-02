export type RuntimeMode = "LIVE_ROS2" | "MOCK" | "OFFLINE";

export type LifecycleState =
  | "unconfigured"
  | "inactive"
  | "active"
  | "finalized"
  | "offline";

export type LifecycleTransition =
  | "configure"
  | "activate"
  | "deactivate"
  | "cleanup";

export type SlamMode = "MAPPING" | "PURE_LOCALIZATION" | "IDLE";

export type HealthState =
  | "TRACKING"
  | "DEGRADED"
  | "LOST"
  | "RELOCATING"
  | "UNINITIALIZED";

export type WorkspaceTab = "live" | "offline" | "maps" | "config";

export type CameraMode = "follow" | "topdown" | "orbit";

export type GlobalMapColorMode = "elevation" | "intensity" | "solid";
export type CurrentScanColorMode = "cyan" | "sensor_id";

export interface SystemStatus {
  mode: RuntimeMode;
  lifecycle_state: LifecycleState;
  slam_mode: SlamMode;
  ros_connected: boolean;
  node_name: string;
  global_map_version: number;
  prior_map_version: number;
  version: string;
  data_roots: string[];
  ws_clients: number;
}

export interface Pose3D {
  x: number;
  y: number;
  z: number;
  qx: number;
  qy: number;
  qz: number;
  qw: number;
}

export interface DegeneracyInfo {
  eigenvalues: [number, number, number, number, number, number];
  min_eigenvalue: number;
  is_degenerate: boolean;
  primary_vector: [number, number, number];
}

export interface LidarChannelHealth {
  sensor_id: number;
  status: "ONLINE" | "OFFLINE" | string;
  hz: number;
  points: number;
  t_d_ms: number;
}

export interface RtkInfo {
  fix_type: "FIX" | "FLOAT" | "SINGLE" | "NONE" | string;
  satellites: number;
  hdop: number;
  enu_aligned: boolean;
}

export interface StageTimings {
  slicer_ms: number;
  deskew_ms: number;
  ieskf_ms: number;
}

export interface TelemetrySnapshot {
  timestamp_ns: number;
  pose: Pose3D;
  health_state: HealthState;
  degeneracy: DegeneracyInfo;
  lidars: LidarChannelHealth[];
  rtk: RtkInfo;
  wheel_slip_rejections: number;
  timings: StageTimings;
}

export interface MapSummaryItem {
  map_id: string;
  name: string;
  path: string;
  size_bytes: number;
  submaps?: number;
  keyframes?: number;
  total_points?: number;
  has_geo_anchor?: boolean;
}

export interface LayerSettings {
  showGlobalMap: boolean;
  globalMapColorMode: GlobalMapColorMode;
  showPriorMap: boolean;
  showCurrentScan: boolean;
  currentScanColorMode: CurrentScanColorMode;
  showTrajectory: boolean;
  showGroundTruth: boolean;
  showTfAxes: boolean;
  showDegeneracyVector: boolean;
  showGrid: boolean;
  pointSize: number;
}

export interface RelocDragSelection {
  x: number;
  y: number;
  z: number;
  yawRad: number;
  screenX: number;
  screenY: number;
}

export interface ToastItem {
  id: string;
  level: "success" | "info" | "warning" | "error";
  title: string;
  detail?: string;
}
