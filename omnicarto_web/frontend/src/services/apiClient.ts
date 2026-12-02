import type {
  LifecycleTransition,
  MapSummaryItem,
  SlamMode,
  SystemStatus,
} from "../types/studio";

export interface FsEntry {
  name: string;
  path: string;
  is_dir: boolean;
  size_bytes?: number;
  mtime?: number;
  exists?: boolean;
}

export interface ConfigFileItem {
  name: string;
  path: string;
  rel_path: string;
  size_bytes: number;
  mtime: number;
}

export interface ConfigValidationError {
  field: string;
  message: string;
}

export interface ConfigValidationResult {
  valid: boolean;
  errors: ConfigValidationError[];
  summary: Record<string, unknown>;
}

export interface JobSummary {
  job_id: string;
  job_type: string;
  status: "PENDING" | "RUNNING" | "SUCCEEDED" | "FAILED" | "CANCELLED";
  created_at: number;
  started_at?: number | null;
  finished_at?: number | null;
  return_code?: number | null;
  progress_pct: number;
  realtime_factor?: number | null;
  processed_frames: number;
  loops_closed: number;
  result: Record<string, unknown>;
  error?: string | null;
  logs?: string[];
}

export interface MapDetailItem extends MapSummaryItem {
  mtime?: number;
  format_version?: number | null;
  platform_type?: string;
  map_frame_id?: string;
  description?: string;
  edges?: number;
  loops?: number;
  descriptors?: number;
  landmarks_6d?: number;
  landmarks_3d?: number;
  geo_anchor_lla?: {
    lat_deg: number;
    lon_deg: number;
    alt_m: number;
  } | null;
}

async function requestJson<T>(url: string, init?: RequestInit): Promise<T> {
  const resp = await fetch(url, {
    headers: {
      "Content-Type": "application/json",
      ...(init?.headers ?? {}),
    },
    ...init,
  });

  if (!resp.ok) {
    let detail = `${resp.status} ${resp.statusText}`;
    try {
      const body = await resp.json();
      if (typeof body?.detail === "string") {
        detail = body.detail;
      } else if (body?.detail?.message) {
        detail = body.detail.message;
      }
    } catch {
      // ignore non-JSON body
    }
    throw new Error(detail);
  }

  return (await resp.json()) as T;
}

export const apiClient = {
  getSystemStatus(): Promise<SystemStatus> {
    return requestJson<SystemStatus>("/api/system/status");
  },

  lifecycleTransition(
    transition: LifecycleTransition,
  ): Promise<{ success: boolean; transition: string; lifecycle_state: string }> {
    return requestJson(`/api/ros/lifecycle/${transition}`, { method: "POST" });
  },

  saveMap(payload: {
    omap_path: string;
    pcd_path?: string;
    run_final_ba?: boolean;
  }): Promise<{ success: boolean; message: string }> {
    return requestJson("/api/ros/save_map", {
      method: "POST",
      body: JSON.stringify(payload),
    });
  },

  switchMode(payload: {
    target_mode: SlamMode;
    map_path?: string;
  }): Promise<{ success: boolean; slam_mode: SlamMode; message: string }> {
    return requestJson("/api/ros/switch_mode", {
      method: "POST",
      body: JSON.stringify(payload),
    });
  },

  triggerRelocalization(payload: {
    initial_pose?: {
      x: number;
      y: number;
      z: number;
      yaw?: number;
      qx?: number;
      qy?: number;
      qz?: number;
      qw?: number;
    };
  }): Promise<{ success: boolean; message: string; strategy?: string }> {
    return requestJson("/api/ros/trigger_relocalization", {
      method: "POST",
      body: JSON.stringify(payload),
    });
  },

  // Maps
  listMaps(): Promise<{ maps: MapDetailItem[]; count: number }> {
    return requestJson("/api/maps");
  },

  async previewMapBinary(mapId: string, voxelLeafM = 0.5): Promise<ArrayBuffer> {
    const resp = await fetch(
      `/api/maps/${encodeURIComponent(mapId)}/preview?voxel_leaf_m=${voxelLeafM}`,
    );
    if (!resp.ok) {
      throw new Error(`Map preview failed (${resp.status})`);
    }
    return resp.arrayBuffer();
  },

  cropMap(
    mapId: string,
    payload: {
      output_path: string;
      min_bound: [number, number, number];
      max_bound: [number, number, number];
    },
  ): Promise<{ success: boolean; message: string; map: MapDetailItem }> {
    return requestJson(`/api/maps/${encodeURIComponent(mapId)}/crop`, {
      method: "POST",
      body: JSON.stringify(payload),
    });
  },

  exportMap(
    mapId: string,
    payload: {
      output_path: string;
      color_mode: "elevation" | "intensity";
      voxel_leaf_m: number;
      binary: boolean;
    },
  ): Promise<{
    success: boolean;
    path: string;
    size_bytes: number;
    download_url: string;
    message: string;
  }> {
    return requestJson(`/api/maps/${encodeURIComponent(mapId)}/export`, {
      method: "POST",
      body: JSON.stringify(payload),
    });
  },

  // Configs
  listConfigs(): Promise<{ configs: ConfigFileItem[]; count: number }> {
    return requestJson("/api/configs");
  },

  readConfig(path: string): Promise<{
    path: string;
    name: string;
    raw_yaml: string;
    structured: Record<string, unknown> | null;
    parse_error: string | null;
  }> {
    return requestJson(`/api/configs/read?path=${encodeURIComponent(path)}`);
  },

  validateConfig(yamlText: string): Promise<ConfigValidationResult> {
    return requestJson("/api/configs/validate", {
      method: "POST",
      body: JSON.stringify({ yaml_text: yamlText }),
    });
  },

  saveConfig(
    path: string,
    yamlText: string,
  ): Promise<{
    saved: boolean;
    path: string;
    backup_path: string | null;
    validation: ConfigValidationResult;
  }> {
    return requestJson("/api/configs/save", {
      method: "POST",
      body: JSON.stringify({ path, yaml_text: yamlText }),
    });
  },

  // Jobs & Filesystem
  browseFs(
    path?: string,
  ): Promise<{ path: string; roots?: string[]; entries: FsEntry[] }> {
    const q = path ? `?path=${encodeURIComponent(path)}` : "";
    return requestJson(`/api/fs/browse${q}`);
  },

  startInspectJob(bagPath: string): Promise<JobSummary> {
    return requestJson("/api/jobs/inspect", {
      method: "POST",
      body: JSON.stringify({ bag_path: bagPath }),
    });
  },

  startOfflineRunJob(payload: {
    bag_path: string;
    config_path: string;
    mode: "mapping" | "localization";
    input_omap?: string;
    output_omap?: string;
    output_tum?: string;
    export_viz_mcap?: string;
    output_stats_json?: string;
    sort_window_sec?: number;
  }): Promise<JobSummary> {
    return requestJson("/api/jobs/offline_run", {
      method: "POST",
      body: JSON.stringify(payload),
    });
  },

  startEvaluateJob(payload: {
    est_tum: string;
    gt_tum?: string;
    stats_json?: string;
    out_dir: string;
  }): Promise<JobSummary> {
    return requestJson("/api/jobs/evaluate", {
      method: "POST",
      body: JSON.stringify(payload),
    });
  },

  getJob(jobId: string): Promise<JobSummary> {
    return requestJson(`/api/jobs/${encodeURIComponent(jobId)}`);
  },

  cancelJob(jobId: string): Promise<JobSummary> {
    return requestJson(`/api/jobs/${encodeURIComponent(jobId)}/cancel`, {
      method: "POST",
    });
  },
};
