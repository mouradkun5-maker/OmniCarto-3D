#!/usr/bin/python3
"""OmniCarto-3D Trajectory Evaluation, Plotting & Markdown Report Generator.

Features:
  - With `--gt <ground_truth.tum>`:
      * Timestamp-associates estimated TUM trajectory against ground truth
      * Performs SE(3) Umeyama alignment (SVD with reflection guard det(R) = +1)
      * Computes APE (translation & rotation) and RPE (RMSE / Mean / Median / Max)
      * Exports 3 high-DPI PNG figures:
          1. `ape_xy_trajectory.png` (XY top-down trajectory colored by APE error)
          2. `xyz_vs_time.png` (X/Y/Z axis comparison vs time + error subplot)
          3. `ape_error_distribution.png` (APE histogram + CDF)
  - Without `--gt`:
      * Exports 3D top/side views colored by elevation (`trajectory_3d_views.png`) and
        start-to-end loop closure drift + speed profile (`trajectory_closure_and_speed.png`)
  - Always generates `report.md` combining accuracy metrics with optional `offline_runner`
    `--output_stats_json` runtime/health metrics.
"""

import argparse
import json
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_tum(path: str):
    """Returns (timestamps[N], positions[N,3], quats_xyzw[N,4])."""
    ts_list, pos_list, q_list = [], [], []
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            parts = [float(x) for x in s.split()]
            if len(parts) < 8:
                continue
            ts_list.append(parts[0])
            pos_list.append(parts[1:4])
            q_list.append(parts[4:8])
    if not ts_list:
        raise RuntimeError(f"Empty TUM file: {path}")
    return np.array(ts_list, dtype=np.float64), np.array(pos_list, dtype=np.float64), np.array(q_list, dtype=np.float64)


def quat_xyzw_to_rotmat(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q / max(1e-12, float(np.linalg.norm(q)))
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def rot_angle_deg(R_err: np.ndarray) -> float:
    tr = float(np.trace(R_err))
    cos_val = max(-1.0, min(1.0, 0.5 * (tr - 1.0)))
    return math.degrees(math.acos(cos_val))


def associate_timestamps(t_est: np.ndarray, t_gt: np.ndarray, max_diff_sec: float = 0.03):
    """Nearest-neighbor timestamp association using binary search."""
    est_idx, gt_idx = [], []
    for i, te in enumerate(t_est):
        j = int(np.searchsorted(t_gt, te))
        best_j = -1
        best_dt = max_diff_sec + 1.0
        for cand in (j - 1, j):
            if 0 <= cand < len(t_gt):
                dt = abs(float(t_gt[cand] - te))
                if dt < best_dt:
                    best_dt = dt
                    best_j = cand
        if best_j >= 0 and best_dt <= max_diff_sec:
            est_idx.append(i)
            gt_idx.append(best_j)
    return np.array(est_idx, dtype=np.int64), np.array(gt_idx, dtype=np.int64)


def umeyama_se3_align(p_est: np.ndarray, p_gt: np.ndarray):
    """Computes optimal rigid transform (R in SO(3), t in R^3) minimizing ||R*p_est + t - p_gt||^2."""
    mu_e = np.mean(p_est, axis=0)
    mu_g = np.mean(p_gt, axis=0)
    Xc = p_est - mu_e
    Yc = p_gt - mu_g
    H = (Xc.T @ Yc) / max(1, len(p_est))
    U, _S, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0.0:
        Vt[-1, :] *= -1.0
        R = Vt.T @ U.T
    t = mu_g - R @ mu_e
    return R, t


def stats_summary(arr: np.ndarray):
    return {
        "rmse": float(np.sqrt(np.mean(arr ** 2))),
        "mean": float(np.mean(arr)),
        "median": float(np.median(arr)),
        "p95": float(np.percentile(arr, 95)),
        "max": float(np.max(arr)),
    }


def evaluate_with_gt(t_e, p_e, q_e, t_g, p_g, q_g, align_se3: bool, out_dir: str, title: str):
    ie, ig = associate_timestamps(t_e, t_g, max_diff_sec=0.03)
    if len(ie) < 3:
        raise RuntimeError(f"Too few matched timestamps between estimate and GT: {len(ie)}")

    t_m = t_e[ie] - t_e[ie[0]]
    pe_m = p_e[ie]
    pg_m = p_g[ig]
    qe_m = q_e[ie]
    qg_m = q_g[ig]

    if align_se3:
        R_align, t_align = umeyama_se3_align(pe_m, pg_m)
    else:
        R_align, t_align = np.eye(3), np.zeros(3)

    pe_aligned = (pe_m @ R_align.T) + t_align
    ape_trans = np.linalg.norm(pe_aligned - pg_m, axis=1)

    ape_rot_deg = np.zeros(len(ie), dtype=np.float64)
    for k in range(len(ie)):
        Re = R_align @ quat_xyzw_to_rotmat(qe_m[k])
        Rg = quat_xyzw_to_rotmat(qg_m[k])
        ape_rot_deg[k] = rot_angle_deg(Rg.T @ Re)

    # Step-to-step RPE (translation)
    rpe_trans = np.linalg.norm(np.diff(pe_aligned, axis=0) - np.diff(pg_m, axis=0), axis=1)

    ape_t_stats = stats_summary(ape_trans)
    ape_r_stats = stats_summary(ape_rot_deg)
    rpe_t_stats = stats_summary(rpe_trans)

    # Figure 1: XY top-down trajectory colored by APE
    fig, ax = plt.subplots(figsize=(8, 6.5), dpi=180)
    ax.plot(pg_m[:, 0], pg_m[:, 1], "k--", linewidth=1.6, label="Ground Truth", zorder=2)
    sc = ax.scatter(
        pe_aligned[:, 0],
        pe_aligned[:, 1],
        c=ape_trans * 100.0,
        cmap="turbo",
        s=18,
        zorder=3,
        label="Estimated (APE cm)",
    )
    ax.scatter([pg_m[0, 0]], [pg_m[0, 1]], c="lime", edgecolors="black", s=80, marker="^", zorder=4, label="Start")
    ax.scatter([pg_m[-1, 0]], [pg_m[-1, 1]], c="red", edgecolors="black", s=80, marker="s", zorder=4, label="End")
    cbar = fig.colorbar(sc, ax=ax)
    cbar.set_label("APE Translation Error [cm]")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_title(f"{title} — XY Trajectory (APE RMSE = {ape_t_stats['rmse']*100:.2f} cm)")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(loc="best")
    fig.tight_layout()
    fig1 = os.path.join(out_dir, "ape_xy_trajectory.png")
    fig.savefig(fig1)
    plt.close(fig)

    # Figure 2: XYZ vs time + APE error curve
    fig, axes = plt.subplots(4, 1, figsize=(9, 8.5), sharex=True, dpi=180)
    labels = ["X [m]", "Y [m]", "Z [m]"]
    for idx in range(3):
        axes[idx].plot(t_m, pg_m[:, idx], "k--", linewidth=1.3, label="GT")
        axes[idx].plot(t_m, pe_aligned[:, idx], color="#0077cc", linewidth=1.3, label="Est")
        axes[idx].set_ylabel(labels[idx])
        axes[idx].grid(True, linestyle=":", alpha=0.6)
        if idx == 0:
            axes[idx].legend(loc="best")
    axes[3].plot(t_m, ape_trans * 100.0, color="#d62728", linewidth=1.3)
    axes[3].axhline(ape_t_stats["rmse"] * 100.0, color="orange", linestyle="--", label=f"RMSE={ape_t_stats['rmse']*100:.2f} cm")
    axes[3].set_ylabel("APE [cm]")
    axes[3].set_xlabel("Elapsed Time [s]")
    axes[3].grid(True, linestyle=":", alpha=0.6)
    axes[3].legend(loc="best")
    axes[0].set_title(f"{title} — XYZ vs Time")
    fig.tight_layout()
    fig2 = os.path.join(out_dir, "xyz_vs_time.png")
    fig.savefig(fig2)
    plt.close(fig)

    # Figure 3: APE Error Distribution Histogram + CDF
    fig, ax1 = plt.subplots(figsize=(8, 4.8), dpi=180)
    err_cm = ape_trans * 100.0
    ax1.hist(err_cm, bins=min(30, max(10, len(err_cm) // 3)), color="#4c72b0", alpha=0.75, edgecolor="white", label="Histogram")
    ax1.axvline(ape_t_stats["rmse"] * 100.0, color="red", linestyle="--", linewidth=1.6, label=f"RMSE ({ape_t_stats['rmse']*100:.2f} cm)")
    ax1.axvline(ape_t_stats["median"] * 100.0, color="green", linestyle="-.", linewidth=1.6, label=f"Median ({ape_t_stats['median']*100:.2f} cm)")
    ax1.set_xlabel("APE Translation Error [cm]")
    ax1.set_ylabel("Pose Count")
    ax1.grid(True, linestyle=":", alpha=0.6)

    ax2 = ax1.twinx()
    sorted_err = np.sort(err_cm)
    cdf = np.linspace(0.0, 100.0, len(sorted_err))
    ax2.plot(sorted_err, cdf, color="#dd8452", linewidth=2.0, label="CDF (%)")
    ax2.set_ylabel("Cumulative Percentage [%]")
    ax2.set_ylim(0, 105)

    ax1.set_title(f"{title} — APE Error Distribution (N={len(ie)})")
    lines1, labels1 = ax1.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax1.legend(lines1 + lines2, labels1 + labels2, loc="lower right")
    fig.tight_layout()
    fig3 = os.path.join(out_dir, "ape_error_distribution.png")
    fig.savefig(fig3)
    plt.close(fig)

    return {
        "matched_poses": int(len(ie)),
        "align_se3": align_se3,
        "ape_trans": ape_t_stats,
        "ape_rot_deg": ape_r_stats,
        "rpe_trans": rpe_t_stats,
        "figures": [os.path.basename(fig1), os.path.basename(fig2), os.path.basename(fig3)],
    }


def evaluate_without_gt(t_e, p_e, out_dir: str, title: str):
    t_rel = t_e - t_e[0]
    diffs = np.diff(p_e, axis=0)
    seg_lens = np.linalg.norm(diffs, axis=1)
    total_len = float(np.sum(seg_lens))
    closure_err = float(np.linalg.norm(p_e[-1] - p_e[0]))
    dts = np.maximum(1e-4, np.diff(t_e))
    speeds = seg_lens / dts

    fig, axes = plt.subplots(1, 2, figsize=(11, 5), dpi=180)
    sc = axes[0].scatter(p_e[:, 0], p_e[:, 1], c=p_e[:, 2], cmap="viridis", s=14)
    axes[0].scatter([p_e[0, 0]], [p_e[0, 1]], c="lime", edgecolors="black", s=70, marker="^", label="Start")
    axes[0].scatter([p_e[-1, 0]], [p_e[-1, 1]], c="red", edgecolors="black", s=70, marker="s", label="End")
    axes[0].set_title("XY Top-Down View (Colored by Z)")
    axes[0].set_xlabel("X [m]")
    axes[0].set_ylabel("Y [m]")
    axes[0].set_aspect("equal", adjustable="datalim")
    axes[0].grid(True, linestyle=":", alpha=0.6)
    axes[0].legend()
    fig.colorbar(sc, ax=axes[0], label="Z [m]")

    axes[1].plot(t_rel, p_e[:, 2], color="#2ca02c", linewidth=1.6)
    axes[1].set_title("Elevation Z vs Time")
    axes[1].set_xlabel("Elapsed Time [s]")
    axes[1].set_ylabel("Z [m]")
    axes[1].grid(True, linestyle=":", alpha=0.6)
    fig.suptitle(f"{title} — Path Length={total_len:.2f}m, Start-End Gap={closure_err:.3f}m")
    fig.tight_layout()
    fig1 = os.path.join(out_dir, "trajectory_3d_views.png")
    fig.savefig(fig1)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 4.2), dpi=180)
    ax.plot(t_rel[1:], speeds, color="#1f77b4", linewidth=1.3)
    ax.set_xlabel("Elapsed Time [s]")
    ax.set_ylabel("Speed [m/s]")
    ax.set_title(f"{title} — Speed Profile (Mean={np.mean(speeds):.2f} m/s, Max={np.max(speeds):.2f} m/s)")
    ax.grid(True, linestyle=":", alpha=0.6)
    fig.tight_layout()
    fig2 = os.path.join(out_dir, "trajectory_closure_and_speed.png")
    fig.savefig(fig2)
    plt.close(fig)

    return {
        "total_poses": int(len(t_e)),
        "path_length_m": total_len,
        "start_end_gap_m": closure_err,
        "mean_speed_mps": float(np.mean(speeds)) if len(speeds) else 0.0,
        "figures": [os.path.basename(fig1), os.path.basename(fig2)],
    }


def write_markdown_report(out_dir: str, title: str, eval_res: dict, has_gt: bool, stats_json: dict):
    report_path = os.path.join(out_dir, "report.md")
    lines = [f"# OmniCarto-3D Evaluation Report — {title}", ""]

    if has_gt:
        at = eval_res["ape_trans"]
        ar = eval_res["ape_rot_deg"]
        rt = eval_res["rpe_trans"]
        lines += [
            "## 1. Trajectory Accuracy (vs Ground Truth)",
            "",
            f"- Matched Poses: `{eval_res['matched_poses']}` | SE(3) Umeyama Alignment: `{eval_res['align_se3']}`",
            "",
            "| Metric | RMSE | Mean | Median | P95 | Max |",
            "| :--- | ---: | ---: | ---: | ---: | ---: |",
            f"| **APE Translation [m]** | **{at['rmse']:.4f}** | {at['mean']:.4f} | {at['median']:.4f} | {at['p95']:.4f} | {at['max']:.4f} |",
            f"| **APE Rotation [deg]** | **{ar['rmse']:.3f}** | {ar['mean']:.3f} | {ar['median']:.3f} | {ar['p95']:.3f} | {ar['max']:.3f} |",
            f"| **RPE Translation [m]** | **{rt['rmse']:.4f}** | {rt['mean']:.4f} | {rt['median']:.4f} | {rt['p95']:.4f} | {rt['max']:.4f} |",
            "",
        ]
    else:
        lines += [
            "## 1. Trajectory Summary (No Ground Truth)",
            "",
            "| Metric | Value |",
            "| :--- | ---: |",
            f"| Poses | {eval_res['total_poses']} |",
            f"| Total Path Length | {eval_res['path_length_m']:.2f} m |",
            f"| Start-to-End Closure Gap | {eval_res['start_end_gap_m']:.4f} m |",
            f"| Mean Speed | {eval_res['mean_speed_mps']:.2f} m/s |",
            "",
        ]

    if stats_json:
        lines += [
            "## 2. Runtime, Map & Health Statistics",
            "",
            "| Metric | Value |",
            "| :--- | ---: |",
            f"| Operating Mode | `{stats_json.get('mode', 'N/A')}` |",
            f"| Bag Duration | {stats_json.get('bag_duration_sec', 0.0):.2f} s |",
            f"| Processed Frames | {stats_json.get('produced_frames', 0)} |",
            f"| Total LiDAR Input Points | {stats_json.get('total_lidar_points', 0)} |",
            f"| Map Submaps / Points | {stats_json.get('map_submaps', 0)} / {stats_json.get('map_points', 0)} |",
            f"| Loop Closures | {stats_json.get('loop_closures', 0)} |",
            f"| RTK Fix Count | {stats_json.get('rtk_fix_count', 0)} |",
            f"| Frame Time (Mean / P95) | {stats_json.get('frame_time_mean_ms', 0.0):.2f} ms / {stats_json.get('frame_time_p95_ms', 0.0):.2f} ms |",
            f"| Streaming Sorter Peak Heap / Late Drops | {stats_json.get('peak_sorter_heap', 0)} / {stats_json.get('late_dropped_events', 0)} |",
            "",
        ]
        hc = stats_json.get("localization_health_counts", {})
        if hc and sum(hc.values()) > 0:
            total_h = sum(hc.values())
            lines += [
                "### Localization Health Distribution",
                "",
                "| State | Frames | Ratio |",
                "| :--- | ---: | ---: |",
            ]
            for st in ("TRACKING", "DEGRADED", "RELOCATING", "LOST", "UNINITIALIZED"):
                c = int(hc.get(st, 0))
                lines.append(f"| `{st}` | {c} | {100.0 * c / total_h:.1f}% |")
            lines.append("")

    lines += ["## 3. Visualizations", ""]
    for fig_name in eval_res["figures"]:
        lines.append(f"![{fig_name}](./{fig_name})")
        lines.append("")

    with open(report_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    return report_path


def main():
    parser = argparse.ArgumentParser(description="Evaluate TUM trajectories and generate plots + report.md.")
    parser.add_argument("--est", required=True, help="Estimated trajectory TUM file")
    parser.add_argument("--gt", default="", help="Optional ground-truth TUM file")
    parser.add_argument("--stats-json", default="", help="Optional offline_runner stats JSON file")
    parser.add_argument("--out-dir", required=True, help="Output directory for PNGs and report.md")
    parser.add_argument("--title", default="OmniCarto-3D", help="Report & plot title")
    parser.add_argument("--no-align", action="store_true", help="Disable SE(3) Umeyama alignment")
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    t_e, p_e, q_e = load_tum(args.est)

    stats_json = {}
    if args.stats_json and os.path.isfile(args.stats_json):
        with open(args.stats_json, "r", encoding="utf-8") as f:
            stats_json = json.load(f)

    if args.gt and os.path.isfile(args.gt):
        t_g, p_g, q_g = load_tum(args.gt)
        eval_res = evaluate_with_gt(t_e, p_e, q_e, t_g, p_g, q_g, not args.no_align, args.out_dir, args.title)
        rep = write_markdown_report(args.out_dir, args.title, eval_res, True, stats_json)
        print(
            f"[evaluate_and_plot] APE RMSE={eval_res['ape_trans']['rmse']:.4f}m "
            f"(max={eval_res['ape_trans']['max']:.4f}m), "
            f"RPE RMSE={eval_res['rpe_trans']['rmse']:.4f}m | Report -> {rep}"
        )
    else:
        eval_res = evaluate_without_gt(t_e, p_e, args.out_dir, args.title)
        rep = write_markdown_report(args.out_dir, args.title, eval_res, False, stats_json)
        print(
            f"[evaluate_and_plot] Path={eval_res['path_length_m']:.2f}m, "
            f"Closure Gap={eval_res['start_end_gap_m']:.4f}m | Report -> {rep}"
        )


if __name__ == "__main__":
    main()
