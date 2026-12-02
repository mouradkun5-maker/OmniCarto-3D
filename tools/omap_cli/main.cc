#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/io/omap_io.h"

namespace {

void PrintUsage(const char* prog) {
  std::cout << "Usage:\n"
            << "  " << prog << " info <input.omap>\n"
            << "  " << prog << " export_pcd <input.omap> <output.pcd|.ply>"
            << " [--color elevation|intensity] [--voxel <leaf_m>] [--binary]\n"
            << "  " << prog << " crop <input.omap> <output.omap>"
            << " --min <xmin> <ymin> <zmin> --max <xmax> <ymax> <zmax>\n"
            << "  " << prog << " list_landmarks <input.omap>\n";
}

const char* PlatformName(omnicarto::config::PlatformType p) noexcept {
  switch (p) {
    case omnicarto::config::PlatformType::kUav:
      return "UAV";
    case omnicarto::config::PlatformType::kUgv:
      return "UGV";
    case omnicarto::config::PlatformType::kLegged:
      return "LEGGED";
    case omnicarto::config::PlatformType::kHandheld:
      return "HANDHELD";
    default:
      return "UNKNOWN";
  }
}

bool EndsWith(const std::string& str, const std::string& suffix) {
  return str.size() >= suffix.size() &&
         str.compare(str.size() - suffix.size(), suffix.size(), suffix) == 0;
}

int CmdInfo(const std::string& omap_path) {
  omnicarto::io::OmapData map;
  std::string err;
  if (!omnicarto::io::LoadOmap(omap_path, map, &err)) {
    std::cerr << "[omap_cli] ERROR: " << err << "\n";
    return EXIT_FAILURE;
  }

  size_t loop_edges = 0;
  for (const auto& e : map.pose_graph.edges) {
    if (e.is_loop_closure) {
      ++loop_edges;
    }
  }

  std::cout << "========================================================\n"
            << "OmniCarto-3D Map Summary (" << omap_path << ")\n"
            << "========================================================\n"
            << "  Format Version   : v" << map.header.format_version << "\n"
            << "  Created (Unix ns): " << map.header.created_unix_ns << "\n"
            << "  Platform Profile : " << PlatformName(map.header.platform_type) << "\n"
            << "  Map Frame ID     : " << map.header.map_frame_id << "\n"
            << "  Description      : "
            << (map.header.description.empty() ? "(none)" : map.header.description) << "\n"
            << "  GeoAnchor Locked : " << (map.header.has_geo_anchor ? "YES" : "NO") << "\n";
  if (map.header.has_geo_anchor) {
    std::cout << std::fixed << std::setprecision(7)
              << "  WGS84 Origin LLA : [" << map.header.geo_anchor_lla_deg_m.x() << " deg, "
              << map.header.geo_anchor_lla_deg_m.y() << " deg, "
              << std::setprecision(3) << map.header.geo_anchor_lla_deg_m.z() << " m]\n";
  }
  std::cout << "  Keyframes        : " << map.pose_graph.keyframes.size() << "\n"
            << "  PoseGraph Edges  : " << map.pose_graph.edges.size()
            << " (Loops: " << loop_edges << ")\n"
            << "  Submaps          : " << map.submaps.size() << "\n"
            << "  Total 3D Points  : " << map.TotalSubmapPoints() << "\n"
            << "  Descriptors      : " << map.descriptor_index.entries.size() << "\n"
            << "  Landmarks (6D/3D): " << map.landmark_database.landmarks_6d.size()
            << " / " << map.landmark_database.landmarks_3d.size() << "\n"
            << "========================================================\n";
  return EXIT_SUCCESS;
}

int CmdExportPcd(int argc, char** argv) {
  if (argc < 4) {
    PrintUsage(argv[0]);
    return EXIT_FAILURE;
  }
  const std::string in_path = argv[2];
  const std::string out_path = argv[3];
  omnicarto::io::CloudColorMode color_mode = omnicarto::io::CloudColorMode::kElevation;
  double voxel_leaf = 0.0;
  bool binary = false;

  for (int i = 4; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--color" && i + 1 < argc) {
      const std::string mode = argv[++i];
      if (mode == "intensity") {
        color_mode = omnicarto::io::CloudColorMode::kIntensity;
      } else if (mode == "elevation") {
        color_mode = omnicarto::io::CloudColorMode::kElevation;
      } else {
        std::cerr << "[omap_cli] Unknown --color '" << mode
                  << "' (expected elevation or intensity).\n";
        return EXIT_FAILURE;
      }
    } else if (arg == "--voxel" && i + 1 < argc) {
      voxel_leaf = std::stod(argv[++i]);
    } else if (arg == "--binary") {
      binary = true;
    } else {
      std::cerr << "[omap_cli] Unrecognized option: " << arg << "\n";
      return EXIT_FAILURE;
    }
  }

  omnicarto::io::OmapData map;
  std::string err;
  if (!omnicarto::io::LoadOmap(in_path, map, &err)) {
    std::cerr << "[omap_cli] ERROR: " << err << "\n";
    return EXIT_FAILURE;
  }

  const bool export_ply = EndsWith(out_path, ".ply") || EndsWith(out_path, ".PLY");
  const bool ok = export_ply
                      ? omnicarto::io::ExportOmapToPly(map, out_path, color_mode, voxel_leaf,
                                                       binary, &err)
                      : omnicarto::io::ExportOmapToPcd(map, out_path, color_mode, voxel_leaf,
                                                       binary, &err);
  if (!ok) {
    std::cerr << "[omap_cli] Export failed: " << err << "\n";
    return EXIT_FAILURE;
  }
  std::cout << "[omap_cli] Exported global colored cloud to: " << out_path << "\n";
  return EXIT_SUCCESS;
}

int CmdCrop(int argc, char** argv) {
  if (argc < 12) {
    PrintUsage(argv[0]);
    return EXIT_FAILURE;
  }
  const std::string in_path = argv[2];
  const std::string out_path = argv[3];

  Eigen::Vector3d min_bound = Eigen::Vector3d::Zero();
  Eigen::Vector3d max_bound = Eigen::Vector3d::Zero();
  bool has_min = false;
  bool has_max = false;

  for (int i = 4; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--min" && i + 3 < argc) {
      min_bound = Eigen::Vector3d(std::stod(argv[i + 1]),
                                  std::stod(argv[i + 2]),
                                  std::stod(argv[i + 3]));
      i += 3;
      has_min = true;
    } else if (arg == "--max" && i + 3 < argc) {
      max_bound = Eigen::Vector3d(std::stod(argv[i + 1]),
                                  std::stod(argv[i + 2]),
                                  std::stod(argv[i + 3]));
      i += 3;
      has_max = true;
    } else {
      std::cerr << "[omap_cli] Unrecognized crop argument: " << arg << "\n";
      return EXIT_FAILURE;
    }
  }

  if (!has_min || !has_max || (min_bound.array() > max_bound.array()).any()) {
    std::cerr << "[omap_cli] Invalid crop bounds (--min must be <= --max on all axes).\n";
    return EXIT_FAILURE;
  }

  omnicarto::io::OmapData map;
  std::string err;
  if (!omnicarto::io::LoadOmap(in_path, map, &err)) {
    std::cerr << "[omap_cli] ERROR: " << err << "\n";
    return EXIT_FAILURE;
  }

  const omnicarto::io::OmapData cropped = omnicarto::io::CropOmapByBounds(map, min_bound, max_bound);
  if (!omnicarto::io::SaveOmap(out_path, cropped, omnicarto::io::DefaultCompressionType(), &err)) {
    std::cerr << "[omap_cli] SaveOmap failed: " << err << "\n";
    return EXIT_FAILURE;
  }

  std::cout << "[omap_cli] Cropped map saved to " << out_path << " ("
            << cropped.TotalSubmapPoints() << " / " << map.TotalSubmapPoints() << " points kept, "
            << cropped.submaps.size() << " submaps).\n";
  return EXIT_SUCCESS;
}

int CmdListLandmarks(const std::string& omap_path) {
  omnicarto::io::OmapData map;
  std::string err;
  if (!omnicarto::io::LoadOmap(omap_path, map, &err)) {
    std::cerr << "[omap_cli] ERROR: " << err << "\n";
    return EXIT_FAILURE;
  }

  std::cout << "6-DoF Landmarks (" << map.landmark_database.landmarks_6d.size() << "):\n";
  std::cout << std::fixed << std::setprecision(4);
  for (const auto& lm : map.landmark_database.landmarks_6d) {
    const auto& t = lm.T_world_landmark.translation;
    const auto& q = lm.T_world_landmark.rotation;
    std::cout << "  ID=" << lm.landmark_id
              << " | known=" << (lm.is_known_survey ? "true" : "false")
              << " | pos=[" << t.x() << ", " << t.y() << ", " << t.z() << "]"
              << " | quat_wxyz=[" << q.w() << ", " << q.x() << ", " << q.y() << ", " << q.z() << "]\n";
  }

  std::cout << "3-DoF Landmarks (" << map.landmark_database.landmarks_3d.size() << "):\n";
  for (const auto& lm : map.landmark_database.landmarks_3d) {
    const auto& p = lm.p_world_landmark;
    std::cout << "  ID=" << lm.landmark_id
              << " | known=" << (lm.is_known_survey ? "true" : "false")
              << " | pos=[" << p.x() << ", " << p.y() << ", " << p.z() << "]\n";
  }
  return EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    PrintUsage(argv[0]);
    return EXIT_FAILURE;
  }

  const std::string subcmd = argv[1];
  try {
    if (subcmd == "info") {
      return CmdInfo(argv[2]);
    }
    if (subcmd == "export_pcd") {
      return CmdExportPcd(argc, argv);
    }
    if (subcmd == "crop") {
      return CmdCrop(argc, argv);
    }
    if (subcmd == "list_landmarks") {
      return CmdListLandmarks(argv[2]);
    }
  } catch (const std::exception& ex) {
    std::cerr << "[omap_cli] Fatal exception: " << ex.what() << "\n";
    return EXIT_FAILURE;
  }

  std::cerr << "[omap_cli] Unknown subcommand '" << subcmd << "'.\n";
  PrintUsage(argv[0]);
  return EXIT_FAILURE;
}
