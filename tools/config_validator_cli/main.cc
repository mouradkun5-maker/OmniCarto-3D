#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>

#include <yaml-cpp/yaml.h>

#include "omnicarto/common/logger.h"
#include "omnicarto/config/config_loader.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto/config/config_validator.h"

namespace {

std::string JsonEscape(std::string_view input) {
  std::string out;
  out.reserve(input.size() + 8);
  for (unsigned char c : input) {
    switch (c) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\b':
        out += "\\b";
        break;
      case '\f':
        out += "\\f";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(c));
          out += buf;
        } else {
          out.push_back(static_cast<char>(c));
        }
        break;
    }
  }
  return out;
}

const char* PlatformTypeToString(omnicarto::config::PlatformType p) noexcept {
  switch (p) {
    case omnicarto::config::PlatformType::kUgv:
      return "UGV";
    case omnicarto::config::PlatformType::kUav:
      return "UAV";
    case omnicarto::config::PlatformType::kLegged:
      return "LEGGED";
    case omnicarto::config::PlatformType::kHandheld:
      return "HANDHELD";
    default:
      return "UNKNOWN";
  }
}

const char* SlamModeToString(omnicarto::config::SlamMode m) noexcept {
  switch (m) {
    case omnicarto::config::SlamMode::kMapping:
      return "MAPPING";
    case omnicarto::config::SlamMode::kPureLocalization:
      return "PURE_LOCALIZATION";
    default:
      return "MAPPING";
  }
}

void PrintSafeDouble(std::ostream& os, double v) {
  if (std::isfinite(v)) {
    os << std::setprecision(10) << v;
  } else {
    os << "null";
  }
}

void EmitJsonResult(const omnicarto::config::ConfigLoadResult& res) {
  const auto& cfg = res.config;
  std::cout << "{";
  std::cout << "\"valid\":" << (res.ok() ? "true" : "false") << ",";

  std::cout << "\"errors\":[";
  for (size_t i = 0; i < res.validation.issues.size(); ++i) {
    if (i > 0) {
      std::cout << ",";
    }
    const auto& issue = res.validation.issues[i];
    std::cout << "{\"field\":\"" << JsonEscape(issue.field_path)
              << "\",\"message\":\"" << JsonEscape(issue.message) << "\"}";
  }
  std::cout << "],";

  std::cout << "\"summary\":{";
  std::cout << "\"platform_type\":\"" << PlatformTypeToString(cfg.platform.type) << "\",";
  std::cout << "\"slam_mode\":\"" << SlamModeToString(cfg.algorithm.mode) << "\",";
  std::cout << "\"lidar_count\":" << cfg.sensors.lidars.size() << ",";
  std::cout << "\"lidar_ids\":[";
  for (size_t i = 0; i < cfg.sensors.lidars.size(); ++i) {
    if (i > 0) {
      std::cout << ",";
    }
    std::cout << cfg.sensors.lidars[i].sensor_id;
  }
  std::cout << "],";
  std::cout << "\"imu_rate_hz\":";
  PrintSafeDouble(std::cout, cfg.sensors.imu.rate_hz);
  std::cout << ",";
  std::cout << "\"imu_invert_accel\":" << (cfg.sensors.imu.invert_accel ? "true" : "false") << ",";
  std::cout << "\"imu_acc_unit_is_g\":" << (cfg.sensors.imu.acc_unit_is_g ? "true" : "false")
            << ",";
  std::cout << "\"wheel_odom_enabled\":"
            << ((cfg.sensors.wheel_odom.enabled || cfg.platform.enable_wheel_odometry) ? "true"
                                                                                       : "false")
            << ",";
  std::cout << "\"nhc_enabled\":"
            << (cfg.platform.enable_non_holonomic_constraint ? "true" : "false") << ",";
  std::cout << "\"gnss_enabled\":" << (cfg.sensors.gnss.enabled ? "true" : "false") << ",";
  std::cout << "\"rtk_enabled\":"
            << ((cfg.sensors.gnss.enabled && cfg.algorithm.backend.enable_rtk_fusion) ? "true"
                                                                                      : "false")
            << ",";
  std::cout << "\"loop_closure_enabled\":"
            << (cfg.algorithm.backend.enable_loop_closure ? "true" : "false") << ",";
  std::cout << "\"estimate_lidar_extrinsics\":"
            << (cfg.algorithm.frontend.estimate_lidar_extrinsics ? "true" : "false") << ",";
  std::cout << "\"slice_period_sec\":";
  PrintSafeDouble(std::cout, cfg.algorithm.frontend.slice_period_sec);
  std::cout << "}";
  std::cout << "}\n";
}

void EmitCliError(const std::string& field, const std::string& message) {
  omnicarto::config::ConfigLoadResult err_res;
  err_res.validation.AddError(field, message);
  EmitJsonResult(err_res);
}

}  // namespace

int main(int argc, char** argv) {
  // Keep stdout strictly reserved for machine-readable JSON output
  omnicarto::common::GetLogger()->set_level(spdlog::level::off);

  std::string single_config;
  std::string platform_path;
  std::string sensor_path;
  std::string preset_path;
  bool use_stdin = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--config" && i + 1 < argc) {
      single_config = argv[++i];
    } else if (arg == "--platform" && i + 1 < argc) {
      platform_path = argv[++i];
    } else if (arg == "--sensor" && i + 1 < argc) {
      sensor_path = argv[++i];
    } else if (arg == "--preset" && i + 1 < argc) {
      preset_path = argv[++i];
    } else if (arg == "--stdin") {
      use_stdin = true;
    } else if (arg == "--help" || arg == "-h") {
      std::cerr << "Usage:\n"
                << "  " << argv[0] << " --config <config.yaml>\n"
                << "  " << argv[0]
                << " --platform <platform.yaml> --sensor <sensor.yaml> --preset <preset.yaml>\n"
                << "  " << argv[0] << " --stdin\n";
      return EXIT_SUCCESS;
    } else {
      EmitCliError("cli", "Unrecognized argument: " + arg);
      return EXIT_FAILURE;
    }
  }

  omnicarto::config::ConfigLoadResult result;

  if (use_stdin) {
    std::ostringstream ss;
    ss << std::cin.rdbuf();
    const std::string yaml_text = ss.str();
    if (yaml_text.empty()) {
      EmitCliError("stdin", "Empty YAML input on stdin.");
      return EXIT_FAILURE;
    }
    try {
      const YAML::Node root = YAML::Load(yaml_text);
      result = omnicarto::config::ConfigLoader::ParseAndValidate(root);
    } catch (const std::exception& ex) {
      EmitCliError("yaml", std::string("YAML parse error: ") + ex.what());
      return EXIT_FAILURE;
    }
  } else if (!single_config.empty()) {
    result = omnicarto::config::ConfigLoader::LoadFromSingleFile(single_config);
  } else if (!platform_path.empty() && !sensor_path.empty() && !preset_path.empty()) {
    result = omnicarto::config::ConfigLoader::LoadFromFiles(platform_path, sensor_path, preset_path);
  } else {
    EmitCliError("cli",
                 "Must specify --config <yaml>, --stdin, or all three of "
                 "--platform/--sensor/--preset.");
    return EXIT_FAILURE;
  }

  EmitJsonResult(result);
  return result.ok() ? EXIT_SUCCESS : EXIT_FAILURE;
}
