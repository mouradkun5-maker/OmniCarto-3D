#include "omnicarto/common/logger.h"

#include <mutex>

#include <spdlog/sinks/stdout_color_sinks.h>

namespace omnicarto {
namespace common {

std::shared_ptr<spdlog::logger> GetLogger() {
  static std::once_flag init_flag;
  static std::shared_ptr<spdlog::logger> logger_instance;

  std::call_once(init_flag, []() {
    auto existing = spdlog::get("omnicarto");
    if (existing != nullptr) {
      logger_instance = existing;
    } else {
      logger_instance = spdlog::stdout_color_mt("omnicarto");
      logger_instance->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%n] [%^%l%$] %v");
      logger_instance->set_level(spdlog::level::info);
    }
  });

  return logger_instance;
}

void SetLogLevel(spdlog::level::level_enum level) {
  GetLogger()->set_level(level);
}

}  // namespace common
}  // namespace omnicarto
