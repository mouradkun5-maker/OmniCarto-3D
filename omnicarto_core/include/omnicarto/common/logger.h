#pragma once

#include <memory>

#include <spdlog/spdlog.h>

namespace omnicarto {
namespace common {

// Thread-safety: Thread-safe.
// Returns the shared core logger instance (sole permitted global facility per AGENTS.md).
std::shared_ptr<spdlog::logger> GetLogger();

// Thread-safety: Thread-safe.
void SetLogLevel(spdlog::level::level_enum level);

}  // namespace common
}  // namespace omnicarto

#define OMNICARTO_LOG_TRACE(...) ::omnicarto::common::GetLogger()->trace(__VA_ARGS__)
#define OMNICARTO_LOG_DEBUG(...) ::omnicarto::common::GetLogger()->debug(__VA_ARGS__)
#define OMNICARTO_LOG_INFO(...) ::omnicarto::common::GetLogger()->info(__VA_ARGS__)
#define OMNICARTO_LOG_WARN(...) ::omnicarto::common::GetLogger()->warn(__VA_ARGS__)
#define OMNICARTO_LOG_ERROR(...) ::omnicarto::common::GetLogger()->error(__VA_ARGS__)
#define OMNICARTO_LOG_CRITICAL(...) ::omnicarto::common::GetLogger()->critical(__VA_ARGS__)
