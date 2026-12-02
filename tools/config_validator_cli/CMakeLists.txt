cmake_minimum_required(VERSION 3.16)

add_executable(config_validator_cli main.cc)

target_link_libraries(config_validator_cli
  PRIVATE
    omnicarto_core::omnicarto_core
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(config_validator_cli PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wno-psabi
  )
  if(ENABLE_ASAN)
    target_compile_options(config_validator_cli PRIVATE
      -fsanitize=address,undefined
      -fno-omit-frame-pointer
      $<$<CXX_COMPILER_ID:GNU>:-fno-var-tracking-assignments>
    )
    target_link_options(config_validator_cli PRIVATE -fsanitize=address,undefined)
  endif()
endif()

install(TARGETS config_validator_cli
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
