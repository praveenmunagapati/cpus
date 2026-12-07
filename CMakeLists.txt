cmake_minimum_required(VERSION 3.16)
project(cpus_silicon_simulators LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(ENABLE_SANITIZERS "Enable ASan and UBSan on GCC/Clang (POSIX)" OFF)

add_library(cpu_strict_warnings INTERFACE)
if(MSVC)
  target_compile_options(cpu_strict_warnings INTERFACE /W4 /WX)
else()
  target_compile_options(
    cpu_strict_warnings
    INTERFACE -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow
              -Werror)
  if(ENABLE_SANITIZERS AND NOT WIN32)
    target_compile_options(cpu_strict_warnings
                           INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(cpu_strict_warnings INTERFACE -fsanitize=address,undefined)
  endif()
endif()

# Standalone CPU simulator executables
foreach(cpu IN ITEMS 4040 8086 80386 x86_64)
  add_executable(sim_${cpu} ${cpu}.c)
  target_link_libraries(sim_${cpu} PRIVATE cpu_strict_warnings)
endforeach()

# Compliance & regression test suites
include(CTest)
if(BUILD_TESTING)
  foreach(cpu IN ITEMS 4040 8086 80386 x86_64)
    add_executable(test_${cpu} tests/test_${cpu}.c)
    target_link_libraries(test_${cpu} PRIVATE cpu_strict_warnings)
    add_test(NAME compliance_${cpu} COMMAND test_${cpu})
    add_test(NAME firmware_${cpu} COMMAND sim_${cpu} --quiet)
  endforeach()
endif()
