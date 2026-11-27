# WebAssembly build of the SLAM core and its flat-recording replay (MSLAM_WASM, see CMakeLists.txt).
# Emscripten, single-threaded. The top-level CMakeLists includes this before any native dependency
# is looked up, so gRPC, protobuf, msensor's drivers, TBB and the tests are never configured.
#
# MSLAM_WASM_DEPS is a directory built by wasm/fetch_deps.sh:
#   share/eigen3/cmake, include/eigen3   Eigen3 CMake package (headers only)
#   include/spdlog, include/fmt          spdlog and fmt, used header-only
#   include/jsoncpp/json                 jsoncpp 1.9.8 headers, as libjsoncpp-dev installs them
#   jsoncpp-src/                         jsoncpp 1.9.8 tree, the sources are built here

if(NOT EMSCRIPTEN)
  message(FATAL_ERROR "MSLAM_WASM needs the Emscripten toolchain: emcmake cmake -DMSLAM_WASM=ON ...")
endif()
if(NOT MSLAM_WASM_DEPS)
  message(FATAL_ERROR "MSLAM_WASM needs -DMSLAM_WASM_DEPS=<dependency directory> (see wasm/fetch_deps.sh)")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# One flag set for every target: the replay links the same objects it was compiled with.
# -fexceptions: the config and recording readers throw. No -march/-mcpu: Emscripten rejects them.
add_compile_options(-msimd128 -fexceptions)
add_link_options(-msimd128 -fexceptions)

# The Debian layout (share/eigen3/cmake) is not found by prefix search: name the config directory.
set(Eigen3_DIR "${MSLAM_WASM_DEPS}/share/eigen3/cmake")
find_package(Eigen3 REQUIRED)
link_libraries(Eigen3::Eigen)

# spdlog and fmt are used header-only: Emscripten builds no shared or static fmt library here.
add_library(spdlog::spdlog INTERFACE IMPORTED)
set_target_properties(spdlog::spdlog PROPERTIES
  INTERFACE_INCLUDE_DIRECTORIES "${MSLAM_WASM_DEPS}/include"
  INTERFACE_COMPILE_DEFINITIONS "SPDLOG_FMT_EXTERNAL;FMT_HEADER_ONLY=1")

# jsoncpp 1.9.8 (the dev container's libjsoncpp-dev is the same version), compiled from source.
add_library(jsoncpp STATIC
  ${MSLAM_WASM_DEPS}/jsoncpp-src/src/lib_json/json_reader.cpp
  ${MSLAM_WASM_DEPS}/jsoncpp-src/src/lib_json/json_value.cpp
  ${MSLAM_WASM_DEPS}/jsoncpp-src/src/lib_json/json_writer.cpp)
target_include_directories(jsoncpp PUBLIC ${MSLAM_WASM_DEPS}/include ${MSLAM_WASM_DEPS}/jsoncpp-src/include)

# The core uses msensor's interface headers only (IMUData, Scan3DI, ILidar, IImu); the msensor
# library, its drivers and the protobuf/gRPC sources (slam_io) are not part of this build.
add_library(msensor INTERFACE)
target_include_directories(msensor INTERFACE ${CMAKE_SOURCE_DIR}/third_party/msensor/include)
add_library(msensor::msensor ALIAS msensor)

add_compile_definitions(MSENSOR_NO_LEGACY_NAMES)
link_libraries(msensor::msensor)

# Threads are off: no oneTBB, and moptim runs every cost on the calling thread.
set(MSLAM_WITH_TBB OFF)
set(MOPTIM_WITH_TBB OFF)

add_subdirectory(third_party/robin-map)
add_subdirectory(third_party/moptim ${CMAKE_BINARY_DIR}/third_party/moptim EXCLUDE_FROM_ALL)
# moptim does not compile without oneTBB unless it sees its executor type complete (see the file).
target_compile_options(moptim PRIVATE
  -include ${CMAKE_SOURCE_DIR}/wasm/moptim_without_tbb.hh)
add_subdirectory(src/map)
add_subdirectory(src/config)
add_subdirectory(src/slam)
add_subdirectory(wasm)
