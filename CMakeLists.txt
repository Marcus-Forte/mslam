cmake_minimum_required(VERSION 3.20)
project(mslam)

include(GNUInstallDirs)

set(CMAKE_CXX_STANDARD 20)
find_package(Eigen3 REQUIRED)
find_package(jsoncpp REQUIRED)
find_package(spdlog REQUIRED)

link_libraries(Eigen3::Eigen)

set(MSLAM_CPU "native" CACHE STRING "Target CPU (e.g. cortex-a76 for Raspberry Pi 5, cortex-a78ae for Jetson Orin, or native)")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  add_compile_options("-march=${MSLAM_CPU}")
else()
  add_compile_options("-mcpu=${MSLAM_CPU}")
endif()
# Silence GCC's aarch64 -Wpsabi notes (by-value Eigen argument passing changed in GCC 10.1). Harmless
# here: the same GCC compiles all code passing Eigen types. Generated code is unchanged.
add_compile_options($<$<COMPILE_LANG_AND_ID:CXX,GNU>:-Wno-psabi>)

include(cmake/findGRPC.cmake)
include(cmake/code_format.cmake)

# msensor tools (replay server, recorder): options here, targets below.
include(cmake/msensor_tools.cmake)

# oneTBB runs the correspondence search and normal estimation in parallel when
# slam.num_threads (registration.num_threads for register_scans) is not 1. It
# is looked up before moptim, which uses it too (MOPTIM_WITH_TBB). Without TBB the build is sequential and such
# a setting only logs a warning.
option(MSLAM_WITH_TBB "Use oneTBB for the parallel registration search" ON)
if(MSLAM_WITH_TBB)
  find_package(TBB QUIET)
  if(NOT TBB_FOUND)
    message(WARNING "MSLAM_WITH_TBB is ON but oneTBB was not found "
                    "(install libtbb-dev); building the sequential version")
  else()
    message(STATUS "MSLAM_WITH_TBB is ON and oneTBB was found; building the parallel version")
  endif()
endif()
set(MOPTIM_WITH_TBB ${MSLAM_WITH_TBB})

add_subdirectory(third_party/robin-map)
# moptim source tree: the submodule by default. Point it at a standalone moptim checkout (e.g. the
# devcontainer's /moptim bind mount) to build mslam against a moptim working tree.
set(MSLAM_MOPTIM_SOURCE_DIR "${CMAKE_SOURCE_DIR}/third_party/moptim" CACHE PATH "moptim source tree")
add_subdirectory(${MSLAM_MOPTIM_SOURCE_DIR} ${CMAKE_BINARY_DIR}/third_party/moptim EXCLUDE_FROM_ALL)
add_subdirectory(third_party/msensor EXCLUDE_FROM_ALL)

add_subdirectory(grpc)
link_libraries(msensor::msensor)

include(cmake/clang_tidy.cmake)

# The commit of the build, for the runs it saves (mslam::buildCommit()).
set(MSLAM_COMMIT "" CACHE STRING
  "Commit to report where git cannot tell it (Docker); empty: ask git")
set(MSLAM_BUILD_INFO ${CMAKE_BINARY_DIR}/generated/BuildInfo.cc)
add_custom_target(mslam-build-info
  COMMAND ${CMAKE_COMMAND}
    "-DSOURCE_DIR=${CMAKE_SOURCE_DIR}"
    "-DOUTPUT=${MSLAM_BUILD_INFO}"
    "-DCOMMIT=${MSLAM_COMMIT}"
    "-DMOPTIM_DIR=${MSLAM_MOPTIM_SOURCE_DIR}"
    -P ${CMAKE_SOURCE_DIR}/cmake/build_info.cmake
  BYPRODUCTS ${MSLAM_BUILD_INFO}
  VERBATIM)
add_library(mslam_build_info STATIC ${MSLAM_BUILD_INFO})
target_include_directories(mslam_build_info PUBLIC ${CMAKE_SOURCE_DIR}/include)
add_dependencies(mslam_build_info mslam-build-info)

add_subdirectory(src/map)
add_subdirectory(src/config)
add_subdirectory(src/slam)

add_executable(mslam
src/main.cc)
target_link_libraries(mslam maps slam slam_io slam_loader slam_run mslam::config msensor::client msensor::mid360 msensor::config)


# playback_publisher and remote_recorder next to mslam (cmake/msensor_tools.cmake).
mslam_add_msensor_tools()


# Point-to-plane registration of whole clouds (not installed).
add_executable(register_scans
src/register_scans.cc)
target_link_libraries(register_scans maps slam slam_io slam_run mslam::config)

# Dense point cloud from a recording and a trajectory, no SLAM (not installed).
add_executable(dense_cloud
src/dense_cloud.cc
src/slam/dense/DenseCloudArguments.cc
src/slam/dense/DenseCloudInputs.cc
src/slam/dense/DenseCloudReport.cc)
target_link_libraries(dense_cloud slam slam_io slam_dense slam_run mslam::config)

install(
	TARGETS mslam
	DESTINATION ${CMAKE_INSTALL_BINDIR}
	RUNTIME_DEPENDENCY_SET mslam_runtime_targets
)

install(
	RUNTIME_DEPENDENCY_SET mslam_runtime_targets
	PRE_INCLUDE_REGEXES "."
	POST_EXCLUDE_REGEXES "^/lib/.*" "^/usr/lib/.*"
	DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

install(
	FILES
		${CMAKE_CURRENT_SOURCE_DIR}/config/mslam.jsonc
		${CMAKE_CURRENT_SOURCE_DIR}/config/msensor_config.json
		${CMAKE_CURRENT_SOURCE_DIR}/config/mid360_config.json
	DESTINATION ${CMAKE_INSTALL_SYSCONFDIR}
)


## Testing ##
option(MSLAM_INTEGRATION_TESTS
  "Build and register the slow end-to-end integration tests with CTest" OFF)
include(CTest)
if(BUILD_TESTING)
add_subdirectory(test)
endif()
