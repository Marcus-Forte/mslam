add_library(mslam_config
CameraConfig.cc
ConfigChecks.cc
Configuration.cc
JsonConfig.cc
JsonSection.cc
RegistrationConfig.cc
Validation.cc)
add_library(mslam::config ALIAS mslam_config)
target_link_libraries(mslam_config PUBLIC jsoncpp spdlog::spdlog)
target_include_directories(mslam_config PUBLIC ${CMAKE_SOURCE_DIR}/include)