add_library(slam 
registration/PointToPlaneRegistration.cc
registration/ImuRegistration.cc
registration/IcpWorkspace.cc
registration/ScanTrust.cc
localization/AlignmentDecision.cc
localization/InitialAligner.cc
localization/Localizer.cc
CorrespondenceFinder.cc
CorrespondenceFinderLogger.cc
NormalEstimator.cc
Transform.cc
Preprocessor.cc
Deskew.cc
ScanSequenceRegistration.cc
ImuPreintegration.cc
ImuMath.cc
ImuExtrinsic.cc
SensorInput.cc
ImuScanSync.cc
../utils/Timing.cc
../utils/Parallel.cc
../utils/FileHash.cc
SlamPipeline.cc
SlamPipelineModes.cc
StatusReport.cc
TrustMonitor.cc
Trajectory.cc
ScanTrajectory.cc
TumTrajectory.cc
SlamRunner.cc
Slam.cc
MapProvenance.cc
RunGraph.cc
KeyframeImages.cc
posegraph/PoseGraphOptimizer.cc
posegraph/KeyframeBuilder.cc
posegraph/LoopCloser.cc
posegraph/PoseGraphLog.cc
posegraph/PoseGraphBackend.cc
posegraph/PoseGraphPublisher.cc)
target_link_libraries(slam
  PUBLIC spdlog::spdlog maps moptim
  PRIVATE msensor::msensor)
target_include_directories(slam PUBLIC ${CMAKE_SOURCE_DIR}/include)
if(MSLAM_WITH_TBB AND TBB_FOUND)
  target_link_libraries(slam PRIVATE TBB::tbb)
  target_compile_definitions(slam PRIVATE MSLAM_HAS_TBB=1)
endif()

# gRPC server, protobuf conversions and point-cloud files. Kept out of `slam`: they don't link moptim.
add_library(slam_io
SlamServer.cc
CameraRelay.cc
Conversion.cc
PointCloudIO.cc
PlyIO.cc
PbscanIO.cc
server/KeyframeStream.cc
server/MapStream.cc
server/StatusConversion.cc
server/StreamCursor.cc)
target_link_libraries(slam_io
  PUBLIC spdlog::spdlog slam_grpc
  PRIVATE msensor::msensor msensor::scan_recorder msensor::sensors_proto
  # The camera relay: msensor's camera client and service.
  msensor::client msensor::server)
target_include_directories(slam_io PUBLIC ${CMAKE_SOURCE_DIR}/include)

# The dense cloud: a recording replayed (slam_io) against a trajectory, with the
# colours from the camera frames. The command line of the tool `dense_cloud`, also
# in dense/, is built with the tool.
find_package(JPEG REQUIRED)
add_library(slam_dense
dense/CameraView.cc
dense/CloudColorizer.cc
dense/DenseCloudBuilder.cc
dense/DenseCloudExport.cc
dense/DenseCloudParameters.cc
dense/DenseScanProcessor.cc
dense/DepthImage.cc
dense/GlobalVoxelFilter.cc
dense/JpegImage.cc)
target_link_libraries(slam_dense
  PUBLIC slam slam_io
  PRIVATE JPEG::JPEG msensor::sensors_proto)
target_include_directories(slam_dense PUBLIC ${CMAKE_SOURCE_DIR}/include)

# A run saved as one folder: the writer and the readers. It needs both `slam`
# (the pipeline) and `slam_io` (the PLY writer).
add_library(slam_run
run/RunFolder.cc
run/RunWriter.cc)
target_link_libraries(slam_run
  PUBLIC slam slam_io mslam::config
  PRIVATE mslam_build_info msensor::msensor)
target_include_directories(slam_run PUBLIC ${CMAKE_SOURCE_DIR}/include)

# The localization start's map loader: the PLY reader (slam_io) feeding the
# aligner's parameters and the provenance rules (slam). A sibling of slam_dense,
# since slam_io must not link moptim.
add_library(slam_loader
LocalizationMapLoader.cc)
target_link_libraries(slam_loader
  PUBLIC slam slam_io
  PRIVATE slam_run)
target_include_directories(slam_loader PUBLIC ${CMAKE_SOURCE_DIR}/include)

# The live program's runs: the loop of each, its raw data and its save. It is
# apart from slam_run, which slam_loader (the start map) links.
add_library(slam_live
live/LiveRuns.cc
live/SensorRecording.cc)
target_link_libraries(slam_live
  PUBLIC slam slam_io slam_run msensor::scan_recorder
  PRIVATE slam_loader maps)
target_include_directories(slam_live PUBLIC ${CMAKE_SOURCE_DIR}/include)
