# Flat recordings and their replay. Native targets are EXCLUDE_FROM_ALL (build them with --target);
# the WebAssembly build (cmake/wasm.cmake) gets only mslam_replay, a node program.

if(EMSCRIPTEN)
  add_executable(mslam_replay replay.cc)
  target_link_libraries(mslam_replay slam maps mslam::config)
  # NODERAWFS: the recording and the config are read from the host file system (node).
  target_link_options(mslam_replay PRIVATE
    -sNODERAWFS=1 -sENVIRONMENT=node -sALLOW_MEMORY_GROWTH=1 -sSTACK_SIZE=1048576)
else()
  # Native check of the flat path: the same driver as the WebAssembly build.
  add_executable(replay_flat EXCLUDE_FROM_ALL replay.cc)
  target_link_libraries(replay_flat slam maps mslam::config)

  add_executable(pbscan_to_flat EXCLUDE_FROM_ALL pbscan_to_flat.cc)
  target_link_libraries(pbscan_to_flat scan_recorder)
endif()
