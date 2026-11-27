# Recordings and their replay. Native targets are EXCLUDE_FROM_ALL (build them with --target). The
# WebAssembly build (cmake/wasm.cmake) gets mslam_replay (node) and mslam_web (browser module).

add_library(replay_core STATIC Replayer.cc WebSession.cc)
target_link_libraries(replay_core PUBLIC slam maps mslam::config)
target_include_directories(replay_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

if(EMSCRIPTEN)
  add_executable(mslam_replay replay.cc)
  target_link_libraries(mslam_replay replay_core)
  # NODERAWFS: the recording and the config are read from the host file system (node).
  target_link_options(mslam_replay PRIVATE
    -sNODERAWFS=1 -sENVIRONMENT=node -sALLOW_MEMORY_GROWTH=1 -sSTACK_SIZE=1048576)

  # Browser module, loaded by a Web Worker: the config is written to the module file system first.
  # Largest WebAssembly memory the browser module may grow to. 2GB is the wasm32 default in Emscripten;
  # the neighboorhood replay peaks at about 0.9 GB. Above it the SLAM aborts with an out-of-memory error,
  # which the page reports (viewer/src/demo/slam.worker.ts).
  set(MSLAM_WASM_MAXIMUM_MEMORY "2GB" CACHE STRING "Maximum WebAssembly memory of the browser module")
  add_executable(mslam_web web_api.cc)
  target_link_libraries(mslam_web replay_core)
  set_target_properties(mslam_web PROPERTIES OUTPUT_NAME mslam_web)
  target_link_options(mslam_web PRIVATE
    -sMODULARIZE=1 -sEXPORT_ES6=1 -sEXPORT_NAME=createMslam
    -sENVIRONMENT=web,worker -sALLOW_MEMORY_GROWTH=1 -sMAXIMUM_MEMORY=${MSLAM_WASM_MAXIMUM_MEMORY} -sSTACK_SIZE=1048576
    "-sEXPORTED_FUNCTIONS=[_mslam_init,_mslam_error,_mslam_push_chunk,_mslam_end_input,_mslam_advance,_mslam_finished,_mslam_scans,_mslam_map_count,_mslam_map_ptr,_mslam_scan_count,_mslam_scan_ptr,_mslam_result_count,_mslam_result_ptr,_mslam_clear_outputs,_mslam_map_cleared,_mslam_pose_ptr,_mslam_shutdown,_malloc,_free]"
    "-sEXPORTED_RUNTIME_METHODS=[HEAPU8,HEAPF32,HEAPF64,UTF8ToString,FS]")
else()
  # Native checks of the same code: replay_flat is mslam_replay built natively.
  add_executable(replay_flat EXCLUDE_FROM_ALL replay.cc)
  target_link_libraries(replay_flat replay_core)

  add_executable(pbscan_to_flat EXCLUDE_FROM_ALL pbscan_to_flat.cc)
  target_link_libraries(pbscan_to_flat scan_recorder)

  add_executable(pbscan_to_chunks EXCLUDE_FROM_ALL pbscan_to_chunks.cc)
  target_link_libraries(pbscan_to_chunks scan_recorder)
endif()
