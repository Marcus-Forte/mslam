
add_executable(test_voxel_hash
test_voxel_hash.cc)
target_link_libraries(test_voxel_hash maps GTest::gtest_main)

gtest_discover_tests(test_voxel_hash)

add_executable(test_frozen_map
test_frozen_map.cc)
target_link_libraries(test_frozen_map maps GTest::gtest_main)

gtest_discover_tests(test_frozen_map)
