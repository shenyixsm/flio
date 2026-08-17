# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target fast_lio_map::fast_lio_map
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${fast_lio_map_TARGETS}.
if(fast_lio_map_TARGETS AND NOT TARGET fast_lio_map::fast_lio_map)
  add_library(fast_lio_map::fast_lio_map INTERFACE IMPORTED)
  set_target_properties(fast_lio_map::fast_lio_map PROPERTIES
    INTERFACE_LINK_LIBRARIES "${fast_lio_map_TARGETS}")
endif()
