cmake_minimum_required(VERSION 3.16)
project(deos_lidar_preprocessor LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(deos_cpp_common REQUIRED)

# --- 1) Saf C++20 FasterVoxelGrid Çekirdek Kütüphanesi (ROS bağımsız, GTest'lenebilir) ---
add_library(faster_voxel_grid_core STATIC
  src/faster_voxel_grid_core.cpp
)
set_target_properties(faster_voxel_grid_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(faster_voxel_grid_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  target_compile_options(faster_voxel_grid_core PRIVATE
    -O3 -Wall -Wextra -Wpedantic -Wconversion -Wshadow
  )
endif()

# --- 2) ROS 2 ComposableNode Paylaşımlı Bileşeni (Zero-Copy Intra-Process) ---
add_library(voxel_filter_component SHARED
  src/voxel_filter_node.cpp
)
target_include_directories(voxel_filter_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  target_compile_options(voxel_filter_component PRIVATE
    -O3 -Wall -Wextra -Wpedantic -Wconversion -Wshadow
  )
endif()

target_link_libraries(voxel_filter_component PUBLIC
  faster_voxel_grid_core
  deos_cpp_common::deos_cpp_common
  rclcpp::rclcpp
  rclcpp_components::component
  ${rcl_interfaces_TARGETS}
  ${sensor_msgs_TARGETS}
)

# Bileşeni `deos_perception_container` (component_container_mt) için kaydet
# ve bağımsız testler için `voxel_filter_node` çalıştırılabilir dosyasını üret
rclcpp_components_register_node(voxel_filter_component
  PLUGIN "deos::lidar::VoxelFilterNode"
  EXECUTABLE voxel_filter_node
)

install(TARGETS
  faster_voxel_grid_core
  voxel_filter_component
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  include/
  DESTINATION include/
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_faster_voxel_grid
    test/test_faster_voxel_grid.cpp
  )
  target_link_libraries(test_faster_voxel_grid
    faster_voxel_grid_core
    voxel_filter_component
  )
  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(test_faster_voxel_grid PRIVATE
      -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror
    )
  endif()
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  deos_cpp_common
  rclcpp
  rclcpp_components
  rcl_interfaces
  sensor_msgs
)

ament_package()
