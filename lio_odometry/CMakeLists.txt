cmake_minimum_required(VERSION 3.8)
project(lio_odometry)

add_compile_options(-O3)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|ARM64")
  add_compile_options(-mtune=cortex-a76)
endif()

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters kdtree)
find_package(OpenMP)
if(OPENMP_FOUND)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()
find_package(GTSAM REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME}_component SHARED
  src/main.cpp
)
target_include_directories(${PROJECT_NAME}_component PRIVATE
  include
  ${PCL_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIRS}
  ${small_gicp_INCLUDE_DIRS}
)

rclcpp_components_register_node(${PROJECT_NAME}_component
  PLUGIN "simple_slam::LioOdometry"
  EXECUTABLE ${PROJECT_NAME}
)
target_link_libraries(${PROJECT_NAME}_component
  ${PCL_LIBRARIES}
  small_gicp::small_gicp
  gtsam
)
target_compile_definitions(${PROJECT_NAME}_component PRIVATE ${PCL_DEFINITIONS})

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
