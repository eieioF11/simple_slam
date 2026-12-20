cmake_minimum_required(VERSION 3.8)
project(simple_slam)

add_compile_options(-O3)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Minimal dependencies for Raspberry Pi 4 (no Iridescence, no PCL, no GTSAM)
find_package(ament_cmake_auto REQUIRED)
find_package(Boost REQUIRED)
find_package(Eigen3 REQUIRED)
ament_auto_find_build_dependencies()

# Web Viewer component (sole viewer)
ament_auto_add_library(web_viewer_component SHARED
  src/web_viewer_main.cpp
)
target_include_directories(web_viewer_component PRIVATE
  include
  ${Boost_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

rclcpp_components_register_node(web_viewer_component
  PLUGIN      "simple_slam::WebViewer"
  EXECUTABLE  web_viewer
)
target_link_libraries(web_viewer_component
  pthread
)

# Install configs, launch files, and Web UI assets
install(
  DIRECTORY config launch web
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
