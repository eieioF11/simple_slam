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

find_package(ament_cmake_auto REQUIRED)
find_package(Boost REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
ament_auto_find_build_dependencies()

# Web Viewer component (the sole viewer for simple_slam)
ament_auto_add_library(web_viewer_component SHARED
  src/web_viewer_main.cpp
)
target_include_directories(web_viewer_component PRIVATE
  include
  ${Boost_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

rclcpp_components_register_node(web_viewer_component
  PLUGIN      "simple_slam::WebViewer"
  EXECUTABLE  web_viewer
)
target_link_libraries(web_viewer_component
  pthread
  ${PCL_LIBRARIES}
)
target_compile_definitions(web_viewer_component PRIVATE ${PCL_DEFINITIONS})

install(
  DIRECTORY config launch web
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
