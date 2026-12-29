cmake_minimum_required(VERSION 3.8)
project(simple_slam)

add_compile_options(-O3)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
find_package(Boost REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenMP)
if (OPENMP_FOUND)
    set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()
find_package(Iridescence REQUIRED)
if(NOT TARGET spdlog)
  # Stand-alone build
  find_package(spdlog REQUIRED)
endif()
ament_auto_find_build_dependencies()

# create component
ament_auto_add_library(iridescence_viewer_component SHARED
  src/main.cpp
)
target_include_directories(iridescence_viewer_component PRIVATE
  include
  ${PCL_INCLUDE_DIRS}
  # ${small_gicp_INCLUDE_DIRS}
)

rclcpp_components_register_node(iridescence_viewer_component
  PLUGIN      "simple_slam::IridescenceViewer"
  EXECUTABLE  iridescence_viewer
)
target_link_libraries(iridescence_viewer_component
  tbb
  Iridescence::Iridescence
  spdlog::spdlog_header_only
  ${PCL_LIBRARIES}
)
target_compile_definitions(iridescence_viewer_component PRIVATE ${PCL_DEFINITIONS})

# create web_viewer component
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

# install config
install(
  DIRECTORY config launch web
  DESTINATION share/${PROJECT_NAME}/
)

# build testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
