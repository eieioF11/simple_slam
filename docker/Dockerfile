# syntax=docker/dockerfile:1

# ==============================================================================
# Stage 1: Builder (compilers, headers, PCL-dev, GTSAM-dev live ONLY here)
# ==============================================================================
FROM ros:jazzy-ros-core AS builder

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_WS=/ros2_ws

ARG BUILD_JOBS=2
ARG ROS2_COMMON_TOOLS_REF=jazzy

# 1. Add koide3 PPA for prebuilt GTSAM without TBB (amd64 & arm64)
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates \
      curl \
      gnupg \
    && curl -fsSL https://koide3.github.io/ppa/ubuntu2404/KEY.gpg \
      | gpg --dearmor -o /usr/share/keyrings/koide3-ppa.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/koide3-ppa.gpg] https://koide3.github.io/ppa/ubuntu2404 ./" \
      > /etc/apt/sources.list.d/koide3-ppa.list \
    && rm -rf /var/lib/apt/lists/*

# 2. Install minimal build-time dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      git \
      python3-colcon-common-extensions \
      libomp-dev \
      libeigen3-dev \
      libmetis-dev \
      libgtsam-notbb-dev \
      libboost-dev \
      libboost-serialization-dev \
      libboost-filesystem-dev \
      libboost-thread-dev \
      libboost-program-options-dev \
      libboost-date-time-dev \
      libboost-timer-dev \
      libboost-chrono-dev \
      libboost-regex-dev \
      ros-jazzy-tf2-ros \
      ros-jazzy-tf2-eigen \
      ros-jazzy-tf2-geometry-msgs \
      ros-jazzy-laser-geometry \
      ros-jazzy-message-filters \
      ros-jazzy-pcl-conversions \
    && rm -rf /var/lib/apt/lists/*

WORKDIR ${ROS_WS}/src

# 3. Copy local simple_slam source (and fetch small_gicp if submodule wasn't initialized)
COPY . ${ROS_WS}/src/simple_slam
RUN if [ ! -f "${ROS_WS}/src/simple_slam/small_gicp/CMakeLists.txt" ]; then \
      rm -rf "${ROS_WS}/src/simple_slam/small_gicp" && \
      git clone --depth 1 https://github.com/koide3/small_gicp.git "${ROS_WS}/src/simple_slam/small_gicp"; \
    fi

# 4. Clone only required submodules from ros2_common_tools (extension_node + data_logger)
#    common_utils is unused by simple_slam and excluded to avoid OpenCV/FLANN deps.
RUN git clone --depth 1 -b "${ROS2_COMMON_TOOLS_REF}" \
      https://github.com/eieioF11/ros2_common_tools.git ${ROS_WS}/src/ros2_common_tools \
    && cd ${ROS_WS}/src/ros2_common_tools \
    && git submodule update --init extension_node data_logger \
    && rm -rf common_utils .git

# 5. Build self-contained merged install space (Release, no tests)
WORKDIR ${ROS_WS}
RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && \
    export CMAKE_BUILD_PARALLEL_LEVEL=${BUILD_JOBS} && \
    colcon build \
      --merge-install \
      --parallel-workers ${BUILD_JOBS} \
      --cmake-args \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTING=OFF"

# ==============================================================================
# Stage 2: Minimal Runtime (no compilers, no -dev headers, no GUI/X11/OpenGL)
# ==============================================================================
FROM ros:jazzy-ros-core AS runtime

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_WS=/ros2_ws

# 1. Install only runtime ROS 2 packages & shared libraries actually linked
RUN apt-get update && apt-get install -y --no-install-recommends \
      libgomp1 \
      libmetis5 \
      libboost-serialization1.83.0 \
      libboost-timer1.83.0 \
      libpcl-common1.14 \
      libpcl-io1.14 \
      libpcl-filters1.14 \
      libpcl-kdtree1.14 \
      libpcl-registration1.14 \
      ros-jazzy-tf2-ros \
      ros-jazzy-tf2-eigen \
      ros-jazzy-tf2-geometry-msgs \
      ros-jazzy-laser-geometry \
      ros-jazzy-message-filters \
      ros-jazzy-rosbag2 \
    && rm -rf /var/lib/apt/lists/*

# 2. Copy GTSAM runtime shared libraries & built ROS 2 install space from builder
COPY --from=builder /usr/local/lib/libgtsam.so* /usr/local/lib/libcephes-gtsam.so* /usr/local/lib/
RUN ldconfig

COPY --from=builder ${ROS_WS}/install ${ROS_WS}/install
COPY docker/ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh && mkdir -p /root/map /root/rosbag

WORKDIR ${ROS_WS}
EXPOSE 8080

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["ros2", "launch", "simple_slam", "simple_slam.launch.py"]
