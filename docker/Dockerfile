FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_WS=/ros2_ws

# 並列ビルド数を指定（GTSAMとcolconの両方に適用）
ARG BUILD_JOBS=1
ARG CACHE_DATE=2026-11-13_2

# 1. 必要なシステム依存パッケージのインストール
# （※package.xmlに記述漏れがあった場合に備え、tf2関連パッケージも明示的に追加）
RUN apt-get update && apt-get install -y \
    git \
    build-essential \
    cmake \
    python3-colcon-common-extensions \
    python3-rosdep \
    libboost-all-dev \
    libpcl-dev \
    libeigen3-dev \
    ros-jazzy-tf2-geometry-msgs \
    ros-jazzy-tf2-sensor-msgs \
    ros-jazzy-tf2-eigen \
    && rm -rf /var/lib/apt/lists/*

# 2. GTSAMをソースからビルドしてインストール
WORKDIR /tmp
RUN git clone -b 4.2.0 https://github.com/borglab/gtsam.git && \
    cd gtsam && \
    mkdir build && cd build && \
    cmake -DCMAKE_BUILD_TYPE=Release \
    -DGTSAM_BUILD_TESTS=OFF \
    -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
    -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
    -DGTSAM_WITH_TBB=OFF \
    -DGTSAM_USE_SYSTEM_EIGEN=ON \
    .. && \
    make -j${BUILD_JOBS} install && \
    ldconfig && \
    rm -rf /tmp/gtsam

WORKDIR $ROS_WS/src

# 3. 対象パッケージのクローン（サブモジュールを再帰的に取得）
RUN git clone --recursive https://github.com/eieioF11/simple_slam.git && \
    git clone -b jazzy --recursive https://github.com/eieioF11/ros2_common_tools.git

WORKDIR $ROS_WS

# 4. rosdepによるROS依存関係の解決
RUN apt-get update && rosdep update && \
    rosdep install --from-paths src --ignore-src -r -y && \
    rm -rf /var/lib/apt/lists/*

# 5. ワークスペースのビルド
RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && \
    export CMAKE_BUILD_PARALLEL_LEVEL=${BUILD_JOBS} && \
    colcon build --symlink-install --parallel-workers ${BUILD_JOBS} --cmake-args -DCMAKE_BUILD_TYPE=Release"

# コンテナ起動時に環境変数を自動ロード
RUN echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && \
    echo "source ${ROS_WS}/install/setup.bash" >> ~/.bashrc

CMD ["bash"]