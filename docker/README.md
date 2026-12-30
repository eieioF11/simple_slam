# simple_slam Docker 環境

`simple_slam`（ROS 2 Jazzy + Web Viewer）を最小依存でビルド・実行するための Docker 構成です。  
マルチステージビルド（`ros:jazzy-ros-core` ベース）を採用しており、最終ランタイムイメージにはコンパイラや `-dev` ヘッダ、X11 / OpenGL / Qt / TBB などの不要な依存を含みません。

## ファイル構成

| ファイル | 役割 |
| --- | --- |
| `Dockerfile` | `builder`（ビルド専用）と `runtime`（最小実行環境）の 2 ステージ構成 |
| `docker-compose.yml` | `simple_slam`（SLAM + Web Viewer）と `web_viewer`（Web Viewer 単体）のサービス定義 |
| `build.sh` | リポジトリルートをコンテキストとして `simple_slam:jazzy` をビルドするスクリプト |
| `ros_entrypoint.sh` | ROS 2 Jazzy と `/ros2_ws/install/setup.bash` を自動ロードするエントリポイント |

---

## ビルド方法

### Docker Compose でビルド（推奨）

```bash
cd docker

# 並列ビルド数を指定してビルド（Raspberry Pi 5 などメモリが限られる環境は 2 推奨）
BUILD_JOBS=4 docker compose build
```

リポジトリルートから実行する場合：

```bash
BUILD_JOBS=4 docker compose -f docker/docker-compose.yml build
```

### スクリプト / `docker build` でビルド

```bash
# リポジトリルートから実行
./docker/build.sh --build-arg BUILD_JOBS=4

# または docker build を直接実行
docker build -f docker/Dockerfile --build-arg BUILD_JOBS=4 -t simple_slam:jazzy .
```

### ビルド引数（`--build-arg`）

| 引数 | デフォルト | 説明 |
| --- | --- | --- |
| `BUILD_JOBS` | `2` | `colcon build` / CMake の並列ジョブ数 |
| `ROS2_COMMON_TOOLS_REF` | `jazzy` | `ros2_common_tools`（`extension_node`, `data_logger`）の取得ブランチ/タグ |

---

## 起動方法

### Docker Compose で起動

```bash
cd docker

# SLAM（LIO v2）+ Web Viewer を起動
docker compose up simple_slam

# ビルドと起動をまとめて実行
BUILD_JOBS=4 docker compose up --build simple_slam

# Web Viewer 単体のみ起動（ブラウザから SLAM Launch や Rosbag を操作する場合）
docker compose up web_viewer
```

起動後、PC やスマホのブラウザから以下へアクセスします：

- `http://localhost:8080`（別端末からは `http://<ホストIP>:8080`）

### 環境変数（Docker Compose）

| 変数 | デフォルト | 説明 |
| --- | --- | --- |
| `BUILD_JOBS` | `2` | ビルド時の並列数 |
| `ROS_DOMAIN_ID` | `0` | ROS 2 ドメイン ID |
| `WEB_PORT` | `8080` | Web Viewer の待ち受けポート |

```bash
ROS_DOMAIN_ID=10 WEB_PORT=8090 docker compose up simple_slam
```

### `docker run` で直接起動・カスタム実行

```bash
# デフォルト起動（simple_slam.launch.py）
docker run --rm -it --network host --ipc host \
  -v ~/map:/root/map \
  -v ~/rosbag:/root/rosbag \
  simple_slam:jazzy

# 別 launch ファイル（例: シミュレーション用 / v1 3D）で起動
docker run --rm -it --network host --ipc host \
  -v ~/map:/root/map \
  simple_slam:jazzy \
  ros2 launch simple_slam simple_slam_sim.launch.py

# コンテナ内で対話シェルを開く
docker run --rm -it --network host --ipc host \
  simple_slam:jazzy bash
```

---

## 永続化ディレクトリ（ボリューム）

`docker-compose.yml` では以下をホスト側へマウントします。

- `docker/maps` ↔ `/root/map`（`/save_map` で保存した 3D PCD / 2D PGM・YAML マップ）
- `docker/rosbags` ↔ `/root/rosbag`（Web Viewer から記録した Rosbag）

---

## 依存関係の設計

- **ビルドステージ (`builder`)**: `ros:jazzy-ros-core` に `libgtsam-notbb-dev`（koide3 PPA・TBB 無効・amd64/arm64 対応）、最小の Boost コンポーネント、最小の ROS 2 ビルド依存（`tf2_*`, `laser_geometry`, `message_filters`, `pcl_conversions`）のみを導入。`ros2_common_tools` のうち未使用の `common_utils` は除外。
- **ランタイムステージ (`runtime`)**: コンパイラ・`-dev` パッケージ・`libpcl-dev`（VTK/Qt/X11/OpenGL）を含めず、実行時に実リンクされる共有ライブラリ（`libgtsam`, `libpcl-{common,io,filters,kdtree,registration}1.14`, `libgomp1`, `libmetis5`, `libboost-{serialization,timer}`）と最小限の ROS 2 ランタイム（`tf2_*`, `laser_geometry`, `message_filters`, `rosbag2`）のみを配置。
