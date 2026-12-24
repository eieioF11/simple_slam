# simple_slam システム全体設計書

## 1. 概要

`simple_slam` は、ROS 2（Jazzy）上で動作するモジュール型 LiDAR SLAM システムである。  
すべての主要ノードは `rclcpp_components`（`component_container_mt`）によるコンポーザブルノードとして実装されており、同一プロセス内のゼロコピー通信（Intra-Process Comms）を活用して低遅延・省 CPU で動作する。

また、各ノードの主要アルゴリズムは ROS 2 非依存のコアヘッダ（`simple_slam/include/simple_slam/core/*_core.hpp`）として分離されており、単体テストや他フレームワークへの移植が容易な設計となっている。

### 1.1 2 つのフロントエンド構成

| バージョン | フロントエンド | 入力センサ | 特徴 | 代表 Launch ファイル |
| --- | --- | --- | --- | --- |
| **v2（推奨）** | `LioOdometry` (`lio_odometry`) | 3D LiDAR + IMU | GTSAM による密結合 LIO（VGICP / Point-to-Plane）、ジャイロ歪み補正対応 | `simple_slam.launch.py`, `simple_slam_sim.launch.py`, `simple_slam_web.launch.py` |
| **v1** | `ScanMatcher` (`scan_matcher`) | 3D LiDAR または 2D LaserScan | IMU 不要のスキャンマッチング（ICP / NDT / GICP / Small GICP） | `simple_slam_v1.launch.py`, `simple_slam_2D_v1.launch.py` |

---

## 2. 全体ノード構成・データフロー

PlantUML ソース: [`fig/simple_slam_architecture.puml`](fig/simple_slam_architecture.puml)

```plantuml
@startuml simple_slam_architecture
title simple_slam - Overall Node Architecture
skinparam componentStyle rectangle
skinparam shadowing false
left to right direction

package "Sensors (Inputs)" {
  queue "in_points\n(PointCloud2)" as in_pc
  queue "in_scan\n(LaserScan, v1 2D)" as in_scan
  queue "imu\n(Imu, v2)" as in_imu
}

package "simple_slam_container (component_container_mt / Intra-Process)" {
  rectangle "Frontend (Select v2 or v1)" {
    component "LioOdometry\n(v2: Tightly-Coupled LIO)\nLioCore" as lio
    component "ScanMatcher\n(v1: ICP/NDT/GICP/SGICP)\nScanMatcherCore" as sm
  }

  component "LoopClosure\n(Coarse-to-Fine GICP)\nLoopClosureCore" as lc
  component "PoseGraphOptimizer\n(GTSAM iSAM2)\nPoseGraphCore" as pgo
  component "MapBuilder\n(3D PCD + 2D Bayes Grid)\nMapBuilderCore" as mb

  rectangle "Viewers (Optional / Standalone)" {
    component "IridescenceViewer\n(Desktop OpenGL/ImGui)" as iview
    component "WebViewer\n(HTTP/WS + 3D WebGL +\nLaunch/Rosbag/SysMon)" as wview
  }
}

package "TF Tree" {
  queue "map -> odom\n(PoseGraphOptimizer, 20Hz)" as tf_mo
  queue "odom -> base_link\n(LioOdometry)\nor map -> base_link (v1)" as tf_ob
}

package "Outputs / Storage" {
  database "~/map/YYYYMMDD_HHMMSS/\nmap.pcd, map.pgm, map.yaml" as disk_map
  database "~/rosbag/\n(WebViewer Rosbag)" as disk_bag
  actor "Browser\n(PC / Smartphone)" as browser
}

in_pc --> lio
in_imu --> lio
in_pc --> sm
in_scan --> sm
in_imu ..> pgo : if use_imu=true

lio --> lc : scan_matcher/keyframe_odom\nscan_matcher/out_points
lio --> pgo : scan_matcher/keyframe_odom
lio --> mb : scan_matcher/keyframe_odom\nscan_matcher/out_points
lio --> iview : out_points, local_map
lio --> wview : out_points, local_map
lio --> tf_ob

sm ..> lc : keyframe_odom, out_points
sm ..> pgo : keyframe_odom
sm ..> mb : keyframe_odom, out_points
sm ..> iview : out_points, local_map
sm ..> wview : out_points, local_map
sm ..> tf_ob

lc --> pgo : loop_closure/constraint
pgo --> mb : optimized_path
pgo --> iview : optimized_path
pgo --> wview : optimized_path
pgo --> tf_mo

mb --> iview : map_builder/global_map\nmap (OccupancyGrid)
mb --> wview : map_builder/global_map\nmap (OccupancyGrid)
mb --> disk_map : save_map (Trigger)

iview ..> mb : save_map service
wview ..> mb : save_map service
wview <--> browser : HTTP + WebSocket (0.0.0.0:8080)
wview --> disk_bag : ros2 bag record
@enduml
```

---

## 3. エンドツーエンド処理シーケンス

PlantUML ソース: [`fig/simple_slam_sequence.puml`](fig/simple_slam_sequence.puml)

```plantuml
@startuml simple_slam_sequence
title simple_slam - End-to-End Processing Sequence
skinparam shadowing false

participant "LiDAR / IMU" as SENSOR
participant "Frontend\n(LioOdometry / ScanMatcher)" as FE
participant "LoopClosure" as LC
participant "PoseGraphOptimizer\n(iSAM2)" as PGO
participant "MapBuilder" as MB
participant "Viewer\n(Web / Iridescence)" as VIEW

SENSOR -> FE : in_points / in_scan / imu
FE -> VIEW : TF (odom -> base_link)\nscan_matcher/out_points

opt Keyframe triggered (trans > min_trans or rot > min_rot)
  FE -> LC : scan_matcher/keyframe_odom\n+ scan_matcher/out_points (ExactTime)
  FE -> PGO : scan_matcher/keyframe_odom
  FE -> MB : scan_matcher/keyframe_odom\n+ scan_matcher/out_points (ExactTime)

  activate PGO
  PGO -> PGO : Add Odometry BetweenFactor\nUpdate iSAM2
  PGO -> VIEW : TF (map -> odom)
  PGO -> MB : optimized_path
  PGO -> VIEW : optimized_path
  deactivate PGO

  activate MB
  MB -> MB : Transform keyframe clouds\nVoxelGrid -> global_map\nBayes raycast -> 2D grid
  MB -> VIEW : map_builder/global_map\nmap (OccupancyGrid)
  deactivate MB

  activate LC
  LC -> LC : Radius search (2D)\nCoarse-to-Fine GICP\nRMSE & Inlier check
  opt Loop Detected
    LC -> PGO : loop_closure/constraint
    activate PGO
    PGO -> PGO : Add Loop BetweenFactor\nRe-optimize iSAM2
    PGO -> MB : optimized_path (corrected)
    PGO -> VIEW : optimized_path & TF (map -> odom)
    deactivate PGO
    MB -> VIEW : Rebuilt global_map & 2D map
  end
  deactivate LC
end

opt User clicks Save Map
  VIEW -> MB : service call /save_map (Trigger)
  MB --> VIEW : saved map.pcd, map.pgm, map.yaml
end
@enduml
```

---

## 4. 座標系（TF ツリー）設計

| 親フレーム | 子フレーム | 配信ノード | 意味 |
| --- | --- | --- | --- |
| `map` | `odom` | `PoseGraphOptimizer`（20 Hz） | ポーズグラフ最適化およびループ閉じ込みによるドリフト補正量 $T_{\text{map}\leftarrow\text{odom}} = T_{\text{opt}} \cdot T_{\text{raw}}^{-1}$ |
| `odom` | `base_link` | `LioOdometry`（スキャンごと） | 局所的に連続なオドメトリ推定姿勢 |
| `map` | `base_link` | `ScanMatcher`（v1 単体時） | v1 スキャンマッチングによる推定姿勢 |

---

## 5. ノード間主要トピック・サービス一覧

| 種別 | 名前 | 型 | 送信元 | 受信先 | 備考 |
| --- | --- | --- | --- | --- | --- |
| Topic | `in_points` / `in_scan` | `PointCloud2` / `LaserScan` | LiDAR ドライバ | `LioOdometry` / `ScanMatcher` | センサ入力 |
| Topic | `imu` | `Imu` | IMU ドライバ | `LioOdometry`（/`PoseGraphOptimizer`） | v2 必須 |
| Topic | `scan_matcher/out_points` | `PointCloud2` | Frontend | `LoopClosure`, `MapBuilder`, Viewers | 変換済みスキャン点群 |
| Topic | `scan_matcher/local_map` | `PointCloud2` | Frontend | Viewers | 可視化用ローカルマップ |
| Topic | `scan_matcher/keyframe_odom` | `Odometry` | Frontend | `LoopClosure`, `PoseGraphOptimizer`, `MapBuilder` | `child_frame_id` にキーフレーム ID、`covariance[0]` に信頼度 |
| Topic | `loop_closure/constraint` | `Odometry` | `LoopClosure` | `PoseGraphOptimizer` | `frame_id`=過去 ID, `child_frame_id`=現在 ID, `pose`=相対変換 |
| Topic | `optimized_path` | `Path` | `PoseGraphOptimizer` | `MapBuilder`, Viewers | 各 `PoseStamped.header.frame_id` にキーフレーム ID |
| Topic | `map_builder/global_map` | `PointCloud2` | `MapBuilder` | Viewers | 最適化済み 3D グローバルマップ |
| Topic | `map` | `OccupancyGrid` | `MapBuilder` | Viewers / Nav2 | ベイズレイキャスティングによる 2D 占有格子地図 |
| Service | `save_map` | `std_srvs/srv/Trigger` | Viewers / CLI | `MapBuilder` | `~/map/YYYYMMDD_HHMMSS/` へ PCD/PGM/YAML 保存 |

---

## 6. 各モジュール詳細設計書

| モジュール | コアクラス | ROS コンポーネント | 詳細設計書 |
| --- | --- | --- | --- |
| LIO オドメトリ（v2） | `LioCore` | `LioOdometry` | [`lio_odometry_design.md`](lio_odometry_design.md) |
| スキャンマッチャー（v1） | `ScanMatcherCore` | `ScanMatcher` | [`scan_matcher_design.md`](scan_matcher_design.md) |
| ループ閉じ込み | `LoopClosureCore` | `LoopClosure` | [`loop_closure_design.md`](loop_closure_design.md) |
| ポーズグラフ最適化 | `PoseGraphCore` | `PoseGraphOptimizer` | [`pose_graph_optimizer_design.md`](pose_graph_optimizer_design.md) |
| マップ生成・保存 | `MapBuilderCore` | `MapBuilder` | [`map_builder_design.md`](map_builder_design.md) |
| 可視化（Iridescence / Web） | `WebViewerServer` / `SystemMonitor` | `IridescenceViewer` / `WebViewer` | [`viewer_design.md`](viewer_design.md) |

---

## 7. パッケージ・ディレクトリ構成

```text
simple_slam/
├── simple_slam/
│   ├── include/simple_slam/
│   │   ├── core/          # ROS 非依存アルゴリズムコア (*_core.hpp)
│   │   └── viewer/        # IridescenceViewer / WebViewer / HTTP+WS サーバ
│   ├── web/               # ブラウザ版 3D WebGL UI (index.html, style.css, app.js)
│   ├── config/            # 2D_v1, 3D_v1, 3D, 3D_sim, web_viewer_param.yaml
│   └── launch/            # 各種 Launch ファイル
├── lio_odometry/          # v2 LIO ROS 2 コンポーネント
├── scan_matcher/          # v1 ScanMatcher ROS 2 コンポーネント
├── loop_closure/          # LoopClosure ROS 2 コンポーネント
├── pose_graph_optimizer/  # PoseGraphOptimizer ROS 2 コンポーネント
├── map_builder/           # MapBuilder ROS 2 コンポーネント
├── small_gicp/            # small_gicp サブモジュール
└── doc/                   # 設計書・PlantUML 図 (doc/fig/*.puml)
```
