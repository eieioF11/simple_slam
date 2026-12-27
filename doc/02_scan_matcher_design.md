# Scan Matcher (v1) 設計書

## 1. 概要

`scan_matcher` は、IMU を使わずに 3D LiDAR（`PointCloud2`）または 2D LiDAR（`LaserScan`）のみで自己位置推定とローカルマップ生成を行う v1 フロントエンドモジュールである。  
位置合わせアルゴリズムは設定により **ICP / NDT / GICP / Small GICP（VGICP・GICP）** の 4 種類から選択できる。

| 層 | クラス | ファイル | 責務 |
| --- | --- | --- | --- |
| ROS 2 コンポーネント層 | `simple_slam::ScanMatcher` | `scan_matcher/include/scan_matcher/scan_matcher_component.hpp` | パラメータ読込、`LaserScan`→`PointCloud2` 変換、TF・点群・キーフレーム Odom・ローカルマップ配信 |
| コア処理層（ROS 非依存） | `simple_slam::ScanMatcherCore` | `simple_slam/include/simple_slam/core/scan_matcher_core.hpp` | 前処理（VoxelGrid / 外れ値除去 / 2D 厚み付け）、等速モデル初期推定、各種スキャンマッチング、スライディングウィンドウ・ローカルマップ管理 |

---

## 2. ROS 2 インターフェース

| 種別 | 名前 | 型 | QoS / 周期 | 内容 |
| --- | --- | --- | --- | --- |
| Sub | `in_points` | `sensor_msgs/msg/PointCloud2` | `SensorDataQoS` | 3D LiDAR 点群入力（`is_2d_mode = false`） |
| Sub | `in_scan` | `sensor_msgs/msg/LaserScan` | `SensorDataQoS` | 2D LiDAR スキャン入力（`LaserProjection` で点群化、`is_2d_mode = true`） |
| TF | `odom` → `base_link` | `geometry_msgs/msg/TransformStamped` | スキャンごと | 推定姿勢ブロードキャスト |
| Pub | `scan_matcher/out_points` | `sensor_msgs/msg/PointCloud2` | `QoS(10)` | オドメトリ座標系へ変換済みのアライン後点群 |
| Pub | `scan_matcher/keyframe_odom` | `nav_msgs/msg/Odometry` | `QoS(10)` / KF 時 | キーフレーム姿勢（`child_frame_id` に連番 KF ID、`pose.covariance[0]` に有効性フラグ） |
| Pub | `scan_matcher/local_map` | `sensor_msgs/msg/PointCloud2` | `QoS(1)` / タイマー | スライディングウィンドウ・ローカルマップ |

---

## 3. データの流れ

PlantUML ソース: [`fig/scan_matcher_dataflow.puml`](fig/scan_matcher_dataflow.puml)

```plantuml
@startuml scan_matcher_dataflow
title ScanMatcher (v1) - Data Flow
skinparam componentStyle rectangle
skinparam shadowing false
left to right direction

package "ROS 2 Inputs" {
  queue "in_points\n(PointCloud2, 3D)" as in_pc
  queue "in_scan\n(LaserScan, 2D)" as in_scan
}

package "ScanMatcher (ROS 2 Component)" {
  component "cloudCallback()\n(is_2d_mode=false)" as cb_pc
  component "scanCallback()\nLaserProjection\n(is_2d_mode=true)" as cb_scan
  component "publishTf()\npublishKeyframeOdom()" as pub_out
  component "Wall Timer\n(storage_map.publish_rate)" as timer_map
}

package "ScanMatcherCore (ROS-Independent Core)" {
  component "Preprocess\nVoxelGrid +\nRadiusOutlierRemoval +\n2D Fake-3D Thickness" as prep
  component "Initial Guess\nConstant Velocity Model\n+ Stop Threshold\n+ 2D Constraint" as guess
  component "scanMatching()\nICP / NDT / GICP /\nsmall_gicp (VGICP/GICP)" as match
  database "State & Local Map (mtx_)\ncurrent_pose_, previous_pose_\nlast_keyframe_pose_\nrecent_keyframes_ -> local_map_" as state_db
  component "getLocalMap()" as get_map
}

package "ROS 2 Outputs" {
  queue "TF\nodom -> base_link" as out_tf
  queue "scan_matcher/out_points\n(PointCloud2)" as out_pc
  queue "scan_matcher/keyframe_odom\n(Odometry)" as out_kf
  queue "scan_matcher/local_map\n(PointCloud2)" as out_lmap
}

in_pc --> cb_pc
in_scan --> cb_scan

cb_pc --> prep : PointCloudXYZ, false
cb_scan --> prep : PointCloudXYZ, true

prep --> match : downsampled_cloud
state_db --> guess : previous_pose_, current_pose_
guess --> match : initial_guess
state_db --> match : target (local_map_)

match --> state_db : update pose &\nkeyframe local_map_
match --> pub_out : scan_matcher_result_t

pub_out --> out_tf
pub_out --> out_pc
pub_out --> out_kf : if is_keyframe

timer_map --> get_map
state_db --> get_map
get_map --> out_lmap
@enduml
```

---

## 4. 処理の流れ

PlantUML ソース: [`fig/scan_matcher_activity.puml`](fig/scan_matcher_activity.puml)

```plantuml
@startuml scan_matcher_activity
title ScanMatcherCore::processCloud() - Processing Flow
skinparam shadowing false

start

:cloudCallback / scanCallback から\n(input_cloud, is_2d_mode) を受信;

if (input_cloud が空?) then (Yes)
  :success = false で返却;
  stop
endif

partition "前処理" {
  :VoxelGrid ダウンサンプリング (voxel_grid_size);
  :RadiusOutlierRemoval 外れ値除去\n(ror_radius, ror_min_neighbors);
  if (is_2d_mode == true?) then (2Dモード)
    :各点に z = +0.1 / 0 / -0.1 を複製し\n擬似 3D 厚み付け;
  endif
}

:mtx_ ロック;

if (local_map_ が空?) then (初回フレーム)
  :local_map_ = downsampled_cloud\n各姿勢を Identity で初期化;
  :is_init = true, is_keyframe = true で返却;
  stop
endif

partition "等速直線運動モデルによる初期推定" {
  :velocity = previous_pose_.inverse() * current_pose_;
  if (v_trans < stop_velocity_trans &&\nv_rot < stop_velocity_rot ?) then (停止判定)
    :velocity = Identity;
  endif
  if (is_2d_mode == true?) then (Yes)
    :velocity の Z=0, Yaw のみに拘束;
  endif
  :initial_guess = current_pose_ * velocity;
}

partition "スキャンマッチング (scanMatching)" {
  :cfg_.type に応じて位置合わせ実行\n(0: ICP / 1: NDT / 2: GICP / 3: SMALL_GICP);
  if (収束した?) then (No)
    :current_pose_ = previous_pose_\nsuccess = false で返却;
    stop
  endif
}

if (is_2d_mode == true?) then (Yes)
  :推定姿勢の Z=0, Roll/Pitch=0 にクリッピング\n点群を再度 transformPointCloud;
endif

:previous_pose_ = current_pose_\ncurrent_pose_ = tmat;

partition "キーフレーム & ローカルマップ更新" {
  :delta_pose = last_keyframe_pose_.inverse() * current_pose_;
  if (delta_trans > kf_min_trans ||\ndelta_rot > kf_min_rot ?) then (キーフレーム更新)
    :recent_keyframes_ に追加 (最大 local_map_window_size);
    :全 recent_keyframes_ を結合 -> VoxelGrid 適用 -> local_map_;
    :last_keyframe_pose_ = current_pose_, is_keyframe = true;
  endif
}

:scan_matcher_result_t を返却 -> TF / 点群 / KF Odom 配信;
stop
@enduml
```

### 4.1 2D LiDAR 対応の仕組み

- 2D スキャンはそのままでは Z 方向の分散がゼロになり 3D GICP/NDT の共分散行列が退化するため、各点を $z = \pm 0.1\text{ m}$ に複製して擬似的な厚みを持たせる。
- 初期推定・マッチング結果の双方で $z = 0$ および Roll / Pitch $= 0$ へ平面拘束することで、Z 方向の浮きや傾きドリフトを防止している。

---

## 5. パラメータ一覧

設定ファイル例: [`simple_slam/config/3D_v1/scan_matcher_param.yaml`](../simple_slam/config/3D_v1/scan_matcher_param.yaml) / [`simple_slam/config/2D_v1/scan_matcher_param.yaml`](../simple_slam/config/2D_v1/scan_matcher_param.yaml)

| パラメータ名 | 型 | デフォルト値 | 説明 |
| --- | --- | --- | --- |
| `scan_matcher.odom_frame_id` / `base_frame_id` | `string` | `"odom"` / `"base_link"` | オドメトリ / ベースフレーム名 |
| `scan_matcher.type` | `int` | `0` | `0`: ICP, `1`: NDT, `2`: GICP, `3`: SMALL_GICP |
| `scan_matcher.storage_map.publish_rate` | `double` | `1.0` | ローカルマップ配信周期 [Hz] |
| `scan_matcher.voxel_grid.size` | `double` | `0.2` | ダウンサンプリング解像度 [m] |
| `scan_matcher.radius_outlier_removal.radius` / `min_neighbors` | `double` / `int` | `0.5` / `2` | 外れ値除去の探索半径 [m] と最小近傍数 |
| `scan_matcher.keyframe.min_trans` / `min_rot` | `double` | `0.5` / `0.3` | キーフレーム更新閾値（並進 [m] / 回転 [rad]） |
| `scan_matcher.local_map.window_size` | `int` | `10` | ローカルマップ保持キーフレーム数 |
| `scan_matcher.stop_velocity.trans` / `rot` | `double` | `0.01` / `0.008` | 停止判定閾値 |
| `scan_matcher.icp.*` / `ndt.*` / `gicp.*` / `sgicp.*` | 各種 | YAML 参照 | 各レジストレーション手法の反復数・収束判定・対応距離・スレッド数 |
