# Pose Graph Optimizer 設計書

## 1. 概要

`pose_graph_optimizer` は、GTSAM のインクリメンタル平滑化ソルバ **iSAM2** を用いて、フロントエンドからのキーフレームオドメトリ制約および `loop_closure` からのループ制約を統合し、大域的に整合したロボット軌跡（`optimized_path`）とドリフト補正変換（TF `map -> odom`）を算出するバックエンド最適化モジュールである。

| 層 | クラス | ファイル | 責務 |
| --- | --- | --- | --- |
| ROS 2 コンポーネント層 | `simple_slam::PoseGraphOptimizer` | `pose_graph_optimizer/include/pose_graph_optimizer/pose_graph_optimizer_component.hpp` | パラメータ読込、Odometry / Loop / IMU 購読、`optimized_path` 配信、20Hz TF (`map -> odom`) 配信 |
| コア処理層（ROS 非依存） | `simple_slam::PoseGraphCore` | `simple_slam/include/simple_slam/core/pose_graph_optimizer_core.hpp` | ファクターグラフ構築、iSAM2 インクリメンタル最適化、IMU 事前積分（オプション）、`map -> odom` 変換算出 |

---

## 2. ROS 2 インターフェース

### 2.1 Subscribe トピック

| トピック名 | メッセージ型 | QoS | 備考 |
| --- | --- | --- | --- |
| `scan_matcher/keyframe_odom` | `nav_msgs/msg/Odometry` | `QoS(10)` | `child_frame_id` をキーフレーム ID として数値化。`pose.covariance[0] < 100.0` を有効オドメトリと判定 |
| `loop_closure/constraint` | `nav_msgs/msg/Odometry` | `QoS(10)` | `header.frame_id`=過去 ID (`target_id`), `child_frame_id`=現在 ID (`current_id`), `pose`=相対姿勢 |
| `imu`（`use_imu: true` 時のみ） | `sensor_msgs/msg/Imu` | `QoS(500)` | バックエンド側でも IMU 制約を入れる場合に使用（v2 LIO 構成では通常 `false`） |

### 2.2 Publish トピック / TF

| 種別 | 名前 | メッセージ型 | 周期 / QoS | 内容 |
| --- | --- | --- | --- | --- |
| Topic | `optimized_path` | `nav_msgs/msg/Path` | 最適化更新ごと / `QoS(1)` | 最適化済み全キーフレーム姿勢（各 `PoseStamped.header.frame_id` にキーフレーム ID を格納） |
| TF | `map` → `odom` | `geometry_msgs/msg/TransformStamped` | 20 Hz（50ms タイマー） | 最新最適化姿勢と生オドメトリ姿勢の差分変換 |

---

## 3. データの流れ

PlantUML ソース: [`fig/pose_graph_optimizer_dataflow.puml`](fig/pose_graph_optimizer_dataflow.puml)

```plantuml
@startuml pose_graph_optimizer_dataflow
title PoseGraphOptimizer - Data Flow
skinparam componentStyle rectangle
skinparam shadowing false
left to right direction

package "ROS 2 Inputs" {
  queue "scan_matcher/keyframe_odom\n(nav_msgs/Odometry)" as in_odom
  queue "loop_closure/constraint\n(nav_msgs/Odometry)" as in_loop
  queue "imu\n(sensor_msgs/Imu, if use_imu=true)" as in_imu
}

package "PoseGraphOptimizer (ROS 2 Component)" {
  component "odomCallback()\n(kf_id, pose, is_odom_valid)" as cb_odom
  component "loopClosureCallback()\n(target_id, current_id, rel_pose)" as cb_loop
  component "imuCallback()" as cb_imu
  component "publishOptimizedPath()" as pub_path
  component "tf_timer_ (50ms / 20Hz)\npublishMapToOdomTf()" as timer_tf
}

package "PoseGraphCore (ROS-Independent Core)" {
  database "imu_buffer_\n(deque<pose_graph_imu_data_t>)" as buf_imu
  component "addOdometry()\nPrior / Between / ImuFactor" as add_odom
  component "addLoopClosure()\nLoop BetweenFactor" as add_loop
  component "GTSAM iSAM2\nupdateIsam2Locked()\n(isam2_update_num times)" as isam2
  database "Graph State (mtx_)\ncurrent_estimate_ (X, V, B)\nlast_pose_, map_to_odom_transform_" as state
  component "getMapToOdom()" as get_tf
}

package "ROS 2 Outputs" {
  queue "optimized_path\n(nav_msgs/Path)" as out_path
  queue "TF\nmap -> odom" as out_tf
}

in_odom --> cb_odom
in_loop --> cb_loop
in_imu --> cb_imu

cb_imu --> buf_imu : pushImu()\n(acc/gyro scale)
cb_odom --> add_odom
cb_loop --> add_loop

buf_imu --> add_odom : IMU integration\n(if use_imu=true)
add_odom --> isam2
add_loop --> isam2
isam2 <--> state

isam2 --> pub_path : pose_graph_result_t\n(optimized_poses)
pub_path --> out_path

timer_tf --> get_tf
state --> get_tf
get_tf --> out_tf
@enduml
```

---

## 4. 処理の流れ

PlantUML ソース: [`fig/pose_graph_optimizer_activity.puml`](fig/pose_graph_optimizer_activity.puml)

```plantuml
@startuml pose_graph_optimizer_activity
title PoseGraphCore - Processing Flow
skinparam shadowing false

start

if (イベント種別?) then (addOdometry)
  :mtx_ ロック\ncurrent_odom_noise 選択\n(valid: odom_noise_ / invalid: invalid_odom_noise_);

  if (last_kf_id_ == -1 ?) then (初回ノード)
    if (use_imu == true?) then (Yes)
      :imu_buffer_ の先頭 init_imu_samples 件から\n重力方向 Roll / Pitch を推定して姿勢補正;
      :timestamp 以前の IMU を消費;
    endif
    :PriorFactor<Pose3>(X(kf_id)) を追加;
    if (use_imu == true?) then (Yes)
      :PriorFactor(V, B) と初期推定を追加\nimu_preintegrated_ リセット;
    endif
  else (2回目以降)
    if (use_imu == true?) then (Yes)
      :timestamp までの IMU を imu_preintegrated_ へ積分\n(gap > imu_gap_thresh は fallback_dt に制限);
    endif
    :relative_pose = last_pose_.between(current_pose);
    :BetweenFactor<Pose3>(X(last), X(kf), relative_pose, noise) 追加;
    if (imu_valid == true?) then (IMU有効)
      :ImuFactor + Bias BetweenFactor 追加\nNavState::predict で初期推定を挿入;
    else (LiDARのみ / IMU無効)
      :optimized_prev_pose * relative_pose を初期推定に挿入;
      if (use_imu == true?) then (Yes)
        :ゼロ速度・バイアス BetweenFactor をフォールバック追加;
      endif
    endif
  endif

  :last_kf_id_ = kf_id, last_pose_ = current_pose;
  :updateIsam2Locked()\n(isam2_->update() を isam2_update_num 回追加反復);
  if (use_imu == true?) then (Yes)
    :prev_velocity_, prev_bias_ 更新\nimu_preintegrated_ リセット;
  endif
  :map_to_odom_transform_ = X_opt(kf) * current_pose.inverse();
  :collectOptimizedPosesLocked() -> optimized_path 配信;

else (addLoopClosure)
  :mtx_ ロック;
  if (target_id >= current_id || ノード未登録?) then (Yes)
    :無視 (ignored_missing_node) して返却;
    stop
  endif
  :BetweenFactor<Pose3>(X(target_id), X(current_id), rel_pose, loop_noise_) 追加;
  :updateIsam2Locked() で全キーフレーム姿勢を再最適化;
  :map_to_odom_transform_ = X_opt(last_kf) * last_pose_.inverse();
  :collectOptimizedPosesLocked() -> optimized_path 配信;
endif

stop
@enduml
```

### 4.1 設計のポイント

- **信頼度に応じたオドメトリノイズ切替**: フロントエンドのマッチングが不安定なフレーム（`covariance[0] >= 100.0`）には `invalid_odom_noise_`（標準偏差 10.0）を割り当て、誤ったオドメトリエッジがループ最適化を歪めるのを防ぐ。
- **ドリフト補正 TF 算出**: 最新キーフレーム $k$ の最適化姿勢 $X_{\text{opt}}(k)$ と生オドメトリ姿勢 $T_{\text{raw}}(k)$ から $T_{\text{map}\leftarrow\text{odom}} = X_{\text{opt}}(k) \cdot T_{\text{raw}}(k)^{-1}$ を更新し、50ms 周期でブロードキャストする。
- **スレッド安全性**: `mtx_` により `addOdometry` / `addLoopClosure` / `pushImu` / `getMapToOdom` 間の競合を排他制御する。

---

## 5. パラメータ一覧

設定ファイル例: [`simple_slam/config/3D/pose_graph_optimizer_param.yaml`](../simple_slam/config/3D/pose_graph_optimizer_param.yaml)

| パラメータ名 | 型 | デフォルト値 | 説明 |
| --- | --- | --- | --- |
| `pose_graph_optimizer.use_imu` | `bool` | `false` | ポーズグラフ側で IMU ファクターを使用するか（v2 LIO 使用時は `false`） |
| `pose_graph_optimizer.isam2.relinearizeThreshold` | `double` | `0.1` | iSAM2 の再線形化閾値 |
| `pose_graph_optimizer.isam2.relinearizeSkip` | `int` | `1` | iSAM2 の再線形化スキップ回数 |
| `pose_graph_optimizer.isam2.update_num` | `int` | `3` | 因子追加後の iSAM2 追加反復回数（3D 設定では `50`） |
| `pose_graph_optimizer.imu_acc_scale` | `double` | `1.0` | IMU 加速度スケール（`use_imu: true` 時） |
| `pose_graph_optimizer.imu_gyro_scale` | `double` | `1.0` | IMU 角速度スケール（`use_imu: true` 時） |
| `pose_graph_optimizer.T_lidar_imu` | `double[7]` | `[0,0,0,0,0,0,1]` | LiDAR→IMU 外部パラメータ（`use_imu: true` 時） |
