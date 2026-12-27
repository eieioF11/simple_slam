# LIO Odometry 設計書

## 1. 概要

`lio_odometry` は、3D LiDAR 点群と IMU 計測値を GTSAM のファクターグラフで密結合（Tightly-Coupled）して自己位置・姿勢・速度・IMU バイアスを推定する LiDAR-Inertial Odometry（LIO）モジュールである。

実装は ROS 2 通信層とアルゴリズム本体（コア層）を分離した 2 層構成となっている。

| 層 | クラス | ファイル | 責務 |
| --- | --- | --- | --- |
| ROS 2 コンポーネント層 | `simple_slam::LioOdometry` | `lio_odometry/include/lio_odometry/lio_odometry_component.hpp` | パラメータ読込、Topic 購読・配信、`PointCloud2` パース、TF 配信、ローカルマップ定期配信 |
| コア処理層（ROS 非依存） | `simple_slam::LioCore` | `simple_slam/include/simple_slam/core/lio_odometry_core.hpp` | IMU/スキャン同期、重力初期化、歪み補正（Deskew）、IMU 事前積分、GTSAM 密結合最適化、ローカルマップ管理 |

---

## 2. ROS 2 インターフェース

### 2.1 Subscribe トピック

| トピック名（デフォルト） | メッセージ型 | QoS | 用途 |
| --- | --- | --- | --- |
| `imu` | `sensor_msgs/msg/Imu` | `SensorDataQoS` | 加速度・角速度の取り込み（Preintegration / Deskew / 初期化） |
| `in_points` | `sensor_msgs/msg/PointCloud2` | `SensorDataQoS` | 3D LiDAR 点群の取り込み（`x, y, z` および点ごとの時刻フィールド `time` / `t` / `offset_time` / `timestamp` を解析） |

### 2.2 Publish トピック / TF

| 種別 | トピック / フレーム名 | メッセージ型 | QoS / 周期 | 内容 |
| --- | --- | --- | --- | --- |
| TF | `odom` → `base_link`（パラメータ可変） | `geometry_msgs/msg/TransformStamped` | スキャン処理ごと | 推定された最新ロボット姿勢 |
| Topic | `scan_matcher/out_points` | `sensor_msgs/msg/PointCloud2` | `QoS(10)` / スキャン処理ごと | ワールド（`odom`）座標系へ変換済みの歪み補正・ダウンサンプル後点群 |
| Topic | `scan_matcher/keyframe_odom` | `nav_msgs/msg/Odometry` | `QoS(10)` / キーフレーム時 | キーフレーム姿勢（`child_frame_id` に連番 ID を格納、`pose.covariance[0]` は正常時 `0.0`・対応点不足時 `9999.0`） |
| Topic | `scan_matcher/local_map` | `sensor_msgs/msg/PointCloud2` | `QoS(1)` / `lio.local_map.publish_rate` Hz | 現在のローカルマップ点群（可視化・デバッグ用） |

---

## 3. データの流れ

PlantUML ソース: [`fig/lio_odometry_dataflow.puml`](fig/lio_odometry_dataflow.puml)

```plantuml
@startuml lio_odometry_dataflow
title LIO Odometry - Data Flow
skinparam componentStyle rectangle
skinparam shadowing false
left to right direction

package "ROS 2 Inputs" {
  queue "imu\n(sensor_msgs/Imu)" as topic_imu
  queue "in_points\n(sensor_msgs/PointCloud2)" as topic_pc
}

package "LioOdometry (ROS 2 Component)" {
  component "imuCallback()" as cb_imu
  component "cloudCallback()\n+ parsePointCloud()\n(range filter & rel_time)" as cb_pc
  component "publishOutputs()" as pub_out
  component "Wall Timer\n(local_map publish_rate)" as timer_map
}

package "LioCore (ROS-Independent Core)" {
  database "imu_buffer_\n(deque<imu_data_t>, max 2000)\n(data_mtx_)" as buf_imu
  database "scan_buffer_\n(deque<buffered_scan_t>, max 5)\n(data_mtx_)" as buf_scan

  component "process()\nSync & Dispatch\n(proc_mtx_)" as proc
  component "initialize()\nGravity Alignment &\nInitial Bias" as init_fn
  component "IMU Preintegration\n(PreintegratedCombinedMeasurements)" as preint
  component "deskewAndDownsample()\nGyro SLERP + VoxelGrid" as deskew
  component "toSmallGicpCloud()\nCov Estimation (OMP)\n(VGICP only)" as to_sg
  component "GTSAM Factor Graph\n+ Levenberg-Marquardt\n(Prior + CombinedImu +\nVGICP / PointToPlane)" as opt

  database "State\nprev_state_ (NavState)\nprev_bias_ (ConstantBias)\nlast_keyframe_pose_" as state_db

  rectangle "Local Map Storage (map_mtx_)" {
    database "VGICP Mode\nvoxelmap_\n(GaussianVoxelMap + LRU)" as vmap
    database "PointToPlane Mode\nrecent_keyframes_\n-> local_map_ + kdtree_" as lmap
  }

  component "getLocalMap()" as get_map
}

package "ROS 2 Outputs" {
  queue "TF\nodom -> base_link" as out_tf
  queue "scan_matcher/out_points\n(PointCloud2: world_cloud)" as out_pc
  queue "scan_matcher/keyframe_odom\n(Odometry: KF pose + valid cov)" as out_kf
  queue "scan_matcher/local_map\n(PointCloud2)" as out_lmap
}

topic_imu --> cb_imu
topic_pc --> cb_pc

cb_imu --> buf_imu : pushImu()\n(acc/gyro scale)
cb_pc --> buf_scan : pushScan()\n(stamp, start/end, pts)

cb_imu ..> proc : trigger process()
cb_pc ..> proc : trigger process()

buf_imu --> proc : imus_for_preint,\nscan_imus
buf_scan --> proc : buffered_scan_t

proc --> init_fn : !initialized_
proc --> preint : initialized_
proc --> deskew : raw_pts + scan_imus

init_fn --> state_db : init_pose, init_bias
init_fn --> vmap : updateVoxelMap()
init_fn --> lmap : updateLocalMap()

preint --> opt : CombinedImuFactor &\npredicted NavState
deskew --> to_sg : VGICP mode
deskew --> opt : PointToPlane mode\n(scan_cloud)
to_sg --> opt : scan_sg (pts + cov)

vmap <--> opt : nearest_neighbor_search /\nupdateVoxelMap()
lmap <--> opt : findNearestPlane (5-NN PCA) /\nupdateLocalMap()
state_db <--> opt : X(0),V(0),B(0) -> X(1),V(1),B(1)

init_fn --> pub_out : lio_output_t
opt --> pub_out : lio_output_t

pub_out --> out_tf
pub_out --> out_pc
pub_out --> out_kf : if is_keyframe

timer_map --> get_map
vmap --> get_map
lmap --> get_map
get_map --> out_lmap
@enduml
```

### 3.1 主要データ構造

| 構造体 | 主なフィールド | 説明 |
| --- | --- | --- |
| `imu_data_t` | `timestamp`, `acc`, `gyro` | タイムスタンプ付き IMU 計測値（`pushImu()` 時に `imu_acc_scale` / `imu_gyro_scale` を乗算） |
| `point_with_time_t` | `p (Vector3f)`, `rel_time` | スキャン開始時刻からの相対時刻付き 3D 点 |
| `buffered_scan_t` | `stamp`, `start_time`, `end_time`, `pts` | IMU との時刻同期待ちバッファ要素 |
| `lio_output_t` | `stamp`, `pose`, `velocity`, `world_cloud`, `is_keyframe`, `is_valid`, `is_init`, `imu_dt`, `corresp_count` | 1 スキャン分の推定結果。`LioOdometry::handleOutputs()` へ返却される |

---

## 4. 処理の流れ

PlantUML ソース: [`fig/lio_odometry_activity.puml`](fig/lio_odometry_activity.puml)

```plantuml
@startuml lio_odometry_activity
title LioCore::process() - Processing Flow
skinparam shadowing false

start

:imuCallback / cloudCallback から\nprocess() を呼び出し;

if (proc_mtx_.try_to_lock() 成功?) then (No)
  :空の outputs を返却;
  stop
else (Yes)
endif

while (ループ: 処理可能なスキャンあり?)
  :data_mtx_ ロック;
  if (scan_buffer_ 空 || imu_buffer_ 空 ||\nimu_buffer_.back().timestamp < scan.end_time) then (Yes)
    :ループ終了 (データ待ち);
    break
  endif

  if (!initialized_) then (初回初期化)
    if (imu_buffer_.size() < init_imu_samples) then (Yes)
      :IMU蓄積待ち -> ループ終了;
      break
    endif
    :scan_buffer_ から先頭スキャン取得;
    partition "initialize(scan)" {
      :先頭 init_imu_samples 件の IMU 平均から\nRoll / Pitch と初期加速度・ジャイロバイアス算出;
      :prev_state_, prev_bias_, last_keyframe_pose_ 設定\nimu_preintegrated_ リセット;
      :scan.end_time までの IMU を消費;
      :deskewAndDownsample() -> init_pose でワールド変換;
      if (factor_type == VGICP?) then (VGICP)
        :toSmallGicpCloud() -> updateVoxelMap();
      else (POINT_TO_PLANE)
        :updateLocalMap() (VoxelGrid + KdTree構築);
      endif
      :initialized_ = true, frame_count_ = 1;
    }
    :lio_output_t (is_init=true, is_keyframe=true) を追加;
  else (通常フレーム処理: processScan)
    :scan_buffer_ からスキャン取得\nimus_for_preint と scan_imus を切り出し;
    partition "1. IMU Preintegration & Deskew" {
      :imus_for_preint (+ 末尾 last_imu_) を\nimu_preintegrated_ へ積分;
      :deskewAndDownsample()\n- ジャイロ積分で回転軌跡生成\n- 点ごとの時刻で SLERP 歪み補正\n- VoxelGrid ダウンサンプリング;
      :max_correspondences 個に均等間引き (opt_indices);
      if (factor_type == VGICP?) then (Yes)
        :toSmallGicpCloud()\n(OpenMP で共分散推定);
      endif
      :初期予測 cur_state = imu_preintegrated_->predict();
    }

    partition "2. 密結合最適化 (opt_outer_iterations 回)" {
      repeat
        :NonlinearFactorGraph 構築\n- PriorFactor: X(0), V(0), B(0);
        if (imu_dt > 1e-4?) then (Yes)
          :CombinedImuFactor(X0,V0,X1,V1,B0,B1) 追加;
        else (No)
          :弱制約 BetweenFactor (フォールバック) 追加;
        endif

        if (factor_type == VGICP?) then (VGICP)
          :voxelmap_->nearest_neighbor_search (OpenMP)\n-> VGICPFactor(X1) + Huber(1.0) 追加;
        else (POINT_TO_PLANE)
          :findNearestPlane (KdTree 5-NN PCA, OpenMP)\n-> PointToPlaneFactor(X1) + Huber(0.1) 追加;
        endif

        :LevenbergMarquardtOptimizer (maxIter=4) で最適化\ncur_state, cur_bias を更新;
      repeat while (反復継続 && delta >= 1e-3?)
    }

    partition "3. 状態・ローカルマップ更新" {
      :prev_state_ = cur_state, prev_bias_ = cur_bias\nimu_preintegrated_->resetIntegrationAndSetBias();
      :match_success = (valid_corresp_count >= 20);
      :scan_cloud を cur_state.pose() でワールド変換 -> aligned_cloud;
      :kf_delta からキーフレーム判定 (kf_min_trans / kf_min_rot);

      if (frame_count_ <= 5 || (is_keyframe && match_success)) then (マップ更新)
        if (factor_type == VGICP?) then (VGICP)
          :updateVoxelMap(scan_sg, cur_state.pose());
        else (POINT_TO_PLANE)
          :updateLocalMap(aligned_cloud)\n(recent_keyframes_ 窓更新 + VoxelGrid + KdTree);
        endif
      endif
      if (is_keyframe) then (Yes)
        :last_keyframe_pose_ = cur_state.pose();
      endif
    }

    :lio_output_t を outputs に追加;
  endif
endwhile

:outputs を返却 -> LioOdometry::handleOutputs() で配信;
stop
@enduml
```

### 4.1 各処理ステージの詳細

1. **点群パース（`LioOdometry::parsePointCloud`）**
   - `PointCloud2` の `x, y, z` と点時刻フィールド（`time` / `t` / `offset_time` / `timestamp`）を直接オフセット参照して読み取る。
   - NaN/Inf 点と距離範囲外（`min_range` 未満 / `max_range` 超過）を除外し、ナノ秒単位の時刻は秒へ正規化して相対時刻 `rel_time` と `scan_duration` を算出する。
2. **初期化（`LioCore::initialize`）**
   - `init_imu_samples` 件の静止 IMU 平均から重力方向を求め、初期 Roll / Pitch と初期加速度・ジャイロバイアスを算出する。
   - 初回スキャンを初期姿勢でワールド変換してローカルマップを構築する。
3. **IMU 事前積分と点群歪み補正（`deskewAndDownsample`）**
   - 前回スキャン終端から今回スキャン終端までの IMU を `PreintegratedCombinedMeasurements` へ積分する。
   - スキャン中の IMU 角速度をバイアス補正・LiDAR 座標系変換して積分し、各点の時刻に応じて SLERP 補間した回転でスキャン終端基準へ歪み補正した後、`VoxelGrid` でダウンサンプリングする。
4. **密結合ファクターグラフ最適化（`processScan`）**
   - 前フレーム状態 `(X(0), V(0), B(0))` と現フレーム状態 `(X(1), V(1), B(1))` を変数とし、以下のファクターを組み立てて Levenberg-Marquardt 法で最大 `opt_outer_iterations` 回の外側反復を行う。
     - **PriorFactor**: `X(0)`, `V(0)`, `B(0)` の事前制約
     - **CombinedImuFactor**: 事前積分された IMU 制約（`imu_dt <= 1e-4` の場合は弱制約の `BetweenFactor` にフォールバック）
     - **LiDAR 観測ファクター（切替式）**:
       - `VGICP` (`VGICPFactor`, Huber 1.0): ソース点 $p_b$ と共分散 $\Sigma_p$、最近傍ボクセルの平均 $q_w$ と共分散 $\Sigma_q$ から、マハラノビス距離の残差 $r = L^{-1}(T p_b - q_w)$（ただし $L L^\top = \Sigma_q + R \Sigma_p R^\top + 10^{-4} I$）を最小化。
       - `POINT_TO_PLANE` (`PointToPlaneFactor`, Huber 0.1): `KdTreeFLANN` の 5 近傍点から PCA で平面法線 $n$ と重心 $q_w$ を推定し、点対平面距離の残差 $r = n^\top (T p_b - q_w)$ を最小化。
5. **キーフレーム判定とローカルマップ更新**
   - 前回キーフレームからの並進量（`kf_min_trans`）または回転量（`kf_min_rot`）を超えた場合にキーフレームとする。
   - 初期 5 フレーム、または `is_keyframe && valid_corresp_count >= 20` の場合にのみローカルマップを更新する。
     - `VGICP`: `small_gicp::GaussianVoxelMap` に直接挿入し、LRU（`lru_horizon`, `lru_clear_cycle`）で古いボクセルを自動整理。
     - `POINT_TO_PLANE`: `recent_keyframes_` のスライディングウィンドウ（最大 `local_map_window_size`）を結合・VoxelGrid フィルタして `KdTreeFLANN` を再構築。

---

## 5. 実行シーケンスと排他制御

PlantUML ソース: [`fig/lio_odometry_sequence.puml`](fig/lio_odometry_sequence.puml)

```plantuml
@startuml lio_odometry_sequence
title LioOdometry & LioCore - Execution Sequence
skinparam shadowing false

participant "IMU Topic\n(/imu)" as IMU
participant "LiDAR Topic\n(/in_points)" as LIDAR
participant "LioOdometry\n(ROS 2 Node)" as NODE
participant "LioCore" as CORE
participant "GTSAM\n(LM Optimizer)" as GTSAM
participant "Local Map\n(VoxelMap / KdTree)" as MAP
participant "ROS 2 Outputs\n(TF / Topics)" as OUT

IMU -> NODE : imuCallback(msg)
activate NODE
NODE -> CORE : pushImu(imu)
NODE -> CORE : process()
deactivate NODE

LIDAR -> NODE : cloudCallback(msg)
activate NODE
NODE -> NODE : parsePointCloud()\n(min/max range filter,\nrel_time & scan_duration)
NODE -> CORE : pushScan(msg_time, start, end, raw_pts)
NODE -> CORE : process()
activate CORE

alt imu_buffer_.back().timestamp >= scan.end_time
  alt !initialized_
    CORE -> CORE : initialize(scan)\n(gravity alignment & bias init)
    CORE -> MAP : updateVoxelMap() / updateLocalMap()
  else initialized_
    CORE -> CORE : IMU Preintegration\ndeskewAndDownsample()
    loop opt_outer_iterations (until delta < 1e-3)
      CORE -> MAP : nearest_neighbor_search / findNearestPlane (OpenMP)
      MAP --> CORE : correspondences
      CORE -> GTSAM : optimize(Prior + CombinedImu +\nVGICP / PointToPlane)
      GTSAM --> CORE : updated X(1), V(1), B(1)
    end
    opt frame_count <= 5 or (is_keyframe && match_success)
      CORE -> MAP : updateVoxelMap() / updateLocalMap()
    end
  end
  CORE --> NODE : vector<lio_output_t>
  deactivate CORE

  loop each output
    NODE -> OUT : sendTransform (odom -> base_link)
    NODE -> OUT : publish scan_matcher/out_points
    opt out.is_keyframe
      NODE -> OUT : publish scan_matcher/keyframe_odom\n(cov[0] = is_valid ? 0 : 9999)
    end
  end
else IMU data not yet caught up to scan.end_time
  CORE --> NODE : empty outputs (wait next IMU)
  deactivate CORE
end
deactivate NODE

... Wall Timer (local_map.publish_rate) ...
NODE -> CORE : getLocalMap()
CORE -> MAP : lock map_mtx_ & copy points
MAP --> CORE : PointCloud
CORE --> NODE : local_map
NODE -> OUT : publish scan_matcher/local_map
@enduml
```

### 5.1 スレッド・排他制御設計

| Mutex / 並列化 | 保護対象 | 設計意図 |
| --- | --- | --- |
| `data_mtx_` | `imu_buffer_`, `scan_buffer_`, `last_imu_` | `imuCallback` / `cloudCallback` と `process()` のバッファ取り出しを短時間ロックで同期 |
| `proc_mtx_` | `process()` の実行権 | `try_to_lock` を使用し、マルチスレッドコンテナ上で最適化処理が多重実行されないように制御（別スレッドは即座に返却） |
| `map_mtx_` | `voxelmap_`, `local_map_`, `kdtree_`, `recent_keyframes_` | 対応点探索・マップ更新と `getLocalMap()`（タイマー配信）の競合を防止 |
| OpenMP (`num_threads`) | `deskewAndDownsample`, 共分散推定, 対応点探索 | 点ごとの歪み補正・最近傍探索を並列化 |

---

## 6. パラメータ一覧

設定ファイル例: [`simple_slam/config/3D/lio_odometry_param.yaml`](../simple_slam/config/3D/lio_odometry_param.yaml)

| パラメータ名 | 型 | デフォルト値 | 説明 |
| --- | --- | --- | --- |
| `lio.odom_frame_id` | `string` | `"odom"` | オドメトリ座標系フレーム名 |
| `lio.base_frame_id` | `string` | `"base_link"` | ロボットベースフレーム名 |
| `lio.min_range` / `lio.max_range` | `double` | `0.5` / `50.0` | 有効点群距離 [m] |
| `lio.stamp_is_scan_end` | `bool` | `false` | `PointCloud2` のヘッダ時刻がスキャン終了時刻かどうか |
| `lio.local_map.publish_rate` | `double` | `1.0` | ローカルマップ配信周期 [Hz] |
| `lio.factor_type` | `string` | `"point_to_plane"` | LiDAR 残差種別（`"point_to_plane"` または `"vgicp"`） |
| `lio.voxel_size` | `double` | `0.25` | 入力スキャンの VoxelGrid サイズ [m] |
| `lio.local_map_voxel_size` | `double` | `0.25` | PointToPlane 用ローカルマップの VoxelGrid サイズ [m] |
| `lio.vgicp.voxel_size` | `double` | `0.5` | VGICP 用 `GaussianVoxelMap` の解像度 [m] |
| `lio.vgicp.num_neighbors` | `int` | `10` | VGICP 共分散推定の近傍点数 |
| `lio.vgicp.lru_horizon` / `lru_clear_cycle` | `int` | `100` / `10` | VGICP ボクセルの LRU 破棄設定 |
| `lio.vgicp.search_offsets` | `int` | `7` | VGICP 近傍ボクセル探索数（`1`: 自ボクセルのみ / `7`: +6隣接 / `27`: 3×3×3） |
| `lio.vgicp.sigma` | `double` | `0.5` | VGICP ファクターのノイズ標準偏差（正規化共分散基準） |
| `lio.max_correspondences` / `min_correspondences` | `int` | `400` / `20` | 最適化に使用する最大対応点数 / 正常判定の最小対応点数 |
| `lio.num_threads` | `int` | `4` | OpenMP 並列スレッド数 |
| `lio.opt_outer_iterations` | `int` | `4` | 対応点再探索を含む外側最適化の最大反復数 |
| `lio.max_plane_dist` | `double` | `1.0` | 対応点探索の最大許容距離 [m] |
| `lio.plane_fit_thresh` | `double` | `0.15` | PointToPlane 平面フィッティング残差閾値 [m] |
| `lio.enable_deskew` | `bool` | `true` | IMU ジャイロ・速度による点群歪み補正の有効化 |
| `lio.keyframe.min_trans` / `min_rot` | `double` | `0.5` / `0.3` | キーフレーム生成閾値（並進 [m] / 回転 [rad]） |
| `lio.local_map.update_min_trans` / `update_min_rot` | `double` | `0.3` / `0.15` | ローカルマップ更新閾値（キーフレーム出力とは独立） |
| `lio.local_map.window_size` | `int` | `20` | PointToPlane モードのキーフレーム保持数 |
| `lio.imu_acc_scale` / `imu_gyro_scale` | `double` | `1.0` / `1.0` | IMU 加速度・角速度のスケール係数（Mid-360 など g 単位出力は `9.81`） |
| `lio.gravity` | `double` | `9.81` | 重力加速度 [m/s²] |
| `lio.init_imu_samples` | `int` | `50` | 初期化に使用する静止 IMU サンプル数 |
| `lio.imu.acc_noise` / `gyro_noise` | `double` | `0.15` / `0.02` | IMU 計測ノイズ標準偏差 |
| `lio.imu.acc_bias_rw` / `gyro_bias_rw` | `double` | `0.005` / `0.0005` | IMU バイアスランダムウォーク標準偏差 |
| `lio.lidar_point_sigma` | `double` | `0.02` | PointToPlane ファクターのノイズ標準偏差 |
| `lio.max_acc_bias` / `max_gyro_bias` | `double` | `3.0` / `0.5` | IMU バイアス暴走防止の上限クランプ（[m/s²] / [rad/s]） |
| `lio.max_pose_jump_trans` / `max_pose_jump_rot` | `double` | `1.5` / `0.8` | 予測姿勢からの異常ジャンプ棄却閾値（[m] / [rad]） |
| `lio.max_velocity` | `double` | `30.0` | 異常速度ガード上限 [m/s] |
| `lio.enable_zupt` | `bool` | `true` | 静止検知時のゼロ速度拘束（ZUPT）有効化 |
| `lio.enable_degeneracy_handling` | `bool` | `true` | 退化シーン検知と退化軸選択的正則化の有効化 |
| `lio.degeneracy_thresh_trans` / `degeneracy_thresh_rot` | `double` | `5000.0` / `2000.0` | 並進・回転情報行列の最小固有値退化判定閾値 |
| `lio.T_lidar_imu` | `double[7]` | `[0,0,0,0,0,0,1]` | LiDAR→IMU 外部パラメータ `[tx, ty, tz, qx, qy, qz, qw]` |
