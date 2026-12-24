# Loop Closure 設計書

## 1. 概要

`loop_closure` は、過去に通過した場所への再訪を検出し、2 段階（Coarse-to-Fine）の GICP 位置合わせとインライア検証によって信頼できる相対姿勢制約（`loop_closure/constraint`）を生成するモジュールである。

| 層 | クラス | ファイル | 責務 |
| --- | --- | --- | --- |
| ROS 2 コンポーネント層 | `simple_slam::LoopClosure` | `loop_closure/include/loop_closure/loop_closure_component.hpp` | `ExactTime` 同期、PCL 変換、`loop_closure/constraint` 配信、検知/棄却ログ出力 |
| コア処理層（ROS 非依存） | `simple_slam::LoopClosureCore` | `simple_slam/include/simple_slam/core/loop_closure_core.hpp` | キーフレーム保持、2D 半径探索、サブマップ構築、Coarse-to-Fine GICP、RMSE/インライア率/Z 差検証 |

---

## 2. ROS 2 インターフェース

| 種別 | トピック名 | メッセージ型 | 同期 / QoS | 内容 |
| --- | --- | --- | --- | --- |
| Sub | `scan_matcher/keyframe_odom` | `nav_msgs/msg/Odometry` | `ExactTime(50)` | キーフレーム ID（`child_frame_id`）と生姿勢 |
| Sub | `scan_matcher/out_points` | `sensor_msgs/msg/PointCloud2` | `ExactTime(50)` | ワールド座標系変換済みのキーフレーム点群 |
| Pub | `loop_closure/constraint` | `nav_msgs/msg/Odometry` | `QoS(10)` | `header.frame_id`=ターゲット ID, `child_frame_id`=現在 ID, `pose`=相対変換 $T_{\text{target}\leftarrow\text{current}}$ |

---

## 3. データの流れ

PlantUML ソース: [`fig/loop_closure_dataflow.puml`](fig/loop_closure_dataflow.puml)

```plantuml
@startuml loop_closure_dataflow
title LoopClosure - Data Flow
skinparam componentStyle rectangle
skinparam shadowing false
left to right direction

package "ROS 2 Inputs" {
  queue "scan_matcher/keyframe_odom\n(nav_msgs/Odometry)" as in_odom
  queue "scan_matcher/out_points\n(sensor_msgs/PointCloud2)" as in_pc
}

package "LoopClosure (ROS 2 Component)" {
  component "ExactTime Synchronizer\n(queue=50)\nsyncCallback()" as sync
  component "publishLoopConstraint()" as pub_lc
}

package "LoopClosureCore (ROS-Independent Core)" {
  component "VoxelGrid Filter\n(voxel_size)" as vg
  database "keyframes_\n(vector<loop_keyframe_t>)\nlast_matched_current_id_\n(mtx_)" as kf_db
  component "2D Radius Candidate Search\n(search_radius,\nskip_recent_frames)" as search
  component "Submap Builder\nTarget (+/-5 KF)\nSource (past 2 KF)\n-> Local Frames" as submap
  component "Coarse-to-Fine Registration\nsmall_gicp GICP\n(coarse: search_radius\n-> fine: 2.0m)" as reg
  component "Inlier Verification\nKdTreeFLANN\n(inlier_ratio >= 0.30,\nrmse <= thresh, |dz| <= 3.0m)" as verify
}

package "ROS 2 Outputs" {
  queue "loop_closure/constraint\n(nav_msgs/Odometry:\nframe_id=target_id,\nchild_frame_id=current_id)" as out_lc
}

in_odom --> sync
in_pc --> sync
sync --> vg : kf_id, pose, cloud
vg --> kf_db : push_back(downsampled)
kf_db --> search
search --> submap : loop_candidate_id
kf_db --> submap : neighboring KFs
submap --> reg : target_cloud, source_cloud,\ninitial_guess (rot only)
reg --> verify : aligned_cloud, relative_pose
verify --> pub_lc : DETECTED\n(loop_closure_result_t)
pub_lc --> out_lc
@enduml
```

---

## 4. 処理の流れ

PlantUML ソース: [`fig/loop_closure_activity.puml`](fig/loop_closure_activity.puml)

```plantuml
@startuml loop_closure_activity
title LoopClosureCore::addKeyframeAndDetect() - Processing Flow
skinparam shadowing false

start

:syncCallback() から\n(kf_id, pose, cloud) を受信;

:VoxelGrid で cloud をダウンサンプリング (voxel_size);
:mtx_ ロック -> keyframes_ に追加;

if (keyframes_.size() < skip_recent_frames + 1 ?) then (Yes)
  :status = NONE で返却;
  stop
endif

:直近 skip_recent_frames 件を除いた過去キーフレームから\n2D距離 (XY) が search_radius 未満の最近傍候補を探索;

if (候補 target_id が見つからない?) then (Yes)
  :status = NONE で返却;
  stop
endif

if (前回ループから min_loop_interval (20) 未満?) then (Yes)
  :status = NONE で返却;
  stop
endif

partition "サブマップ構築" {
  :Target サブマップ: target_idx 前後 target_submap_radius (5) KF を結合\n-> target_pose.inverse() でターゲットローカル座標系へ変換;
  :Source サブマップ: cur_idx から過去 source_submap_past (2) KF を結合\n-> current_pose.inverse() で現在ローカル座標系へ変換;
}

partition "Coarse-to-Fine small_gicp 位置合わせ" {
  :初期推定 initial_guess:\n並進 = 0, 回転 = R_target^T * R_current;
  :Coarse GICP (max_corr_dist = search_radius);
  :Fine GICP (max_corr_dist = fine_max_corr_dist = 2.0m,\n初期値 = Coarse 結果) -> relative_pose;
}

partition "整合性検証 (KdTreeFLANN)" {
  :aligned_cloud の各点から target_cloud の最近傍距離を探索;
  :dist < inlier_dist_thresh (1.0m) の点から\ninlier_ratio と inlier_rmse を算出;

  if (inlier_ratio < min_inlier_ratio (0.30) ||\ninlier_rmse > fitness_score_thresh ?) then (棄却)
    :status = REJECTED_SCORE で返却;
    stop
  endif

  if (|relative_pose.z| > max_z_diff (3.0m) ?) then (棄却)
    :status = REJECTED_Z で返却;
    stop
  endif
}

:last_matched_current_id_ = current_kf.id;
:status = DETECTED -> loop_closure/constraint を配信;
stop
@enduml
```

### 4.1 誤検出（False Positive）防止の工夫

- **2D 距離候補探索**: 長距離走行後の Z 方向ドリフトの影響を受けずにループ候補を拾うため、XY 平面距離で候補を検索し、初期推定の並進もゼロから開始する。
- **サブマップ同士の Coarse-to-Fine GICP**: 単一スキャンではなくターゲット前後 ±5 KF・ソース過去 2 KF のサブマップを用いることで点密度と幾何特徴を高め、粗探索（`search_radius`）→ 精密探索（`2.0 m`）の 2 段階で収束させる。
- **インライア率 + RMSE + Z 差による 3 重検証**: `inlier_ratio >= 0.30`、`inlier_rmse <= fitness_score_thresh`、かつ $|\Delta z| \le 3.0\text{ m}$ をすべて満たす場合のみ `DETECTED` として制約を発行する。

---

## 5. パラメータ一覧

設定ファイル例: [`simple_slam/config/3D/loop_closure_param.yaml`](../simple_slam/config/3D/loop_closure_param.yaml)

| パラメータ名 | 型 | デフォルト値 | 説明 |
| --- | --- | --- | --- |
| `loop_closure.search_radius` | `double` | `15.0` | ループ候補探索の 2D 半径 [m]（および Coarse GICP 最大対応距離） |
| `loop_closure.skip_recent_frames` | `int` | `50` | 探索対象から除外する直近キーフレーム数 |
| `loop_closure.fitness_score_thresh` | `double` | `0.65` | 許容するインライア RMSE 上限 [m] |
| `loop_closure.voxel_size` | `double` | `0.3` | 保持するキーフレーム点群のダウンサンプリング解像度 [m] |
| `loop_closure.gicp.max_iterations` | `int` | `50` | GICP 最大反復回数 |
| `loop_closure.sgicp.num_threads` | `int` | `4` | `small_gicp` の並列スレッド数 |
| `loop_closure.sgicp.correspondence_randomness` | `int` | `20` | 共分散推定に用いる近傍点数 |
| `loop_closure.sgicp.voxel_resolution` | `double` | `1.0` | `small_gicp` ボクセル解像度 [m] |
| `loop_closure.sgicp.registration_type` | `string` | `"GICP"` | 登録アルゴリズム種別 |
