# Map Builder 設計書

## 1. 概要

`map_builder` は、フロントエンドが生成したキーフレーム点群と `pose_graph_optimizer` の最適化済み軌跡（`optimized_path`）を統合し、**3D グローバル点群マップ** と **2D 占有格子地図（ベイズレイキャスティング）** を再構築・配信・ファイル保存するモジュールである。

| 層 | クラス | ファイル | 責務 |
| --- | --- | --- | --- |
| ROS 2 コンポーネント層 | `simple_slam::MapBuilder` | `map_builder/include/map_builder/map_builder_component.hpp` | `ExactTime` 同期、`optimized_path` 購読、`global_map` / `map` 配信、`save_map` サービス提供 |
| コア処理層（ROS 非依存） | `simple_slam::MapBuilderCore` | `simple_slam/include/simple_slam/core/map_builder_core.hpp` | キーフレーム点群保持、姿勢補正結合、Bresenham + 対数オッズ 2D グリッド生成、PCD / PGM / YAML 保存 |

---

## 2. ROS 2 インターフェース

| 種別 | 名前 | 型 | QoS / 同期 | 内容 |
| --- | --- | --- | --- | --- |
| Sub | `scan_matcher/keyframe_odom` | `nav_msgs/msg/Odometry` | `ExactTime(10)` | キーフレーム ID と生姿勢 $T_{\text{raw}}$ |
| Sub | `scan_matcher/out_points` | `sensor_msgs/msg/PointCloud2` | `ExactTime(10)` | 生姿勢で変換済みのキーフレーム点群 |
| Sub | `optimized_path` | `nav_msgs/msg/Path` | `QoS(10)` | 最適化済みキーフレーム姿勢群 $T_{\text{opt}}$ |
| Pub | `map_builder/global_map` | `sensor_msgs/msg/PointCloud2` | `QoS(1).transient_local()` | 最適化済み 3D グローバル点群マップ |
| Pub | `map` | `nav_msgs/msg/OccupancyGrid` | `QoS(1).transient_local()` | 2D 占有格子地図（Nav2 互換） |
| Service | `save_map` | `std_srvs/srv/Trigger` | — | `~/map/YYYYMMDD_HHMMSS/` に `map.pcd`, `map.pgm`, `map.yaml` を保存 |

---

## 3. データの流れ

PlantUML ソース: [`fig/map_builder_dataflow.puml`](fig/map_builder_dataflow.puml)

```plantuml
@startuml map_builder_dataflow
title MapBuilder - Data Flow
skinparam componentStyle rectangle
skinparam shadowing false
left to right direction

package "ROS 2 Inputs" {
  queue "scan_matcher/keyframe_odom\n(nav_msgs/Odometry)" as in_odom
  queue "scan_matcher/out_points\n(sensor_msgs/PointCloud2)" as in_pc
  queue "optimized_path\n(nav_msgs/Path)" as in_path
  queue "save_map\n(std_srvs/Trigger)" as srv_save
}

package "MapBuilder (ROS 2 Component)" {
  component "ExactTime Synchronizer\n(queue=10)\nkeyframeCallback()" as cb_kf
  component "pathCallback()" as cb_path
  component "saveMapService()" as cb_save
}

package "MapBuilderCore (ROS-Independent Core)" {
  component "addKeyframe()\nVoxelGrid (global_voxel_size)" as add_kf
  database "Keyframe Store (mtx_)\nkeyframe_clouds_[id]\nkeyframe_raw_poses_[id]" as kf_db
  component "buildMap()\nCorrection Transform\nT_opt * T_raw^-1\n+ Global VoxelGrid" as build_3d
  component "build2DGridMapWithBayes()\nZ-filter + Bresenham Raycast\nLog-Odds Update" as build_2d
  database "Latest Maps (mtx_)\nlatest_global_cloud_\nlatest_grid_map_" as map_db
  component "saveMaps()\nPCD Binary + PGM + YAML" as save_fn
}

package "ROS 2 / File Outputs" {
  queue "map_builder/global_map\n(PointCloud2, transient_local)" as out_3d
  queue "map\n(OccupancyGrid, transient_local)" as out_2d
  database "~/map/YYYYMMDD_HHMMSS/\nmap.pcd, map.pgm, map.yaml" as out_files
}

in_odom --> cb_kf
in_pc --> cb_kf
in_path --> cb_path
srv_save --> cb_save

cb_kf --> add_kf : kf_id, raw_pose, cloud
add_kf --> kf_db

cb_path --> build_3d : optimized_poses
kf_db --> build_3d
build_3d --> build_2d : transformed_clouds,\nframe_origins
build_3d --> map_db : latest_global_cloud_
build_2d --> map_db : latest_grid_map_

build_3d --> out_3d
build_2d --> out_2d

cb_save --> save_fn
map_db --> save_fn
save_fn --> out_files
@enduml
```

---

## 4. 処理の流れ

PlantUML ソース: [`fig/map_builder_activity.puml`](fig/map_builder_activity.puml)

```plantuml
@startuml map_builder_activity
title MapBuilderCore - Processing Flow
skinparam shadowing false

start

if (イベント種別?) then (addKeyframe)
  :VoxelGrid で cloud をダウンサンプリング\n(global_voxel_size);
  :mtx_ ロック\nkeyframe_raw_poses_[kf_id] = raw_pose\nkeyframe_clouds_[kf_id] = downsampled_cloud;

elseif (buildMap) then (optimized_path 受信)
  :mtx_ ロック;
  if (keyframe_clouds_ 空 || optimized_poses 空?) then (Yes)
    :updated = false で返却;
    stop
  endif

  partition "1. 3D グローバルマップ再構築" {
    while (各 (id, opt_pose) について)
      if (keyframe_clouds_ に id あり?) then (Yes)
        :補正変換を計算\ncorrection = opt_pose * raw_pose^-1;
        :点群を補正変換 -> transformed_clouds & global_cloud へ結合;
        :frame_origins に opt_pose の並進位置を記録;
      endif
    endwhile
    :global_cloud 全体に VoxelGrid 適用 -> latest_global_cloud_;
  }

  partition "2. 2D 占有格子地図生成 (ベイズレイキャスティング)" {
    :z_min_filter <= pt.z <= z_max_filter の点群から\nXY バウンディングボックス (+ grid_padding) とサイズ算出;
    :log_odds_map を 0.0 で初期化;
    while (各フレームと有効点について)
      :origin -> pt を Bresenham 線分でセル列挙;
      :通過セルに l_free を加算 (下限 l_min);
      :終端セルに l_occ を加算 (上限 l_max);
    endwhile
    :各セルの対数オッズ l を確率 p = 1/(1+exp(-l)) へ変換\n(|l| < 1e-5 は未知 -1、それ以外は 0..100);
    :latest_grid_map_ 更新;
  }

  :global_map と map (OccupancyGrid) を配信;

else (saveMaps)
  :mtx_ ロック;
  :保存先 ~/map/YYYYMMDD_HHMMSS/ を作成;
  if (latest_global_cloud_ 非空?) then (Yes)
    :pcl::io::savePCDFileBinary() で map.pcd 保存;
  endif
  if (latest_grid_map_ 非空?) then (Yes)
    :P5 バイナリ形式で map.pgm 書き出し\nNav2 互換の map.yaml 書き出し;
  endif
  :map_save_result_t を返却;
endif

stop
@enduml
```

### 4.1 設計のポイント

- **ループ閉じ込み後の即時再構築**: 各キーフレーム点群は受信時の生姿勢座標系で保持されており、最適化パス受信時に $T_{\text{corr}} = T_{\text{opt}} \cdot T_{\text{raw}}^{-1}$ を適用して全フレームを再合成するため、ループ閉じ込み後の歪み補正が 3D/2D マップ双方へ即座に反映される。
- **ベイズ対数オッズ 2D マップ**: 床・天井を `z_min_filter` / `z_max_filter` で除外し、ロボット位置から観測点への Bresenham レイキャスティングにより自由空間（$l_{\text{free}} = \ln(0.3/0.7)$）と占有セル（$l_{\text{occ}} = \ln(0.7/0.3)$）を更新することで、動的物体の残像を抑えたクリアな 2D 地図を生成する。

---

## 5. パラメータ一覧

設定ファイル例: [`simple_slam/config/3D/map_builder_param.yaml`](../simple_slam/config/3D/map_builder_param.yaml)

| パラメータ名 | 型 | デフォルト値 | 説明 |
| --- | --- | --- | --- |
| `map_builder.global_voxel_size` | `double` | `0.2` | キーフレームおよび 3D グローバルマップの VoxelGrid サイズ [m] |
| `map_builder.grid_resolution` | `double` | `0.05` | 2D 占有格子地図の解像度 [m/cell] |
| `map_builder.z_min_filter` | `double` | `0.1` | 2D マップ生成時の Z 下限（床面除外） [m] |
| `map_builder.z_max_filter` | `double` | `1.5` | 2D マップ生成時の Z 上限（天井除外） [m] |
