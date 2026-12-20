# Viewer（WebViewer / IridescenceViewer）設計書

## 1. 概要

`simple_slam` は、用途に応じて使い分けられる 2 種類の可視化コンポーネントを提供する。

| コンポーネント | 対象環境 | ファイル | 特徴 |
| --- | --- | --- | --- |
| `simple_slam::WebViewer` | PC / タブレット / スマホ（LAN 内ブラウザ） | `simple_slam/include/simple_slam/viewer/web_viewer_component.hpp`, `web_viewer_server.hpp`, `web_viewer_system.hpp`, `simple_slam/web/*` | Boost.Beast による HTTP + WebSocket サーバ内蔵、外部 CDN 不要の WebGL 3D 表示、SLAM 起動/停止・Rosbag 記録/削除・JSK 風リソース監視・PC シャットダウン対応 |
| `simple_slam::IridescenceViewer` | デスクトップ Linux（OpenGL / GLFW） | `simple_slam/include/simple_slam/viewer/iridescence_viewer_component.hpp`, `imgui_spdlog_sink.hpp` | Iridescence（OpenGL + ImGui）によるローカル 3D 描画、ローカルマップ別ウィンドウ、2D グリッドテクスチャ、spdlog コンソール |

---

## 2. アーキテクチャ

PlantUML ソース: [`fig/viewer_architecture.puml`](fig/viewer_architecture.puml)

```plantuml
@startuml viewer_architecture
title Viewer (WebViewer & IridescenceViewer) - Architecture
skinparam componentStyle rectangle
skinparam shadowing false
left to right direction

package "ROS 2 Topics / TF / Services" {
  queue "map_builder/global_map\n(PointCloud2)" as t_gmap
  queue "scan_matcher/local_map\n(PointCloud2)" as t_lmap
  queue "scan_matcher/out_points\n(PointCloud2)" as t_cur
  queue "optimized_path\n(Path)" as t_path
  queue "map\n(OccupancyGrid)" as t_grid
  queue "/rosout\n(Log)" as t_log
  queue "TF\nmap, odom, base_link" as t_tf
  queue "save_map\n(Trigger Service)" as s_save
}

package "WebViewer (simple_slam::WebViewer)" {
  component "ROS 2 Subscribers &\nTF2 Listener +\nPose / System Timers" as wv_ros
  component "WebViewerServer\n(Boost.Beast HTTP + WS\n0.0.0.0:8080)" as wv_srv
  component "ManagedProcess\n(SLAM Launch / Rosbag\nstdin=/dev/null + pipe)" as wv_proc
  component "SystemMonitor\n(/proc, /sys, disk)\n+ Rosbag Scanner/Delete\n+ Polkit/Sudo Shutdown" as wv_sys
}

package "Browser Client (PC / Smartphone)" {
  component "Top Tab & Action Bar\n(3D / Local / Split /\n2D Grid / Logs / Rosbags)" as ui_tabs
  component "SlamScene3D\n(Zero-Dep WebGL 3D +\nTouch & Orbit Camera)" as ui_3d
  component "GridMap2D\n(Canvas Pan/Zoom)" as ui_2d
  component "JSK PieChart Overlay &\nSystem Monitor / Rosbag Mgr" as ui_sys
}

package "IridescenceViewer (Desktop Alternative)" {
  component "IridescenceViewer\n(OpenGL + ImGui +\nImGuiSpdlogSink)" as iview
}

t_gmap --> wv_ros
t_lmap --> wv_ros
t_cur --> wv_ros
t_path --> wv_ros
t_grid --> wv_ros
t_log --> wv_ros
t_tf --> wv_ros
wv_ros ..> s_save : Trigger

wv_ros --> wv_srv : Binary Frames (0x01..0x05)\n+ JSON (pose, log, system_state)
wv_srv <--> wv_proc : slam_start/stop\nrosbag_start/stop
wv_srv <--> wv_sys : metrics, rosbag_list/delete\nsystem_shutdown

wv_srv <--> ui_tabs : HTTP (web/*)\n+ WebSocket (/ws)
ui_tabs --> ui_3d
ui_tabs --> ui_2d
ui_tabs --> ui_sys

t_gmap ..> iview
t_lmap ..> iview
t_cur ..> iview
t_path ..> iview
t_grid ..> iview
t_log ..> iview
t_tf ..> iview
iview ..> s_save
@enduml
```

---

## 3. WebViewer 通信プロトコル（`/ws`）

### 3.1 サーバー → クライアント（バイナリフレーム）

点群やグリッドマップは 4 バイト整列バイナリフレームで送信し、ブラウザ側では `Float32Array` / `Int8Array` をゼロコピー参照する。

| Byte 0 (`msg_type`) | 用途 | ペイロード構造（Little-Endian） |
| --- | --- | --- |
| `0x01` | `global_map` | `[4B header][uint32 count][float32 x,y,z × count]` |
| `0x02` | `local_map` | 同上（`map -> odom` 変換済み） |
| `0x03` | `current_cloud` | 同上（`map -> odom` 変換済み・レート制限あり） |
| `0x04` | `optimized_path` | 同上 |
| `0x05` | `grid_map` | `[4B header][uint32 w, h][float32 res, ox, oy, oz][int8 data × w × h]` |

### 3.2 サーバー ↔ クライアント（JSON テキストフレーム）

- **Server → Client**:
  - `pose`: TF 状態、`map_pose` / `odom_pose`（4x4 列優先行列）、各点群点数、接続クライアント数
  - `system_state`: 動的検出された `launch_files`、SLAM / Rosbag 実行状態、アクティブトピック一覧、`metrics`（CPU 全体・コア別・メモリ・温度・ディスク・Load Average）
  - `rosbag_list`: 指定ディレクトリ内の rosbag 一覧（サイズ・ファイル数・形式・記録中フラグ・空き容量）
  - `log` / `log_history`: `/rosout` および子プロセス（`slam_launch`, `rosbag_record`）出力ログ
  - `viewer_reset`: 全接続ブラウザの表示状態リセット通知
  - `action_result`: ボタン操作結果のトースト通知
- **Client → Server** (`type: "action"`):
  - `save_map`, `slam_start`, `slam_stop`, `refresh_launch_files`, `rosbag_start`, `rosbag_stop`, `refresh_topics`, `rosbag_list`, `rosbag_delete`, `viewer_reset`, `system_shutdown`

---

## 4. 主な機能と安全設計

- **子プロセス管理（`ManagedProcess`）**: `fork` + `setpgid(0, 0)` によりプロセスグループ単位で管理し、`stdin` を `/dev/null` にリダイレクト（`ros2 bag record` の TTY `SIGTTOU` 停止防止）。停止時は `SIGCONT` → `SIGINT` → `SIGTERM` → `SIGKILL` の順で安全終了し、`ros2 bag` の `metadata.yaml` フラッシュを保証する。
- **Rosbag 安全削除**: パストラバーサル禁止・指定ディレクトリ直下検証・記録中 bag の削除ブロック＋確認モーダル（`confirm: true` 必須）。
- **シャットダウン安全設計**: 確認モーダル（`confirm: true` 必須）に加え、シャットダウン実行前に稼働中の `rosbag` と `SLAM` を自動停止する。Polkit ルール（`README.md` 参照）により非対話実行可能。
- **マルチデバイス・スマホ対応**: レスポンシブ 2 段上部タブバー（横スクロール対応）、ボトムシートパネル、1 本指回転・2 本指パン/ピンチ・ダブルタップリセット、JSK 風 SVG PieChart オーバーレイ（CPU / MEM / TEMP / DISK）。

---

## 5. パラメータ一覧

設定ファイル: [`simple_slam/config/web_viewer_param.yaml`](../simple_slam/config/web_viewer_param.yaml)

| パラメータ名 | 型 | デフォルト値 | 説明 |
| --- | --- | --- | --- |
| `web_viewer.host` / `port` | `string` / `int` | `"0.0.0.0"` / `8080` | HTTP / WebSocket 待ち受けアドレスとポート |
| `web_viewer.web_root` | `string` | `""`（自動検出） | Web 静的ファイル（`index.html`, `style.css`, `app.js`）配置ディレクトリ |
| `web_viewer.launch_dir` | `string` | `""`（自動検出） | SLAM launch ファイルの探索ディレクトリ（UI からも動的変更可） |
| `web_viewer.default_rosbag_dir` | `string` | `"~/rosbag"` | Rosbag のデフォルト保存・管理ディレクトリ |
| `web_viewer.shutdown_command` | `string` | `""`（自動選択） | カスタムシャットダウンコマンド |
| `web_viewer.max_global_points` / `max_local_points` / `max_current_points` | `int` | `300000` / `100000` / `50000` | WebSocket 転送時の最大点数上限（超過時は均等間引き） |
| `web_viewer.pose_publish_rate` / `current_cloud_rate` | `double` | `20.0` / `10.0` | TF 姿勢・現在スキャンの配信レート [Hz] |
