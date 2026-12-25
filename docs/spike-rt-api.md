# SPIKE-RT API 互換対応表

基本走行とライン追従は、RasPike-ART 用 SPIKE-RT `904096dea0bc56e053a67902754880a4d636fc29` の公開ヘッダーを使ってビルドする。`controllers/common/spike_robot.cpp` が公開 API に入出力を渡し、Webots では `compatibility/spike_rt/webots_runtime.cpp` が同じ C 関数へ仮想デバイスを接続する。Webots の Supervisor 真値は検証用 CSV に使う。 [SPIKE-RT C API](https://spike-rt.github.io/spike-rt/ja/html/modules.html) · [ETロボコンの RasPike-ART 用 SPIKE-RT](https://github.com/ETrobocon/spike-rt-RasPike-ART)

| 区分 | 公開 API | Webots での動作 | 対応 |
| --- | --- | --- | --- |
| モーター初期化 | `pup_motor_get_device`, `pup_motor_setup` | PUP ポートでデバイスを取得し、正方向とエンコーダーのゼロ点を設定する | 実装済み |
| モーター速度・角度 | `pup_motor_set_speed`, `pup_motor_get_speed`, `pup_motor_get_count`, `pup_motor_reset_count` | 角度は整数の度、速度は整数の度毎秒。制御側では rad 系に戻して使う | 実装済み |
| モーター停止 | `pup_motor_stop`, `pup_motor_brake`, `pup_motor_hold` | 惰性、ジョイント減衰での制動、現在角の保持を分ける。走行終了時は `brake`、アームの初期位置は `hold` を使う | 実装済み |
| カラー | `pup_color_sensor_get_device`, `pup_color_sensor_rgb`, `pup_color_sensor_reflection` | 下向きカメラから10ビット相当の RGB と整数の反射率（%）を求める。ライン追従の PID は反射率を入力にし、青マーカーは RGB から判定する | 実装済み |
| 距離・フォース | `pup_ultrasonic_sensor_get_device`, `pup_ultrasonic_sensor_distance`, `pup_force_sensor_get_device`, `pup_force_sensor_force`, `pup_force_sensor_touched` | 距離は mm、力は N。公開資料の日本語記述と同梱 Pybricks の `DISTL` 実装に基づき距離を mm に統一した。タッチ判定は仕様範囲の中点0.75 Nを暫定採用する | 実装済み |
| IMU | `hub_imu_init`, `hub_imu_get_acceleration`, `hub_imu_get_angular_velocity` | ハブ座標の mm/s² と °/s を返す。CSV では m/s² と rad/s に換算する | 実装済み |
| ASP3 時間 | `get_tim`, `dly_tsk` | 単位は µs。シミュレーション時刻を返し、待機は Webots 物理周期に切り上げる | 単一コントローラーで実装済み |
| その他の PUP API | `pup_motor_set_power`, `pup_motor_get_power`, `pup_color_sensor_color`, `pup_color_sensor_hsv` など | 出力デューティ、色分類や追加のセンサー設定は互換対象の拡張時に扱う | 未実装 |
| ASP3 タスク管理 | `tslp_tsk`, `act_tsk`, `slp_tsk`, `wup_tsk` など | 優先度、起床待ちキュー、マルチタスクの動作は今後の互換対象 | 未実装 |

仮想車体の標準ポートは右輪 A、左輪 B、アーム C、後部フォース D、カラー E、距離 F。既存のデバイス名 `side force` とCSV列名は維持している。`SpikePorts` で配線・正回転方向を設定する。動作確認は Webots 上で行った。実機で使用する際は、その競技ソフトウェアの配線、起動手順、物理センサーの反射率を確認する。

`--sensor-profile=spec` では周辺センサーの公称100 Hzとサンプル保持をモデル化する。SDKのハードウェア内部の設定と、APIで読める更新周期を区別する。 [センサー仕様近似モード](physics-parameters.md#センサー仕様近似モード)

[モーターの公開ヘッダー](https://spike-rt.github.io/spike-rt/en/html/motor_8h_source.html) · [カラーセンサー](https://spike-rt.github.io/spike-rt/ja/html/colorsensor_8h.html) · [超音波センサー](https://spike-rt.github.io/spike-rt/ja/html/group__UltrasonicSensor.html) · [IMU](https://spike-rt.github.io/spike-rt/en/html/imu_8h.html) · [TOPPERS/ASP3](https://www.toppers.jp/asp3-kernel.html)
