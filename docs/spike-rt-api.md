# SPIKE-RT API 互換対応表

初回は公開 API の調査のみ。ローカルの SPIKE-RT `904096dea0bc56e053a67902754880a4d636fc29` の宣言と、公開 C API リファレンスを確認した。互換対象の競技ソフトウェアを入手した段階で、そのビルドが実際に使う SPIKE-RT または RasPike-ART のリビジョンを固定する。 [SPIKE-RT C API](https://spike-rt.github.io/spike-rt/ja/html/modules.html) · [ETロボコンの RasPike-ART 用 SPIKE-RT](https://github.com/ETrobocon/spike-rt-RasPike-ART) · [libraspike-art の対応情報](https://github.com/ETrobocon/libraspike-art)

| 区分 | 確認した公開 API | 確認事項と実装時の検証内容 | 対応 |
| --- | --- | --- | --- |
| モーター初期化 | `pup_motor_get_device`, `pup_motor_setup` | PUP ポート取得、方向とカウントリセットの指定。無効なポートや初期化順序を対象版で確認する | 未実装 |
| モーター速度・角度 | `pup_motor_set_speed`, `pup_motor_get_speed`, `pup_motor_get_count`, `pup_motor_reset_count` | 角度は度、速度は度毎秒。Webots の rad 系から変換し、リセット、符号、丸めを検証する | 未実装 |
| モーター出力 | `pup_motor_set_power`, `pup_motor_get_power` | −100〜100 の出力指定。速度制御と区別し、電圧および負荷を変えて測定する | 未実装 |
| モーター停止 | `pup_motor_stop`, `pup_motor_brake`, `pup_motor_hold` | 惰性、制動、角度保持のそれぞれを検証する | 未実装 |
| カラー | `pup_color_sensor_get_device`, `pup_color_sensor_rgb`, `pup_color_sensor_reflection`, `pup_color_sensor_color`, `pup_color_sensor_hsv` | 生 RGB、反射率、表面または光源の選択、離散色と生 HSV を検証する | 未実装 |
| 距離 | `pup_ultrasonic_sensor_get_device`, `pup_ultrasonic_sensor_distance` | 調査版の日本語資料は mm、ローカルヘッダーの英語コメントは cm。対象版の既知距離で単位を確定し、計測範囲外と失敗の戻り値も確認する | 未実装 |
| IMU | `hub_imu_init`, `hub_imu_get_acceleration`, `hub_imu_get_angular_velocity` | 調査版では mm/s² と °/s。ハブ装着方向ごとの軸変換、初期化、静止時出力を検証する | 未実装 |
| ASP3 時間・タスク | `get_tim`, `dly_tsk`, `tslp_tsk`, `act_tsk`, `slp_tsk`, `wup_tsk` | `kernel.h` で確認。対象版の時刻単位、優先度、起床のキューイング、タイムアウト、エラー値、周期起動の動作をテストする | 未実装 |

[モーターの公開ヘッダー](https://spike-rt.github.io/spike-rt/en/html/motor_8h_source.html) · [カラーセンサー](https://spike-rt.github.io/spike-rt/ja/html/colorsensor_8h.html) · [超音波センサー](https://spike-rt.github.io/spike-rt/ja/html/group__UltrasonicSensor.html) · [IMU](https://spike-rt.github.io/spike-rt/en/html/imu_8h.html) · [TOPPERS/ASP3](https://www.toppers.jp/asp3-kernel.html)
