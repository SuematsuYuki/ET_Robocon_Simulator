# 物理パラメーター一覧

車輪径56 mmと部品構成は公開されたRe-HackSの試作機写真に基づく。取付座標、質量、慣性、路面特性は仮値。正式組立図や実測値で置き換えるときは、測定日、走行体構成、測定方法、単位、試行回数を記録する。 [Re-HackS公開資料](https://docs.etrobo.jp/rules/2026/20260213_presentation_tec.pdf#page=6)

| 設定（`protos/SpikeDrive.proto`） | 仮値 | 意味 |
| --- | --- | --- |
| `chassisSize` | 0.132 × 0.112 × 0.033 m | シャーシ下部の前後 × 左右 × 上下 |
| `chassisClearance` | 0.030 m | 水平な路面から車体箱の下面まで |
| `chassisMass` | 0.570 kg | タイヤ、支持部、フォースパッド、アームを除く車体の質量 |
| `centerOfMass` | (0.014, 0, 0.074) m | 車体原点からの重心オフセット |
| `inertiaMatrix` | 対角 (0.00140, 0.00240, 0.00215) kg·m²、非対角 0 | 車体剛体の慣性テンソル。質量、寸法や重心の更新時は併せて評価する |
| `wheelDiameter` / `wheelWidth` | 0.056 / 0.018 m | 直径は公開値、幅は仮値 |
| `trackWidth` | 0.144 m | 左右タイヤ中心間隔 |
| `wheelMass` | 0.030 kg | 片輪の質量。タイヤ慣性は Webots の形状計算で得る |
| `skidRadius` / `skidForwardOffset` / `skidMass` | 0.008 m / 0.068 m / 0.005 kg | 前方支持球の半径、中心の前後オフセット、質量 |
| `motorMaxTorque` | (0.16, 0.16) N·m | 左右輪のトルク上限 |
| `motorMaxVelocity` | (13, 13) rad/s | 左右輪の角速度上限。試作シーケンスは左右の小さい方で指令を制限する |
| `motorAcceleration` | (40, 40) rad/s² | 左右輪の Webots 速度制御での加速上限 |
| `hubPosition` | (−0.017, 0, 0.103) m | ハブと内蔵IMUの中心。Hubは横軸周りに −0.48 rad 傾けて取り付ける |
| `colorSensorPosition` / `distanceSensorPosition` | (0.082, 0, 0.024) / (−0.031, 0, 0.164) m | 床を向くカメラと前方を向くソナーの位置 |
| `forceSensorPosition` | (−0.022, −0.068, 0.084) m | 右側面フォースパッドの位置。パッド質量は 0.006 kg |
| `armPivot` / `armMass` / `armMaxTorque` | (0.059, 0, 0.046) m / 0.036 kg / 0.10 N·m | アーム軸、可動部の質量、モーター上限。角度可動域は −0.65〜0.25 rad |
| `tireMaterial` / `skidMaterial` / `chassisMaterial` | `tire` / `skid` / `chassis` | ワールド内の接触材名 |

`worlds/validation.wbt` の `DEF SPIKE SpikeDrive` でフィールドを上書きできる。タイヤ変更時はトレッド、箱の幅と高さ、重心、支持球の位置を確認する。タイヤ半径とトレッドはオドメトリにも反映される。

センサー出力のうち、距離と側面フォースは現段階で理想的な線形の応答表を使う。カラーの輝度は撮像結果からの近似。実機の応答曲線、ノイズ、フォースパッドの押し込み特性は実測して補正する。デフォルト全質量は 0.677 kg。

| 設定場所 | 仮値 | 意味 |
| --- | --- | --- |
| `WorldInfo.basicTimeStep` | 8 ms | 物理、制御、エンコーダー更新、CSV の周期 |
| `WorldInfo.randomSeed` | 2027 | Webots の乱数シード |
| `WorldInfo.optimalThreadCount` | 1 | 物理計算の並列数 |
| `ContactProperties` | タイヤ 0.85、支持部 0.06、シャーシ 0.45 | `course` とのクーロン摩擦係数 |
| `ContactProperties` | タイヤ `forceDependentSlip` 0.001、3 組の `bounce` 0 | 荷重依存の滑りと反発の調整値 |
| `COURSE` / `TEST_STEP` | 2.60 × 1.80 m / 0.008 m | 路面寸法と段差の高さ。黒線幅は 0.025 m |
| `WebotsWheel::setVelocity` | 0.06 N·m·s | 停止中のジョイント減衰。停止時には同時に速度指令を 0 にする |

[Webots Physics](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/physics.md) · [ContactProperties](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/contactproperties.md) · [Brake](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/brake.md)
