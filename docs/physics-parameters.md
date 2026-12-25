# 物理パラメーター一覧

車輪寸法と回転中心、取り付け位置の基準は `ReHackS.blend` のCAD形状から求めた。質量、慣性、トルク・加速上限、当たり判定の寸法、路面特性は仮値。実測値で置き換えるときは、測定日、走行体構成、単位、試行回数を記録する。 [BlenderからWebotsへの変換手順](rehacks-mesh.md)

| 設定（`protos/SpikeDrive.proto`） | 設定値 | 意味 |
| --- | --- | --- |
| `chassisSize` | 0.116 × 0.090 × 0.036 m | シャーシ下部の衝突箱。前後 × 左右 × 上下 |
| `chassisClearance` | 0.029 m | CAD基準面から車体の衝突箱の下面まで |
| `chassisMass` | 0.570 kg | タイヤ、支持部、フォースパッド、アームを除く車体の質量 |
| `centerOfMass` | (−0.025, 0, 0.074) m | 車体原点からの重心オフセット。後部支持の接地を考慮した仮値 |
| `inertiaMatrix` | 対角 (0.00140, 0.00240, 0.00215) kg·m²、非対角 0 | 車体剛体の慣性テンソル。質量、寸法や重心の更新時は併せて評価する |
| `wheelDiameter` / `wheelWidth` | 0.056 / 0.014 m | 公式CADのタイヤ径と幅 |
| `trackWidth` | 0.112 m | 公式CADの左右タイヤ中心間隔 |
| `wheelMass` | 0.030 kg | 片輪の質量。タイヤ慣性は Webots の形状計算で得る |
| `casterCenter` / `casterRadius` / `casterMass` | (−0.0864, 0, 0.0128) m / 0.0096 m / 0.005 kg | 後部支持球の中心と半径はCAD値、質量は仮値 |
| `motorMaxTorque` | (0.16, 0.16) N·m | 左右輪のトルク上限 |
| `motorMaxVelocity` | (13, 13) rad/s | 左右輪の角速度上限。試作シーケンスは左右の小さい方で指令を制限する |
| `motorAcceleration` | (40, 40) rad/s² | 左右輪の Webots 速度制御での加速上限 |
| `hubPosition` | (−0.0176, 0, 0.0848) m | ハブのCAD基準点。内蔵IMUに横軸周り −0.6435 rad の取り付け角を適用 |
| `colorSensorPosition` / `distanceSensorPosition` | (0.040, 0, 0.0077) / (0.0215, 0, 0.148) m | アーム中立時のカラーの光学原点と、距離センサーの発射原点。CADの表面近傍から発射する |
| `forceSensorPosition` | (−0.0864, 0, 0.104) m | 後部フォースパッドの位置。パッド質量0.006 kgは仮値 |
| `armPivot` / `armMass` / `armMaxTorque` | (0.032, 0, 0.052) m / 0.036 kg / 0.10 N·m | アーム軸はCAD値。可動部の質量、トルクと角度可動域（−0.65〜0.25 rad）は仮値 |
| `tireMaterial` / `casterMaterial` / `chassisMaterial` | `tire` / `skid` / `chassis` | ワールド内の接触材名 |

`worlds/validation.wbt` の `DEF SPIKE SpikeDrive` でフィールドを上書きできる。タイヤ変更時はトレッド、箱の幅と高さ、重心、支持球の位置を確認する。タイヤ半径とトレッドはオドメトリにも反映される。

センサー出力のうち、距離と後部フォースは現段階で理想的な線形の応答表を使う。カラーの輝度は撮像結果からの近似。実機の応答曲線、ノイズ、フォースパッドの押し込み特性は実測して補正する。デフォルト全質量は 0.677 kg。

## バッテリー近似モデル

`SpikeDrive.batteryPercent` は開始時の残量。既定値は100%。通常起動と自動試験では `--battery-percent` で0〜100%を指定する。正の残量では `0.70 + 0.30 × 残量[%] / 100` を左右輪とアームの最大トルク・最大回転速度に掛ける。例えば残量30%では上限が満充電時の79%になる。0%ではモーターの駆動トルクを0にする。

係数は実測前の仮値で、短い走行の開始残量による出力差を調べるためのモデル。試行内は残量を固定する。放電による残量推移や負荷に応じた電圧降下には、電圧・電流・回転速度の実機測定に基づくモデルが必要になる。試行ごとの設定値は自動試験の `trials.csv` に記録される。 [Webots Motor](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/motor.md)

## センサー仕様近似モード

通常起動は従来の理想寄り設定。`--sensor-profile=spec` は一時ワールドで `sensorSpecifications TRUE` と物理刻み2 msを選ぶ。制御周期は8 ms、カラー・距離・フォース・エンコーダーは10 msで更新し、APIで再取得しても次の測定までは同じ出力を返す。IMUは物理刻みの2 msで近似する。周期と応答パラメーターは `compatibility/spike_rt/sensor_model.hpp`、幾何形状やセンサーの設定は `protos/SpikeDrive.proto` にある。 [センサー・モーター仕様調査](etrobo-sensor-specifications.md)

| 項目 | 近似モードで反映 | 実測または追加実装が必要な項目 |
| --- | --- | --- |
| IMUとHub | Hub外形88 × 56 × 32 mm。ローカルSDKのレンジを基に ±8 g と ±2000 °/s、分解能0.244 mgと0.070 °/sを適用する。 | 実機でのIC・軸の確認、SDKのフィルターや温度補正、実効更新周期、Hub質量の分離 |
| カラー | CADで確認した取り付け位置と100 Hz、RGBと反射率の既存SPIKE-RT API。 | メーカーの推奨読み取り距離16 mmとの関係、実機の測色スポットと反射特性、4000 Kの照明モデル、周囲光・HSV・LED API |
| 超音波 | 詳細技術仕様の通常測距50〜2000 mm、1 mm刻み、前方±35°の複数レイ。範囲外のシミュレーター出力は2000 mm。 | 実機の無反応コード、±20 mmの精度の再現、距離に依存する検出角、高速測距モード |
| フォース | 力2.5〜10 N、0.1 N刻み、10 N飽和。2.5 N未満の力出力は0 Nとし、タッチは別に0.75 Nを暫定閾値とする。 | パッドの変位応答、力の精度±0.65 Nの再現、ピーク検出モード |
| エンコーダー | 10 msごとの更新、APIからは整数の度。 | ギアの遊び、角度精度と実効周期の実測 |
| モーター | 現行の速度・トルクの上限値を車体PROTOで調整できる。 | 搭載モーター型番、トルク対速度・電圧・電流の関係。45602のストール仕様は走行トルクに流用しない。 |

ローカルSDKの `prime_hub_spike-rt` は LSM6DS3TR-C ドライバーを参照し、内部の公称データレートを833 Hzに設定している。これはWebotsの2 ms更新や実機のAPI読み出し周期とは別の層の値。距離の通常範囲には商品紹介の最短値より詳細技術仕様を採用した。 [SPIKE-RT RasPike-ART 公開ソース](https://github.com/ETrobocon/spike-rt-RasPike-ART) · [LEGO距離センサー詳細仕様](https://assets.education.lego.com/v3/assets/blt293eea581807678a/blt64c2b9534cf10f68/5f8801b8bc43790f5c4389ea/techspecs_technicdistancesensor.pdf)

近似モードのノイズとバイアスはコードの `sensorParameters` で設定できる。標準設定ではいずれもゼロで、乱数シードは2027。メーカーの許容誤差をノイズの標準偏差に置き換えない。CSV にはモデル適用前の `raw_*`、SPIKE-RT経由の模擬計測値、デバイス更新時刻を分けて記録する。`raw_*` は仮想環境から得た信号で、実機の参照測定結果は別途取得する。

| 設定場所 | 仮値 | 意味 |
| --- | --- | --- |
| `WorldInfo.basicTimeStep` | 8 ms | 物理、制御、エンコーダー更新、CSV の周期 |
| `WorldInfo.randomSeed` | 2027 | Webots の乱数シード |
| `WorldInfo.optimalThreadCount` | 1 | 物理計算の並列数 |
| `ContactProperties` | タイヤ 0.85、支持部 0.06、シャーシ 0.45 | `course` とのクーロン摩擦係数 |
| `ContactProperties` | タイヤ `forceDependentSlip` 0.001、3 組の `bounce` 0 | 荷重依存の滑りと反発の調整値 |
| `COURSE` / `TEST_STEP` | 2.60 × 1.80 m / 0.008 m | 路面寸法と段差の高さ。黒線幅は 0.025 m |
| `WebotsWheel::setVelocity` | 0.06 N·m·s | 停止中のジョイント減衰。停止時には同時に速度指令を 0 にする |

## 2026年L/Rコース

`worlds/basic_2026.wbt` の路面には、公開発表資料の添付図と同じ画像を使用する。画像を Webots のテクスチャ用に 2048 × 1024 ピクセルへ再サンプリングし、路面上の比率は元画像（1052 × 712 ピクセル）の比率に合わせる。黒線、色マーカー、円、QRコードは撮像できる平面上の印刷で、衝突面は単一の平らなマットとして扱う。 [ETロボコン2026 開催発表会資料](https://docs.etrobo.jp/rules/2026/20260213_presentation_tec.pdf#page=10)

| 2026年の販売コース | 横幅 | 奥行き |
| --- | --- | --- |
| レプリカ全体 | 約 6,630 mm | 約 4,860 mm |
| レプリカ片側 | 約 3,365 mm | 約 4,260 mm |
| サンプルコース | 約 1,440 mm | 約 1,440 mm |

全体と片側のレプリカ寸法にはのりしろを含む。`BasicCourse2026.size` は全体レプリカの寸法を採用し、衝突面を **6.630 × 4.860 m** に設定する。公開コース図は元の縦横比を保ち、マット中央に収める。現在の設定で画像領域は約 **6.630 × 4.487 m**。印刷範囲と余白の配分はシミュレーターでの仮定で、区間の厳密な寸法には本番配布データが必要になる。L/Rの切り替えは全体レプリカ上のスタート位置を選ぶ。 [2026年開催発表会の販売コース寸法](https://docs.etrobo.jp/information/2026/et2026_presentation_announcement.pdf#page=9) · [2026年競技規約 §5.2](https://docs.etrobo.jp/rules/2026/ETRC2026_rules_basic_applied_1.0.2.pdf#page=14)

[Webots Physics](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/physics.md) · [ContactProperties](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/contactproperties.md) · [Brake](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/brake.md)
