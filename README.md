# ET_Robocon_Simulator

ETロボコン2027向けに、実機が手元にない状態で競技用 C++ ソフトウェアを開発・検証するための Webots プロジェクトです。

走行体は、公式LDrawデータを取り込んだ `ReHackS.blend` を基にしています。車体、左右輪、アーム、後部フレームと支持球は別メッシュです。CADから確認した車輪径は56 mm、トレッドは112 mmです。カラーセンサーはCADの組み付けどおりアームに連動します。質量や重心、慣性などは仮値です。 [BlenderからWebotsへの変換手順](docs/rehacks-mesh.md)

既定のワールドには、提示された2026年ベーシック・アプライド共通のL/Rコース図を使っています。スタート直線で、エンコーダーによる **0.40 m 直進 → 停止 → 0.22 m 後退 → 停止 → 左に 90° 旋回 → 停止**のデモを実行します。CSV で Webots の真値とオドメトリを比較し、センサー出力とアーム角度を確認できます。 [ETロボコン2026 開催発表会のコース全体図](https://docs.etrobo.jp/rules/2026/20260213_presentation_tec.pdf#page=10)

## WSL2 で起動する

この作業環境では試作版はビルド済みです。Windows Terminal で **Ubuntu（WSL2）** を開き、次の2行を実行してください。

```bash
cd ~/ET_Robocon_Simulator
bash ./run-simulator.sh
```

Webots が開くと、ロボットはL側のスタート付近から自動で直進、後退、左旋回を行い、約7秒で停止します。R側へ切り替えるには `bash ./run-simulator.sh --right`、従来の障害物と段差のある検証用コースを開くには `bash ./run-simulator.sh --practice` を実行します。

標準では公式モデルを軽量化した外観で起動します。外観を細部まで確認するには `bash ./run-simulator.sh --detailed-visual` を使います。詳細版は読み込みと描画に時間がかかります。

WSLg版の起動スクリプトは Qt の `QT_SCALE_FACTOR=1.5` を設定し、メニュー、ツールバー、文字を含む Webots 全体を150%で表示します。この WSL ユーザーの `webots` コマンドとアプリメニューにも同じ設定を入れています。既に開いているウィンドウを閉じ、新しく起動すると反映されます。 [Qt High DPI](https://doc.qt.io/qt-6/highdpi.html)

このコマンドはワールドの一時コピーを開きます。Webots で保存するとその時点のカメラと車体の姿勢が一時コピーに記録され、次回起動時は元の設定から始まります。競技参考コースの設定を編集するときは `worlds/basic_2026.wbt` を直接開いてください。

### Windows版Webotsで滑らかに表示する

WSLgの3D表示がカクつく場合は、Ubuntuターミナルから `--windows` を付けて起動します。Windows版Webots R2027aと同梱のGCCを使い、同じC++コントローラーをWindows用にビルドしてから実行します。次の例はL側のセンサー仕様近似モードです。

```bash
cd ~/ET_Robocon_Simulator
bash ./run-simulator.sh --windows --line-trace --sensor-profile=spec
```

R側は `--right` を追加します。Windows版は100%で表示し、3D画面の更新上限は60 FPSです。標準では軽量版を読み込みます。Blenderから書き出した軽量化前のメッシュを使う場合は、`--detailed-visual` を追加します。

```bash
bash ./run-simulator.sh --windows --detailed-visual --line-trace --sensor-profile=spec
```

`--windows` を省略するとWSLg上のLinux版で起動します。Windows版を標準の場所と別のディレクトリにインストールしている場合は、そのWSL上のパスを `ET_SIM_WINDOWS_WEBOTS_HOME` に指定してください。 [描画速度の計測結果](docs/test-specification.md#描画負荷の確認)

### 開始時のバッテリー残量

`--battery-percent` に0〜100の値を指定できます。省略時は100%です。次はWindows版で残量30%からライントレースする例です。

```bash
bash ./run-simulator.sh --windows --line-trace --sensor-profile=spec --battery-percent 30
```

自動走行試験でも `python3 tools/run-trials.py --trials 10 --seed 2027 --battery-percent 30` と指定できます。残量は走行中は固定で、モーターの最大トルクと最大回転速度に仮の出力係数を適用します。 [バッテリー近似モデル](docs/physics-parameters.md#バッテリー近似モデル)

### ライントレース

```bash
bash ./run-simulator.sh --line-trace           # L側
bash ./run-simulator.sh --line-trace --right   # R側
```

START付近で黒線の左縁を検出し、SPIKE-RTの `pup_color_sensor_reflection` で得る反射率を使ってPID制御で追従します。最初の青いラインマーカーでブレーキをかけます。追従中に白地の検知が続いた場合や時間上限に達した場合も停止します。

描画が重く、走行結果をCSVで確認する場合は、次のコマンドで3D画面の描画を省略できます。カラーセンサーとライントレースは動作し、青マーカーで停止すると自動で終了します。

```bash
ET_SIM_QUIT=1 bash ./run-simulator.sh --line-trace --batch --mode=fast --no-rendering --minimize
```

Webots下部の **Console** には、走行中に約1シミュレーション秒ごとと区間の切り替わりに、輝度、制御偏差、旋回指令、エンコーダーから推定した前進速度、左右輪の指令・実測速度を表示します。非表示の場合は **Tools → New Console** で開けます。 [Webots Console](https://www.cyberbotics.com/doc/guide/the-console)

走行ログは `logs/line_trace.csv` に出力します。`line_brightness_pct` は制御に使った反射率、`line_error` は目標反射率との差を正規化した値、`line_steering_rad_s` は車体の旋回角速度指令です。既定のPIDゲインは `controllers/common/line_trace.hpp`、反射率の目標、速度配分、停止条件は `controllers/common/line_trace.cpp` で調整できます。変更後はC++を再ビルドしてください。

直線はモーターの回転速度上限まで使います。カーブではPIDが求めた旋回量を優先し、外輪が速度上限を超えない範囲で前進速度を決めます。タイヤ径56 mm・回転上限13 rad/s・満充電の設定で、直線の理論上限は約0.364 m/sです。左右輪の目標速度は整数の度毎秒に丸めて `pup_motor_set_speed` に渡します。 [SPIKE-RT モーター API](https://spike-rt.github.io/spike-rt/en/html/motor_8h_source.html)

### センサー仕様近似モード

Windows Terminalで **Ubuntu（WSL2）** を開き、プロジェクトのディレクトリに移動します。

```bash
cd ~/ET_Robocon_Simulator
```

ライントレースにセンサー仕様の近似を適用するには `--sensor-profile=spec` を付けます。

```bash
bash ./run-simulator.sh --line-trace --sensor-profile=spec          # L側
bash ./run-simulator.sh --line-trace --sensor-profile=spec --right  # R側
```

3D画面の描画を省いて、L側の走行結果をCSVで確認する場合は次を実行します。走行が終わると自動で終了します。R側を走らせる場合は `--right` を `--batch` の前に追加してください。

```bash
ET_SIM_QUIT=1 bash ./run-simulator.sh --line-trace --sensor-profile=spec \
  --batch --mode=fast --no-rendering --minimize
```

基本走行デモにも `bash ./run-simulator.sh --sensor-profile=spec` で適用できます。既定のプロファイルは `ideal` です。

近似モードでは物理刻み2 ms、制御周期8 ms、カラー・距離・フォース・エンコーダーの測定周期10 msを使います。センサーは測定値を次の更新まで保持し、距離やフォースには測定範囲と分解能を適用します。 [仕様との対応と設定場所](docs/physics-parameters.md#センサー仕様近似モード)

ライントレースのログは `logs/line_trace.csv` に保存されます。`raw_*` は近似モデル適用前のWebotsセンサー値、`true_*` はSupervisorによる車体姿勢の真値です。

### 初回ビルド・再ビルド

新しくクローンした場合や C++ コードを変更した場合は、リポジトリのルートで次のコマンドを実行します。`WEBOTS_HOME` には Webots の `include/controller` を含むインストール先を指定します。

```bash
/usr/bin/cmake -S . -B build -DWEBOTS_HOME=/usr/local/webots
/usr/bin/cmake --build build --parallel
```

基本走行とライントレースは SPIKE-RT の公開ヘッダーを使います。既定の参照先は `~/etrobo/spike-rt` です。別の場所を使う場合はサブモジュールを含むソースツリーを `-DSPIKE_RT_ROOT=/path/to/spike-rt` で指定してください。走行コードは SPIKE-RT のモーター・センサーAPIと TOPPERS の時刻・待機APIを呼び、Webots 側は仮想ドライバーで応答します。 [SPIKE-RT API 互換対応表](docs/spike-rt-api.md)

Ubuntu 24.04.4、Webots Linux 版 R2027a、GCC 13.3、CMake 3.28.3、WSLg で確認しました。VS Code で作業する場合は WSL 側で `code .` を実行します。 [Webots のインストール資料](https://www.cyberbotics.com/doc/guide/installation-procedure) · [WSLg](https://github.com/microsoft/wslg)

GUI の表示が不要な場合は WSLg のセッションで次のコマンドを実行します。走行完了時に Webots は自動で終了します。

```bash
ET_SIM_QUIT=1 bash ./run-simulator.sh --batch --mode=fast --no-rendering --minimize --stdout --stderr
```

実行結果は `logs/basic_drive.csv` に保存され、再実行すると上書きされます。別に保存する場合は絶対パスを `ET_SIM_LOG` に指定します。表計算ソフトでは `true_x_m` と `true_y_m`、または `odom_x_m` と `odom_y_m` を XY 散布図にすると走行軌跡を確認できます。重ね合わせの座標変換は[実機測定・補正手順](docs/calibration.md)を参照してください。

車体は `protos/SpikeDrive.proto`、コース寸法は `protos/BasicCourse2026.proto`、摩擦と乱数シードは `worlds/basic_2026.wbt`、基本走行の目標値は `controllers/common/drive.cpp` にあります。マット全体は2026年レプリカの公表寸法 **6.630 × 4.860 m**（のりしろを含む）です。公開コース図は縦横比を保ってマットの中央に配置しています。 [物理パラメーター一覧](docs/physics-parameters.md)

`ground_r`、`ground_g`、`ground_b` は SPIKE-RT 互換 API の10ビット相当のRGBを8ビット表示に換算した値です。仮想カラーセンサーは基本走行では中央画素、ライン追従では視野の平均を使います。`ground_brightness_pct` は RGB から求めた表示用の輝度です。CSV には前方距離、Hub軸での角速度と加速度、側面フォース、アームエンコーダー角も出力します。アームは `pup_motor_hold` で初期位置に保ちます。

## 自動走行試験

Ubuntu（WSL2）でLinux版WebotsとC++コントローラーを用意し、次を実行します。L/Rを交互に走らせ、最初の青マーカーまでの完走率・時間・失敗原因を集計します。画面の描画を省き、センサー仕様近似モードを既定で使用します。

```bash
cd ~/ET_Robocon_Simulator
/usr/bin/cmake --build build --parallel
python3 tools/run-trials.py --trials 20 --seed 2027
```

PIDを探索するには `--kp 2.0,2.25,2.5 --ki 0.35,0.45,0.55 --kd 0.035` のように候補を指定します。結果は `logs/trials-日時/` にCSVとSVGで保存します。 [PID探索・ソース変更前後の比較手順](docs/automated-trials.md)

## 自動テスト

```bash
/usr/bin/ctest --test-dir build --output-on-failure
/usr/bin/cmake -S . -B build -DWEBOTS_HOME=/usr/local/webots -DET_TEST_WEBOTS=ON
/usr/bin/ctest --test-dir build -V
```

Webots 統合試験には Python 3 と WSLg などのディスプレイ環境が必要です。Webots がない環境では `-DET_BUILD_WEBOTS=OFF` を指定した別のビルドディレクトリで、C++ の単体テストを実行できます。最新の確認結果と許容差は[テスト仕様書](docs/test-specification.md)を参照してください。

## 開発資料

- [要求仕様書](docs/requirements.md)
- [アーキテクチャ設計書](docs/architecture.md)
- [開発計画書](docs/development-plan.md)
- [ディレクトリ構成](docs/directory-structure.md)
- [環境調査](docs/environment.md)
- [物理パラメーター一覧](docs/physics-parameters.md)
- [SPIKE-RT API 互換対応表](docs/spike-rt-api.md)
- [実機測定・補正手順](docs/calibration.md)
- [テスト仕様書](docs/test-specification.md)
