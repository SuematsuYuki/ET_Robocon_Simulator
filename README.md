# ET_Robocon_Simulator

ETロボコン2027向けに、実機が手元にない状態で競技用 C++ ソフトウェアを開発・検証するための Webots プロジェクトです。

初回試作では、SPIKE Prime を想定した差動二輪車が仮コース上で、エンコーダーを使って **0.40 m 直進 → 停止 → 0.22 m 後退 → 停止 → 左に 90° 旋回 → 停止**を実行します。Webots の物理計算による座標とエンコーダーによる推定座標を CSV で比較できます。物理パラメーターはすべて仮値です。

## WSL2 で起動する

この作業環境では試作版はビルド済みです。Windows Terminal で **Ubuntu（WSL2）** を開き、次の2行を実行してください。

```bash
cd ~/ET_Robocon_Simulator
bash ./run-simulator.sh
```

Webots が開くと、ロボットは自動で直進、後退、左旋回を行い、約7秒で停止します。

このコマンドは `validation.wbt` の一時コピーを開きます。Webots で保存するとその時点のカメラと車体の姿勢が一時コピーに記録され、次回起動時は `validation.wbt` の設定から始まります。コースそのものを編集するときは `worlds/validation.wbt` を直接開いてください。

### 初回ビルド・再ビルド

新しくクローンした場合や C++ コードを変更した場合は、リポジトリのルートで次のコマンドを実行します。`WEBOTS_HOME` には Webots の `include/controller` を含むインストール先を指定します。

```bash
/usr/bin/cmake -S . -B build -DWEBOTS_HOME=/usr/local/webots
/usr/bin/cmake --build build --parallel
```

Ubuntu 24.04.4、Webots Linux 版 R2027a、GCC 13.3、CMake 3.28.3、WSLg で確認しました。VS Code で作業する場合は WSL 側で `code .` を実行します。 [Webots のインストール資料](https://www.cyberbotics.com/doc/guide/installation-procedure) · [WSLg](https://github.com/microsoft/wslg)

GUI の表示が不要な場合は WSLg のセッションで次のコマンドを実行します。走行完了時に Webots は自動で終了します。

```bash
ET_SIM_QUIT=1 webots --batch --mode=fast --no-rendering --minimize --stdout --stderr worlds/validation.wbt
```

実行結果は `logs/basic_drive.csv` に保存され、再実行すると上書きされます。別に保存する場合は絶対パスを `ET_SIM_LOG` に指定します。表計算ソフトでは `true_x_m` と `true_y_m`、または `odom_x_m` と `odom_y_m` を XY 散布図にすると走行軌跡を確認できます。重ね合わせの座標変換は[実機測定・補正手順](docs/calibration.md)を参照してください。

車体のデフォルト値は `protos/SpikeDrive.proto`、路面と乱数シードは `worlds/validation.wbt`、基本走行の目標値は `controllers/common/drive.cpp` にあります。[物理パラメーター一覧](docs/physics-parameters.md)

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
