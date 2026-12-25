# 自動走行試験

対象は2026年参考コースのSTARTから最初の青マーカーまでのライントレース。Ubuntu（WSL2）のLinux版WebotsとC++コントローラーを使う。Python 3の標準ライブラリで実行し、Webotsが使うWSLgなどの表示環境が必要。走行画面を省いて高速実行する。

```bash
cd ~/ET_Robocon_Simulator
/usr/bin/cmake --build build --parallel
python3 tools/run-trials.py --trials 20 --seed 2027
```

試行数は `--trials`、コースは `--side L`、`--side R`、`--side both` で指定する。両側を選ぶとL/Rを交互に走る。センサー仕様近似が既定で、`--profile ideal` で理想寄りの設定を選べる。`--nominal` で摩擦やセンサーへのばらつきの注入を省き、変更前の動作を確認できる。`--sim-timeout` はシミュレーション秒、`--wall-timeout` はWebots起動からの実時間秒。

## 試行と判定

バッチ用のPythonスクリプトがシードで条件を生成し、試行ごとにワールドとWebotsを新しく起動する。プロセス境界でC++のPID・フィルター・オドメトリ、モーターの初期状態、センサーの保持値と乱数を初期化する。別のPython Supervisorが開始時に物理状態をリセットし、順番に3つの通過点を通ったか、青マーカーの座標内で車体が停止したかを判定する。C++側はセンサー値で走行を判断し、Supervisorに終端状態を通知する。 [Webots Supervisor API](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/supervisor.md)

| 変数 | 初期の一様分布 |
| --- | --- |
| タイヤと路面の摩擦係数 | 0.70〜1.00 |
| カラーセンサーの明るさノイズ | 標準偏差0〜2パーセントポイントを試行ごとに選び、各測定に正規分布の共通RGBオフセットを加える |
| 左右の各モーターの最大トルク | 基準0.16 N·mの±12%、左右独立 |
| 左右の各モーターの最大回転速度 | 基準13 rad/sの±8%、左右独立 |
| 初期位置と向き | コースに沿って±10 mm、横方向±6 mm、ヨー角±0.05 rad |

試行条件は仮値。乱数シード、条件、ワールドとバイナリを記録する。同じWebots・実行環境・モデルでの再現試験を想定している。Supervisorの制限時刻を過ぎると試行を終了し、外部の監視は実時間制限でその試行のWebotsと子プロセスを停止する。完走、黒線の見失い、誤マーカー、コース外、時間切れ、異常終了などを個別に集計する。途中で中断しても、完了済みの試行は `trials.csv` に残る。

## バッテリー残量をそろえて比較する

`--battery-percent` で試行開始時の残量を指定する。省略時は100%で、指定値は一括試験中の全試行に適用する。残量条件だけを比較するときは試行数、シード、コース側、ゲインをそろえ、出力先を分ける。

```bash
python3 tools/run-trials.py --trials 20 --seed 2027 --battery-percent 100 --output logs/battery-100
python3 tools/run-trials.py --trials 20 --seed 2027 --battery-percent 30 --output logs/battery-30
```

## PID探索

```bash
python3 tools/run-trials.py --trials 12 --seed 2027 \
  --kp 2.0,2.25,2.5 --ki 0.35,0.45,0.55 --kd 0.035 --validation-trials 12
```

指定した全組み合わせを同じ試行条件で比較する。指定を省いたゲインはC++側の既定値を使う。完走率が高い候補を優先し、同率なら完走時間の中央値で選ぶ。複数候補の探索後は最良候補を別の乱数条件で再試験する。別条件での試行は既定5件で、`--validation-trials` で変更できる。探索側の完走率が高くても、採用時は別条件の成績と失敗原因を合わせて評価する。

現在のコントローラーは旋回を優先して外輪の上限から前進速度を求める。速度配分の変更前に探索したPID値を使う場合は、同じ条件で新しい既定値 `2.25 / 0.45 / 0.035` と比較する。

## ソースコード変更前後の比較

変更前の状態で本機能に対応するコントローラーをビルドし、保存する。変更後に再ビルドし、保存した実行ファイルを渡す。同じコース、摩擦、モーター、ノイズ、初期姿勢で前後を比較する。

```bash
# 変更前のビルド後に保存
cp controllers/basic_drive/basic_drive build/basic_drive-before

# ソース変更後に再ビルドして比較
/usr/bin/cmake --build build --parallel
python3 tools/run-trials.py --trials 30 --seed 2027 --baseline-controller build/basic_drive-before
```

純粋にコード差を比較する場合はPID探索を同時に行わず、必要なら前後に共通のPIDゲインを1組指定する。複数ゲインを探索した場合、比較は選定ゲインを使う新しいバイナリと、既定ゲインを使う変更前バイナリの間で行われる。

## 出力

既定の出力先は `logs/trials-日時/`。`--output` で新規ディレクトリを指定できる。

| ファイル | 内容 |
| --- | --- |
| `experiment.json` | シード、試行条件、PID候補と選定結果、バイナリとワールドのチェックサム |
| `trials.csv` | 試行ごとの条件、終了理由、走行時間、実時間、個別ログへのパス |
| `summary.csv` | 完走率、Wilsonの95%区間、完走時間の中央値と90パーセンタイル、失敗理由別の件数 |
| `summary.svg` | ブラウザーで開ける完走率と中央値のグラフ |
| `comparison.csv` | 前後比較を選んだ場合の試行ごとの結果と、双方が完走した場合のタイム差 |
| 試行番号のディレクトリ | `drive.csv`、`webots.log`、Supervisorが終了を判定した場合の `supervisor.json` |

少数の試行は接続と動作確認に使い、ゲインの採用には別条件での走行数を増やす。完走率を評価する際は、走行の失敗と、Webotsの起動・コントローラー異常による試験基盤の失敗を区別する。実機ログが取れたら、仮のばらつき幅を実測に合わせると試験の結果を判断しやすくなる。
