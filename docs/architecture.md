# アーキテクチャ設計書

```mermaid
flowchart LR
    App[基本走行とライン追従] --> Control[差動二輪制御とオドメトリ]
    Control -->|左右輪角速度| API[SPIKE-RT の公開 API]
    API --> Adapter[Webots 仮想ドライバー]
    Adapter -->|ジョイント指令| Physics[車体 PROTO と ODE]
    Physics -->|車輪角度| Adapter
    Adapter -->|車輪角度・センサー値| API
    API --> Control
    Control --> Logger[CSV]
    Physics -->|Supervisor の座標・姿勢| Logger
    Logger --> Analysis[走行試験・実機データ比較]
```

## 実装の境界

- 車体 PROTO は寸法、質量、接触材、ジョイントを所有する。直径とトレッドを `Robot.customData` でコントローラーへ渡し、物理モデルとオドメトリの初期値をそろえる。路面との材料ペアはワールドで定義する。
- C++ の走行制御は左右車輪角度と時間を入力とし、左右車輪の速度指令を返す。Webots の依存関係はアダプター側に持つ。制御入力に Supervisor の真値を使わず、オドメトリは初期原点から積分する。
- ワールドは ENU を採用する。地面は XY 平面、Z は上。車体の +X が前、+Y が左。+Z 周りの反時計回りを正とする。モデルと C++ の内部単位は m、kg、s、rad。
- Webots の同期ステップごとに、前ステップの結果を取得し、オドメトリを更新して CSV に記録する。次の区間と指令を決定して次ステップへ進む。CSV の区間名・指令は各行の観測に至った区間のものとする。

## 物理モデルの実現可能性

| 項目 | 方針 |
| --- | --- |
| 剛体・慣性・衝突 | `Solid` の衝突形状と `Physics` の質量・重心・慣性テンソルを使う。タイヤと凹凸の相互作用はジオメトリを使って実機データと比較する。 |
| トルク・回転速度・制動 | `RotationalMotor` の上限と加速制限、`Brake` のジョイント減衰を使う。左右差、指令遅延、逆起電力を含むトルク速度特性、電圧低下は負荷試験に基づくモデルをドライバーに追加する。 |
| 摩擦・滑り | `ContactProperties` で材料ペア、クーロン摩擦、荷重依存のすべりを設定できる。静止・動摩擦の個別係数や速度依存性は標準の単一係数で表現できないため、測定結果から追加モデルの要否を判断する。 |
| センサー | 車輪は `PositionSensor`。IMU は `Gyro` と `Accelerometer`、距離は `DistanceSensor`、色は下向きの `Camera` またはコース反射率のサンプリングを候補にする。色の観測方式は照明、視野、取り付け高さへの依存性を比較して選ぶ。 |
| 測定誤差・再現性 | Webots の乱数シードを固定する。追加センサーは、周期ごとのサンプル保持、時刻付き遅延キュー、バイアス・分解能・ノイズを共通の計測モデルで扱う。実機データにノイズ分布とバイアスの根拠を持たせる。 |

[Webots Physics](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/physics.md) · [Motor](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/motor.md) · [ContactProperties](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/contactproperties.md) · [WorldInfo](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/worldinfo.md)

## SPIKE-RT の統合方針

競技アプリは同じ公開ヘッダーでビルドし、リンク先を実機とホストで切り替える。ホスト側の C リンケージは既存のポート ID、型、符号、単位、エラー契約を保持する。モーターとセンサーの仮想バックエンドに Webots 操作を集約する。シミュレーション時間をタスク管理の時間源とし、ステップの呼び出しは一か所で行う。待機・起床・タイムアウト・優先度の順序は対象 ASP3 ヘッダーと実機トレースで確認する。候補 API と版差は[互換対応表](spike-rt-api.md)に記載する。
