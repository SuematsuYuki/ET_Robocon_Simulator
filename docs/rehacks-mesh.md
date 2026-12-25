# Re-HackS の公式モデルを Webots に変換する

入力は `ReHackS.blend`。ブレンドファイル内のLDrawの親子関係を使い、評価後のメッシュをBlenderのPython APIで読み取る。出力はWebotsの `CadShape` が読み込める Wavefront OBJ と MTL。面ごとのLDrawパレット色と評価済み法線を保存する。Blender独自のシェーダーノードは、Webotsで表示できる材質に置き換わる。

```bash
blender --background --factory-startup --disable-autoexec --threads 1 ReHackS.blend \
  --python-exit-code 1 --python tools/export_rehacks.py -- --output meshes/rehacks

blender --background --factory-startup --disable-autoexec --threads 1 ReHackS.blend \
  --python-exit-code 1 --python tools/export_rehacks.py -- --light --output meshes/rehacks-light
```

Blender 4.0.2で単一スレッド変換を2回行い、出力の一致を確認した。単一スレッドを指定するのは、並列の法線計算で出力末尾の丸めが変わる場合があるため。変換はBlendファイルを開いて読み取るだけで、保存操作は行わない。入力を差し替える場合は、スクリプトの部品名と下記の軸が対応するか確認する。[変換スクリプト](../tools/export_rehacks.py) · [出力した寸法と部品数](../meshes/rehacks/geometry.json)

標準の軽量版は、部品ごとに平坦な面をまとめて細かい形状を簡略化し、可動部ごとに面を材質でまとめて描画呼び出しを減らす。全体の三角形は約153万面から約19万面になった。軽量版の寸法レポートも原本CADを計測した値を記載する。切り替えるのは外観のOBJで、ジョイント、衝突形状、センサー設定、SPIKE-RT制御は同じ定義を使う。詳細版は起動時に `--detailed-visual` を指定するか、ワールドの `SpikeDrive` に `detailedVisual TRUE` を設定する。 [軽量版の出力レポート](../meshes/rehacks-light/geometry.json)

両ワールドの `WorldInfo.FPS` は30。これは3D画面の更新上限で、物理演算やセンサーの周期はそれぞれの設定で決まる。 [Webots WorldInfo](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/worldinfo.md)

## 寸法と組み付け

Blender上の1単位は1 m。前方はBlender −Y、左方向は＋X、上方は＋Z。Webotsでは前方＋X・左方向＋Y・上方＋Zへ回転し、原点を左右輪の軸中心の真下に置く。タイヤ径と幅は変換前の頂点から測定し、精度が確認できる桁でPROTOに設定した。

| 部位 | Webotsでの取り付け |
| --- | --- |
| 車体 | `chassis.obj` と `upper_body.obj` を車体に固定 |
| 左右輪 | タイヤ径56 mm、幅14 mm、中心間112 mm。中心は (0, ±56, 28) mm。回転軸は＋Y |
| アーム | `Arm.ldr` の軸中心 (32, 0, 52) mm、回転軸は＋Y。先端とカラーセンサーの筐体も可動部に含む |
| 後部支持 | 後部フレームを車体に固定。支持球は中心 (−86.4, 0, 12.8) mm、直径19.2 mmの `BallJoint` の球体 |
| カラー | アーム中立時の光学面は (40, 0, 約8.4) mm。メッシュとの重なりを避け、カメラを光学面の約0.7 mm下に配置 |
| 距離・IMU・フォース | 距離は二つの窓の中点から約2 mm前方、IMUはハブ中心と同じ傾き、フォースは後部パッド面に置く |

LDrawアセンブリの外にあるカメラと地面を除外し、面に使われない線もOBJに出力しない。外観用OBJには車体やコースとの衝突計算をさせず、衝突は車体・アームの箱、タイヤの円柱、支持球の球を使う。回転する歯車列の各軸は個別に駆動せず、アームの出力軸を1つのジョイントで近似する。

CADから得た寸法・軸と、シミュレーションの物理値は区別する。重心、慣性、部位ごとの質量、アーム角度の制限、摩擦、光学視野は仮値。センサー仕様近似モードでも、カラーの取り付けはCAD上の位置を優先する。実機の反射特性を合わせるには床面とレンズの距離、測色スポット、黒・白・色紙に対する出力を測定する。 [物理パラメーター一覧](physics-parameters.md)
