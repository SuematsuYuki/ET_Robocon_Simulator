# ディレクトリ構成

```text
ET_Robocon_Simulator/
├── CMakeLists.txt
├── controllers/
│   ├── basic_drive/     Webots のデバイス操作、シミュレーション時刻、CSV
│   └── common/          C++ の走行シーケンスとオドメトリ
├── docs/                仕様と開発資料
├── protos/              パラメーターを公開する車体モデル
├── tests/               C++ 単体テストと Webots 統合試験
├── worlds/              検証用ワールド
├── .gitignore
└── README.md
```

ビルドすると `controllers/basic_drive/basic_drive` に実行ファイルを配置する。`build/` と `logs/` はテストと走行で生成する。

SPIKE-RT 互換層と計測ツールの追加時に `compatibility/` と `calibration/` を作る。形状や路面画像を外部ファイルに移す場合は、参照元の Webots ファイルに対する相対パスで `meshes/` または `textures/` を使う。
