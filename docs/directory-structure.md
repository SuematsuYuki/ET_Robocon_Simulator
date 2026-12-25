# ディレクトリ構成

```text
ET_Robocon_Simulator/
├── CMakeLists.txt
├── compatibility/      SPIKE-RT の C API と Webots 仮想デバイスを接続
├── controllers/
│   ├── basic_drive/     Webots のデバイス操作、シミュレーション時刻、CSV
│   └── common/          C++ の走行シーケンスとオドメトリ
├── docs/                仕様と開発資料
├── meshes/rehacks/      公式LDraw由来の外観メッシュと寸法レポート
├── meshes/rehacks-light/ 同じモデルから生成した標準表示用の軽量メッシュ
├── protos/              パラメーターを公開する車体モデル
├── tests/               C++ 単体テストと Webots 統合試験
├── textures/            2026年L/Rコースの公開図を使った路面テクスチャ
├── tools/               BlenderからWebots向けメッシュを生成するスクリプト
├── worlds/              2026年L/Rコースと障害物・段差の検証用ワールド
├── .gitignore
└── README.md
```

ビルドすると `controllers/basic_drive/basic_drive` に実行ファイルを配置する。`build/` と `logs/` はテストと走行で生成する。

計測ツールの追加時は `calibration/` を使う。外部の形状や路面画像は、参照元の Webots ファイルに対する相対パスで `meshes/` または `textures/` を使う。
