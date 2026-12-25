# 環境調査

調査日 2026-12-25、JST。

| 項目 | 確認した構成 |
| --- | --- |
| OS | Ubuntu 24.04.4 LTS、x86_64、WSL2 カーネル 6.6.87.2 |
| GUI | WSLg、Wayland ソケットと X11 の `DISPLAY=:0`、Mesa llvmpipe で OpenGL 4.5 |
| Webots | Linux 版 R2027a、`/usr/local/bin/webots` は `/usr/local/webots/webots` へのリンク |
| コンパイラ | Ubuntu GCC 13.3.0、C++17 |
| ビルド | `/usr/bin/cmake` 3.28.3、PATH 上の SPIKE-RT 同梱 CMake は 3.24.3 |
| その他のツール | Python 3.12.3、`/usr/bin/git` 2.43.0、VS Code の WSL 側 `code` コマンドあり |
| 開始時のリポジトリ | `ET_Robocon_Simulator`、`master` が `origin/master` を追跡、コミット `3cd85b8`、初期 README のみ |
| SPIKE-RT | 既存の `~/etrobo/spike-rt` のヘッダーを読み取り、コミット `904096dea0bc56e053a67902754880a4d636fc29` を確認 |

ホストの標準コンパイラと `/usr/bin/cmake` で開発する。試作版のビルドには SPIKE-RT のクロスコンパイラ、RTOS 設定、Git のネットワークアクセスを必要としない。

公式規約ページで 2026 年版の規約を確認した。2027 年のコース図面は調査時点で確認できなかったため、ワールドには走行検証用の独自配置を採用した。 [ETロボコン規約](https://www.etrobo.jp/rules/) · [Webots 起動オプション](https://cyberbotics.com/doc/guide/starting-webots)
