# ETロボコン2026

SPIKE Prime（Re-HackS）向けの SPIKE-RT アプリケーションです。
入口は `make` で、ビルド本体は Docker 内の SPIKE-RT が担当します。

## 必要なもの

- [GNU Make](https://www.gnu.org/software/make/)
- [Docker](https://docs.docker.com/get-docker/)（Compose V2 を含む）

導入手順は [doc/setup.md](doc/setup.md) を見てください。入ったら Docker を起動した状態で:

```bash
make build    # asp.bin を作る
make upload   # 実機へ書く（ハブは DFU モード）
make help     # コマンドと実行モードの確認
```

コマンドの詳細・ログ・USB は [doc/build.md](doc/build.md) です。

Make や Docker の入れ方、ビルドや書き込みで詰まったときは、このリポジトリを開いた状態で AI に聞いてください。導入は `doc/setup.md`、ビルドは `doc/build.md` を見て案内します。

## 構成

```
.
├── Makefile          # 開発の入口。Docker を起動して SPIKE-RT の make img を呼ぶ
├── Makefile.inc      # アプリのソースとコンパイルオプション
├── Dockerfile        # ビルド用イメージ（SPIKE-RT とクロスコンパイラ）
├── compose.yml
├── usb-setup.bat     # Windows / WSL で USB を渡す（make upload が自動実行）
├── app.cpp / app.cfg / app.h
├── src/              # アプリケーション
│   ├── Control/      # シナリオ・シーンの実行管理
│   ├── Scenario/     # 難所全体の流れ
│   ├── Scene/        # 難所の中の状態
│   ├── driving/      # 走行
│   ├── Judgement/    # 判定
│   ├── Device/       # センサ・モータのラッパ
│   └── Calculation/  # 自己位置推定・PID など
└── doc/
    ├── setup.md      # Make / Docker の導入
    ├── build.md      # ビルドと書き込み
    ├── git-remotes.md # origin と domain-doc のリモート
    ├── sumo.md       # ET相撲の攻略メモ
    ├── trial-run.md  # 試走会プログラム（難所ごとのシナリオ）
    └── domain-doc/   # 競技・走行体の資料（別リポジトリ）
```

試走会で難所ごとに走らせる手順は [doc/trial-run.md](doc/trial-run.md) です。
ハブのボタンで走らせる難所を選べるので、書き込み直しなしで項目を切り替えられます。

パッケージの役割は [AGENTS.md](AGENTS.md)、競技まわりは [doc/domain-doc/](doc/domain-doc/) を参照してください。Git の `origin` は whale-done です。取り違えたときは [doc/git-remotes.md](doc/git-remotes.md) を見てください。
