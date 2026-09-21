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
make test     # 台本の実行順序をPCで確認する（実機不要）
make params   # 実機で合わせる値（params/*.yml）をブラウザで調整する
make calib    # 実機で測った誤差から補正値を計算して書き戻す（doc/calibration.md）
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
├── app.cpp / app.cfg / app.h   # 入口
├── src/
│   ├── Plans/        # 台本（難所ごとの走る手順）★ ふだん編集するのはここ
│   ├── Plan.hpp/.cpp # 区間を順に実行する仕組み（先頭に書き方のカタログ）
│   ├── Moves.cpp     # 走り方の中身（モータへの出力はここだけ）
│   ├── Robot.hpp/.cpp# 走行体（センサと毎周期の計測値）
│   ├── Calibration.cpp # 明るさ測定とコース選択
│   └── Device/       # センサ・モータのラッパ
├── params/           # 実機で合わせる値（*.yml）★ 値を直すのはここ。presets/ は試走会ごとの値
├── test/             # PCで動く実行順序のテスト（make test）
├── tools/
│   ├── params/       # パラメータ調整GUI（make params）
│   ├── calib/        # 誤差のキャリブレーション（make calib）
│   ├── rallyroute/   # ETラリーのゲート配置と経路計算（make rally）
│   └── sim/          # 走行シミュレータ（make sim）
└── doc/
    ├── setup.md      # Make / Docker の導入
    ├── build.md      # ビルドと書き込み
    ├── git.md        # ブランチ〜PR の手順（初学者向け）
    ├── calibration.md # 距離・角度・距離センサの誤差を測って補正する手順
    ├── design/       # 走らせ方の書き方と、設計の記録
    ├── delivery.md   # ボトルデリバリーの攻略メモ
    ├── rally.md      # ETラリーの攻略メモ
    ├── sumo.md       # ET相撲の攻略メモ
    ├── detail/       # 競技規約・走行体・開発環境などの詳細
    ├── guide/        # 競技と審査、モデリングの進め方ガイド
    ├── reference/    # UML 仕様や審査の傾向など参考資料
    └── team/         # チームの検討メモ・シーケンス図・クラス図
```

パッケージの役割は [AGENTS.md](AGENTS.md)、競技まわりは [doc/guide/](doc/guide/) を参照してください。
