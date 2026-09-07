# AGENTS.md

このリポジトリを扱うすべてのAIモデル・エージェントは、以下のルールを必ず順守すること。

## セットアップ・ビルドで困ったとき

ユーザーが Make / Docker の導入、`make build`、`make upload`、USB 書き込みなどで詰まったら、記憶や一般論だけで答えず、必ず次を読んで手順を教えること。

- 導入（GNU Make、Docker、usbipd）: `doc/setup.md`
- ビルドと実機書き込み: `doc/build.md`

ドキュメントに書いてある手順を先に示し、環境（Windows / WSL / Linux）に合わせて具体的な次のコマンドを出すこと。

## コミットメッセージ

[Conventional Commits](https://www.conventionalcommits.org/ja/v1.0.0/) に従い、要約は日本語で書く。
`<type>` は英語、その後ろの説明は日本語。scope は任意。

```
<type>(任意のscope): 日本語の要約
```

よく使う type:

- `feat`: 新機能
- `fix`: バグ修正
- `docs`: ドキュメント
- `build`: ビルドや Docker / Make
- `refactor`: 挙動を変えない整理
- `chore`: 雑務

例:

```
fix: USB未接続時のエラーを分かりやすくする
docs: セットアップ手順を doc/setup.md に分離する
```

本文が必要なら空行のあとに、なぜその変更かを日本語で書く。

## パッケージの責務

### Controlパッケージ
このリポジトリではロボコンの定石である「ストラテジパターン」を採用する。
「難所」をシナリオ(Scenario)、難所の中の「状態」をシーン(Scene)と定義する。
Controlパッケージにはシナリオ・シーンのインターフェース(IScenario, IScene)と、
それらを実行管理するランナー(ScenarioRunner, SceneRunner)を格納する。

### Scenarioパッケージ
具象シナリオ(SampleScenario, SumoScenario)を格納する。
シナリオは複数のシーンを組み合わせて難所全体の流れを定義する。

### Sceneパッケージ
具象シーン(DrivingScene, BottleSearchScene, ForkScanScene, BottleApproachScene)を格納する。
具象シーンでは、判定クラスと走行クラスを用いて走行体を制御する。
※ 改善の余地があるため、このパッケージの構成は厳密なルールとして縛らない。

### Deviceパッケージ
デバイスインスタンスの二重生成を防ぐためにRobotContext構造体でシングルトーン設計にしている。
SPIKEAPIのラッパーをDeviceパッケージに格納する。

### Drivingパッケージ
具象走行クラス(StraightDriving, TurnDriving, TurnToHeadingDriving, lineTrace)を格納する。
※ 改善の余地があるため、このパッケージの構成は厳密なルールとして縛らない。

### Judgementパッケージ
具象判定クラス(AngleJudgement, DistanceJudgement, HeadingJudgement, LineJudgement,
BottleDetectionJudgement)を格納する。
※ 改善の余地があるため、このパッケージの構成は厳密なルールとして縛らない。

### Calculationパッケージ
自己位置推定(Odometry)やPID制御(PidController)など、計算ロジックを格納する。

### パッケージ間の依存関係
- Scenarioパッケージ → Sceneパッケージ（シナリオがシーンを組み立てる）
- Sceneパッケージ → Drivingパッケージ / Judgementパッケージ / Calculationパッケージ
- Drivingパッケージ・Judgementパッケージ → Deviceパッケージ（デバイスへ直接アクセス）

## Git リモート

`origin` だけを使う。本体もドキュメントも同じリポジトリ
（[KAIT-WHALES/whale-done](https://github.com/KAIT-WHALES/whale-done)）にある。
`git pull` / `git push` / PR はすべて `origin`。

## 競技・ドメイン資料

`doc/` 配下に競技と走行体の資料が入っている。以前は別リポジトリ
（`domain-doc`）を git subtree で取り込んでいたが、モノレポに統合した。

| ディレクトリ | 中身 |
|---|---|
| `doc/detail/` | 競技規約・モデル審査規約・走行体・開発環境などの詳細 |
| `doc/guide/` | 競技と審査、モデリングの進め方ガイド |
| `doc/reference/` | UML 仕様や審査の傾向など参考資料 |
| `doc/team/` | チームの検討メモ・シーケンス図・クラス図 |

ふつうのドキュメントと同じように、このリポジトリで直接編集して `origin` へ push する。
subtree pull や別リモートへの push はもう不要。