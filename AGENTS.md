# AGENTS.md

このリポジトリを扱うすべてのAIモデル・エージェントは、以下のルールを必ず順守すること。

## セットアップ・ビルドで困ったとき

ユーザーが Make / Docker の導入、`make build`、`make upload`、USB 書き込みなどで詰まったら、記憶や一般論だけで答えず、必ず次を読んで手順を教えること。

- 導入（GNU Make、Docker、usbipd）: `doc/setup.md`
- ビルドと実機書き込み: `doc/build.md`
- `origin` と domain-doc の取り違え: `doc/git-remotes.md`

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
具象シナリオ(SampleScenario と、コース順に LineTraceScenario, BottleDeliveryScenario,
SumoScenario, RallyScenario, GarageScenario)を格納する。
シナリオは複数のシーンを組み合わせて難所全体の流れを定義する。
難所ごとに1シナリオを対応させ、試走会では TrialRunCatalog が
選択された難所のシナリオだけを ScenarioRunner へ積む(`doc/trial-run.md`)。

### Sceneパッケージ
具象シーン(DrivingScene, BottleSearchScene, ForkScanScene, BottleApproachScene,
BottlePickupScene, DeliveryDropScene, ArmScene, SumoReleaseScene, RallyGateScene,
HeadingResetScene)を格納する。
具象シーンでは、判定クラスと走行クラスを用いて走行体を制御する。
※ 改善の余地があるため、このパッケージの構成は厳密なルールとして縛らない。

### Deviceパッケージ
デバイスインスタンスの二重生成を防ぐためにRobotContext構造体でシングルトーン設計にしている。
SPIKEAPIのラッパー(ColorSensor, GyroSensor, MotorController, Display, Button,
UltrasonicSensor, Clock, ArmMotor)をDeviceパッケージに格納する。
ポートは A=右モータ / B=左モータ / C=アーム / D=フォースセンサ /
E=カラーセンサ / F=超音波センサ。
アームモータはCOUNTERCLOCKWISEで組み、正の値で上がる。
カラーセンサはアームの基部にあり、アームを上げると前を向く。
そのためアームを上げている間はライントレースができない。
挿さっていないポートを触るとSPIKE-RT側でヌル参照になって落ちるので、
spikeapi::Motor::hasError()で有無を確かめてから操作すること。

### Drivingパッケージ
具象走行クラス(StraightDriving, TurnDriving, TurnToHeadingDriving, lineTrace,
StopDriving, PivotTurnDriving)を格納する。
TurnDrivingは左右逆回転の超信地旋回、PivotTurnDrivingは片輪を軸にした軸足旋回。
※ 改善の余地があるため、このパッケージの構成は厳密なルールとして縛らない。

### Judgementパッケージ
具象判定クラス(AngleJudgement, DistanceJudgement, HeadingJudgement, LineJudgement,
BottleDetectionJudgement, TimeJudgement, ColorJudgement, ColorCountJudgement)を格納する。
シナリオの切り替えの境目は走行距離ではなく青マーカーの検知(ColorJudgement)で表す
(`doc/trial-run.md`)。
※ 改善の余地があるため、このパッケージの構成は厳密なルールとして縛らない。

### Calculationパッケージ
自己位置推定(Odometry)やPID制御(PidController)、色判別(ColorClassifier)、
アームのP制御(ArmControl)など、計算ロジックを格納する。デバイスには依存させない。

### シナリオ間の引き継ぎ
ScenarioRunnerはシナリオ間で何もリセットしない。
前のシナリオの結果を次へ渡すときはRobotContextのMission構造体に置く
(例: デリバリーが何本目の青線まで行ったかをET相撲が使う)。

### パッケージ間の依存関係
- Scenarioパッケージ → Sceneパッケージ（シナリオがシーンを組み立てる）
- Sceneパッケージ → Drivingパッケージ / Judgementパッケージ / Calculationパッケージ
- Drivingパッケージ・Judgementパッケージ → Deviceパッケージ（デバイスへ直接アクセス）

## Git リモート

`origin` はこのアプリ本体（[KAIT-WHALES/whale-done](https://github.com/KAIT-WHALES/whale-done)）を指す。
`domain-doc` はドキュメント専用リポジトリで、`git push` の既定先ではない。

`origin` が domain-doc を指している、URL に `domain-doc/.git` のような余分な `/` がある、といった状態では fetch / push が失敗する。確認と直し方は `doc/git-remotes.md` を見ること。

## domain-doc との関係

`doc/domain-doc/` は git subtree として管理されており、単独のリポジトリ
`https://github.com/KAIT-WHALES/domain-doc.git`（リモート名: `domain-doc`）と連携している。

### 基本方針

- **`doc/domain-doc/` 配下のドキュメントは、domain-docリポジトリ側が正（唯一の変更源）とする。**
- **このリポジトリ側から `doc/domain-doc/` 配下を変更してはならない。**
  - ドキュメントの新規作成・編集・削除のいずれも禁止。
  - 編集が必要な場合は、domain-docリポジトリ側で変更し、このリポジトリへ subtree pull で取り込むこと。

### やむを得ずこのリポジトリから変更する場合

1. 変更を行ったら**必ずその場で、すぐに** domain-doc リポジトリへ push すること。
   （変更したまま放置してはならない。）
2. push 手順（domain-doc リポジトリの `main` ブランチへ反映）:
   ```
   git subtree split --prefix=doc/domain-doc -b subtree-push-tmp HEAD
   git push domain-doc subtree-push-tmp:main
   git branch -D subtree-push-tmp
   ```
3. **domain-doc リポジトリと差分が重なった場合（競合・コンフリクト）は、必ず domain-doc 側の変更を優先すること。**
   - このリポジトリ側の変更を捨ててでも、domain-doc 側の内容を採用する。
   - domain-doc 側の変更が正であり、このリポジトリ側の変更はそれに従属するものとして扱う。