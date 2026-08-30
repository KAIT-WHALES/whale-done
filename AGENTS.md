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
Controlパッケージにはシナリオ・シーンのインターフェース(IScenario, IScene)、
それらを実行管理するランナー(ScenarioRunner, SceneRunner)、
走行/判定の分割単位である区間(Step)を格納する。

### Scenarioパッケージ
具象シナリオ(SampleScenario, SumoScenario)と、その基底(ScriptScenario)を格納する。
シナリオは複数のシーンを組み合わせて難所全体の流れを定義する。

**具象シナリオは ScriptScenario を継承し、compose() にシーンの並びを書くだけにする。**

```cpp
void SumoScenario::compose(Script& s, RobotContext& ctx) {
    s.scene("1_移動")     .lineTrace(40).untilDistanceMm(100);
    s.scene("2_姿勢補正") .turnToDeg(0).power(25).toleranceDeg(9);
    s.scene("3_押し出し") .straight(40).untilBlackLine();
}
```

### Sceneパッケージ
シーンの枠組み(StepScene, ActionScene, Script)と、
分岐を持つ具象シーン(BottleSearchScene, ForkScanScene)を格納する。

**シーンは原則としてクラスを作らず、シナリオの compose() に1行で書く。**
汎用の ActionScene が「走行1つ + 終了条件いくつか」を担うため、
単一区間のシーンに専用クラスは要らない。
クラスを書くのは、**1つのシーンの中で条件によって次にやることが変わるとき**だけ
（例：BottleSearchScene の 旋回⇄停止 の往復）。

書き方のカタログは `src/Scene/Script.hpp` の先頭と `doc/design/scene-guide.md` にある。
新しいシーンを作る依頼を受けたら、まずそこを読ませること。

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

### 設計の経緯

構造を変える提案をする前に、必ず次を読むこと。過去に検討して却下した設計が記録してある。

- `doc/design/flow-redesign.md` … 走行/判定の分割単位を「区間(Step)」に変えた経緯
- `doc/design/script-redesign.md` … シーンをクラスから「台本の1行」に変えた経緯
- `doc/design/scene-guide.md` … 初学者向けのシーンの作り方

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