# シーン記述の再設計 — シーンをクラスから「台本の1行」に変えた記録

> 対象ブランチ：`feat/sumo-step-redesign`。
> 目的：「管理は一元化されたが、初学者がシーンを作る側に回るには難しい」
> 「シナリオが増えるたびにシーンも増えて管理が大変」という指摘への対応。
> 走行/判定の分割単位を `Step` に変えた前段の記録は
> [flow-redesign.md](flow-redesign.md) にある。本書はその上に載る変更である。
>
> 書き方そのものは [scene-guide.md](scene-guide.md) にまとめた。本書は経緯と設計判断を残す。

## 1. 何が問題だったか

`Step` / `StepScene` の導入で実行の仕組みは1本化された。残っていたのは
**シーンを1つ作るときの手間と、その手間が持っている暗黙の前提**である。

### 1.1 シーンの4分の3が「ただの1区間」だった

再設計前のシーン8つのうち、**6つは「走行1つ + Guard 1〜2個 → Done」の単一Step**
だった（`LineTraceScene` / `PostureAlignScene` / `TurnToBottleScene` /
`BottleApproachScene` / `PushAlignScene` / `PushScene`）。
実質的な分岐を持つのは `BottleSearchScene` だけである。

それでも1つ作るのに `.hpp`/`.cpp` の2ファイル・`Config` 構造体・`Outcome` 列挙・
コンストラクタ初期化リスト・毎回同じ形の `onOutcome` の switch が必要で、
「300mm 直進する」だけで約60行になっていた。

### 1.2 メンバ宣言順が暗黙の前提になっていた

```cpp
HeadingTarget target_;              // ← これが先
TurnToHeadingDriving driving_;      // ← target_ を参照する
HeadingJudgement guard_;            // ← target_ を参照する
Step step_;                         // ← driving_ を参照する
```

宣言順を入れ替えると未初期化のオブジェクトへの参照になるが、**コンパイルは通る**。
C++ に慣れていないメンバーが最初に踏む種類の罠であり、
「シーンを作るのは簡単」と言える状態ではなかった。

### 1.3 Observer の登録忘れが実際にバグになった

`Step` に `addGuard` と `addObserver` を手で対応付ける必要があり、
距離センサを見る判定を足したのに計測役を回し忘れる、という事故が起きている
（`9dfd07f fix: 停止区間にBottleSamplerをObserverとして登録し忘れていた`）。
手で対応付ける限り再発する。

### 1.4 シーンの並びとインデックスを手で同期させていた

`SumoScenario` は `SceneIndex` 列挙を `addScene` の呼び出し順と手作業で一致させ、
`tick()` で `prevIndex`/`newIndex` を比較して `jumpTo` していた。
シーンを1つ挟むと列挙値が全部ずれる。

### 1.5 `SceneRunner` が Failed のシーンへ永久に再入していた

`SceneStatus::Failed` を受けても `currentIndex_` を進めず `entered_` だけ戻していたため、
同じシーンの `onEnter` → `tick` → `onExit` を延々と繰り返す状態になっていた。

## 2. 診断

`Step` という分割単位は正しい。**「シーン＝クラス」という対応付けが余計だった。**

区間が1つしかないシーンにとって、クラスは
「走行1つ・終了条件いくつか」というごく短い情報を包むためだけの器であり、
その器を書くコストと、器が持つ暗黙の前提（宣言順・登録の対応付け）が、
情報そのものより大きくなっていた。

## 3. 採用した設計：シーンをデータにする

```
【台本】 Scenario の compose()      ← 書くのはここだけ。1シナリオ1ファイル
   ↓ ActionSpec（ただの値）を組み立てる
【汎用】 ActionScene (StepScene派生) ← フレームワーク。触らない
   ↓ 中身は既存の
【部品】 Step / IDriving / IJudgement ← 変更なし
```

- [`ActionSpec`](../../src/Scene/ActionSpec.hpp) … 「走り方＋終了条件」を表すただの値。
  参照を持たないので自由にコピーできる。
- [`SceneHandle` / `Script`](../../src/Scene/Script.hpp) … メソッドチェーンで
  `ActionSpec` を組み立てる。**初学者が読むのはこのヘッダ先頭のカタログだけ**。
- [`ActionScene`](../../src/Scene/ActionScene.hpp) … `ActionSpec` から
  走行・判定・目標値・`Step` を生成して実行する汎用シーン。
- [`ScriptScenario`](../../src/Scenario/ScriptScenario.hpp) … `compose()` を
  実装するだけで済むシナリオ基底。

### 3.1 宣言順の罠をなくす

`ActionScene` は目標値（`HeadingTarget` など）を自分のメンバとして持ち、
**部品の生成をすべてコンストラクタ「本体」で行う**。本体に入った時点で
全メンバが構築済みなので、宣言順に依存しない。
`Step` は走行が決まってから作れるよう `std::unique_ptr<Step>` で持つ。

目標値を走行と判定の両方へ「同じ実体への参照」として渡す点は
[flow-redesign.md §3.1](flow-redesign.md) のままで、それを機械的に保証する形になった。

### 3.2 Observer の自動登録

`untilNearerThanMm` / `untilBottleFound` は、渡された `BottleSampler` を
**Guard と同時に Observer としても登録する**（重複は除く）。
1.3 の事故は書き方の上で起こせなくなった。

### 3.3 単位を度とミリメートルに統一する

シナリオに書く角度はすべて度で、`Rad` はカタログに一切現れない。
[flow-redesign.md §6](flow-redesign.md) のジャイロ度/ラジアン取り違えと
同じ種類の事故を、API の名前で防ぐ。

### 3.4 終了条件の書き忘れは走らせない

終了条件が0個のシーンは `Step` を登録せず、`StepScene::onEnter` が
その場でログを出して `Failed` にする。止まる条件が無いまま走り出すことはない。
ただし `turnToDeg` / `turnToward` は「目標の向きに着いたら止まる」以外に
意味がないため、書かなければ自動で補う。

### 3.5 分岐は `skipIf` で台本の行に書く

```cpp
s.scene("4_代替探索")
    .use<ForkScanScene>()
    .skipIf([this](RobotContext&) { return bottleSampler_.found(); });
```

`SceneRunner` は `onEnter` の直前に条件を評価し、真なら入らずに次へ進む。

> **[flow-redesign.md §3.4](flow-redesign.md) が却下した「シーンの自己スキップ」とは別物である。**
> 却下されたのは `ForkScanScene::markHandled()` → `BottleApproachScene::handled()` という
> **2つのシーンクラスがフラグで暗黙に結合する**形で、シーン列を見ても実際に走る経路が
> 読めなくなる点が問題だった。`skipIf` は条件式が台本のそのシーンの行に書いてあり、
> `compose()` を上から読むだけで経路が分かる。
> 「分岐は Scenario が持つ」という §3.4 の結論はそのまま守られ、
> `SceneIndex` 列挙と `jumpTo` のインデックス計算だけが消えた。

### 3.6 ログの名前を台本の名前に揃える

`IScene::setLabel()` を追加し、`.use<>()` で差し込んだ自作シーンにも
台本に書いた名前を付ける。実機ログを上から読めば通ったシーンがそのまま分かる。

### 3.7 Failed の扱いを `ScenarioRunner` に揃える

`SceneRunnerPolicy{ continueOnFailed }` を導入した。既定では失敗したシーンで
走行を打ち切り、`aborted()` が真になる。`ScriptScenario::tick` はこれを
`ScenarioStatus::Failed` として返す。1.5 の無限再入は起こらない。

## 4. 結果

| | 前 | 後 |
|---|---|---|
| ET相撲のシーンクラス | 8個（16ファイル） | 2個（`BottleSearchScene` / `ForkScanScene`） |
| 「300mm直進する」の記述量 | 約60行・新規2ファイル | 1行 |
| シナリオを1つ増やす | シーンクラスをその数だけ追加 | ファイル1つ |
| 走る順番の読み方 | 8ファイル + `SceneIndex` + `tick()` の分岐 | `compose()` を上から読む |

`SumoScenario::compose()` の8行が `doc/sumo.md` の手順と1対1で対応する。

## 5. 今回の変更に含まれないもの

- `ForkScanScene` 本体は未実装のスタブのまま（[flow-redesign.md §7](flow-redesign.md) と同じ）。
  未発見のまま通過すると、後続の「向き直り」が既定値の heading=0 を向いてしまう。
- astahモデルへの反映。今回は整合を取らない方針で進めた。反映するときは
  `区間` の上に「台本(Script)」「動作シーン(ActionScene)」を置く形になる。
- `BottleSearchScene` の内部は変更していない。区間の遷移表を持つ手本として残している。
