# ET相撲フロー再設計 — 走行/判定の分割単位を組み替えた記録

> 対象コミット：`feat/sumo-step-redesign` ブランチ。
> 目的：「判定パッケージ・走行パッケージに分割する意味がない」という指摘を受けて行った
> 再設計の経緯と、採用した設計を記録する。astahモデルへの反映が必要な差分は
> [astah-diff.md](astah-diff.md) にまとめてある。

## 1. 何が問題だったか

以前の設計は `IDriving`（走行）と `IJudgement`（判定）を別パッケージに分け、
`driveUntil(走行, 判定)` で「判定が成立するまで走行を実行する」という1区間を組み立てていた。
Strategyパターンの教科書的な形だが、実際には次のような問題が起きていた。

### 1.1 目標が2箇所に複製され、ずれると永久ループする

姿勢合わせでは、同じ目標角度を `TurnToHeadingDriving`（走行）と `HeadingJudgement`（判定）の
**両方**に別々の値としてセットしていた。しかも走行側は `kCoastRad`（0.12rad）という
自前の閾値で「近づいたら自分で止まる」処理を持っていたため、判定側の許容誤差を
0.10radのように狭くすると、走行は0.12radで停止してしまい判定は成立せず、
モータが止まったまま条件不成立の永久ループに陥る。

`setHeadingTarget()` という「2箇所へ同じ値を書き込むためだけのヘルパー」が存在すること
自体が、この分割が機能していない証拠だった。

### 1.2 終了条件がbool 1本しか返せない

doc/sumo.md の手順3（ボトル探索）は「黒線検知（最優先）」「ボトル発見」
「最大180度到達」という3本の並列した終了条件を持つ。`IJudgement::judge()` は
bool しか返せないため、これを表現できず、シーン側が判定を5個抱えて
`shouldAbortByLine()` のような合成ロジックを自作していた。

### 1.3 「止める」責務が誰にもない

`driveUntil` は判定成立時に `run()` を呼ばないだけで、モータには前回の指令が
残ったままになる。後始末の `motor.setPower(0, 0)` がシーン側に散らばっていた。

### 1.4 判定が副作用を持ち、冪等でなくなっていた

ボトル検知判定は `judge()` の中で「消費済みシーケンス番号」を書き換えており、
同じ周期に2回呼ぶと2回目はfalseを返す。角度判定も `judge()` 内でその場積算する
実装で、「判定＝問い合わせ」という前提から外れていた。

## 2. 診断

分割そのものは間違っていない。**分割の単位が間違っていた。**

以前の単位は「1走行 × 1判定」。これが成立するのは、終了条件が単一のboolで、
副作用がなく、どの条件で終わったかを問わない区間だけである。
ET相撲の実際の区間は次の形をしている。

```
1つの区間 = 1つの目標 + 1つの制御則 + 複数の終了条件（優先度つき） + 毎周期の観測
```

「1つの制御則」と「1つの終了条件」しか表現できない分割だったため、
残り（目標の共有・複数終了条件・観測・停止）が全部シーン側に漏れ出していた。

## 3. 採用した設計：走行/判定の分割単位を「区間（Step）」に変える

```
Step = 走行1つ + Guard列（判定+終了理由、追加順が優先度） + Observer列（毎周期の観測）
```

`Step::tick()` は次の3段で固定する（[Step.hpp](../../src/Control/Step.hpp)）。

1. Observer を全部回す（観測は終了判定より必ず先）
2. Guard を追加順に評価。成立したら `driving.stop(ctx)` を呼び、終了理由を返す
3. どれも成立しなければ `driving.run(ctx)` を呼び、`kStepRunning` を返す

シーンは `StepScene`（[StepScene.hpp](../../src/Scene/StepScene.hpp)）を継承し、
Stepを組み立てて「終了理由 → 次のStep」の遷移表（`onOutcome`）を書くだけになる。

### 3.1 目標の共有

`HeadingTarget` / `DistanceTarget` / `AngleTarget` / `DurationTarget`
（[Target.hpp](../../src/Calculation/Target.hpp)）を走行と判定の**両方が同じ実体として参照する**。
`TurnToHeadingDriving` から `kCoastRad` による自己停止を削除し、
「いつ止めるか」の判断を完全にStepへ一本化した。目標値が2箇所でずれる問題が
構造的に起こらなくなる。

### 3.2 複数終了条件

Guardの列と優先度（追加順）で表現する。手順3の「黒線検知（最優先）／ボトル発見／
最大角到達」がそのまま3本のGuardになる（実際にはボトル探索を旋回Stepと停止Stepの
2つに分けたため、黒線検知は両方のStepの最優先Guardとして重複登録している。
[LineAbortJudgement](../../src/Judgement/LineAbortJudgement.hpp) 参照）。

### 3.3 判定を副作用のない問い合わせに戻す

「読む」責務（センサアクセスと蓄積）を `IStepObserver` へ切り出した
（[IStepObserver.hpp](../../src/Calculation/IStepObserver.hpp)）。
判定はObserverが蓄積した結果を問い合わせるだけになり、`judge()` は同一周期に
何度呼んでも同じ答えを返す。基準点が必要な判定（距離・角度・経過時間）は、
`reset()` で「未初期化」に戻し、`reset()` 後の最初の `judge(ctx)` 呼び出しで
基準点を遅延取得する統一パターンにした。

- `BottleDetectionJudgement`：「いま目の前にあるか」（1回の計測、その瞬間）
- `SearchResultJudgement`：「この停止区間で見つけたと言えるか」（複数回計測の多数決）

見ているものの時間軸が違うため、意図的に2クラスへ分けている
（domain-doc [レビュー依頼_シーン自己スキップ.md](../domain-doc/team/レビュー依頼_シーン自己スキップ.md)
5-2 の決着と同じ分割）。

### 3.4 分岐はScenarioが持つ

「手順3で発見済みなら代替フロー（ForkScanScene）を飛ばす」という分岐だけが
ET相撲固有の攻略知識であり、`SumoScenario::tick()` が `SceneRunner::jumpTo()` で
明示的に行う。以前あった `ForkScanScene::markHandled()` →
`BottleApproachScene::handled()` というフラグの暗黙結合は廃止した
（シーン列を見ても実際に走る経路が読めなくなる、という
domain-doc側の既知の指摘への対応でもある）。

## 4. doc/sumo.md とシーンの対応

> **追記（[script-redesign.md](script-redesign.md)）**：この対応表を書いた時点では
> シーンはすべてクラスだった。その後、単一区間のシーン6つはクラスをやめ、
> [SumoScenario::compose()](../../src/Scenario/SumoScenario.cpp) の1行になっている。
> 下表の「シーン」列は、いまは compose() のシーン名を指す。

| doc/sumo.mdの手順 | シーン |
|---|---|
| 1. 移動 | `1_移動`（compose内） |
| 2. 姿勢補正 | `2_姿勢補正`（compose内） |
| 3. ボトル探索 | `3_探索` = [BottleSearchScene](../../src/Scene/BottleSearchScene.hpp)（旋回Step+停止Step） |
| 3.末尾「向きを合わせる」 | `5_向き直り`（compose内） |
| 4. 直線アプローチ | `6_接近`（compose内） |
| 5. 押し出し姿勢への旋回 | `7_押出姿勢`（compose内） |
| 6. 押し出し | `8_押出`（compose内） |
| （代替フロー） | `4_代替探索` = [ForkScanScene](../../src/Scene/ForkScanScene.hpp)（本体は未実装のスタブ） |

以前の設計は「2回スイープして計測を平均する」実装だったが、doc/sumo.md（本ブランチで
最新化済み）は「1回のスイープで発見したら即座に停止・記録」というシーケンスに変わった。
複数回計測の緩和策（ミスUC「相撲ボトルを誤認識する」）は、1回のスイープを廃止する
のではなく、**各停止区間で距離センサを複数回サンプルし多数決を取る**
（[BottleSampler](../../src/Calculation/BottleSampler.hpp)）ことでモデル上維持している。

## 5. コースの左右（Lコース/Rコース）

以前は `Calibration::isLeftCourse` がキャリブレーション以外のどこからも参照されて
おらず、Rコースは未対応だった。`SumoScenario::compose()` で
`sign = isLeftCourse ? +1.0 : -1.0` を算出し、探索の旋回方向と
押し出し姿勢（`7_押出姿勢`）の目標角度にだけ掛けている（他のシーンはコースを知らない）。

## 6. ジャイロの単位バグ（この再設計と独立に見つかった別件）

`hub_imu_get_heading()` は方位角を度で返すが、`Odometry::update()` へ
度のまま渡していたため、headingを参照する全クラスが誤動作していた。
[Orchestrator.cpp](../../src/Orchestrator.cpp) で `utility::degToRad()` を
経由するよう修正済み。実機でheading増加が左旋回(CCW)になっているかは
`Calibration::invertGyroHeading` で確認・調整すること（[Context.hpp](../../src/Context.hpp)）。

## 7. 今回の変更に含まれないもの

- ForkScanScene本体（doc/sumo.mdの「代替フロー」）は未実装のスタブのまま。
  未発見のままこのシーンを通過した場合、後続はheading=0（既定値）へ向けて
  進んでしまう。本実装時に解消すること。
- astahモデルへの反映（[astah-diff.md](astah-diff.md) を参照して作業すること）。
