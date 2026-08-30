# シーンの作り方（初学者向け）

シナリオ（難所の攻略手順）は、**走らせたいシーンを上から順に1行ずつ書く**だけで作れます。
新しいクラスを作る必要はありません。

読むのはこのページ1枚だけで十分です。`Step` や `SceneRunner` などの
実行の仕組みは読まなくても書けます。

---

## 1. まずはこれをコピーする

[`src/Scenario/SampleScenario.cpp`](../../src/Scenario/SampleScenario.cpp) が雛形です。

```cpp
void SampleScenario::compose(Script& s, RobotContext& ctx) {
    s.scene("1_前進")
        .straight(40)              // どう走るか
        .untilDistanceMm(300.0);   // いつ止まるか

    s.scene("2_右に90度")
        .spin(25)
        .untilRotationDeg(90.0);
}
```

覚えることは2つだけです。

1. **どう走るか**（1シーンに1つ）
2. **いつ止まるか**（何個でも書ける）

単位はすべて **度(deg)** と **ミリメートル(mm)** です。シナリオに `rad` は出てきません。

---

## 2. 走り方の一覧

| 書き方 | 動き |
|---|---|
| `.straight(power)` | まっすぐ進む |
| `.lineTrace(power)` | 黒線をなぞって進む |
| `.spin(power)` | その場で回る（+で右まわり / −で左まわり） |
| `.turnToDeg(deg)` | 決めた向きに向き直る（0度＝前方＝灰色の円の方向） |
| `.turnToward(sampler)` | 探索で記録した向きに向き直る |
| `.stay()` | 止まったまま（観測だけしたいとき） |

## 3. 終了条件の一覧

**何個でも書けます。書いた順が優先度**になります（先に書いたものが先に成立します）。

| 書き方 | 止まる条件 |
|---|---|
| `.untilDistanceMm(mm)` | その距離だけ進んだ |
| `.untilRotationDeg(deg)` | その角度だけ回った |
| `.untilSec(sec)` | その秒数が過ぎた |
| `.untilHeadingReached()` | 目標の向きに着いた |
| `.untilBlackLine()` | 黒線を見つけた |
| `.untilNearerThanMm(sampler, mm)` | ボトルがその距離まで近づいた |
| `.untilBottleFound(sampler, hits)` | ボトルを指定回数以上検知した |
| `.orDistanceMm(mm)` | `untilDistanceMm` と同じ。保険の条件だと読ませたいとき |

## 4. 調整・その他

| 書き方 | 意味 |
|---|---|
| `.power(p)` | パワーを後から指定する |
| `.toleranceDeg(deg)` | 向き直りの許容誤差 |
| `.watch(observer)` | 毎周期の観測を足す |
| `.use<SceneClass>(args...)` | 自作のシーンクラスを差し込む |
| `.skipIf(条件)` | 条件が真ならこのシーンを飛ばす |

---

## 5. よく書く形（コピペ用）

**指定距離だけ進む**

```cpp
s.scene("移動").lineTrace(40).untilDistanceMm(100.0);
```

**その場で向きを合わせる**（終了条件は書かなくても「着いたら止まる」が自動でつきます）

```cpp
s.scene("姿勢補正").turnToDeg(0).power(25).toleranceDeg(9.0);
```

**保険つきで進む**（本命の条件を先に、保険を後に書く）

```cpp
s.scene("接近")
    .straight(35)
    .untilNearerThanMm(sampler, 80)   // 本命：ソナーで近づいたら止まる
    .orDistanceMm(400.0);             // 保険：ソナーが不安定でも400mmで止まる
```

**止まってセンサを見るだけ**

```cpp
s.scene("停止監視").stay().watch(sampler).untilSec(0.3);
```

**条件によってシーンを飛ばす**

```cpp
s.scene("代替探索")
    .use<ForkScanScene>()
    .skipIf([this](RobotContext&) { return sampler_.found(); });
```

---

## 6. 気をつけること

### 終了条件を書き忘れない

`.straight(40)` だけ書いて終了条件を書かないと、そのシーンは
**開始した瞬間に失敗して走行が止まります**（暴走はしません）。
実機ログに次のように出るので、それを見て終了条件を足してください。

```
[シーン名] onEnter: 実行できるStepがない（終了条件の書き忘れを確認する）
```

ただし `.turnToDeg()` と `.turnToward()` だけは、書かなければ
「目標の向きに着いたら止まる」が自動でつきます。

### ログの名前は台本の名前と同じ

`s.scene("3_探索")` と書けば、実機ログにも `[3_探索]` と出ます。
`.use<>()` で差し込んだ自作クラスも同じ名前になります。
ログを上から読めば、実際にどのシーンを通ったかがそのまま分かります。

---

## 7. クラスを書くべき境界線

**1つのシーンの中で、条件によって「次にやること」が変わるときだけ**
シーンクラスを書きます。

例：[`BottleSearchScene`](../../src/Scene/BottleSearchScene.hpp) は
「30度旋回 → 0.3秒停止して監視 → まだ見つからなければまた旋回」という
往復（状態機械）を持つので、クラスとして書いています。

それ以外は必ず `compose()` に1行で書いてください。
「まっすぐ進む」「向きを変える」程度でクラスを作ると、
シナリオが増えるたびにファイルが増えて管理できなくなります。

### クラスを書くときは

`StepScene` を継承し、区間（`Step`）を組み立てて
「終了理由 → 次の区間」の遷移表を `onOutcome()` に書きます。
`BottleSearchScene` をそのまま真似るのが早道です。
仕組みの背景は [flow-redesign.md](flow-redesign.md) にあります。

---

## 8. 新しい「走り方」「終了条件」を足したくなったら

カタログに無い動きが必要になったときは、フレームワーク側に部品を足します。

1. 走り方なら `src/Driving/` に `IDriving` の実装を追加する
2. 終了条件なら `src/Judgement/` に `IJudgement` の実装を追加する
3. [`src/Scene/ActionSpec.hpp`](../../src/Scene/ActionSpec.hpp) の
   `DriveKind` / `UntilKind` に値を足す
4. [`src/Scene/ActionScene.cpp`](../../src/Scene/ActionScene.cpp) の
   `createDriving()` / `createJudgement()` に対応を書く
5. [`src/Scene/Script.hpp`](../../src/Scene/Script.hpp) にメソッドを1つ足し、
   先頭のカタログとこのページの表を更新する

ここは経験者に頼んで構いません。
