# 走らせ方を書く（初学者向け）

読むのはこのページ1枚で足ります。コードは `src/Plans/` だけ編集すれば動きが変わります。

---

## 1. 全体像

プログラムは全部で6ファイルです。

```
電源ON
 └ app.cpp ……………………………… 入口。この順に呼ぶだけ
    ├ calibrate()  ……………… src/Calibration.cpp   明るさを測り、コースを選ぶ
    ├ makeSumoPlan(plan) …… src/Plans/Sumo.cpp    走る手順（台本）を組み立てる
    │                                              ★ ふだん編集するのはここだけ
    └ 8msごとにくり返す
       ├ robot().update() … src/Robot.cpp         センサを読んで計測値を更新する
       └ plan.tick() ……… src/Plan.cpp           いまの区間を1周期ぶん進める
                                                   走り方の中身は src/Moves.cpp
```

センサとモータの操作（`src/Device/`）は SPIKE のAPIをそのまま包んだだけなので、
壊れたとき以外は触りません。

## 2. 台本と区間

走行は **区間(Step)** を上から順に実行するだけです。
1つの区間は【どう走るか】1つと【いつ止まるか】1つ以上でできています。

```cpp
void makeSumoPlan(Plan& plan) {
    plan.step("1_移動")    .lineTrace(40).untilMm(100);
    plan.step("2_姿勢補正").turnTo(0);
    plan.step("3_押し出し").straight(40).untilBlackLine();
}
```

終了条件が成立したら、モータを止めて次の区間へ進みます。
単位は **度(deg) / ミリメートル(mm) / 秒** です。ラジアンは出てきません。

見本は [`src/Plans/Sample.cpp`](../../src/Plans/Sample.cpp) です。新しい難所はこれをコピーして作ります。

## 3. どう走るか（1区間に1つ）

| 書き方 | 動き |
|---|---|
| `.straight(power)` | まっすぐ進む |
| `.lineTrace(power)` | 黒線をなぞって進む（既定：右エッジ） |
| `.lineTrace(power, Edge::Left)` | 黒線の反対側（左エッジ）をなぞって進む |
| `.spin(power)` | その場で回る（+で右まわり / −で左まわり） |
| `.turnTo(deg)` | 決めた向きに向き直る（0度＝前方＝灰色の円の方向） |
| `.turnTo([]{ ... })` | 向きが走る直前まで決まらないとき（探索の結果など） |
| `.armTo(deg)` | アームを指定角度まで動かす（走行はしない。電源投入時が0度） |
| `.stay()` | 止まったまま |
| `.move([]{ ... })` | 自作の走り方（毎周期呼ばれる） |

`.turnTo()` はパワーと許容誤差も渡せます：`.turnTo(90, 25, 9.0)`（既定は 25 / 9度）。
`.armTo()` も同じ形です：`.armTo(90, 25, 5.0)`（既定は 25 / 5度）。

## 4. いつ止まるか（何個でも。書いた順が優先度）

| 書き方 | 止まる条件 |
|---|---|
| `.untilMm(mm)` | その距離だけ進んだ |
| `.untilDeg(deg)` | その角度だけ回った |
| `.untilSec(sec)` | その秒数が過ぎた |
| `.untilBlackLine()` | 黒線を見つけた |
| `.untilColor(Color::Blue)` | 指定した色を見つけた（`Black`/`White`/`Red`/`Yellow`/`Green`/`Blue`） |
| `.untilColor({Color::Red, Color::Blue}, 変数)` | 並べたどれかの色を見つけた。見つけた色を変数に書く（見つからなければ `None`） |
| `.untilColorCount(Color::Blue, 3)` | 指定した色の線をその本数だけ横切った（線の上を走り続けても1本と数える） |
| `.untilColorCount(Color::Blue, []{ ... })` | 本数が走る直前まで決まらないとき（手前の区間で読んだ色で決まる、など） |
| `.untilNear(80)` | 距離センサでその距離[mm]より近くに物が見えた |
| `.untilNear(80, 変数)` | 同上。見えたら変数を `true` にする（見えなければ `false`） |
| `.until([]{ ... })` | 自作の終了条件（true を返したら次へ） |

`.turnTo()` と `.armTo()` には「目標に着いたら止まる」が自動でつきます。
区間が終わるとアームはその角度で保持されるので、`.armTo()` のあとの区間で走っても
アームは下がりません（保持のためにモータへ出力を書く必要はありません）。

### 黒線の検知は2通りある

- `.untilBlackLine()` … 反射光を、走る前に測った明るさ（`targetBrightness`）と比べます。
  **ライントレース中の黒線検知はこちら**。照明の変化に強く、コースごとに測り直しています。
- `.untilColor(Color::Black)` … カラーセンサのHSV値をしきい値で判定します。
  マーカーの色（青・赤・黄・緑）を見分けたいときはこちらしかありません。

色のしきい値は [`src/Color.hpp`](../../src/Color.hpp) の先頭にまとまっています。
思ったところで止まらないときは、まずここを実機に合わせて調整してください。
色を何周期続けて見たら成立とするか（既定2回）は `src/Moves.cpp` の `kColorHits` です。

## 5. そのほか

| 書き方 | 意味 |
|---|---|
| `.onStart([]{ ... })` | 区間の開始時に1回だけ実行する |
| `.watch([]{ ... })` | 毎周期実行する（センサの記録など） |
| `.skipIf([]{ ... })` | 条件が真なら、この区間を飛ばす |

## 6. 自作の走り方・終了条件から走行体を触る

`robot()` でどこからでも走行体に触れます（実機は1台しかないので、渡し回しません）。

```cpp
robot().stepMm / stepDeg / stepSec   // この区間が始まってからの進み具合
robot().headingDeg                   // いまの向き（前が0度、左まわりで増える）
robot().sonar.getRawDistance()       // 距離センサ [mm]（測れないときは-1。getDistance と混ぜない）
robot().color.getReflection()        // カラーセンサの反射光
robot().motor.setPower(right, left)  // モータへ出力する
```

一覧は [`src/Robot.hpp`](../../src/Robot.hpp) にあります。

## 7. よく書く形（コピペ用）

**保険つきで進む**（本命を先に、保険を後に書く）

```cpp
plan.step("接近")
    .straight(35)
    .untilNear(80)   // 本命：距離センサで80mmまで近づいた
    .untilMm(400);   // 保険：それでも400mm進んだら止める
```

**止まってセンサを見るだけ**

```cpp
plan.step("観察").stay().watch([] { record(); }).untilSec(0.3);
```

**条件によって区間を飛ばす**

```cpp
plan.step("向き直り").skipIf([] { return !bottleFound; }).turnTo([] { return bottleDeg; });
```

## 8. 区間の中で「次にやること」が変わるとき

1つの区間の中で状態が移り変わる動き（回る⇄止まるの往復など）は、**区間を分けて並べます**。
くり返すなら `for` 文で区間を足し、見つかったら `.skipIf()` で残りを飛ばします。
区間をまたいで使う値（見つけたか・見つけた向き）は、台本ファイルの変数に置きます。

**台本の中でクラスは作りません。** 手本は [`src/Plans/Sumo.cpp`](../../src/Plans/Sumo.cpp) の `3_探索` です。

```cpp
bool bottleFound = false;  // 台本ファイルの先頭（無名名前空間）に置く

for (int k = 1; k <= 6; ++k) {
  plan.step("旋回").skipIf([] { return bottleFound; }).spin(-25).untilDeg(30);
  plan.step("監視").skipIf([] { return bottleFound; })
      .stay().untilNear(200, bottleFound).untilSec(0.3);
}
```

それでも書けないとき（センサの読み方やモータの出し方の工夫が要るとき）は、
§10 のとおり `src/Moves.cpp` にメソッドを1つ足します。
クラスが要りそうだと思ったら、作る前に相談してください。

## 9. 気をつけること

**終了条件を書き忘れない。**
`.straight(40)` だけ書いて終了条件がない区間は、走らせずに飛ばします（暴走はしません）。
Bluetoothのログにこう出るので、条件を足してください。

```
[区間名] 終了条件がないので飛ばした（until...の書き忘れ）
```

**ログを読めば通った経路が分かる。**
区間の開始・終了と、終わった理由がそのまま出ます。

```
[1_移動] 開始
[1_移動] 終了: 距離に到達
[2_姿勢補正] 開始
```

## 10. 新しい走り方を足したくなったら

`src/Moves.cpp` に `Step& Step::新しい名前(...)` を1つ書き、`src/Plan.hpp` に宣言を足します。
既存の `straight` が3行なので、それを真似れば足ります。

まずは `.move([]{ ... })` に直接書いて動かし、何度も使うと分かってから移すのが早いです。

## 11. 確かめる

```bash
make test    # 台本の実行順序をPCで確認する（実機不要・数秒）
make build   # asp.bin を作る
make upload  # 実機へ書く
```
