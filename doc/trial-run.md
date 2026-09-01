# 試走会プログラム

試走会（大会当日の試走、および練習会）で、**難所ごとに切り出して走らせる**ためのプログラム。

本番は難所を通しで走るが、調整中に毎回スタートから通すのは時間の無駄になる。
そこで難所ごとに独立したシナリオを用意し、**ハブのボタンでどれを走らせるか選べる**ようにしてある。
書き込み直しなしで項目を切り替えられるので、1回の試走枠で複数の難所を回せる。

## 走らせ方

1. `make build` して `make upload` する（[doc/build.md](build.md)）
2. ハブを起動すると、これまで通りの順でキャリブレーションが進む
   1. Bluetooth接続
   2. コース選択（左/右ボタンでL/R、センターボタンで確定）
   3. 黒輝度・白輝度の測定
3. 最後に **試走会の項目選択** が入る

```
左ボタン  : 前の項目へ
右ボタン  : 次の項目へ
センター  : 確定
```

ハブの画面には選択番号（1〜6）が出る。項目名はBluetooth側に出るので、
どれを選んでいるかはシリアルモニタで確認する。

4. 確定後、フォースセンサーを押すと選んだ項目だけが走る

## 項目一覧

番号はコースを回る順序に合わせてある。

| # | 項目 | 難所 | 中身 |
|---|---|---|---|
| 1 | ライントレース調整 | − | 指定距離だけライントレースして止まる |
| 2 | ボトルデリバリー | 規約5.16 | キャリーボトルの色を読み、同色のドロップゾーンへ運ぶ |
| 3 | ET相撲 | 規約5.15 | 力士ボトルを探索して土俵外へ押し出す |
| 4 | ETラリー | 規約5.17 | 赤→青→黄の順にゲートを通過する |
| 5 | ガレージ（フィニッシュ） | 規約5.14 | ガレージへ入って規定時間 完全停止する |
| 6 | 通し走行 | − | 1〜5をこの順で連続実行する |

> ガレージはフィニッシュ成立と同時に競技終了になる（規約5.14）。
> このため通し走行では**最後**に置いてある。

## 各シナリオの構成

シナリオは `src/Scenario/` に1難所ずつ置いてある。
どれも「シーンを並べるだけ」で、分岐は各シーンが内部で判断する。

### 1. ライントレース調整 — `LineTraceScenario`

| # | シーン | 走行 | 判定 |
|---|---|---|---|
| 1 | Line1_Trace | LineTrace | DistanceJudgement |
| 2 | Line2_Stop | StopDriving | TimeJudgement |

全難所の土台になる走行の調整用。`LineTraceScenarioConfig` の
`baseSpeed` / `kp` / `ki` / `kd` を触って、まっすぐ速く走れる値を探す。

### 2. ボトルデリバリー — `BottleDeliveryScenario`

| # | シーン | 中身 |
|---|---|---|
| 1 | Delivery1_LineTrace | ピックアップポジションまでライントレース |
| 2 | Delivery2_PostureAlign | 黒ラインと平行になるよう姿勢補正 |
| 3 | Delivery3_PickupApproach | ボトルの色を読める位置まで前進 |
| 4 | Delivery4_ColorRead | 停止してカラーセンサで色を判別（`ColorReadScene`） |
| 5 | Delivery5_Drop | 判別した色のドロップゾーンへ運んで置く（`DeliveryDropScene`） |
| 6 | Delivery6_Stop | 停止 |

ボトルの色はスタート準備時に決まり、リクエストできない（規約5.16.1）ので、
走行中に読む必要がある。読み取り結果は `DeliveryPlan` に入り、
運搬シーンが色から距離を決める。

**色が読めなかった場合も止まらない。** 「色一致5点」を諦めて
`fallbackZoneDistanceMm` のゾーンへ運び、「デリバリー1点」を取りにいく。

置いたあとは `releaseDistanceMm` だけ後退して離れる。
判定はリザルトポイント提示時なので、置いたあとに触って倒すと0点になる。

### 3. ET相撲 — `SumoScenario`

攻略の考え方は [doc/sumo.md](sumo.md) を参照。シーン構成もそちらに対応している。

### 4. ETラリー — `RallyScenario`

`RallyWaypoint`（向く角度＋進む距離）を赤→青→黄の順に並べた列を、
`lapCount` 周ぶん繰り返す。各区間は「旋回 → 直進」の2シーン。

> **ゲート配置は大会当日の試走前に公開される（規約6.3.1）。**
> `defaultRallyWaypoints()` は形を示すための暫定値でしかない。
> 当日測った値に必ず差し替えること。

ゲートは**走行体全体**が通過して初めて成立する（規約5.17.3）ので、
`distanceMm` は車体の全長ぶん通り抜ける値にする。
同色の連続通過は1回と見なされるため、同じゲートを往復しても点にならない。

### 5. ガレージ — `GarageScenario`

| # | シーン | 中身 |
|---|---|---|
| 1 | Garage1_Approach | ガレージ手前までライントレース |
| 2 | Garage2_TurnToEntry | ガレージへ向けて旋回 |
| 3 | Garage3_Entry | ガレージエリアへ進入 |
| 4 | Garage4_Hold | 完全停止を継続 |

規約の既定時間は3秒だが、取りこぼしを避けるため `holdSec` は 4.0 秒にしてある。
3秒のカウント中に動くと、そのターンではもうフィニッシュできない。

## 調整するところ

各シナリオの調整値は `〜ScenarioConfig` 構造体に集めてある。
試走会ではここだけ触ればよい。

| シナリオ | 構造体 | 場所 |
|---|---|---|
| ライントレース | `LineTraceScenarioConfig` | `src/Scenario/LineTraceScenario.hpp` |
| ボトルデリバリー | `BottleDeliveryScenarioConfig` | `src/Scenario/BottleDeliveryScenario.hpp` |
| ET相撲 | `SumoScenarioConfig` | `src/Scenario/SumoScenario.hpp` |
| ETラリー | `RallyScenarioConfig` | `src/Scenario/RallyScenario.hpp` |
| ガレージ | `GarageScenarioConfig` | `src/Scenario/GarageScenario.hpp` |
| 色判別のしきい値 | `ColorThresholds` | `src/Calculation/ColorClassifier.hpp` |

> ⚠️ **距離と角度の既定値は暫定値。**
> 「走行体規定書」「ETロボコン2026 難所組立図」が手元に無いため、
> コース上の実寸から出した値ではない。試走会で実測して差し替えること。

`ColorThresholds` は会場の照明で変わる。色がうまく出ないときは、
`Delivery4_ColorRead` がBluetoothへ出す得票数（赤/青/黄/その他）を見て
`achromaticSaturation` と色相境界を動かす。

## 追加したクラス

難所ごとのシナリオを組むために、既存のパッケージへ以下を足してある。

| パッケージ | クラス | 役割 |
|---|---|---|
| Calculation | `ColorClassifier` | HSV値からコース上の色を判別する（純粋な計算） |
| Driving | `StopDriving` | モータを停止させ続ける |
| Judgement | `TimeJudgement` | 経過時間が目標秒数に達したか |
| Judgement | `ColorJudgement` | 目標の色を連続して検知したか |
| Scene | `DeliveryPlan` | 判別した色を色判別シーンと運搬シーンで共有する |
| Scene | `ColorReadScene` | 停止して色を多数決で判別する |
| Scene | `DeliveryDropScene` | 色に応じたドロップゾーンへ運んで置く |
| Scenario | `TrialRunCatalog` | 項目の一覧と、項目からシナリオを組む処理 |

「その場で止まって待つ」は `StopDriving` + `TimeJudgement` を
`DrivingScene` に渡すだけで表せるので、専用のシーンは作っていない。
