# 調査：超音波センサの `-1` 問題と pbio 生モード直読み

**結論**
- 超音波センサが返す `-1` は「エラー」ではなく、**「範囲内に反射体なし」という正常な観測値**である。
- エラー由来の値と衝突するのは `pbio_error_t` のうち `PBIO_ERROR_FAILED` ただ1つ。他は `-2` 〜 `-11` に落ちるため識別できる。
- `pup_device_get_values()` を直接呼び、`pbio_error_t` と値を分離して保持すれば、両者は切り分けられる。

**対象** spike-rt / external/libpybricks（pbio）
**目的** ET相撲のボトル探索で距離センサが `-1` を返す件について、原因を層構造から切り分け、ソフト側に残された手段を確定する

## 1. 背景

ET相撲は土俵の任意の位置に置かれた力士ボトルを探索する課題であり、超音波センサの検出可否がそのまま得点に直結する。しかし実機では次の状態が観測されている。

- 約 300mm より遠いとほぼ全て `-1` が返る
- ロボット静止・対象静止でも「約5秒ブラインド → 0.3〜1秒検出」を反復し、**有効率は約 10%**（26秒ログ）

物理的には、ボトルの肩・首・キャップ・ペタロイド底が二重曲面であることによる約 13dB の損失が主因とされる。これを回避する最有力手段はセンサ取付高さをボトル胴（直円筒部）へ下げることだが、**競技規約9章が「走行体組立図に準拠しない走行体の使用」を禁止事項として定めているため実施できない。**

したがってハード側の余地はなく、ソフト側に何が残っているかを pbio 層まで降りて確認する必要が生じた。

## 2. 調査方法

1. spike-rt のドライバ実装 `pup_ultrasonic_sensor_distance()` を読解
2. Pybricks 本家 `lib/pbio/include/pbio/error.h` で `pbio_error_t` の定義順を確認
3. 実際にビルドが通っている実装（AnimatoAJS-RCT/EtRobocon2026 の `app/UltrasonicProbeTracer.cpp`）と照合し、モード enum 名を裏取り

## 3. 結果

### 3.1 層構造

pbio は Pybricks の移植可能 I/O ライブラリであり、spike-rt が丸ごと同梱している。SPIKE Prime のモーター・センサはすべてこの層を通る。

```
アプリ（ET相撲のコード）
  ↓
SpikeAPI (C++)         spikeapi::UltrasonicSensor
  ↓
spike-rt drivers (C)   pup_ultrasonic_sensor_distance()
  ↓
pbio                   pup_device_get_values() / pbio_error_t / モード enum
  ↓
LPF2 デバイス           センサ本体
```

**SpikeAPI は `pup_device_t*` を隠蔽している。** したがってセンサの生モードを扱うには pbio まで降りる以外にない。

### 3.2 `-1` は2つの由来を持つ

```c
int32_t pup_ultrasonic_sensor_distance(pup_device_t *pdev) {
  int32_t distance;
  pbio_error_t err = pup_device_get_values(
      pdev, PBIO_IODEV_MODE_PUP_ULTRASONIC_SENSOR__DISTL, &distance);
  if (err != PBIO_SUCCESS) {
    syslog(LOG_ERROR, "...failed.");
    distance = -err;      // ← ここだけが本物のエラー
  }
  return distance;        // ← それ以外は生値。無反射なら -1
}
```

- **DISTL の生値 `-1`** … 「範囲内に反射体なし」。LEGO 公式が *If the Distance Sensor cannot read a valid distance it will return -1* と明記する正常な観測情報
- **`-PBIO_ERROR_FAILED`** … 本物の読み取り失敗

戻り値が `int32_t` 単独であるため、呼び出し側からこの2つは区別できない。

### 3.3 衝突するのは1個だけ

| 値 | 定数 | 備考 |
|---|---|---|
| 0 | `PBIO_SUCCESS` | |
| 1 | `PBIO_ERROR_FAILED` | `-1` になる。DISTL の `-1` と衝突 |
| 2 | `PBIO_ERROR_INVALID_ARG` | |
| 3 | `PBIO_ERROR_IO` | |
| 4 | `PBIO_ERROR_BUSY` | |
| 5 | `PBIO_ERROR_NO_DEV` | |
| 6 | `PBIO_ERROR_NOT_IMPLEMENTED` | |
| 7 | `PBIO_ERROR_NOT_SUPPORTED` | |
| 8 | `PBIO_ERROR_AGAIN` | |
| 9 | `PBIO_ERROR_INVALID_OP` | |
| 10 | `PBIO_ERROR_TIMEDOUT` | |
| 11 | `PBIO_ERROR_CANCELED` | |

他のエラーは `-2` 〜 `-11` に落ちるため識別可能である。**曖昧なのは `-1` ただ1つで、しかもそれが最頻値**というのが問題の構造である。

### 3.4 読めるモードと直読みの手順

```c
#include <spike/pup/ultrasonicsensor.h>

pup_device_t* dev = pup_ultrasonic_sensor_get_device(PBIO_PORT_ID_F);

int32_t value = 0;
pbio_error_t err = pup_device_get_values(
    dev, PBIO_IODEV_MODE_PUP_ULTRASONIC_SENSOR__TRAW, &value);

//   err == 0 && value == -1  → エコーなし（正常）
//   err != 0                 → 本物の読み取り失敗
```

`err` と `value` を分離して保持できる点が本質であり、これにより 3.2 の切り分けが初めて可能になる。

コード上で確認できたモードは4つ。

| モード | 型 | 単位 | レンジ | 内容 |
|---|---|---|---|---|
| `DISTL` | int16 | mm | 0…2500 | 通常の測距（既定） |
| `DISTS` | int16 | mm | 0…320 | 短距離高速。公称 50-300mm ±15mm |
| `TRAW` | int32 | µs | 0…14577 | 生の往復エコー時間 |
| `ADRAW` | int16 | — | 0…1024 | 10bit ADC 生値（受信振幅と**推定**） |

`14577µs × 343m/s ÷ 2 = 2.500m` が DISTL のレンジ上限と一致することから、**TRAW は DISTL の元データ**と判断できる。

### 3.5 モード切替のコスト

- 切替後 **最低 50ms** は stale データが返る（Pybricks の `lego_device_stale_data_delay()`）。手順は「切替 → 50ms 待機 → 1回読み捨て → 本読み」
- したがって**毎周期の切替は成立しない**。フェーズ境界で1回のみなら許容範囲
- DISTL の実効更新は実測 100ms オーダー。制御周期 8ms で読むと同一値を10回以上読むことになる（走査で反射帯が進行方向へ伸びる原因）

## 4. 考察・設計上の含意

### 4.1 `-1` をエラー扱いする実装は、正常な観測情報を捨てている

「エコーあり＝存在の強い証拠／エコーなし＝不在の弱い証拠」という非対称性がある以上、`-1` は「この方位には何もない」という有効な入力として扱うべきである。同様に `SENSOR_INVALID_MM = 900` のような足切りも、DISTL の RAW レンジが 0…2500 である以上、正当な測定値を破棄していることになる。

### 4.2 切り分けは実装可能である

`pup_device_get_values()` を直接呼んで `pbio_error_t` を分離すれば、`-1` の由来は確定できる。実装コストは小さい。

### 4.3 モード運用はフェーズ固定になる

50ms の切替コストにより、走査中に DISTL と ADRAW を往復する設計は取れない。「探索フェーズは1モード固定、接近フェーズで1回だけ切替」が現実的な上限である。

### 4.4 更新レートと制御周期の不整合は既知の副作用を生む

100ms 更新に対し 8ms 周期で読むため、同一値の連続を「反射帯の広がり」と誤認する。中心角を求める際は端の重複値を刈る処理が必要になる。

## 5. 未確認事項

- [ ] **ADRAW が実際に受信振幅を返すか** — 現状は推定。連続値なら自前で閾値を下げられるが未検証
- [ ] **TRAW が DISTL の妥当性判定を迂回できるか** — DISTL が `-1` のとき TRAW に時間が残っているか未検証
- [ ] **DISTS の実検出率** — レンジ 50-300mm は ET相撲の接近帯に合致するが未測定
- [ ] SINGL / LISTN / LIGHT / PING / CALIB は資料上の表のみで、コード上の存在は未確認

> Pybricks 本家の最新 master では、モード enum が `pbio/iodev.h` から別ヘッダへ移動している。**spike-rt がピン留めしている版が正**であり、定数名は使用前に必ずローカルを確認すること。

```
~/etrobo/spike-rt/drivers/include/libcpp/spike/UltrasonicSensor.h
~/etrobo/spike-rt/drivers/include/spike/pup/ultrasonicsensor.h
~/etrobo/spike-rt/drivers/spike/pup/ultrasonicsensor.c
~/etrobo/spike-rt/drivers/spike/pup_device.h
~/etrobo/spike-rt/external/libpybricks/lib/pbio/include/pbio/error.h
~/etrobo/spike-rt/external/libpybricks/lib/pbio/include/pbio/iodev.h
```

## 6. 出典

- `pbio_error_t` の定義順 … Pybricks 本家 `lib/pbio/include/pbio/error.h`
- ドライバ実装の引用 … AnimatoAJS-RCT/EtRobocon2026 `docs/ultrasonicsensor_approve.md`
- モード名4つ … 同リポジトリ `app/UltrasonicProbeTracer.cpp`（ビルドが通っている実装）
- 実機ログの有効率 … 同リポジトリ `docs/log/robot_log_20260802_103515.txt`（26秒、静止ロガー）
- 走行体の改造禁止 … 競技規約9章（[detail/02_競技規約.md](../detail/02_競技規約.md)）

## 7. 次アクション（提案）

- [ ] `pup_device_get_values()` を直接呼ぶ計測用コードを1本作り、`err` と `value` を分離した TSV を BLE へ流す
- [ ] ボトルを 200/300/400/500/600/800mm に置き、DISTL の検出率ベースラインを取得（`err == 0` かつ `50 ≤ value < 2500` を検出と数える）
- [ ] **最優先** 同条件で DISTL → TRAW → ADRAW を順に読み、**DISTL が `-1` のとき TRAW / ADRAW が何を返すか**を確認
- [ ] 300mm / 500mm で DISTS を測定し、DISTL との検出率を比較

> 上記3・4は他チームでも「実機計測待ち」で止まっている項目であり、先に測れば知見として先行できる。

## 8. 関連

- [引き継ぎ_距離の信頼性判定.md](引き継ぎ_距離の信頼性判定.md) — 実測の結果、TRAW を使う判断はすでにここで確定している（本調査はその根拠の裏取り）
- [工夫点_検証プログラム.md](工夫点_検証プログラム.md) §3 — 計測プログラムが TRAW を直接読む理由
