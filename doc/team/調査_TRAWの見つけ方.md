# 調査：超音波センサの TRAW をどうやって見つけたか

**結論**
- SPIKE API の `getDistance()` が返しているのは、センサの **DISTL モード**（加工済みの距離 [mm]）だけだった。DISTL はエコーが弱いと `-1` を返すので、曲面のペットボトルではほとんど値が出ない。
- SPIKE API の下には **pbio**（Pybricks の I/O ライブラリ）があり、センサには DISTL のほかに **DISTS・TRAW・ADRAW** のモードがある。SPIKE API からは選べないので、pbio の `pup_device_get_values()` を直接呼んで読む。
- 実機で DISTL・TRAW・DISTS を試し、**ボトルが見えたのは TRAW だけ**だった（検知 39/39）。そのため TRAW を使うことにした。

**元にした資料**
- [pbio調査_超音波センサ生モード直読み.md](pbio調査_超音波センサ生モード直読み.md)：層構造、`-1` の由来、モードの一覧
- [引き継ぎ_距離の信頼性判定.md](引き継ぎ_距離の信頼性判定.md)：TRAW での実測データ
- [調査結果.md](調査結果.md)：TRAW と DISTL の関係
- [工夫点_検証プログラム.md](工夫点_検証プログラム.md)：計測プログラムの設計
- リポジトリ `KAIT-WHALES/sumo-probe-detect`（計測プログラム）、`KAIT-WHALES/study_ultrasonic`（DISTL と TRAW の比較プログラム）

## 1. きっかけ

ET相撲では、土俵に置かれた力士ボトル（ペットボトル）を超音波センサで探す。ところが実機では、`getDistance()` がほとんど `-1` を返した。

- 約 300mm より遠いと、ほぼ全て `-1`
- 走行体もボトルも止めたままでも、「約5秒何も見えない → 0.3〜1秒だけ見える」を繰り返す。有効な値が出たのは**約 10%**（他チームの 26 秒の静止ログ）

ボトルは肩・首・キャップ・底が二重の曲面になっていて、反射が約 13dB 弱まるとされる。センサをボトルの胴（まっすぐな円筒部）の高さまで下げれば改善が見込めるが、**競技規約9章が走行体の改造を禁止しているので、ハード側では手が打てない**。

なお、平らな壁なら SPIKE API でも普通に測れる（壁まで物差しで 300mm のとき、DISTL は 295mm）。問題はボトルが曲面であることに限られる。

そこで、ソフト側に何が残っているかを確かめるため、SPIKE API の中を下の層へ追っていった。

## 2. SPIKE API の中を追う

### 2.1 SPIKE API の下に pbio があった

SPIKE-RT の C API の型には、最初から `pbio_` が付いている（ポート指定の `PBIO_PORT_ID_F`、戻り値の `pbio_error_t` など。[07_SPIKE-RT_API.md](../detail/07_SPIKE-RT_API.md)）。これは、SPIKE-RT が **Pybricks**（SPIKE Prime ハブを MicroPython で動かすオープンソースのファームウェア）の I/O ライブラリ **pbio** を丸ごと取り込んでいるため（`spike-rt/external/libpybricks/lib/pbio/`）。モーターもセンサも、最後はすべて pbio を通る。

```
アプリ（ET相撲のコード）
  ↓
SpikeAPI (C++)         spikeapi::UltrasonicSensor::getDistance()
  ↓
spike-rt drivers (C)   pup_ultrasonic_sensor_distance()
  ↓
pbio                   pup_device_get_values() / pbio_error_t / モードの enum
  ↓
LPF2 デバイス           センサ本体（エコーの判定はここで行う）
```

C++ の SpikeAPI は、センサのハンドル `pup_device_t*` を外に出していない。そのため、センサの別のモードを使うには pbio まで降りるしかない。

### 2.2 ドライバのソースを読む

`getDistance()` が呼んでいる SPIKE-RT のドライバは、次のようになっていた。

```c
int32_t pup_ultrasonic_sensor_distance(pup_device_t *pdev) {
  int32_t distance;
  pbio_error_t err = pup_device_get_values(
      pdev, PBIO_IODEV_MODE_PUP_ULTRASONIC_SENSOR__DISTL, &distance);
  if (err != PBIO_SUCCESS) {
    distance = -err;      // 本当の読み取り失敗
  }
  return distance;        // それ以外は DISTL の値そのまま。反射体なしなら -1
}
```

ここから2つのことが分かった。

1. **SPIKE API は、pbio の `pup_device_get_values()` を DISTL モード固定で呼んでいるだけ**。モードを引数で変えれば、別の値も読めるはずだ。
2. **`-1` には2つの由来がある**
   - DISTL の値としての `-1`：「範囲内に反射体なし」。LEGO 公式も *If the Distance Sensor cannot read a valid distance it will return -1* と書いている、正常な観測値
   - `-PBIO_ERROR_FAILED`（= `-1`）：本当の読み取り失敗。ほかのエラーは `-2`〜`-11` になるので区別できるが、これだけ重なる

戻り値が `int32_t` 1つなので、呼ぶ側はこの2つを区別できない。`pup_device_get_values()` を直接呼べば、エラー（`pbio_error_t`）と値を別々に受け取れる。

### 2.3 pbio のヘッダでモードを探す

pbio のヘッダ（`pbio/iodev.h`）を見ると、超音波センサには DISTL のほかにもモードがあった。

| モード | 型 | 単位 | 範囲 | 内容 |
|---|---|---|---|---|
| `DISTL` | int16 | mm | 0…2500 | 通常の測距。**SPIKE API が使っているのはこれだけ** |
| `DISTS` | int16 | mm | 0…320 | 近距離用。公称 50〜300mm ±15mm |
| `TRAW` | int32 | µs | 0…14577 | **エコーが返るまでの生の時間** |
| `ADRAW` | int16 | — | 0…1024 | 10bit ADC の生値（受信の強さと**推定**。未検証） |

TRAW の範囲の上限 14577µs を「音速 343m/s で往復」として換算すると 2.500m になり、DISTL の上限と一致する。そこから、**TRAW は DISTL の元になっている生データ**だと判断した。DISTL は TRAW を加工したもので、その途中でエコーの弱い測定を `-1` に落としているのではないか、という見立てになる。

### 2.4 モード名の裏取り

pbio は版によってモードの enum の置き場所や名前が変わる（Pybricks 本家の最新 master では `pbio/iodev.h` から別のヘッダへ移っている）。そこで、**実際にビルドが通っている他チームのコード**（AnimatoAJS-RCT/EtRobocon2026 の `app/UltrasonicProbeTracer.cpp`）と照らし合わせて、モード名を確認した。SPIKE-RT が固定している版のヘッダが正しい名前なので、使う前に必ずローカルのヘッダを確認すること。

```
~/etrobo/spike-rt/drivers/spike/pup/ultrasonicsensor.c
~/etrobo/spike-rt/external/libpybricks/lib/pbio/include/pbio/error.h
~/etrobo/spike-rt/external/libpybricks/lib/pbio/include/pbio/iodev.h
```

## 3. TRAW の読み方

```c
#include <spike/pup/ultrasonicsensor.h>
#include <pbio/iodev.h>

pup_device_t* dev = pup_ultrasonic_sensor_get_device(PBIO_PORT_ID_F);

int32_t value = 0;
pbio_error_t err = pup_device_get_values(
    dev, PBIO_IODEV_MODE_PUP_ULTRASONIC_SENSOR__TRAW, &value);

//   err != PBIO_SUCCESS → 本当の読み取り失敗
//   value == 32767      → エコーなし
//   それ以外             → エコーが返るまでの時間 [µs]
```

**注意：モードの切替は遅い**
- モードを切り替えると、最低 **50ms** は前のモードの値が返る（Pybricks の `lego_device_stale_data_delay()`）。手順は「切替 → 1回読んで捨てる → 本番の読み取り」。
- そのため、**DISTL と TRAW を毎周期行き来することはできない**。探索中は TRAW に固定し、近づくときに1回だけ DISTL に切り替える、といった使い方になる。
- 本プロジェクトの実装は `src/Device/UltrasonicSensor.cpp` の `getRawDistance()`。最初の1回だけ TRAW に切り替え、2回目を捨ててから使っている。

## 4. 実機で確かめた順番

調べただけでは TRAW でボトルが見えるかは分からないので、計測プログラム `sumo-probe-detect` で実機を使って確かめた。走行体を旋回させながら 180° を往復で走査し、ボトルを検知できるかを数える。

| 日付 | コミット | やったこと | 結果 |
|---|---|---|---|
| 2026-08-26 | `255a822`〜`9c31def` | SPIKE API（DISTL）で走査 | DISTL は弱いエコーを `-1` に落とし、ボトルでは当てにならない |
| 2026-08-27 09:54 | `3e8ec3e` | **pbio の TRAW を直接読むように変更** | — |
| 2026-08-27 12:03 | （ログの時刻） | TRAW で学校で計測 | **検知 39/39（100%）** |
| 2026-08-27 13:04 | `2c2f33f` | 近距離用の DISTS に変更（依頼による） | **DISTS でもボトルが見えない**。TRAW に戻すことにした |
| 2026-08-31 | whale-done `d8d9be6` | 本番のコードに TRAW を入れる | — |
| 2026-09-04 | study_ultrasonic `6ca5aad` | DISTL と TRAW を並べてログに出し、換算を調べる | 5章 |

> `sumo-probe-detect` の `continuous-scan` ブランチは、今も `2c2f33f`（DISTS）のまま。TRAW に戻すコミットはまだない。DISTS で見えなかったという計測の数値も残っていない。

2026-08-27 の計測の条件と結果（[引き継ぎ_距離の信頼性判定.md](引き継ぎ_距離の信頼性判定.md) §2）：

| | 1-1（距離235mm・左40°） | 1-2（距離235mm・左53°） |
|---|---|---|
| 検知率 | 19/19 | 20/20 |
| 方位の誤差（凹みの中央） | 平均 −1.9°、σ 4.4° | 平均 −1.1°、σ 5.3° |

## 5. TRAW から距離への換算

`study_ultrasonic` で DISTL と TRAW を並べて出すと、ふつうの式（音速 343m/s、往復なので ÷2）では距離が**実際の半分**になった（[調査結果.md](調査結果.md)）。

```
DISTL=1388mm TRAW=4136us(709mm)   ← (709mm) は ÷2 ありで換算した値
DISTL=765mm  TRAW=2262us(387mm)
```

物差しで確かめると、壁まで 300mm で TRAW は 901µs、DISTL は 295mm だった。**÷2 をしない係数 0.3375mm/µs** で換算すると 304mm になって合う。本プロジェクトではこの係数を使っている（`src/Device/UltrasonicSensor.hpp` の `kSoundMmPerUs`）。TRAW が片道の時間に相当する値を返しているように見えるが、なぜそうなるかは分かっていない。

> 2.3 の「14577µs ÷2 = 2.500m で DISTL の上限と一致」は ÷2 ありの計算で、この実測とは合わない。TRAW が DISTL の元データだという判断は、範囲の上限からの推定にとどまる。

## 6. TRAW で分かること・分からないこと

- **分かる**：その方向に何かあるか（エコーが返ったか）と、その方向。検知 100%、方位の誤差 σ 4〜5°。
- **分からない**：ボトルまでの距離。ボトルに対する TRAW は 846µs か 1563µs の2つにほぼ固まり、実際の距離とは関係なく出た（正答率 0/881 サンプル）。846µs は 1111 回測って標準偏差 0.4µs しかなく、本物の飛行時間とは考えにくいので、**測距に失敗したときの固定値**と判断した。

そのため本番のコードでは、TRAW は「何かあるか」と方位の判定にだけ使い、距離が必要な接近には DISTL を使っている（[sumo.md](../sumo.md)）。

> [引き継ぎ_距離の信頼性判定.md](引き継ぎ_距離の信頼性判定.md) の「145mm / 268mm」は、÷2 ありの係数で換算した値。0.3375 で換算し直すと約 285mm / 527mm になる。どちらでも実際の距離 202.5mm とは合わない。

## 7. 分かっていないこと

- [ ] TRAW がエコーの強弱をどこまで無視できるか。エコーの判定はセンサ本体のマイコンが行っていて、ハブ側からは見えない
- [ ] DISTL が `-1` のとき、TRAW と ADRAW が何を返すか
- [ ] ADRAW が本当に受信の強さを返すか
- [ ] 遠い層（320mm、400mm）でのボトルの検知率
- [ ] DISTL でボトルを何 mm まで検知できるか（200〜800mm に置いた検出率）
- [ ] 計測した CSV は `sumo-probe-detect` の `pc/logs/` にあるが、Git の管理対象外でどのリポジトリにも入っていない
