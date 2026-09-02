#pragma once

namespace kait {

class UltrasonicSensor;
class Display;

/**
 * TRAW 計測モード。**pbio の TRAW 生値だけ**を Bluetooth シリアルへ CSV で吐き続ける。
 * 距離換算もフィルタもしない。距離補正の係数を実測で決めるための調査用。
 *
 * ## 使い方
 *
 * 1. `TRAW_PROBE=1 make build && make upload`（`Makefile.inc` の既定値を 1 にしても同じ）
 * 2. ハブに 'T' が出たら Bluetooth シリアルで接続する（接続するまで待ち続ける）
 * 3. ターミナルのログをファイルに保存する（TeraTerm のログ、`screen -L` など）
 *
 * ## 出力
 *
 * ```
 * # TRAW probe ...
 * seq,us,traw
 * 0,0,1234
 * 1,5012,1234
 * ```
 *
 * - `seq` : 読み取り回数。欠番が出ていないかの確認用
 * - `us`  : 計測開始からの経過時間[µs]（uint32 なので約71分で一周する）
 * - `traw`: pup_device_get_values() が返した TRAW の生値。無加工
 *   - pbio がエラーを返したときだけ `UltrasonicSensor::kInvalidRawTime`(INT32_MIN)
 *   - エコーなしを表す値（32767 とみられる）もそのまま出る
 *
 * ## 最初に見るべきこと
 *
 * - **`traw` が何 µs 刻みで更新されるか**：pbio は最後に受信した値を返すだけで、
 *   読んでも新しい測定は起きない。連続する同じ値を潰すと実効更新周期が分かる。
 * - **既知距離2点での傾き**：`a = (d2 - d1) / (t2 - t1)` が 0.1715 mm/µs なら単位は µs。
 *   そのときの切片 `b = d1 - a * t1` が固定オフセット。
 *
 * この関数は戻らない（無限ループ）。
 */
void runTrawProbe(UltrasonicSensor& sensor, Display& display);

}  // namespace kait
