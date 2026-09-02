#pragma once
#include <libcpp/spike/UltrasonicSensor.h>
#include <cstdint>

extern "C" {
#include <spike/pup/ultrasonicsensor.h>
}

namespace kait {

/**
 * 超音波センサ。
 *
 * SPIKE API の DISTL（`getDistance`）に加えて、pbio の **TRAW**（往復エコー時間 [µs]）を
 * 直接読む経路を持つ。DISTL は弱いエコーを -1 に落とすため、曲面で黒ラベルの力士ボトルが
 * 見えないことがある。TRAW は生の飛行時間なのでエコーさえ返れば値が取れる。
 *
 * ⚠️ **DISTL 系と TRAW 系を混ぜて呼ばないこと。**
 * pbio はモードを切り替えるたびに 50ms 待つ。`getDistance()` と `getRawDistance()` を
 * 交互に呼ぶと 1 回ごとに 50ms 掛かり、制御周期に間に合わなくなる。
 * どちらか一方に統一して使う。
 *
 * ⚠️ **pbio は TRAW にスケーリングを掛けない。**
 * `pup_device_get_values()` はセンサが送ってきた生値をキャストして返すだけで、
 * LPF2 が申告する単位情報（RAW/SI レンジ、単位文字列）は uartdev.c で捨てられている。
 * そのため「TRAW の単位が本当に µs か」「固定オフセットがいくつか」は実測でしか決まらない。
 * 生値がほしいときは `getRawTimeUs()`、mm 換算がほしいときは `getRawDistance()` を使う。
 */
class UltrasonicSensor {
public:
    /** TRAW[µs] → 距離[mm]。音速 343m/s、往復なので ÷2、µs→s で ÷1000 → まとめて ÷2000 */
    static constexpr double kSoundMmPerUs = 343.0 / 2000.0;
    /** これを超える TRAW は測定範囲外とみなす。32767 はエコーなしを表す */
    static constexpr int32_t kRawMaxUs = 30000;
    /** TRAW が読めなかったときに返す値。実測値と衝突しない番兵にする */
    static constexpr int32_t kInvalidRawTime = INT32_MIN;
    /** 値が取れなかったときに返す距離 */
    static constexpr double kInvalidDistance = -1.0;
    /** ボトル有無を判定する既定のしきい値[mm] */
    static constexpr double kDefaultPresenceMm = 450.0;

    UltrasonicSensor();

    /** SPIKE API の DISTL による距離[mm] */
    int32_t getDistance();

    /**
     * pbio TRAW の生値。**単位変換もレンジ判定もしない**（較正用）。
     * pbio エラーのときだけ `kInvalidRawTime` を返す。
     * エコーなしを表す値（32767 とみられる）もそのまま返るので、呼び出し側で判断すること。
     */
    int32_t getRawTimeUs();

    /**
     * pbio TRAW から求めた距離[mm]。
     * エコーなし・測定範囲外・pbio エラーのときは `kInvalidDistance`(-1) を返す。
     */
    double getRawDistance();

    /**
     * `getRawDistance()` がしきい値以内なら true（＝目の前に物がある）。
     * 値が取れなかったときは false。
     */
    bool getRawPresence();

    void setPresenceThresholdMm(double mm) { presenceThresholdMm_ = mm; }
    double getPresenceThresholdMm() const { return presenceThresholdMm_; }

private:
    /** 初回の TRAW 読み取り時にモードを切り替える（切替に 50ms かかるので一度だけ） */
    void primeRawMode();

    spikeapi::UltrasonicSensor ultraSonicSensor_;
    pup_device_t* device_;
    double presenceThresholdMm_;
    bool rawPrimed_;
};

}  // namespace kait
