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
 */
class UltrasonicSensor {
public:
    /**
     * TRAW[µs] → 距離[mm]。音速 343m/s、往復なので ÷2、µs→s で ÷1000 → まとめて ÷2000。
     *
     * 以前ここが 0.3375（÷2 を落とした値）になっていて、返る距離が実際の約2倍だった。
     * 真値202.5mmと分かっている場所の実測で、生値 846µs を145mm・1563µs を268mm と
     * 読むのが正しい（doc/team/引き継ぎ_距離の信頼性判定.md §2.2）。この値なら一致する。
     * tools/sim/ の偽物も同じ 343/2000 を使っている。
     */
    static constexpr double kSoundMmPerUs = 343.0 / 2000.0;
    /** これを超える TRAW は測定範囲外とみなす。32767 はエコーなしを表す */
    static constexpr int32_t kRawMaxUs = 30000;
    /** 値が取れなかったときに返す距離 */
    static constexpr double kInvalidDistance = -1.0;

    UltrasonicSensor();

    /** SPIKE API の DISTL による距離[mm] */
    int32_t getDistance();

    /**
     * pbio TRAW から求めた距離[mm]。
     * エコーなし・測定範囲外・pbio エラーのときは `kInvalidDistance`(-1) を返す。
     *
     * ⚠️ この値をmmのしきい値で絞って「近さ」を判定しないこと。TRAWの往復時間から
     * 求めた距離は実測とずれが大きく、しきい値判定に使うと本来検知すべき範囲でも
     * 外れてしまう（探索中にボトルを見失う）。近さの判定はDISTL（`getDistance`）を使う。
     */
    double getRawDistance();

    /** `getRawDistance()` でエコーが取れたら true（＝視界のどこかに物がある）。距離は問わない。 */
    bool getRawPresence();

private:
    /** 初回の TRAW 読み取り時にモードを切り替える（切替に 50ms かかるので一度だけ） */
    void primeRawMode();

    spikeapi::UltrasonicSensor ultraSonicSensor_;
    pup_device_t* device_;
    bool rawPrimed_;
};

}  // namespace kait
