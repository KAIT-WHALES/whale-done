#include "SampleScenario.hpp"

namespace kait {

SampleScenario::SampleScenario() : ScriptScenario("SampleScenario") {}

// シナリオは「走らせたいシーンを上から順に書く」だけで作れる。
// 使える書き方の一覧は src/Scene/Script.hpp の先頭にまとまっている。
//
// 覚えることは2つだけ。
//   1. どう走るか   … straight / lineTrace / spin / turnToDeg / stay
//   2. いつ止まるか … until... で始まるもの（何個でも書ける。書いた順が優先度）
void SampleScenario::compose(Script& s, RobotContext& ctx) {
    (void)ctx;

    // 300mm まっすぐ進む。
    s.scene("1_前進")
        .straight(40)
        .untilDistanceMm(300.0);

    // その場で右に90度回る。回りすぎないよう、3秒経ったら諦める保険もつける。
    // 終了条件は書いた順に評価されるので、「回りきった」が先、「時間切れ」が後。
    s.scene("2_右に90度")
        .spin(25)
        .untilRotationDeg(90.0)
        .untilSec(3.0);

    // 前方（0度）に向き直る。向き直りは終了条件を書かなくても
    // 「目標の向きに着いたら止まる」が自動でつく。
    s.scene("3_前を向く")
        .turnToDeg(0)
        .power(25)
        .toleranceDeg(5.0);

    // 黒線をなぞって進み、1秒たったら終わる。
    // skipIf をつけると、条件が真のときだけこのシーンを飛ばせる。
    s.scene("4_ライントレース")
        .lineTrace(40)
        .untilSec(1.0)
        .skipIf([](RobotContext& c) { return !c.calibration.isLeftCourse; });
}

}  // namespace kait
