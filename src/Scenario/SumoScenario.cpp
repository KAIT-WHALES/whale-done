#include "SumoScenario.hpp"

#include "../Scene/BottleSearchScene.hpp"
#include "../Scene/ForkScanScene.hpp"
#include "../Calculation/utility.hpp"

namespace kait {

namespace {

// ══ 実機で合わせるのはここだけ ═══════════════════════════════════════════
// 手順1：移動（ライントレース）
constexpr double kMoveDistanceMm      = 100.0;
constexpr int    kMovePower           = 40;

// 手順2/4/5：向き直りの共通設定
constexpr double kHeadingToleranceDeg = 9.0;
constexpr int    kTurnPower           = 25;

// 手順3：ボトル探索
constexpr double kScanMaxAngleDeg     = 180.0;
constexpr double kScanStepAngleDeg    = 30.0;
constexpr double kScanPauseSec        = 0.3;
constexpr int    kScanTurnPower       = 25;
constexpr int32_t kBottleThresholdMm  = 200;
constexpr double kLineIgnoreMarginDeg = 10.0;  // 最大旋回角付近で黒線検知を無視する余裕角度
constexpr double kMinArmRotationDeg   = 20.0;  // 開始ラインの誤検知を無視する最低旋回量
constexpr int    kRequiredHits        = 2;     // 1回の停止で「発見」とみなす最低ヒット数

// 手順6：ボトルへの直線接近
constexpr int    kApproachPower       = 35;
constexpr int32_t kApproachStopMm     = 80;    // ソナー実測でここまで近づいたら停止
constexpr double kApproachMaxMm       = 400.0; // ソナーが不安定な場合の保険（積算走行距離）

// 手順7：押し出し
constexpr int    kPushPower           = 40;
// ═════════════════════════════════════════════════════════════════════════

}  // namespace

SumoScenario::SumoScenario()
    : ScriptScenario("SumoScenario"), bottleSampler_(kBottleThresholdMm) {}

void SumoScenario::compose(Script& s, RobotContext& ctx) {
    // 探索セッションの開始時に一度だけ、確定済みの検知結果まで含めて消す。
    bottleSampler_.reset();

    // Lコース=+1 / Rコース=-1。フィールドがLコースと線対称なため、
    // 旋回方向と目標方位はこの符号を掛けるだけで両コースに対応する。
    const double sign = ctx.calibration.isLeftCourse ? 1.0 : -1.0;

    // 探索の旋回方向：Lコースは左（負値）、Rコースは右（正値）
    const int searchTurnPower = static_cast<int>(-sign * static_cast<double>(kScanTurnPower));

    s.scene("1_移動")
        .lineTrace(kMovePower)
        .untilDistanceMm(kMoveDistanceMm);

    // heading=0 は「前方（灰色の円の方向）」の定義そのものなので、コースの左右に関わらず同じ。
    s.scene("2_姿勢補正")
        .turnToDeg(0)
        .power(kTurnPower)
        .toleranceDeg(kHeadingToleranceDeg);

    // 旋回⇄停止を往復する本物の状態機械なので、ここだけはシーンクラスのまま。
    s.scene("3_探索")
        .use<BottleSearchScene>(bottleSampler_, BottleSearchScene::Config{
            utility::degToRad(kScanMaxAngleDeg),
            utility::degToRad(kScanStepAngleDeg),
            kScanPauseSec,
            searchTurnPower,
            kRequiredHits,
            kBottleThresholdMm,
            utility::degToRad(kLineIgnoreMarginDeg),
            utility::degToRad(kMinArmRotationDeg),
        });

    // 代替フロー。手順3で見つかっていれば入らない。
    s.scene("4_代替探索")
        .use<ForkScanScene>()
        .skipIf([this](RobotContext&) { return bottleSampler_.found(); });

    s.scene("5_向き直り")
        .turnToward(bottleSampler_)
        .power(kTurnPower)
        .toleranceDeg(kHeadingToleranceDeg);

    // 本来の終了条件はソナーの実測値。積算走行距離は保険なので後に書く（＝優先度が低い）。
    s.scene("6_接近")
        .straight(kApproachPower)
        .untilNearerThanMm(bottleSampler_, kApproachStopMm)
        .orDistanceMm(kApproachMaxMm);

    // 押し出し方向が「コースの左側」になるよう向き直る。絶対方位はL/Rで反転する。
    s.scene("7_押出姿勢")
        .turnToDeg(sign * 90.0)
        .power(kTurnPower)
        .toleranceDeg(kHeadingToleranceDeg);

    s.scene("8_押出")
        .straight(kPushPower)
        .untilBlackLine();
}

}  // namespace kait
