#pragma once
#include <cstdint>

namespace kait {

// コース上で識別したい色。
// カラーセンサのHSV値から ColorClassifier が判別する。
enum class CourseColor {
    Unknown,
    Black,
    White,
    Red,
    Yellow,
    Green,
    Blue,
};

// 色判別のしきい値。試走会でコースの照明に合わせて調整する前提で、
// すべて外から差し替えられるようにしている。
// 色相(h)は [0,359]、彩度(s)・明度(v)は [0,100] を想定する。
struct ColorThresholds {
    // 無彩色の判定。彩度がこれ未満なら明度だけで白黒を決める
    int32_t achromaticSaturation {25};
    // 明度がこれ以下なら黒とみなす
    int32_t blackValue {20};
    // 明度がこれ以上なら白とみなす
    int32_t whiteValue {55};

    // 有彩色の色相境界（下限を含み、上限を含まない）
    int32_t redHueMax {20};      // [0, 20)   と [redHueMin, 360) が赤
    int32_t yellowHueMax {75};   // [20, 75)  が黄
    int32_t greenHueMax {165};   // [75, 165) が緑
    int32_t blueHueMax {265};    // [165,265) が青
    int32_t redHueMin {330};     // [330,360) も赤
};

// 実測した青マーカーのHSVをもとに、青の色相帯を測った値の中心へ寄せる。
//
// 色相の帯はコース印刷と会場照明で動くので、既定値のままだと
// 会場によっては青を拾えない。シナリオの区切りが青の検知なので、
// ここがずれると何も切り替わらなくなる。
//
// measuredHue を中心に ±hueTolerance を青の帯とし、
// 隣の帯（緑側・赤側）とぶつからないように丸める。
// 測った彩度が低いときは、無彩色とみなす閾値もそれより下へ下げる。
ColorThresholds calibrateBlueBand(const ColorThresholds& base,
                                  int32_t measuredHue,
                                  int32_t measuredSaturation,
                                  int32_t hueTolerance = 35);

// HSV値からコース上の色を判別する。
// 判別できない場合は CourseColor::Unknown を返す。
CourseColor classifyHsv(int32_t hue, int32_t saturation, int32_t value,
                        const ColorThresholds& thresholds = ColorThresholds{});

// ログ出力用の色名（日本語）
const char* toColorName(CourseColor color);

}  // namespace kait
