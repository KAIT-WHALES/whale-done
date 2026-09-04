#include "ColorClassifier.hpp"

namespace kait {

CourseColor classifyHsv(int32_t hue, int32_t saturation, int32_t value,
                        const ColorThresholds& thresholds) {
    // 実測した青の窓があるなら、色相・彩度・明度の3軸で先に判定する。
    // 彩度が低い青が無彩色へ落ちるのを避けるため、白黒の判定より前に見る
    if (thresholds.blue.valid &&
        withinColorWindow(hue, saturation, value, thresholds.blue)) {
        return CourseColor::Blue;
    }

    // 彩度が低い領域は色相が不安定なので、明度だけで白黒を決める
    if (saturation < thresholds.achromaticSaturation) {
        if (value <= thresholds.blackValue) {
            return CourseColor::Black;
        }
        if (value >= thresholds.whiteValue) {
            return CourseColor::White;
        }
        return CourseColor::Unknown;
    }

    // 彩度があっても明度が低すぎる場合は黒ラベル（力士ボトル）とみなす
    if (value <= thresholds.blackValue) {
        return CourseColor::Black;
    }

    // 色相を [0,359] に正規化してから境界と比較する
    int32_t normalizedHue = hue % 360;
    if (normalizedHue < 0) {
        normalizedHue += 360;
    }

    // 赤は色相環をまたぐので下端と上端の両方を見る
    if (normalizedHue < thresholds.redHueMax || normalizedHue >= thresholds.redHueMin) {
        return CourseColor::Red;
    }
    if (normalizedHue < thresholds.yellowHueMax) {
        return CourseColor::Yellow;
    }
    if (normalizedHue < thresholds.greenHueMax) {
        return CourseColor::Green;
    }
    if (normalizedHue < thresholds.blueHueMax) {
        // 実測窓があるのにそこへ入らなかったものは、色相が青の帯でも青としない。
        // 影や光沢のような「青っぽいだけのもの」を弾くのが窓の役目なので、
        // ここで色相だけを理由に青へ戻してしまうと意味がなくなる
        if (thresholds.blue.valid) {
            return CourseColor::Unknown;
        }
        return CourseColor::Blue;
    }
    return CourseColor::Unknown;
}

bool withinColorWindow(int32_t hue, int32_t saturation, int32_t value,
                       const CalibratedColor& window) {
    if (!window.valid) {
        return false;
    }
    int32_t h = hue % 360;
    if (h < 0) {
        h += 360;
    }
    return h >= window.hueMin && h <= window.hueMax &&
           saturation >= window.saturationMin && saturation <= window.saturationMax &&
           value >= window.valueMin && value <= window.valueMax;
}

const char* toColorName(CourseColor color) {
    switch (color) {
        case CourseColor::Black:  return "黒";
        case CourseColor::White:  return "白";
        case CourseColor::Red:    return "赤";
        case CourseColor::Yellow: return "黄";
        case CourseColor::Green:  return "緑";
        case CourseColor::Blue:   return "青";
        case CourseColor::Unknown:
        default:                  return "不明";
    }
}

}  // namespace kait
