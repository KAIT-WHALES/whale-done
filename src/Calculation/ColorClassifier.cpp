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

namespace {

int32_t clampTo(int32_t value, int32_t low, int32_t high) {
    if (value < low)  return low;
    if (value > high) return high;
    return value;
}

}  // namespace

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

ColorThresholds calibrateBlue(const ColorThresholds& base,
                              int32_t hueMin, int32_t hueMax,
                              int32_t saturationMin, int32_t saturationMax,
                              int32_t valueMin, int32_t valueMax,
                              const ColorWindowMargin& margin) {
    ColorThresholds t = base;

    CalibratedColor w;
    w.valid = true;
    w.hueMin = clampTo(hueMin - margin.hue, 0, 359);
    w.hueMax = clampTo(hueMax + margin.hue, 0, 359);
    w.saturationMin = clampTo(saturationMin - margin.saturation, 0, 100);
    w.saturationMax = clampTo(saturationMax + margin.saturation, 0, 100);
    w.valueMin = clampTo(valueMin - margin.value, 0, 100);
    w.valueMax = clampTo(valueMax + margin.value, 0, 100);
    t.blue = w;

    // 窓が使えないときのために色相帯も寄せておく。
    // 隣の帯とぶつからないよう丸め、帯が潰れないようにする
    int32_t lower = w.hueMin;
    int32_t upper = w.hueMax + 1;
    if (lower < t.yellowHueMax + 5) {
        lower = t.yellowHueMax + 5;
    }
    if (upper > t.redHueMin - 5) {
        upper = t.redHueMin - 5;
    }
    if (upper <= lower + 10) {
        upper = lower + 10;
    }
    t.greenHueMax = lower;
    t.blueHueMax = upper;

    // 測った彩度より高いしきい値だと、その青が無彩色に落ちてしまう
    const int32_t saturationFloor = saturationMin - 8;
    if (saturationFloor < t.achromaticSaturation) {
        t.achromaticSaturation = (saturationFloor > 5) ? saturationFloor : 5;
    }

    return t;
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
