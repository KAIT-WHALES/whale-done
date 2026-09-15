#include "ColorClassifier.hpp"

#include <cstdint>

namespace kait {

CourseColor classifyHsv(int32_t hue, int32_t saturation, int32_t value,
                        const ColorThresholds& thresholds) {
    // 実測した黒の窓があるなら、何よりも先に黒を弾く。
    // 黒は明度が低いだけで色相・彩度は青とよく似た値を返すので、
    // 青の窓を先に見ると、窓を少し広げただけで黒が青になってしまう。
    // 「黒線の上か青線の上か」を分けるのが目的なので、
    // 迷ったら黒、というこの順番が要になる。
    if (thresholds.black.valid &&
        withinColorWindow(hue, saturation, value, thresholds.black)) {
        return CourseColor::Black;
    }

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

int32_t hsvMatchCost(int32_t hue, int32_t saturation, int32_t value,
                     const ColorReference& reference) {
    // 彩度が極端に低いところでは色相は当てにならないので見ない。
    // （SPIKE-RT 側の変換も s<=3 で色相を0に潰している）
    int32_t hueError = 0;
    if (reference.saturation > 5 && saturation > 5) {
        int32_t h = hue % 360;
        if (h < 0) {
            h += 360;
        }
        hueError = h > reference.hue ? h - reference.hue : reference.hue - h;
        if (hueError > 180) {
            hueError = 360 - hueError;
        }
    }

    const int32_t saturationError = saturation > reference.saturation
                                        ? saturation - reference.saturation
                                        : reference.saturation - saturation;
    const int32_t valueError = value > reference.value
                                   ? value - reference.value
                                   : reference.value - value;

    // 重みは pbio と同じ。彩度の差をもっとも重く見るが、
    // 黒と青を分けるのは実際には明度なので、明度にも色相より重い重みを置く。
    return hueError * hueError
         + 5 * saturationError * saturationError
         + 2 * valueError * valueError;
}

namespace {

void considerReference(int32_t hue, int32_t saturation, int32_t value,
                       const ColorReference& reference, CourseColor color,
                       CourseColor& bestColor, int32_t& bestCost,
                       CourseColor& secondColor, int32_t& secondCost) {
    if (!reference.valid) {
        return;
    }
    const int32_t cost = hsvMatchCost(hue, saturation, value, reference);
    if (cost < bestCost) {
        secondCost = bestCost;
        secondColor = bestColor;
        bestCost = cost;
        bestColor = color;
    } else if (cost < secondCost) {
        secondCost = cost;
        secondColor = color;
    }
}

}  // namespace

CourseColor classifyByNearestReference(int32_t hue, int32_t saturation, int32_t value,
                                       const ColorReferences& references) {
    CourseColor bestColor = CourseColor::Unknown;
    CourseColor secondCostColor = CourseColor::Unknown;
    int32_t bestCost = INT32_MAX;
    int32_t secondCost = INT32_MAX;

    considerReference(hue, saturation, value, references.blue,  CourseColor::Blue,
                      bestColor, bestCost, secondCostColor, secondCost);
    considerReference(hue, saturation, value, references.blueEdge, CourseColor::Blue,
                      bestColor, bestCost, secondCostColor, secondCost);
    considerReference(hue, saturation, value, references.black, CourseColor::Black,
                      bestColor, bestCost, secondCostColor, secondCost);
    considerReference(hue, saturation, value, references.white, CourseColor::White,
                      bestColor, bestCost, secondCostColor, secondCost);

    if (bestColor == CourseColor::Unknown) {
        return CourseColor::Unknown;
    }
    if (secondCost == INT32_MAX) {
        // 候補が1つしかないなら比べようがない
        return bestColor;
    }

    // 2位と十分に差が付いていなければ、どちらとも言わない。
    // ただし青の中央とエッジのように、1位と2位が同じ色なら差は要らない。
    if (bestColor == CourseColor::Blue &&
        references.blue.valid && references.blueEdge.valid &&
        secondCostColor == CourseColor::Blue) {
        return bestColor;
    }
    const int32_t ratio = references.requiredCostRatioPercent > 0
                              ? references.requiredCostRatioPercent
                              : 100;
    if (static_cast<int64_t>(bestCost) * ratio > static_cast<int64_t>(secondCost) * 100) {
        return CourseColor::Unknown;
    }
    return bestColor;
}

ColorThresholds clampBlueWindowAboveBlack(const ColorThresholds& base,
                                          const CalibratedColor& measuredBlue,
                                          const CalibratedColor& measuredBlack,
                                          int32_t guardPercent) {
    ColorThresholds t = base;
    if (!measuredBlack.valid) {
        return t;
    }

    // 明度の境界。既定は黒の実測上限のすぐ上。
    int32_t boundary = measuredBlack.valueMax + 1;

    if (measuredBlue.valid) {
        if (measuredBlue.valueMin > measuredBlack.valueMax) {
            // 黒の上限と青の下限のあいだに境界を置く
            const int32_t percent = clampTo(guardPercent, 0, 100);
            const int32_t gap = measuredBlue.valueMin - measuredBlack.valueMax;
            boundary = measuredBlack.valueMax + gap * percent / 100;
            if (boundary <= measuredBlack.valueMax) {
                boundary = measuredBlack.valueMax + 1;
            }
        } else {
            // 明度で分離できていない（黒と青の明度が重なっている）。
            // 青を取りこぼしてでも黒を青と言わないことを優先し、
            // 青の実測下限をそのまま境界にする。
            boundary = measuredBlue.valueMin;
        }
    }
    boundary = clampTo(boundary, 1, 100);

    // 黒の窓。色相と彩度はわざと開けっぱなしにする。
    // 黒の上では chroma が小さく、色相も彩度も意味のある値にならない
    // （比なので彩度だけは大きく出る）。信じられるのは明度だけなので、
    // 「明度が境界より下なら何色に見えていても黒」とする。
    CalibratedColor blackWindow {};
    blackWindow.valid = true;
    blackWindow.hueMin = 0;
    blackWindow.hueMax = 359;
    blackWindow.saturationMin = 0;
    blackWindow.saturationMax = 100;
    blackWindow.valueMin = 0;
    blackWindow.valueMax = boundary - 1;
    t.black = blackWindow;

    // 青の窓の下限も境界まで引き上げる。
    // classifyHsv() は黒を先に見るので判定自体は黒が勝つが、
    // 窓の値をそのまま人が読むので、実際の境界と食い違わせない。
    if (t.blue.valid) {
        if (t.blue.valueMin < boundary) {
            t.blue.valueMin = boundary;
        }
        if (t.blue.valueMax < t.blue.valueMin) {
            t.blue.valueMax = t.blue.valueMin;
        }
    }

    // 無彩色扱いの境界も黒側へ寄せておく。
    // calibrateBlue() は青の彩度に合わせてこれを下げることがあるが、
    // 下げすぎると黒が「彩度のある暗い色」として扱われる。
    if (t.blackValue < blackWindow.valueMax) {
        t.blackValue = blackWindow.valueMax;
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
