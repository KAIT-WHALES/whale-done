#include "BlueEdgeCalibration.hpp"

#include "../Driving/lineTrace.hpp"
#include "../Calculation/ColorClassifier.hpp"

#include <cstdio>
#include <cstdint>
#include <serial/serial.h>
#include <serial/newlib.h>
#include <syssvc/serial.h>

namespace kait {

namespace {

// 走行1tickぶんの生データ。あとで何度でも判定をやり直せるよう、
// 集計結果ではなくサンプルそのものを残しておく。
// これがあるおかげで「作った窓でこのパスを判定し直したら
// 黒を何件青と誤るか」をその場で数えられる。
struct Sample {
    uint16_t h;
    uint8_t  s;
    uint8_t  v;
    uint8_t  reflection;
    uint8_t  label;
};

constexpr uint8_t kLabelOther = 0;
constexpr uint8_t kLabelBlue  = 1;
constexpr uint8_t kLabelBlack = 2;
constexpr uint8_t kLabelWhite = 3;

// 10ms×1500 = 15秒ぶん。数パス走らせるには足りる。
// タスクのスタックへ置くには大きすぎるので、ファイルスコープの静的領域に取る。
constexpr int kMaxSamples = 1500;
Sample g_samples[kMaxSamples];
int    g_sampleCount    = 0;
bool   g_sampleOverflow = false;

// パーセンタイル計算用。これもスタックを避けて静的に持つ。
constexpr int32_t kHistogramSize = 360;
long g_histogram[kHistogramSize];

enum class Field { Hue, Saturation, Value, Reflection };

int32_t fieldOf(const Sample& sample, Field field) {
    switch (field) {
        case Field::Hue:        return static_cast<int32_t>(sample.h);
        case Field::Saturation: return static_cast<int32_t>(sample.s);
        case Field::Value:      return static_cast<int32_t>(sample.v);
        case Field::Reflection: return static_cast<int32_t>(sample.reflection);
    }
    return 0;
}

// ある色の、ある項目の分布。
// min〜max をそのまま窓にすると、マーカーに差し掛かる／離れる瞬間の
// 混ざったサンプルまで入ってしまうので、パーセンタイルも一緒に出す。
struct Distribution {
    bool  valid {false};
    long  count {0};
    int32_t min {0}, max {0};
    int32_t p02 {0}, p15 {0}, p50 {0}, p85 {0}, p98 {0};
};

int32_t percentileFromHistogram(long total, int32_t percent) {
    // 累積が total*percent/100 を超えた最初の階級を返す
    const long threshold = total * percent / 100;
    long cumulative = 0;
    for (int32_t i = 0; i < kHistogramSize; ++i) {
        cumulative += g_histogram[i];
        if (cumulative > threshold) {
            return i;
        }
    }
    return kHistogramSize - 1;
}

Distribution distributionOf(uint8_t label, Field field) {
    Distribution d {};
    for (int32_t i = 0; i < kHistogramSize; ++i) {
        g_histogram[i] = 0;
    }
    for (int i = 0; i < g_sampleCount; ++i) {
        if (g_samples[i].label != label) {
            continue;
        }
        const int32_t value = fieldOf(g_samples[i], field);
        if (!d.valid) {
            d.valid = true;
            d.min = d.max = value;
        } else {
            if (value < d.min) d.min = value;
            if (value > d.max) d.max = value;
        }
        if (value >= 0 && value < kHistogramSize) {
            ++g_histogram[value];
        }
        ++d.count;
    }
    if (!d.valid) {
        return d;
    }
    d.p02 = percentileFromHistogram(d.count, 2);
    d.p15 = percentileFromHistogram(d.count, 15);
    d.p50 = percentileFromHistogram(d.count, 50);
    d.p85 = percentileFromHistogram(d.count, 85);
    d.p98 = percentileFromHistogram(d.count, 98);
    return d;
}

void printDistribution(RobotContext& ctx, const char* name, const char* unit,
                       const Distribution& d) {
    if (!d.valid) {
        fprintf(ctx.device.fp, "  %s%s: サンプルなし\n", name, unit);
        return;
    }
    fprintf(ctx.device.fp,
            "  %s%s: 全体=%ld〜%ld  中央帯(15%%〜85%%)=%ld〜%ld  中央値=%ld  下位2%%=%ld 上位2%%=%ld\n",
            name, unit,
            static_cast<long>(d.min), static_cast<long>(d.max),
            static_cast<long>(d.p15), static_cast<long>(d.p85),
            static_cast<long>(d.p50),
            static_cast<long>(d.p02), static_cast<long>(d.p98));
}

// 「青っぽいか」を大まかに見るための既定のしきい値での判定。
// キャリブレーション前提の関数なので、実測窓は使わない。
CourseColor roughClassify(int32_t hue, int32_t saturation, int32_t value) {
    const ColorThresholds defaults {};
    return classifyHsv(hue, saturation, value, defaults);
}

uint8_t labelOf(CourseColor color) {
    switch (color) {
        case CourseColor::Blue:  return kLabelBlue;
        case CourseColor::Black: return kLabelBlack;
        case CourseColor::White: return kLabelWhite;
        default:                 return kLabelOther;
    }
}

void recordSample(int32_t h, int32_t s, int32_t v, int32_t reflection, uint8_t label) {
    if (g_sampleCount >= kMaxSamples) {
        g_sampleOverflow = true;
        return;
    }
    Sample& sample = g_samples[g_sampleCount++];
    sample.h = static_cast<uint16_t>(h);
    sample.s = static_cast<uint8_t>(s);
    sample.v = static_cast<uint8_t>(v);
    sample.reflection = static_cast<uint8_t>(reflection < 0 ? 0 : (reflection > 255 ? 255 : reflection));
    sample.label = label;
}

// 窓・最近傍それぞれの成績。
// 「黒を青と言った件数」がゼロに近いことが最優先で、
// そのうえで「青を取りこぼした件数」が少ないほどよい。
struct Score {
    long blackAsBlue {0};   // 黒サンプルを青と判定した数（致命的な誤り）
    long blackTotal {0};
    long blueMissed {0};    // 青サンプルを青と判定できなかった数
    long blueTotal {0};
};

Score scoreWindow(const ColorThresholds& thresholds) {
    Score score {};
    for (int i = 0; i < g_sampleCount; ++i) {
        const Sample& sample = g_samples[i];
        const CourseColor detected =
            classifyHsv(sample.h, sample.s, sample.v, thresholds);
        if (sample.label == kLabelBlack) {
            ++score.blackTotal;
            if (detected == CourseColor::Blue) ++score.blackAsBlue;
        } else if (sample.label == kLabelBlue) {
            ++score.blueTotal;
            if (detected != CourseColor::Blue) ++score.blueMissed;
        }
    }
    return score;
}

Score scoreReferences(const ColorReferences& references) {
    Score score {};
    for (int i = 0; i < g_sampleCount; ++i) {
        const Sample& sample = g_samples[i];
        const CourseColor detected =
            classifyByNearestReference(sample.h, sample.s, sample.v, references);
        if (sample.label == kLabelBlack) {
            ++score.blackTotal;
            if (detected == CourseColor::Blue) ++score.blackAsBlue;
        } else if (sample.label == kLabelBlue) {
            ++score.blueTotal;
            if (detected != CourseColor::Blue) ++score.blueMissed;
        }
    }
    return score;
}

void printScore(RobotContext& ctx, const char* name, const Score& score) {
    const long blackPercent = score.blackTotal > 0 ? score.blackAsBlue * 100 / score.blackTotal : 0;
    const long bluePercent  = score.blueTotal  > 0 ? score.blueMissed  * 100 / score.blueTotal  : 0;
    fprintf(ctx.device.fp,
            "  %-16s 黒→青の誤り %ld/%ld件(%ld%%)   青の取りこぼし %ld/%ld件(%ld%%)\n",
            name,
            score.blackAsBlue, score.blackTotal, blackPercent,
            score.blueMissed,  score.blueTotal,  bluePercent);
}

// 青マーカーへ差し掛かってから離れるまでライントレースしながらサンプリングする。
// 「離れた」は、一度でも青を見たあとに一定tick連続で青でなくなったことで判定する。
// 青だけでなく全tickを記録するので、手前を走っている間の黒も一緒に貯まる。
bool runOnePass(RobotContext& ctx, LineTrace& driving) {
    bool everBlue = false;
    int offBlueStreak = 0;
    constexpr int kOffBlueTicksToFinish = 30;  // 10ms×30 = 0.3秒、黒に戻ったとみなす

    driving.inspection(ctx);

    while (1) {
        ColorSensor::HSV hsv {};
        ctx.device.colorSensor.getHSV(hsv);
        const int32_t h = static_cast<int32_t>(hsv.h);
        const int32_t s = static_cast<int32_t>(hsv.s);
        const int32_t v = static_cast<int32_t>(hsv.v);
        const int32_t reflection = ctx.device.colorSensor.getReflection();

        const CourseColor rough = roughClassify(h, s, v);
        recordSample(h, s, v, reflection, labelOf(rough));

        if (rough == CourseColor::Blue) {
            everBlue = true;
            offBlueStreak = 0;
        } else if (everBlue) {
            ++offBlueStreak;
            if (offBlueStreak >= kOffBlueTicksToFinish) {
                break;
            }
        }

        driving.run(ctx);

        // 押しっぱなしで即終了できるよう、右ボタンでも打ち切れるようにする
        if (ctx.device.hubButton.isRightPressed()) {
            break;
        }

        dly_tsk(10);
    }

    ctx.device.motor.setPower(0, 0);
    return everBlue;
}

CalibratedColor rangeOf(const Distribution& hue, const Distribution& saturation,
                        const Distribution& value) {
    CalibratedColor c {};
    if (!hue.valid || !saturation.valid || !value.valid) {
        return c;
    }
    c.valid = true;
    c.hueMin = hue.min;              c.hueMax = hue.max;
    c.saturationMin = saturation.min; c.saturationMax = saturation.max;
    c.valueMin = value.min;           c.valueMax = value.max;
    return c;
}

// 実測したパスの記録から、黒を避けた判定窓と最近傍の代表点を作る。
struct Recipe {
    ColorThresholds legacyWindow {};   // 従来どおり、青だけを見て作った窓
    ColorThresholds guardedWindow {};  // 黒と重ならないよう下限を上げた窓
    ColorReferences references {};     // 最近傍判定の代表点
    CalibratedColor measuredBlue {};
    CalibratedColor measuredBlack {};
    bool separable {false};            // 明度で黒と青を分けられたか
    int32_t boundary {0};              // 黒と青の明度の境界
};

// 青の窓のもとにする範囲。中央帯(15%〜85%)を使う。
// min〜max のままだと、マーカーの入口と出口で黒・白と混ざったサンプルが
// 入ってしまい、明度の下限が黒の高さまで落ちてしまう。
Recipe buildRecipe(const Distribution& blueHue, const Distribution& blueSat,
                   const Distribution& blueVal, const Distribution& blackHue,
                   const Distribution& blackSat, const Distribution& blackVal) {
    Recipe recipe {};
    recipe.measuredBlue  = rangeOf(blueHue, blueSat, blueVal);
    recipe.measuredBlack = rangeOf(blackHue, blackSat, blackVal);

    if (!recipe.measuredBlue.valid) {
        return recipe;
    }

    // 従来どおりの作り方（比較用）
    recipe.legacyWindow =
        calibrateBlue(ColorThresholds{},
                      blueHue.min, blueHue.max,
                      blueSat.p15, blueSat.p85,
                      blueVal.p15, blueVal.p85);

    // 黒と重ならないように下限を上げたもの。
    // 黒の上限は上位2%点を使う（たまたま拾った明るい1点に引きずられないため）。
    CalibratedColor blackCore = recipe.measuredBlack;
    if (blackCore.valid) {
        blackCore.valueMax = blackVal.p98;
        blackCore.saturationMax = blackSat.p98;
    }
    CalibratedColor blueCore = recipe.measuredBlue;
    blueCore.valueMin = blueVal.p15;
    blueCore.saturationMin = blueSat.p15;

    recipe.guardedWindow =
        clampBlueWindowAboveBlack(recipe.legacyWindow, blueCore, blackCore);
    recipe.separable = blackCore.valid && blueCore.valueMin > blackCore.valueMax;
    recipe.boundary = recipe.guardedWindow.black.valid
                          ? recipe.guardedWindow.black.valueMax + 1
                          : 0;

    // 最近傍の代表点。中央値をその色の代表とする。
    // 青はマーカーの真ん中（中央値）と、暗い側のエッジ（下位15%あたり）の
    // 2点を持たせる。ライントレースは線の端を追うので、真ん中だけを
    // 代表にすると通過中のほとんどが「黒のほうが近い」になってしまう。
    recipe.references.blue = ColorReference{true, blueHue.p50, blueSat.p50, blueVal.p50};
    if (blueVal.p15 < blueVal.p50) {
        recipe.references.blueEdge =
            ColorReference{true, blueHue.p50, blueSat.p15, blueVal.p15};
    }
    if (blackHue.valid) {
        recipe.references.black =
            ColorReference{true, blackHue.p50, blackSat.p50, blackVal.p50};
    }
    return recipe;
}

void printWindow(RobotContext& ctx, const char* name, const CalibratedColor& w) {
    if (!w.valid) {
        fprintf(ctx.device.fp, "  %s: なし\n", name);
        return;
    }
    fprintf(ctx.device.fp, "  %s: H=%ld〜%ld S=%ld〜%ld V=%ld〜%ld\n", name,
            static_cast<long>(w.hueMin), static_cast<long>(w.hueMax),
            static_cast<long>(w.saturationMin), static_cast<long>(w.saturationMax),
            static_cast<long>(w.valueMin), static_cast<long>(w.valueMax));
}

// 作った設定で、もう一度走らせて実地で確かめる。
// 数字の上で分離できていても、走らせると誤検知が出ることがあるので、
// ここまで含めて「青にだけ反応する」と言えるようにする。
void runVerificationPass(RobotContext& ctx, LineTrace& driving, const Recipe& recipe) {
    // SPIKE-RT（pbio）側の最近傍判定も同時に試す。
    // 候補色を実測した青・黒・白だけに差し替えると、getColor() は
    // 「登録した中でいちばん近い色」を返すので、絶対的なしきい値なしに
    // 「青と黒のどちらに近いか」を聞けるようになる。
    ColorSensor::HSV palette[4] {};
    int32_t paletteSize = 0;
    const ColorReference& blue = recipe.references.blue;
    const ColorReference& blueEdge = recipe.references.blueEdge;
    const ColorReference& black = recipe.references.black;
    if (blue.valid) {
        palette[paletteSize++] = ColorSensor::HSV{
            static_cast<uint16_t>(blue.hue), static_cast<uint8_t>(blue.saturation),
            static_cast<uint8_t>(blue.value)};
    }
    if (blueEdge.valid) {
        palette[paletteSize++] = ColorSensor::HSV{
            static_cast<uint16_t>(blueEdge.hue), static_cast<uint8_t>(blueEdge.saturation),
            static_cast<uint8_t>(blueEdge.value)};
    }
    if (black.valid) {
        palette[paletteSize++] = ColorSensor::HSV{
            static_cast<uint16_t>(black.hue), static_cast<uint8_t>(black.saturation),
            static_cast<uint8_t>(black.value)};
    }
    palette[paletteSize++] = ColorSensor::HSV{0, 0, 100};  // 白
    ctx.device.colorSensor.setDetectableColors(palette, paletteSize);

    long windowBlue = 0, referenceBlue = 0, pbioBlue = 0, ticks = 0;
    bool everBlue = false;
    int offBlueStreak = 0;
    constexpr int kOffBlueTicksToFinish = 30;

    driving.inspection(ctx);

    while (1) {
        ColorSensor::HSV hsv {};
        ctx.device.colorSensor.getHSV(hsv);
        ColorSensor::HSV nearest {};
        ctx.device.colorSensor.getColor(nearest);

        const bool byWindow =
            classifyHsv(hsv.h, hsv.s, hsv.v, recipe.guardedWindow) == CourseColor::Blue;
        const bool byReference =
            classifyByNearestReference(hsv.h, hsv.s, hsv.v, recipe.references) == CourseColor::Blue;
        // pbio が返すのは登録した候補色そのものなので、青の候補と一致したかを見る
        const bool byPbio =
            (blue.valid && nearest.h == blue.hue && nearest.v == blue.value) ||
            (blueEdge.valid && nearest.h == blueEdge.hue && nearest.v == blueEdge.value);

        if (byWindow)    ++windowBlue;
        if (byReference) ++referenceBlue;
        if (byPbio)      ++pbioBlue;
        ++ticks;

        if (byWindow || byReference || byPbio) {
            everBlue = true;
            offBlueStreak = 0;
        } else if (everBlue) {
            ++offBlueStreak;
            if (offBlueStreak >= kOffBlueTicksToFinish) {
                break;
            }
        }

        driving.run(ctx);
        if (ctx.device.hubButton.isRightPressed()) {
            break;
        }
        dly_tsk(10);
    }

    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp,
            "検証パス: %ld tick中、青と判定した数 → 窓:%ld  最近傍:%ld  pbio(getColor):%ld\n",
            ticks, windowBlue, referenceBlue, pbioBlue);
    fprintf(ctx.device.fp,
            "  青マーカーを1本通っただけなら、どれも「通過にかかったtick数」程度になるはず。\n"
            "  極端に多いなら黒でも反応している。0なら青を拾えていない。\n");
}

}  // namespace

void runBlueEdgeCalibration(RobotContext& ctx) {
    fprintf(ctx.device.fp,
            "=== 青エッジキャリブレーション（実験） ===\n"
            "青マーカーの手前にラインの上に置いてください。\n"
            "手前を走っているあいだの黒も一緒に記録して、黒と青の境界を探します。\n"
            "左ボタン: このパスを開始（ライントレースしながら通過）\n"
            "右ボタン: パスを中断\n"
            "センター: 計測を終えて結果を確定\n");

    LineTrace driving(40, 0.7, 0.0, 0.0);
    BlueEdgeSample& sample = ctx.calibration.blueEdgeSample;

    g_sampleCount = 0;
    g_sampleOverflow = false;

    while (1) {
        if (ctx.device.hubButton.isCenterPressed()) {
            while (ctx.device.hubButton.isCenterPressed()) {
                dly_tsk(10);
            }
            break;
        }

        if (ctx.device.hubButton.isLeftPressed()) {
            while (ctx.device.hubButton.isLeftPressed()) {
                dly_tsk(10);
            }
            fprintf(ctx.device.fp, "パス開始: ライントレースしながら青を探します...\n");
            const bool foundBlue = runOnePass(ctx, driving);
            ++sample.passCount;
            if (!foundBlue) {
                fprintf(ctx.device.fp, "青を検出できませんでした。もう一度置き直してください。\n");
            } else {
                const Distribution blueVal = distributionOf(kLabelBlue, Field::Value);
                const Distribution blackVal = distributionOf(kLabelBlack, Field::Value);
                fprintf(ctx.device.fp,
                        "パス%d完了（累計 青%ld件 / 黒%ld件）: 明度 青=%ld〜%ld 黒=%ld〜%ld\n",
                        sample.passCount, blueVal.count, blackVal.count,
                        static_cast<long>(blueVal.min), static_cast<long>(blueVal.max),
                        static_cast<long>(blackVal.min), static_cast<long>(blackVal.max));
            }
            if (g_sampleOverflow) {
                fprintf(ctx.device.fp,
                        "⚠ 記録上限(%d件)に達しました。以降のtickは記録していません。\n",
                        kMaxSamples);
            }
            fprintf(ctx.device.fp, "続けて計測するなら左ボタン、確定するならセンターを押してください。\n");
        }

        dly_tsk(10);
    }

    const Distribution blueHue  = distributionOf(kLabelBlue,  Field::Hue);
    const Distribution blueSat  = distributionOf(kLabelBlue,  Field::Saturation);
    const Distribution blueVal  = distributionOf(kLabelBlue,  Field::Value);
    const Distribution blueRefl = distributionOf(kLabelBlue,  Field::Reflection);
    const Distribution blackHue  = distributionOf(kLabelBlack, Field::Hue);
    const Distribution blackSat  = distributionOf(kLabelBlack, Field::Saturation);
    const Distribution blackVal  = distributionOf(kLabelBlack, Field::Value);
    const Distribution blackRefl = distributionOf(kLabelBlack, Field::Reflection);

    if (!blueVal.valid) {
        fprintf(ctx.device.fp, "青を一度も検出できませんでした。結果はありません。\n");
        return;
    }

    const Recipe recipe = buildRecipe(blueHue, blueSat, blueVal,
                                      blackHue, blackSat, blackVal);

    sample.valid = true;
    sample.blue = recipe.measuredBlue;
    sample.black = recipe.measuredBlack;
    sample.blueSampleCount = blueVal.count;
    sample.blackSampleCount = blackVal.count;

    fprintf(ctx.device.fp, "\n=== 結果（%dパス、記録%d tick） ===\n",
            sample.passCount, g_sampleCount);

    fprintf(ctx.device.fp, "青マーカー（%ld件）\n", blueVal.count);
    printDistribution(ctx, "色相H", "", blueHue);
    printDistribution(ctx, "彩度S", "", blueSat);
    printDistribution(ctx, "明度V", "", blueVal);
    printDistribution(ctx, "反射率", "", blueRefl);

    fprintf(ctx.device.fp, "黒ライン（%ld件）\n", blackVal.count);
    printDistribution(ctx, "色相H", "", blackHue);
    printDistribution(ctx, "彩度S", "", blackSat);
    printDistribution(ctx, "明度V", "", blackVal);
    printDistribution(ctx, "反射率", "", blackRefl);

    fprintf(ctx.device.fp, "\n黒と青の分かれ目\n");
    if (!blackVal.valid) {
        fprintf(ctx.device.fp,
                "  黒のサンプルがありません。青マーカーの手前から助走をつけて走らせてください。\n");
    } else if (recipe.separable) {
        fprintf(ctx.device.fp,
                "  明度で分けられます。黒の上位2%%=%ld < 青の下位15%%=%ld → 境界 V=%ld\n",
                static_cast<long>(blackVal.p98), static_cast<long>(blueVal.p15),
                static_cast<long>(recipe.boundary));
    } else {
        fprintf(ctx.device.fp,
                "  ⚠ 明度が重なっています（黒の上位2%%=%ld ≧ 青の下位15%%=%ld）。\n"
                "    センサの高さを下げる／マーカーをまたぐ速度を落とすなどして、\n"
                "    青の上をもっと長く走らせてから測り直してください。\n",
                static_cast<long>(blackVal.p98), static_cast<long>(blueVal.p15));
    }
    fprintf(ctx.device.fp,
            "  彩度Sは黒でも高く出ます（S=chroma/max の比なので、\n"
            "  全チャンネルが小さい黒ではわずかな差でも大きくなる）。\n"
            "  黒と青を分けるのに使えるのは実質、明度Vと反射率です。\n");

    fprintf(ctx.device.fp, "\n作った判定\n");
    printWindow(ctx, "従来の窓（青だけを見て作る）  ", recipe.legacyWindow.blue);
    printWindow(ctx, "黒を避けた窓                  ", recipe.guardedWindow.blue);
    printWindow(ctx, "  うち黒とみなす範囲          ", recipe.guardedWindow.black);
    fprintf(ctx.device.fp,
            "  最近傍の代表点: 青=(H%ld,S%ld,V%ld) 青エッジ=(H%ld,S%ld,V%ld) 黒=(H%ld,S%ld,V%ld)\n",
            static_cast<long>(recipe.references.blue.hue),
            static_cast<long>(recipe.references.blue.saturation),
            static_cast<long>(recipe.references.blue.value),
            static_cast<long>(recipe.references.blueEdge.hue),
            static_cast<long>(recipe.references.blueEdge.saturation),
            static_cast<long>(recipe.references.blueEdge.value),
            static_cast<long>(recipe.references.black.hue),
            static_cast<long>(recipe.references.black.saturation),
            static_cast<long>(recipe.references.black.value));

    fprintf(ctx.device.fp, "\n記録したサンプルで判定し直した結果\n");
    printScore(ctx, "従来の窓",   scoreWindow(recipe.legacyWindow));
    printScore(ctx, "黒を避けた窓", scoreWindow(recipe.guardedWindow));
    printScore(ctx, "最近傍",     scoreReferences(recipe.references));
    fprintf(ctx.device.fp,
            "  「黒→青の誤り」が0件になっているものを本番へ持っていってください。\n");

    fprintf(ctx.device.fp,
            "\n左ボタンで、いま作った判定のまま実際にもう一度走らせて確かめられます。\n"
            "センターで終了します。\n");

    while (1) {
        if (ctx.device.hubButton.isCenterPressed()) {
            while (ctx.device.hubButton.isCenterPressed()) {
                dly_tsk(10);
            }
            break;
        }
        if (ctx.device.hubButton.isLeftPressed()) {
            while (ctx.device.hubButton.isLeftPressed()) {
                dly_tsk(10);
            }
            fprintf(ctx.device.fp, "検証パス開始...\n");
            runVerificationPass(ctx, driving, recipe);
            fprintf(ctx.device.fp, "もう一度なら左ボタン、終了はセンターです。\n");
        }
        dly_tsk(10);
    }
}

}  // namespace kait
