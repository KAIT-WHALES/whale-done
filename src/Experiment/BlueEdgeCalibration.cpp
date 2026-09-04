#include "BlueEdgeCalibration.hpp"

#include "../Driving/lineTrace.hpp"
#include "../Calculation/ColorClassifier.hpp"

#include <cstdio>
#include <serial/serial.h>
#include <serial/newlib.h>
#include <syssvc/serial.h>

namespace kait {

namespace {

// このパスで実測した1回ぶんの範囲
struct PassResult {
    bool valid {false};
    int32_t hueMin {0},        hueMax {0};
    int32_t saturationMin {0}, saturationMax {0};
    int32_t valueMin {0},      valueMax {0};
    long sampleCount {0};
};

// 「青っぽいか」を大まかに見るための色相帯だけの判定。
// キャリブレーション前提の関数なので、既定の色相帯だけを使う
// （ColorThresholds{} の既定値。彩度・明度の窓はまだ作れていない）。
bool looksBlue(int32_t hue, int32_t saturation, int32_t value) {
    const ColorThresholds defaults {};
    return classifyHsv(hue, saturation, value, defaults) == CourseColor::Blue;
}

// 青マーカーへ差し掛かってから離れるまでライントレースしながらサンプリングする。
// 「離れた」は、一度でも青を見たあとに一定tick連続で青でなくなったことで判定する。
PassResult runOnePass(RobotContext& ctx, LineTrace& driving) {
    PassResult result {};
    bool everBlue = false;
    int offBlueStreak = 0;
    constexpr int kOffBlueTicksToFinish = 30;  // 8ms×30 = 0.24秒、黒に戻ったとみなす

    driving.inspection(ctx);

    while (1) {
        ColorSensor::HSV hsv {};
        ctx.device.colorSensor.getHSV(hsv);
        const int32_t h = static_cast<int32_t>(hsv.h);
        const int32_t s = static_cast<int32_t>(hsv.s);
        const int32_t v = static_cast<int32_t>(hsv.v);

        if (looksBlue(h, s, v)) {
            if (!everBlue) {
                result.hueMin = result.hueMax = h;
                result.saturationMin = result.saturationMax = s;
                result.valueMin = result.valueMax = v;
                everBlue = true;
            } else {
                if (h < result.hueMin) result.hueMin = h;
                if (h > result.hueMax) result.hueMax = h;
                if (s < result.saturationMin) result.saturationMin = s;
                if (s > result.saturationMax) result.saturationMax = s;
                if (v < result.valueMin) result.valueMin = v;
                if (v > result.valueMax) result.valueMax = v;
            }
            ++result.sampleCount;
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
    result.valid = everBlue;
    return result;
}

void mergePass(BlueEdgeSample& sample, const PassResult& pass) {
    if (!pass.valid) {
        return;
    }
    if (!sample.valid) {
        sample.hueMin = pass.hueMin;
        sample.hueMax = pass.hueMax;
        sample.saturationMin = pass.saturationMin;
        sample.saturationMax = pass.saturationMax;
        sample.valueMin = pass.valueMin;
        sample.valueMax = pass.valueMax;
    } else {
        if (pass.hueMin < sample.hueMin) sample.hueMin = pass.hueMin;
        if (pass.hueMax > sample.hueMax) sample.hueMax = pass.hueMax;
        if (pass.saturationMin < sample.saturationMin) sample.saturationMin = pass.saturationMin;
        if (pass.saturationMax > sample.saturationMax) sample.saturationMax = pass.saturationMax;
        if (pass.valueMin < sample.valueMin) sample.valueMin = pass.valueMin;
        if (pass.valueMax > sample.valueMax) sample.valueMax = pass.valueMax;
    }
    sample.valid = true;
    sample.sampleCount += pass.sampleCount;
    ++sample.passCount;
}

}  // namespace

void runBlueEdgeCalibration(RobotContext& ctx) {
    fprintf(ctx.device.fp,
            "=== 青エッジキャリブレーション（実験） ===\n"
            "青マーカーの手前にラインの上に置いてください。\n"
            "左ボタン: このパスを開始（ライントレースしながら通過）\n"
            "右ボタン: パスを中断\n"
            "センター: 計測を終えて結果を確定\n");

    LineTrace driving(40, 0.7, 0.0, 0.0);
    BlueEdgeSample& sample = ctx.calibration.blueEdgeSample;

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
            const PassResult pass = runOnePass(ctx, driving);
            if (!pass.valid) {
                fprintf(ctx.device.fp, "青を検出できませんでした。もう一度置き直してください。\n");
            } else {
                mergePass(sample, pass);
                fprintf(ctx.device.fp,
                        "パス%d完了（サンプル%ld件）: H=%ld〜%ld S=%ld〜%ld V=%ld〜%ld\n",
                        sample.passCount, pass.sampleCount,
                        static_cast<long>(pass.hueMin), static_cast<long>(pass.hueMax),
                        static_cast<long>(pass.saturationMin), static_cast<long>(pass.saturationMax),
                        static_cast<long>(pass.valueMin), static_cast<long>(pass.valueMax));
                fprintf(ctx.device.fp,
                        "合算(%dパス): H=%ld〜%ld S=%ld〜%ld V=%ld〜%ld\n",
                        sample.passCount,
                        static_cast<long>(sample.hueMin), static_cast<long>(sample.hueMax),
                        static_cast<long>(sample.saturationMin), static_cast<long>(sample.saturationMax),
                        static_cast<long>(sample.valueMin), static_cast<long>(sample.valueMax));
            }
            fprintf(ctx.device.fp, "続けて計測するなら左ボタン、確定するならセンターを押してください。\n");
        }

        dly_tsk(10);
    }

    if (!sample.valid) {
        fprintf(ctx.device.fp, "青を一度も検出できませんでした。結果はありません。\n");
        return;
    }

    // 静止計測（中央のみ）と同じ余裕を足して窓を作り、比較できるようにする。
    const ColorThresholds edgeWindow =
        calibrateBlue(ColorThresholds{},
                      sample.hueMin, sample.hueMax,
                      sample.saturationMin, sample.saturationMax,
                      sample.valueMin, sample.valueMax);

    fprintf(ctx.device.fp,
            "\n=== 結果（%dパス、サンプル%ld件） ===\n"
            "実測範囲: H=%ld〜%ld S=%ld〜%ld V=%ld〜%ld\n"
            "窓(余裕込み): H=%ld〜%ld S=%ld〜%ld V=%ld〜%ld\n",
            sample.passCount, sample.sampleCount,
            static_cast<long>(sample.hueMin), static_cast<long>(sample.hueMax),
            static_cast<long>(sample.saturationMin), static_cast<long>(sample.saturationMax),
            static_cast<long>(sample.valueMin), static_cast<long>(sample.valueMax),
            static_cast<long>(edgeWindow.blue.hueMin), static_cast<long>(edgeWindow.blue.hueMax),
            static_cast<long>(edgeWindow.blue.saturationMin), static_cast<long>(edgeWindow.blue.saturationMax),
            static_cast<long>(edgeWindow.blue.valueMin), static_cast<long>(edgeWindow.blue.valueMax));
    fprintf(ctx.device.fp,
            "この範囲を、静止して中央だけを測った既存のキャリブレーション結果と\n"
            "見比べてみてください（特にSとVの下限がどれだけ広がるか）。\n");
}

}  // namespace kait
