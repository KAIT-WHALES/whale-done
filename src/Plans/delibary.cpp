#include <algorithm>
#include <cmath>

#include "Plan.hpp"

namespace kait {

void makedeilbaryPlan(Plan& plan) {
    const double side = robot().leftCourse ? 1.0 : -1.0;
    static Color targetColor = Color::White; // 掴んだボトルの色を記憶する変数

    plan.step("1_青検知まで走行")
        .lineTrace(40)
        .untilColor(Color::Blue)            // 青を検知したら次へ
        .untilSec(15.0);

    plan.step("2_アーム持ち上げ")
        .armTo(90)                       
        .untilSec(1.0);

    plan.step("3_直進")
        .straight(30)
        .untilColor(Color::Gray)               
        .untilSec(4.0);

    plan.step("4_アーム下げる")
        .armTo(0)                        
        .untilSec(1.0);

    plan.step("5_ボトル色の確認")
        .onStart([] {
            // 目の前にあるボトルの色を記憶しておく
            targetColor = robot().color.getColor();
            robot().print("[Target Color Set] %d\n", static_cast<int>(targetColor));
        })
        .stay()
        .untilSec(0.2);

    plan.step("6_ボトルをつかむ")
        .armTo(50, 20)                      // アームを閉じてボトルをつかむ
        .untilSec(1.5);

    plan.step("7_黒線まで移動")
        .straight(25)
        .untilBlackLine();

    plan.step("8_黒線に沿って運搬")
        .lineTrace(35)                      // ボトルを運びながら黒線に沿って進む
        .until([] {
            // Step 5で記憶した「ボトルと同じ色」に到達したら止まる
            return robot().color.getColor() == targetColor;
        }, "ボトルと同じ色のエリア到着")
        .untilSec(30.0)
        .watch([] {
            kait::ColorSensor::HSV hsv;
            robot().color.getHSV(hsv);
            robot().print("[Carrying] h:%d, s:%d, v:%d\n", hsv.h, hsv.s, hsv.v);
        });

    plan.step("9_サークル中央へ微調整")
        .straight(20)
        .untilMm(50);                       // 色エリアの中央へ少し進む

    plan.step("10_ボトルを置く")
        .armTo(0)                           // アームを開いてボトルを置く
        .untilSec(1.0);

    plan.step("11_離脱")
        .straight(-30)                      // 後退してボトルから離れる
        .untilMm(150);
}

}