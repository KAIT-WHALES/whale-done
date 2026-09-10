#include <algorithm>
#include <cmath>

#include "Plans.hpp"

namespace kait {

void makedeliveryPlan(Plan& plan) {
    const double side = robot().leftCourse ? 1.0 : -1.0;
    plan.step("1_アーム操作")
        .armTo(90)　//アームを上げてペットボトルの色を検知
        .armTo(0)　//アームを下げる
        .lineTrace(40)
        .untilColor(Color::Blue)  // 本命：青マーカーを見つけたら止まる
        .untilSec(60)            // 保険：見つからなくても60秒で止まる
        .turnTo(90)　//デリバリー地点のほうに向きたい
        .straight(30)
        .untilColor(Color::Blue||Red||Yellow)
        .straight(-30)
        .turnTo(-90)
        .watch([]{
            // 黒線を誤検知して止まる場合があるため、常にHSV値をログに出す。
            kait::ColorSensor::HSV hsv;
            robot().color.getHSV(hsv);
            robot().print("h: %d, s: %d, v: %d\n", hsv.h, hsv.s, hsv.v);
        });
}

}
