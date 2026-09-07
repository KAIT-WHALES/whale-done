#include <algorithm>
#include <cmath>

#include "Plans.hpp"

namespace kait {

void makeLapPlan(Plan& plan) {
    const double side = robot().leftCourse ? 1.0 : -1.0;
    plan.step("1_ライントレース")
        .lineTrace(40)
        .untilColor(Color::Blue)  // 本命：青マーカーを見つけたら止まる
        .untilSec(60)            // 保険：見つからなくても60秒で止まる
        .watch([]{
            // 黒線を誤検知して止まる場合があるため、常にHSV値をログに出す。
            kait::ColorSensor::HSV hsv;
            robot().color.getHSV(hsv);
            robot().print("h: %d, s: %d, v: %d\n", hsv.h, hsv.s, hsv.v);
        });
}

}
