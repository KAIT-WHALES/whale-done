#pragma once

namespace kait {

// 走る前の準備。Bluetoothをつなぎ、コースを選び、黒と白の明るさ・青ライン直上を測る。
// 測った結果は robot() の targetBrightness / leftCourse / blueWindow に入る。
void calibrate();

}  // namespace kait
