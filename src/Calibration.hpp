#pragma once

namespace kait {

// 走る前の準備。Bluetoothをつなぎ、コースを選び、黒と白の明るさを測る。
// 測った結果は robot() の targetBrightness / leftCourse に入る。
void calibrate();

}  // namespace kait
