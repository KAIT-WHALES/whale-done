#pragma once
#include <libcpp/spike/Motor.h>
#include <cstdint>

namespace kait {

// ボトルを持ち上げる／下ろすアームのモータ。
//
// ⚠️ 接続ポートは未確定。走行モータが A/B、フォースセンサが D、
//    カラーセンサが E、超音波が F を使っているので既定を PORT_C にしてあるが、
//    実機で確認して合わせること。
//
// SPIKE API の Motor に角度指定で動かすAPIが無いため、
// 目標角度への追従は ArmScene 側のtickループで行う。
// ここは薄いラッパーに留める。
class ArmMotor {
public:
    explicit ArmMotor(EPort port = EPort::PORT_C);

    void setPower(int power);
    // 現在角度[deg]（resetAngle()を呼んだ位置が0度）
    int32_t getAngle();
    // その位置で保持する（規約5.11の「完全停止」を満たす）
    void hold();
    // 現在位置を0度にする
    void resetAngle();

private:
    spikeapi::Motor motor_;
};

}  // namespace kait
