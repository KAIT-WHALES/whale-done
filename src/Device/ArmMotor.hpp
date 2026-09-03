#pragma once
#include <libcpp/spike/Motor.h>
#include <cstdint>

namespace kait {

// ボトルを持ち上げる／下ろすアームのモータ（ポートC）。
//
// 向きは SpikeMCP の機体側と同じ COUNTERCLOCKWISE で組む
// （KAIT-WHALES/SpikeMCP src/Device/MotorController.cpp）。
// これで「正の値で上がる」になる。
//
// spikeapi::Motor はコンストラクタで reset_count = true なので、
// 生成した時点の位置（＝電源投入時の下がっている位置）が0度になる。
//
// つながっていないポートを触ると SPIKE-RT 側でヌル参照になって落ちるため、
// hasError() で有無を確かめてから操作する。アームを外した走行体でも
// そのまま起動できるようにするための保険。
class ArmMotor {
public:
    explicit ArmMotor(EPort port = EPort::PORT_C);

    // アームがつながっているか。false のとき操作は全て何もしない
    bool isConnected();

    void setPower(int power);
    // 現在角度[deg]（生成した位置が0度）
    int32_t getAngle();
    // その位置で保持する（規約5.11の「完全停止」を満たす）
    void hold();
    // 現在位置を0度にする
    void resetAngle();

private:
    spikeapi::Motor motor_;
};

}  // namespace kait
