// シミュレータの偽SPIKE API（tools/sim/fake/）が、中身を tools/sim/World.cpp に聞くための口。
// 実機のヘッダ（extern "C" の中から include されることがある）と混ざっても名前が崩れないよう、
// 全体を extern "C++" で包む。
#pragma once
#include <cstdint>

extern "C++" {

enum class EPort { PORT_A, PORT_B, PORT_C, PORT_D, PORT_E, PORT_F };

namespace sim {

void setMotorPower(EPort port, int power);
void holdMotor(EPort port);
int32_t motorCount(EPort port);
void resetMotorCount(EPort port);

float headingDeg();
uint64_t nowUs();
void resetClock();

int32_t reflection();
void hsv(uint16_t& h, uint8_t& s, uint8_t& v);
double sonarMm();  // 何も見えなければ -1

}  // namespace sim
}
