namespace kait {
namespace utility {

// 角度を [-π, π] の範囲に正規化する
inline double normalizeAngle(double angle) {
  constexpr double kPi = 3.14159265358979;
  while (angle >= kPi) angle -= 2 * kPi;
  while (angle < -kPi) angle += 2 * kPi;
  return angle;
}

}
}
