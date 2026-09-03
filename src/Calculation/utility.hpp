namespace kait {
namespace utility {

// 度をラジアンに変換する。
// SPIKE API の IMU::getHeading() は「度」を返すが、
// このリポジトリの角度は全てラジアンで扱うので境界でここを通す。
inline double degToRad(double degrees) {
  constexpr double kPi = 3.14159265358979;
  return degrees * kPi / 180.0;
}

// 角度を [-π, π] の範囲に正規化する
inline double normalizeAngle(double angle) {
  constexpr double kPi = 3.14159265358979;
  while (angle >= kPi) angle -= 2 * kPi;
  while (angle < -kPi) angle += 2 * kPi;
  return angle;
}

}
}
