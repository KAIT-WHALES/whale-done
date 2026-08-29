#pragma once

namespace kait {
namespace utility {

// 円周率。リポジトリ全体でこの1箇所だけを唯一の定義とする。
constexpr double kPi = 3.14159265358979;

// 角度を [-π, π] の範囲に正規化する
inline double normalizeAngle(double angle) {
  while (angle >= kPi) angle -= 2 * kPi;
  while (angle < -kPi) angle += 2 * kPi;
  return angle;
}

// 度からラジアンへ変換する
inline constexpr double degToRad(double deg) {
  return deg * kPi / 180.0;
}

// ラジアンから度へ変換する
inline constexpr double radToDeg(double rad) {
  return rad * 180.0 / kPi;
}

}
}
