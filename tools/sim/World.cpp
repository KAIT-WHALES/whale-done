// シミュレータの世界。走行体の動き・センサの見え方・ボトルの押され方を決める。
//
// 実機のコード（app.cpp と src/ の全部）はそのまま動かし、いちばん下の SPIKE API だけを
// tools/sim/fake/ の偽物に差し替えている。偽物が返す値はここで作る。
#include "World.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace sim {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// シミュレータの走行体。実機を測って合わせるほど、アニメーションが実機に近づく。
// ponytail: 寸法は未実測の暫定値。試走会で走行体を測って差し替える。
constexpr double kTreadMm = 120.0;        // 左右の車輪の間隔
constexpr double kWheelDiameterMm = 56.0;  // 車輪の直径（src/Robot.cpp と同じ実物）
constexpr double kColorSensorMm = 70.0;    // 車軸からカラーセンサまで（前が正）
constexpr double kSonarMm = 0.0;           // 車軸から距離センサまで。真上にある（高さ約130mm）
constexpr double kBodyFrontMm = 110.0;     // 車軸から車体の前端まで（ボトルを押す面）
constexpr double kBodyRearMm = 70.0;       // 車軸から車体の後端まで
constexpr double kBodyWidthMm = 140.0;     // 車体の幅

// 車輪の速さは（パワー − 動き出しに要るパワー）× この値。摩擦のぶんが引かれるので、
// 動き出しぎりぎりのパワーではゆっくりしか動かない。
// ponytail: 目測。パワー40でまっすぐ1秒走らせて進んだ距離から合わせる
// （速さ[mm/秒] = (40 − kDriveDeadband) × この値 × 3.14 × 車輪の直径 / 360）。
constexpr double kWheelDegPerSecPerPower = 14.0;  // 車輪の回転の速さ [度/秒]
constexpr int kDriveDeadband = 10;    // 前後に走るとき、これ未満のパワーでは動かない
constexpr int kSpinDeadband = 25;     // その場旋回はこれ未満だと動かない（実機で確かめた値）
constexpr double kMotorLagSec = 0.08;  // パワーを変えてから速さが追いつくまで

// アーム
constexpr double kArmDegPerSecPerPower = 6.0;
constexpr int kArmMinPowerUp = 20;    // 上げるときは重力に逆らうぶん多く要る
constexpr int kArmMinPowerDown = 8;
constexpr double kArmMinDeg = -5.0;   // 下限（ここで機械的に止まる）
constexpr double kArmMaxDeg = 110.0;
constexpr double kArmForwardDeg = 45.0;  // これより上げるとカラーセンサが前を向く
constexpr double kColorReachMm = 30.0;   // 前を向いたカラーセンサがボトルの色を読める距離（車体の前端から）

// 距離センサ
constexpr double kSonarHalfAngleDeg = 12.0;  // 見える範囲（正面から左右それぞれ）
constexpr double kSonarMaxMm = 2000.0;
// ═════════════════════════════════════════════════════════════════

constexpr double kPi = 3.14159265358979;
constexpr uint8_t kField[3] = {20, 158, 78};  // コースの外（緑）

double rad(double deg) { return deg * kPi / 180.0; }

}  // namespace

World& world() {
  static World instance;
  return instance;
}

bool World::loadMap(const std::string& path) {
  FILE* f = std::fopen(path.c_str(), "rb");
  if (f == nullptr) return false;
  char magic[3] = {0};
  int maxval = 0;
  const bool ok = std::fscanf(f, "%2s %d %d %d", magic, &mapWidthPx, &mapHeightPx, &maxval) == 4 &&
                  std::strcmp(magic, "P6") == 0 && maxval == 255;
  std::fgetc(f);  // ヘッダの後ろの改行1つ
  if (ok) {
    map_.resize(static_cast<size_t>(mapWidthPx) * mapHeightPx * 3);
    const size_t n = std::fread(map_.data(), 1, map_.size(), f);
    std::fclose(f);
    return n == map_.size();
  }
  std::fclose(f);
  return false;
}

RobotShape World::shape() {
  return {kTreadMm, kBodyFrontMm, kBodyRearMm, kBodyWidthMm, kColorSensorMm, kSonarMm};
}

void World::placeBySensor(const Pose& sensor) {
  theta_ = theta0_ = rad(sensor.deg);
  x_ = sensor.x - kColorSensorMm * std::cos(theta_);
  y_ = sensor.y + kColorSensorMm * std::sin(theta_);
}

Pose World::pose() const {
  return {x_, y_, theta_ * 180.0 / kPi};
}

Pose World::sensorPose() const {
  return {x_ + kColorSensorMm * std::cos(theta_), y_ - kColorSensorMm * std::sin(theta_),
          theta_ * 180.0 / kPi};
}

bool World::offMap() const {
  return x_ < 0 || y_ < 0 || x_ > mapWidthPx * kMmPerPx || y_ > mapHeightPx * kMmPerPx;
}

// ---------------------------------------------------------------- モータ --

void World::setPower(int port, int power) {
  power = std::max(-100, std::min(100, power));
  power_[port] = power;
  if (port == 2) armHeld_ = false;
}

void World::hold(int port) {
  power_[port] = 0;
  if (port == 2) {
    armHeld_ = true;
  } else {
    wheelDegPerSec_[port] = 0;  // 保持は止まる力が強いので、すぐ止める
  }
}

double World::count(int port) const {
  return (port == 2 ? armDeg_ : wheelDeg_[port]) - countBase_[port];
}

void World::resetCount(int port) {
  countBase_[port] = port == 2 ? armDeg_ : wheelDeg_[port];
}

double World::headingDeg() const {
  return (theta_ - theta0_) * 180.0 / kPi;  // 起動時を0とし、左まわりで増える
}

void World::step(double dt) {
  // 車輪。左右が逆向き（その場旋回）のときは、動き出すのにより大きなパワーが要る
  const int dead = (power_[0] * power_[1] < 0) ? kSpinDeadband : kDriveDeadband;
  const double follow = std::min(1.0, dt / kMotorLagSec);
  double moved[2];
  for (int i = 0; i < 2; ++i) {
    const int over = std::max(0, std::abs(power_[i]) - dead);
    const double target = (power_[i] < 0 ? -over : over) * kWheelDegPerSecPerPower;
    wheelDegPerSec_[i] += (target - wheelDegPerSec_[i]) * follow;
    const double deg = wheelDegPerSec_[i] * dt;
    wheelDeg_[i] += deg;
    moved[i] = deg * kPi * kWheelDiameterMm / 360.0;
  }
  const double forward = (moved[0] + moved[1]) / 2.0;
  const double turn = (moved[0] - moved[1]) / kTreadMm;  // 右が速いと左へ曲がる

  // アームを下ろしているとき、前に抱えたボトルは一緒に動く（後ろへ下がると置いていく）
  std::vector<std::pair<double, double>> held(bottles.size(), {0.0, 0.0});
  std::vector<bool> holding(bottles.size(), false);
  for (size_t i = 0; i < bottles.size(); ++i) {
    double u, v;
    toRobot(bottles[i], u, v);
    holding[i] = armDeg_ < kArmForwardDeg && forward >= 0 && u > 0 &&
                 u <= kBodyFrontMm + bottles[i].r + 3 && std::abs(v) < kBodyWidthMm / 2;
    held[i] = {u, v};
  }

  x_ += forward * std::cos(theta_ + turn / 2.0);
  y_ -= forward * std::sin(theta_ + turn / 2.0);
  theta_ += turn;

  for (size_t i = 0; i < bottles.size(); ++i) {
    if (holding[i]) fromRobot(bottles[i], held[i].first, held[i].second);
  }

  // アーム
  if (!armHeld_) {
    const int p = power_[2];
    const bool moves = (p > 0 && p >= kArmMinPowerUp) || (p < 0 && -p >= kArmMinPowerDown);
    if (moves) armDeg_ += p * kArmDegPerSecPerPower * dt;
    armDeg_ = std::max(kArmMinDeg, std::min(kArmMaxDeg, armDeg_));
  }

  pushBottles();
  timeUs_ += static_cast<uint64_t>(dt * 1e6 + 0.5);
}

// ボトルの位置を走行体から見た座標にする（u=前、v=左。上向きを正にして計算する）
void World::toRobot(const Bottle& b, double& u, double& v) const {
  const double c = std::cos(theta_), s = std::sin(theta_);
  const double dx = b.x - x_, dy = -(b.y - y_);
  u = dx * c + dy * s;
  v = -dx * s + dy * c;
}

void World::fromRobot(Bottle& b, double u, double v) const {
  const double c = std::cos(theta_), s = std::sin(theta_);
  b.x = x_ + u * c - v * s;
  b.y = y_ - (u * s + v * c);
}

// 車体の前に重なったボトルを、前へ押し出す（横や後ろの当たりは見ない）
void World::pushBottles() {
  for (Bottle& b : bottles) {
    double u, v;
    toRobot(b, u, v);
    if (u > 0 && u < kBodyFrontMm + b.r && std::abs(v) < kBodyWidthMm / 2) {
      fromRobot(b, kBodyFrontMm + b.r, v);
    }
  }
}

// ---------------------------------------------------------------- センサ --

void World::seenRgb(uint8_t out[3]) const {
  const Pose p = sensorPose();
  if (armDeg_ > kArmForwardDeg) {
    // アームを上げると、カラーセンサは車体の前端で前を向く。目の前のボトルの色だけが見える
    for (const Bottle& b : bottles) {
      double u, v;
      toRobot(b, u, v);
      if (u > 0 && u - b.r - kBodyFrontMm <= kColorReachMm && std::abs(v) < b.r) {
        std::memcpy(out, b.rgb, 3);
        return;
      }
    }
    out[0] = out[1] = out[2] = 0;  // 何も無い（暗い）
    return;
  }
  // 床を見る。センサの光が当たる範囲（3×3画素＝6mm角）の平均
  const int cx = static_cast<int>(p.x / kMmPerPx), cy = static_cast<int>(p.y / kMmPerPx);
  int sum[3] = {0, 0, 0}, n = 0;
  for (int yy = cy - 1; yy <= cy + 1; ++yy) {
    for (int xx = cx - 1; xx <= cx + 1; ++xx) {
      const uint8_t* px = kField;
      if (xx >= 0 && yy >= 0 && xx < mapWidthPx && yy < mapHeightPx) {
        px = &map_[(static_cast<size_t>(yy) * mapWidthPx + xx) * 3];
      }
      for (int i = 0; i < 3; ++i) sum[i] += px[i];
      ++n;
    }
  }
  for (int i = 0; i < 3; ++i) out[i] = static_cast<uint8_t>(sum[i] / n);
}

int World::measureReflection(const uint8_t rgb[3]) {
  // 反射光は明るさで決める。黒で8、白で90くらい（SPIKEの実機に近い幅）
  const double lum = 0.299 * rgb[0] + 0.587 * rgb[1] + 0.114 * rgb[2];
  return static_cast<int>(8 + lum / 255.0 * 82 + 0.5);
}

int World::reflection() const {
  uint8_t rgb[3];
  seenRgb(rgb);
  return measureReflection(rgb);
}

void World::hsv(int& h, int& s, int& v) const {
  uint8_t rgb[3];
  seenRgb(rgb);
  const double r = rgb[0] / 255.0, g = rgb[1] / 255.0, b = rgb[2] / 255.0;
  const double mx = std::max({r, g, b}), mn = std::min({r, g, b}), d = mx - mn;
  double hue = 0;
  if (d > 0) {
    if (mx == r) hue = 60 * std::fmod((g - b) / d + 6, 6.0);
    else if (mx == g) hue = 60 * ((b - r) / d + 2);
    else hue = 60 * ((r - g) / d + 4);
  }
  h = static_cast<int>(hue + 0.5) % 360;
  s = static_cast<int>((mx > 0 ? d / mx : 0) * 100 + 0.5);
  v = static_cast<int>(mx * 100 + 0.5);
}

double World::sonarMm() const {
  const double sx = x_ + kSonarMm * std::cos(theta_), sy = y_ - kSonarMm * std::sin(theta_);
  double best = -1;
  for (const Bottle& b : bottles) {
    const double dx = b.x - sx, dy = -(b.y - sy);
    const double d = std::hypot(dx, dy);
    if (d <= b.r) return 0;
    double diff = std::atan2(dy, dx) - theta_;
    diff = std::remainder(diff, 2 * kPi);
    if (std::abs(diff) <= rad(kSonarHalfAngleDeg) + std::asin(b.r / d)) {
      const double surface = d - b.r;
      if (surface <= kSonarMaxMm && (best < 0 || surface < best)) best = surface;
    }
  }
  return best;
}

}  // namespace sim

// ---------------------------------------------------------------- 偽APIの中身 --

#include "fake/sim_api.h"

extern "C" {
#include <pbio/iodev.h>
}

namespace {
// src/Device/MotorController.cpp では PORT_A が rightMotor だが、実機で確かめた台本の
// 動き（.spin の + が右まわり、turnTo の正の出力が左まわり、Lコースの探索 spin(-30) が
// 左まわり）はどれも「setPower の1つ目＝PORT_A が左の車輪」のときに成り立つ。
// シミュレータは実機の動きのほうに合わせる。
//
// ponytail: 相撲の枝（test/sumo-sweep）では「PORT_A が右の車輪で、headingDeg は右まわりで
// 増える」と実機で見えた、という報告がある。ここを入れ替えるとシミュレータの走行体が
// 左右反転し、コースの座標で走るラリー（R1_..._直進）がラリー場の外へ出てしまうため、
// この枝では main の割り当てに戻してある。実機がほんとうに逆だったのなら、直す場所は
// シミュレータではなく実機側（src/Device/MotorController.cpp のポートと
// src/Robot.cpp の kInvertHeading）で、そのときはラリー・周回の左右も measure し直すこと。
int portIndex(EPort port) {
  switch (port) {
    case EPort::PORT_A: return 1;  // 左の車輪
    case EPort::PORT_B: return 0;  // 右の車輪
    case EPort::PORT_C: return 2;  // アーム
    default: return -1;
  }
}
}  // namespace

namespace sim {
void setMotorPower(EPort port, int power) {
  if (portIndex(port) >= 0) world().setPower(portIndex(port), power);
}
void holdMotor(EPort port) {
  if (portIndex(port) >= 0) world().hold(portIndex(port));
}
int32_t motorCount(EPort port) {
  return portIndex(port) >= 0 ? static_cast<int32_t>(std::lround(world().count(portIndex(port)))) : 0;
}
void resetMotorCount(EPort port) {
  if (portIndex(port) >= 0) world().resetCount(portIndex(port));
}
float headingDeg() { return static_cast<float>(world().headingDeg()); }
uint64_t nowUs() { return world().nowUs(); }
void resetClock() { world().resetClock(); }
int32_t reflection() { return world().reflection(); }
void hsv(uint16_t& h, uint8_t& s, uint8_t& v) {
  int hh, ss, vv;
  world().hsv(hh, ss, vv);
  h = static_cast<uint16_t>(hh);
  s = static_cast<uint8_t>(ss);
  v = static_cast<uint8_t>(vv);
}
double sonarMm() { return world().sonarMm(); }
}  // namespace sim

struct pup_device_t {
  int dummy;
};

extern "C" {
pup_device_t* pup_ultrasonic_sensor_get_device(pbio_port_id_t) {
  static pup_device_t device;
  return &device;
}

pbio_error_t pup_device_get_values(pup_device_t*, uint8_t, int32_t* values) {
  const double mm = sim::world().sonarMm();
  // TRAW の生値 [マイクロ秒]。1µsあたり0.3375mm（src/Device/UltrasonicSensor.hpp の実測）。
  // エコーが無ければ 32767（src/Device/UltrasonicSensor.cpp）
  *values = mm < 0 ? 32767 : static_cast<int32_t>(mm / 0.3375);
  return PBIO_SUCCESS;
}
}
