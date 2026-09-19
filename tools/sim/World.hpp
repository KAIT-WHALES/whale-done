// シミュレータの世界（コース・走行体・ボトル）。偽SPIKE API（fake/）はここに値を聞く。
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace sim {

// 座標はコース画像と同じ向き（x=右、y=下、単位mm）。角度は度で、0=右、90=上（左まわりで増える）。
struct Pose {
  double x;
  double y;
  double deg;
};

struct Bottle {
  std::string name;
  double x;
  double y;
  double r;
  uint8_t rgb[3];
};

struct RobotShape {  // 画面に描くための寸法
  double treadMm, frontMm, rearMm, widthMm, colorSensorMm, sonarMm;
};

class World {
 public:
  bool loadMap(const std::string& ppmPath);
  // カラーセンサの位置と向きで置く（線の上に置く位置で指定するほうが分かりやすいため）
  void placeBySensor(const Pose& sensor);
  void step(double dt);

  // 偽SPIKE APIから呼ばれる
  void setPower(int port, int power);
  void hold(int port);
  double count(int port) const;
  void resetCount(int port);
  double headingDeg() const;
  uint64_t nowUs() const { return timeUs_; }
  void resetClock() { timeUs_ = 0; }
  int reflection() const;
  void hsv(int& h, int& s, int& v) const;
  double sonarMm() const;

  // 記録用
  Pose pose() const;        // 車軸の位置と向き
  Pose sensorPose() const;  // カラーセンサの位置
  double armDeg() const { return armDeg_; }
  bool offMap() const;
  static RobotShape shape();
  static int measureReflection(const uint8_t rgb[3]);  // キャリブレーション用

  std::vector<Bottle> bottles;
  int mapWidthPx = 0;
  int mapHeightPx = 0;
  static constexpr double kMmPerPx = 2.0;

 private:
  void seenRgb(uint8_t out[3]) const;
  void pushBottles();
  void toRobot(const Bottle& b, double& u, double& v) const;
  void fromRobot(Bottle& b, double u, double v) const;

  std::vector<uint8_t> map_;
  double x_ = 0, y_ = 0, theta_ = 0, theta0_ = 0;  // theta はラジアン
  double wheelDegPerSec_[2] = {0, 0};  // 0=右, 1=左
  double wheelDeg_[2] = {0, 0};
  double countBase_[3] = {0, 0, 0};
  int power_[3] = {0, 0, 0};  // 0=右, 1=左, 2=アーム
  bool armHeld_ = false;
  double armDeg_ = 0;
  uint64_t timeUs_ = 0;
};

World& world();

}  // namespace sim
