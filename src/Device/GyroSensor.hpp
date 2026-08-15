#pragma once

#include <libcpp/spike/IMU.h>

namespace kait {

class GyroSensor
{
private:
  spikeapi::IMU imu_;
public:

  /** 加速度 mm/s^2 */
  struct Acceleration {
    float x;
    float y;
    float z;
  };

  /** 角速度 degree/s */
  struct AngularVelocity {
    float x;
    float y;
    float z;
  };

  GyroSensor();
  // SPIKE APIは度を返すが、アプリ全体のheadingはラジアンなのでここで変換する
  float getHeading() const;
  void resetHeading();
  void setTilt(float angle);
  bool isTilted() const;
  bool isStationary() const;
};

} //namespace kait
