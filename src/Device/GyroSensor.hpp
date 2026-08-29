#pragma once

extern "C" {
#include <libcpp/spike/IMU.h>
}

namespace kait {

class GyroSensor{
private:
  spikeapi::IMU gyrosensor_;
public:

  /** 加速度 mm/s^2（spikeapi::IMU::Acceleration と同じ型） */
  using Acceleration = spikeapi::IMU::Acceleration;

  /** 角速度 degree/s（spikeapi::IMU::AngularVelocity と同じ型） */
  using AngularVelocity = spikeapi::IMU::AngularVelocity;
    
  /**
   * コンストラクタ
   */
  GyroSensor(void);
     
  /**
   * 加速度を取得する
   * @param accel[out] 加速度
   */
  void getAcceleration(Acceleration &accel);
  /**
   * 角速度を取得する
   * @param ang[out] 角速度
   */
  void getAngularVelocity(AngularVelocity &ang);
  
  /**
   * レディ状態を取得する
   * @return レディ状態
   */
  bool isReady() const;
  /**
   * 静止状態を取得する
   * @return 静止状態
   */
  bool isStationary() const;
  /**
   * 傾きを設定する
   * @param angle 傾き
   */
  void setTilt(float angle);
  /**
   * 方位を取得する
   * @return 方位
   */
  float getHeading() const;
  /**
   * 方位をリセットする
   */       
  void resetHeading();
};
} //namespace spikeapi
