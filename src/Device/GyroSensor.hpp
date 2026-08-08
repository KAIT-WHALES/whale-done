#ifndef SPIKE_CPP_API_IMU_H_
#define SPIKE_CPP_API_IMU_H_

extern "C" {
#include <spike/hub/imu.h>
}

namespace spikeapi {

class IMU
{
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
    

  /**
   * コンストラクタ
   */
  IMU(void);
     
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
   * 温度を取得する
   * @return 温度
   */
  float getTemperature() const;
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

  bool hasError();
};

} //namespace spikeapi


#endif // !SPIKE_CPP_API_IMU_H_
