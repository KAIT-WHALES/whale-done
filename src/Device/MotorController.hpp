#pragma once
#include <libcpp/spike/Motor.h>
#include <cstdint>

namespace kait {

class MotorController {
public:
    MotorController();
    void setPower(int rightPower, int leftPower);
    int32_t getLeftEncoder();
    int32_t getRightEncoder();

    enum class EDirection;

    Motor(EPort port,EDirection direction = EDirection::CLOCKWISE, bool reset_count = true) : mHasError(false);
    /** 
   * エンコーダをリセットする 
   * @return - 
   */ 
  void resetCount() const;
    
  /** 
   * エンコーダの値を取得する 
   * @return エンコーダの値 [°] 
   */ 
  int32_t getCount() const;
    
  /** 
   * モータの回転速度を取得する 
   * @return 回転速度 [°/秒] 
   */ 
  int32_t getSpeed() const;
    
  /** 
   * モータの回転速度を設定する 
   * @param speed モータの回転速度 [°/秒] 
   * @return - 
   */ 
  void setSpeed(int speed) const;
    
  /** 
   * モータのパワー値を取得する 
   * @return パワー値（-100 ～ +100） 
   */ 
  int32_t getPower() const;
    
  /** 
   * モータのパワー値を設定する 
   * @param power モータのパワー値（-100 ～ +100） 
   * @return - 
   */ 
  void setPower(int power) const;
    
  /** 
   * モータを止める 
   * @return - 
   */ 
  void stop() const;
    
  /** 
   * ブレーキをかけてモータを止める 
   * @return - 
   */ 
  void brake() const;
    
  /** 
   * モータを止めて角度を維持する 
   * @return - 
   */ 
  void hold() const;
    
  /** 
   * モータがストールしているか調べる 
   * @return true ストールしている
   * @return false ストールしていない 
   */ 
  bool isStalled() const;
    
  /** 
   * モータのデューティ値を下げる 
   * @param duty_limit 新しいデューティ値（0-100） 
   * @return 元の状態に戻すための最大電圧 
   */ 
  int32_t setDutyLimit(int duty_limit) const;
    
  /** 
   * モータのデューティ値を元に戻す 
   * @param old_value pup_motor_set_duty_limitの戻り値 
   */ 
  void restoreDutyLimit(int old_value) const;

private:
    spikeapi::Motor rightMotor;
    spikeapi::Motor leftMotor;

}; // class Motor
}  // namespace spikeapi
