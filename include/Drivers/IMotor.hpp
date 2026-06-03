#pragma once

#include "libcpp/spike/Motor.h"

namespace kait {

class IMotor {
public:
    virtual ~IMotor() = default;
    virtual void setPower(int power) = 0;
    virtual int32_t getPower() const = 0;
    virtual int32_t getCount() const = 0;
    virtual void resetCount() = 0;
    virtual void stop() = 0;
};

class MotorController final : public IMotor {
public:
    MotorController(spikeapi::Motor &motor_);
    void setPower(int power) override;
    int32_t getPower() const override;
    int32_t getCount() const override;
    void resetCount() override;
    void stop() override;
private:
    spikeapi::Motor &motor_;
    static int clampPower(int power);
};

}
