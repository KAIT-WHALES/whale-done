#pragma once
#include <libcpp/spike/IMU.h>
#include <cstdint>

namespace kait {

class GyroSensor {
public:
    using AngularVelocity = spikeapi::IMU::AngularVelocity;
    using Acceleration = spikeapi::IMU::Acceleration;

    GyroSensor();
    void getAcceleration(Acceleration& acc);
    void getAngularVelocity(AngularVelocity& ang);
    bool isReady() const { return imu_.isReady(); }
    bool isStationary() const;
    void setTilt(float angle);
    float getHeading() const;
    void resetHeading();
private:
    spikeapi::IMU imu_;
};

}
