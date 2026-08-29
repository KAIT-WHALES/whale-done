#pragma once
#include <cstdint>

namespace kait {

// ロボットの位置情報（mm単位、rad単位）
// どのクラスでも汎用的にこのデータ構造を利用できるようにする
struct Position {
    double x;        // X座標 [mm]
    double y;        // Y座標 [mm]
    double heading;  // 車体方位角 [rad]
};

// 左右エンコーダ値から自己位置を推定するオドメトリクラス
class Odometry {
public:
    Odometry();

    // 毎tick呼び出し、左右エンコーダ値から位置を更新する
    void update(int32_t leftEncoder, int32_t rightEncoder, double gyroAngle);

    // 現在の推定位置を取得する
    const Position& getPosition() const;

    // 位置とエンコーダの記録をリセットする
    void reset();

private:
    Position position_;
    int32_t prevLeftEncoder_;
    int32_t prevRightEncoder_;
    bool initialized_;

    // 車輪パラメータ
    static constexpr double kWheelDiameterMm = 56.0;   // 車輪直径 [mm]
    static constexpr double kTreadWidthMm = 125.0;      // トレッド幅 [mm]
    // エンコーダ1カウントあたりの移動距離 [mm]（SPIKE Motor: 360カウント/回転）
    static constexpr double kMmPerCount = (kWheelDiameterMm * 3.14159265358979) / 360.0;
};

}  // namespace kait
