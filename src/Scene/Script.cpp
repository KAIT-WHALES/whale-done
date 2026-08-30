#include "Script.hpp"

#include <cstdio>

#include "ActionScene.hpp"
#include "../Calculation/BottleSampler.hpp"

namespace kait {

SceneHandle::SceneHandle(const char* label) : label_(label) {}

// ---------------------------------------------------------------- 走り方 --

SceneHandle& SceneHandle::setDrive(DriveKind kind, int drivePower) {
    spec_.drive = kind;
    spec_.power = drivePower;
    return *this;
}

SceneHandle& SceneHandle::straight(int power) { return setDrive(DriveKind::Straight, power); }
SceneHandle& SceneHandle::lineTrace(int power) { return setDrive(DriveKind::LineTrace, power); }
SceneHandle& SceneHandle::spin(int power) { return setDrive(DriveKind::Spin, power); }
SceneHandle& SceneHandle::stay() { return setDrive(DriveKind::Stay, 0); }

SceneHandle& SceneHandle::turnToDeg(double deg) {
    const double rad = utility::degToRad(deg);
    setDrive(DriveKind::TurnToHeading, spec_.power);
    spec_.headingRad = [rad](RobotContext&) { return rad; };
    return *this;
}

SceneHandle& SceneHandle::turnToward(const BottleSampler& sampler) {
    setDrive(DriveKind::TurnToHeading, spec_.power);
    // 目標方位は探索が終わるまで決まらないため、シーンに入った時点で読む。
    spec_.headingRad = [&sampler](RobotContext&) { return sampler.detectedHeadingRad(); };
    return *this;
}

// ------------------------------------------------------------------ 調整 --

SceneHandle& SceneHandle::power(int p) {
    spec_.power = p;
    return *this;
}

SceneHandle& SceneHandle::toleranceDeg(double deg) {
    spec_.toleranceRad = utility::degToRad(deg);
    return *this;
}

void SceneHandle::addObserver(IStepObserver& observer) {
    for (int i = 0; i < spec_.observerCount; ++i) {
        if (spec_.observers[i] == &observer) {
            return;  // 同じ観測を二重に回さない
        }
    }
    if (spec_.observerCount >= Step::kMaxObservers) {
        return;
    }
    spec_.observers[spec_.observerCount++] = &observer;
}

SceneHandle& SceneHandle::watch(IStepObserver& observer) {
    addObserver(observer);
    return *this;
}

// -------------------------------------------------------------- 終了条件 --

SceneHandle& SceneHandle::addUntil(UntilKind kind, double value, BottleSampler* sampler) {
    if (spec_.untilCount >= Step::kMaxGuards) {
        return *this;
    }
    spec_.untils[spec_.untilCount++] = UntilSpec{kind, value, sampler};
    // 距離センサを見る終了条件は、その計測役(BottleSampler)を毎周期回さないと
    // 値が更新されない。登録忘れが実際にバグになったため、ここで自動登録する。
    if (sampler != nullptr) {
        addObserver(*sampler);
    }
    return *this;
}

SceneHandle& SceneHandle::untilDistanceMm(double mm) {
    return addUntil(UntilKind::DistanceMm, mm, nullptr);
}

SceneHandle& SceneHandle::untilRotationDeg(double deg) {
    return addUntil(UntilKind::RotationRad, utility::degToRad(deg), nullptr);
}

SceneHandle& SceneHandle::untilSec(double sec) {
    return addUntil(UntilKind::Sec, sec, nullptr);
}

SceneHandle& SceneHandle::untilHeadingReached() {
    return addUntil(UntilKind::HeadingReached, 0.0, nullptr);
}

SceneHandle& SceneHandle::untilBlackLine() {
    return addUntil(UntilKind::BlackLine, 0.0, nullptr);
}

SceneHandle& SceneHandle::untilNearerThanMm(BottleSampler& sampler, int32_t mm) {
    return addUntil(UntilKind::NearerThanMm, static_cast<double>(mm), &sampler);
}

SceneHandle& SceneHandle::untilBottleFound(BottleSampler& sampler, int hits) {
    return addUntil(UntilKind::BottleFound, static_cast<double>(hits), &sampler);
}

// ------------------------------------------------------------------ 分岐 --

SceneHandle& SceneHandle::skipIf(std::function<bool(RobotContext&)> condition) {
    skipCondition_ = std::move(condition);
    return *this;
}

// ------------------------------------------------------ フレームワーク内部 --

std::unique_ptr<IScene> SceneHandle::build() {
    if (custom_) {
        // 自作のシーンクラスにも台本に書いた名前を付ける。
        // ログに出る名前が compose() の行と一致し、経路をそのまま追える。
        custom_->setLabel(label_.c_str());
        return std::move(custom_);
    }

    // 向き直りの終了条件は「目標の向きに着いたら止まる」以外にないので、
    // 書かれていなければ補う。それ以外の走り方は書き忘れを補わない
    // （勝手に止まる条件を決めると、意図しない場所で止まるため）。
    if (spec_.untilCount == 0 && spec_.drive == DriveKind::TurnToHeading) {
        untilHeadingReached();
    }

    // label_ は Script が所有し、生成したシーンより長生きする。
    return std::make_unique<ActionScene>(label_.c_str(), spec_);
}

SceneHandle& Script::scene(const char* label) {
    entries_.push_back(std::make_unique<SceneHandle>(label));
    return *entries_.back();
}

void Script::clear() {
    entries_.clear();
}

}  // namespace kait
