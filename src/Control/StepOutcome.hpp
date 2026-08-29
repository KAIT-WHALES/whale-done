#pragma once

namespace kait {

// Stepの終了理由。各Sceneが自分のGuard列に応じて自由に値を割り当ててよいので、
// 共有の列挙型ではなく素朴なintにしている（Scene間でoutcome空間を共有する必要はない）。
using StepOutcome = int;

// 「まだ終了していない」ことを表す予約値。Guardのoutcomeにこの値は使えない。
constexpr StepOutcome kStepRunning = 0;

}  // namespace kait
