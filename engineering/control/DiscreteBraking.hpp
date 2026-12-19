// SPDX-License-Identifier: GPL-3.0-or-later
// Shared by altitude, speed and angular references at 200 Hz.
#pragma once
#include "wing_internal.h"

namespace wing
{
// 从本帧的中点开始，按阶梯减速到零。末帧可使用剩余速率。
// With the incoming half-step, distance = dt*n*(q - (n-1)*step/2),
// n = ceil(q/step). Invert triangular breakpoints before the final
// linear segment. A continuous stopping distance misses the last step.
inline double stoppable_rate(double room, double acceleration_limit) noexcept
{
    if (room <= 0.)
        return 0.;
    const double step = acceleration_limit * dt;
    const double frames = fmax(1., ceil(sqrt(.25 + 2. * room / (step * dt)) - .5));
    return room / (frames * dt) + .5 * (frames - 1.) * step;
}
} // namespace wing
