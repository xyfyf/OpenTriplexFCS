// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "flight11.h"

namespace opentriplex
{
// Private SI box in predicted actuator coordinates. Unlike F11Problem,
// forward thrust and upward thrust are distinct constraints.
struct ResponseProblem {
    double b[5][F11_EFFECTORS], target[5];
    double lo[F11_EFFECTORS], hi[F11_EFFECTORS], preference[F11_EFFECTORS];
    double thrust_scale_n{1800.};
};
[[nodiscard]] bool allocate_response(const ResponseProblem& problem, double *solution,
                                     double *residual, unsigned& iterations) noexcept;
} // namespace opentriplex
