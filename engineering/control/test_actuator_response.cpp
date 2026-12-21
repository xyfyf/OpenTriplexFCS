// SPDX-License-Identifier: GPL-3.0-or-later
#include "ActuatorResponse.hpp"
#include "ResponseModel.hpp"
#include <cassert>
#include <cmath>

using namespace opentriplex;

int main()
{
    ActuatorResponse model{};
    F11Sense m{};
    m.feedback.thrust[0] = 900.;
    m.feedback.thrust[1] = 500.;
    m.feedback.surface[1] = .1;
    m.unavailable = 1u;
    m.jammed = 2u;
    m.locked_surface = 2u;
    F11Actuators cmd{};
    cmd.thrust[0] = cmd.thrust[1] = 1000.;
    cmd.tilt[0] = cmd.tilt[1] = 1.;
    cmd.surface[0] = .6;
    cmd.surface[1] = -.6;
    cmd.surface[2] = -.01;
    cmd.surface[3] = .13;
    const auto a = model.predict(m, cmd);
    assert(a && std::abs(a->thrust[0] - 900. * std::exp(-1. / 9.)) < 1.e-10);
    assert(std::abs(a->thrust[1] - (1000. - 500. * std::exp(-1. / 9.))) < 1.e-10);
    assert(std::abs(a->tilt[0] - .45 * F11_DT) < 1.e-12 && a->tilt[1] == 0.);
    assert(std::abs(a->surface[0] - .0125) < 1.e-12 && a->surface[1] == .1);
    assert(std::abs(a->surface[2] + .01 * (1. - std::exp(-.1))) < 1.e-12);
    // Rate-limited for the first 2 ms, then exponential for 3 ms.
    assert(std::abs(a->surface[3] - (.13 - .125 * std::exp(-.06))) < 1.e-12);
    assert(std::abs(dynamic::surface_command(0., a->surface[3], .12, .14, .05) - .13) < 1.e-11);
    cmd.surface[0] = .271;
    const auto saturated = model.predict(m, cmd);
    assert(saturated && saturated->surface[0] == a->surface[0]);
    assert(dynamic::surface_command(0., a->surface[0], .271, .299, .05) == .271);
    m.supply_lost = 3u;
    m.winding = .5;
    m.unavailable = 0u;
    assert(model.predict(m, cmd)->thrust[0] == a->thrust[0]);
    model.tilt_rate = NAN;
    assert(!model.predict(m, cmd));
    model = {};
    cmd.thrust[4] = NAN;
    assert(!model.predict(m, cmd));
    cmd = {};
    m.feedback.tilt[0] = -.001;
    assert(!model.predict(m, cmd));
}
