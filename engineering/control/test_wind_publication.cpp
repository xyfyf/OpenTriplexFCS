// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed observations. Check generation and publication against the same
// conditions without integrating an aircraft or running a pilot cycle.
#include "WindResponse.hpp"
#include "WindReview.hpp"
#include "wing_internal.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <limits>

namespace
{
struct Reading {
    F11Sense sample{};
    F11Flight flight{};
    OtWing state{};
    OtWingInput x{};
    OtWingCommand y{};

    Reading()
    {
        sample.nav.q[0] = 1.;
        sample.nav.v[0] = x.track.vn = y.track.along = 60.;
        sample.speed = x.airspeed = state.tas = 60.;
        sample.mass = x.mass = 2400.;
        sample.density = x.density = 1.225;
        x.gyro_valid = 1u;
        flight.request.intent = x.request.intent = OT_CRUISE;
        y.mode = OT_WING;
        y.heading_blend = y.flow.climb_fraction = 1.;

        // Each anchor is acquired 50 ms after its predecessor. The final
        // sample is just before rollover. The next release will wrap.
        constexpr uint32_t last = UINT32_MAX - 2499u;
        for (unsigned i = 0u; i <= 6u; ++i) {
            const uint32_t time = last - (6u - i) * 50000u;
            x.wind_stamp = {1u, time, time};
            x.track.wind_e = -.01 * (6u - i);
            assert(wing::observe_wind(state.wind_history, x, false, y.wind_response));
        }
        sample.wind_stamp = x.wind_stamp;
        update();
        assert(y.wind_response.correction_rad_s < 0.);
        assert(wing::matches_wind_observation(sample, flight, y));
    }

    void update()
    {
        wing::predict_lift(state, x, y);
        assert(wing::update_wind_heading(state.wind_correction_rad_s, x, y));
    }

    // An inhibited frame must reject the earlier signed command. The
    // newly generated zero correction is admissible in its place.
    void withdraw()
    {
        assert(!wing::wind_steering_permitted(x, y));
        assert(!wing::matches_wind_observation(sample, flight, y));
        update();
        assert(y.wind_response.correction_rad_s == 0. && y.wind_response.requested_yaw_rad_s == 0.);
        assert(wing::matches_wind_observation(sample, flight, y));
    }

    void observe(bool gap = false)
    {
        sample.wind_stamp = x.wind_stamp;
        assert(wing::observe_wind(state.wind_history, x, gap, y.wind_response));
        update();
        assert(wing::matches_wind_observation(sample, flight, y));
    }
};

void authority()
{
    const Reading active;
    for (unsigned flag : {OT_WIND_LIMIT, OT_OUTSIDE_PATH, OT_NO_AUTHORITY, OT_ROTOR_SHORTFALL,
                          OT_RETURN_LATCH, OT_TRANSFER_PAUSED, OT_FLOW_CAUTION, OT_FLOW_LIMIT,
                          OT_CORRIDOR_HELD, OT_ALLOCATION_LIMIT}) {
        auto r = active;
        r.y.flags |= flag;
        r.withdraw();
    }
    for (auto bit : {&F11Sense::unavailable, &F11Sense::jammed, &F11Sense::locked_surface,
                     &F11Sense::supply_lost}) {
        auto r = active;
        r.sample.*bit = r.x.degraded = 1u;
        r.withdraw();
    }
    for (auto bit : {&F11Sense::retain, &F11Sense::synchronize, &F11Sense::inhibit_unloading}) {
        auto r = active;
        r.sample.*bit = true;
        r.x.degraded = 1u;
        r.withdraw();
    }
    auto fixed = active;
    fixed.sample.fixed_heading = true;
    fixed.x.gyro_valid = 0u;
    fixed.withdraw();
    auto selection = active;
    selection.flight.request.heading_selected = selection.x.request.heading_selected = 1u;
    selection.withdraw();
    auto sector = active;
    sector.flight.request.heading_limit = sector.x.request.heading_limit = .64;
    sector.withdraw();
    auto inhibit = active;
    inhibit.flight.request.intent = inhibit.x.request.intent = OT_INHIBIT;
    inhibit.withdraw();
    auto flow = active;
    flow.y.flow.limiting = 1u;
    flow.withdraw();
    auto corridor = active;
    corridor.y.corridor.history.held = 1u;
    corridor.withdraw();
    auto transfer = active;
    transfer.y.mode = OT_TRANSFER;
    transfer.withdraw();
    auto blend = active;
    blend.y.heading_blend = 0.;
    blend.withdraw();
    auto loss = active;
    loss.sample.speed = loss.x.airspeed = 53.;
    loss.y.wind_response.trend.rate_mps2[0] = 1.2;
    loss.y.wind_response.axial_rate_mps2 = -1.2;
    wing::predict_lift(loss.state, loss.x, loss.y);
    assert(loss.y.flags & OT_LIFT_FORECAST);
    loss.withdraw();
}

void motion()
{
    Reading r;
    r.sample.speed = r.x.airspeed = 25.;
    r.update();
    assert(r.y.wind_response.correction_rad_s < 0.);
    assert(wing::matches_wind_observation(r.sample, r.flight, r.y));
    r.sample.speed = r.x.airspeed = std::nextafter(25., 0.);
    wing::predict_lift(r.state, r.x, r.y);
    r.withdraw();
    for (double along : {0., -1.}) {
        Reading test;
        test.sample.nav.v[0] = test.x.track.vn = along;
        // A stale positive along-track field cannot override the sample.
        assert(!wing::matches_wind_observation(test.sample, test.flight, test.y));
        test.y.track.along = along;
        test.withdraw();
    }
}

void rejected_read(Reading& r)
{
    unsigned char saved[sizeof r.state.wind_history];
    std::memcpy(saved, &r.state.wind_history, sizeof saved);
    const auto report = r.y.wind_response;
    assert(!wing::observe_wind(r.state.wind_history, r.x, false, r.y.wind_response));
    assert(std::memcmp(saved, &r.state.wind_history, sizeof saved) == 0);
    assert(wing::same_wind_response(report, r.y.wind_response));
}

void clocks()
{
    Reading r;
    rejected_read(r); // unchanged release cannot earn another growth increment
    r.x.wind_stamp.release_us += 5000u;
    assert(r.x.wind_stamp.release_us < r.x.wind_stamp.time_us);
    r.sample.wind_stamp = r.x.wind_stamp;
    assert(!wing::matches_wind_observation(r.sample, r.flight, r.y));
    auto changed = r;
    changed.x.track.wind_e += .01;
    rejected_read(changed);
    auto invalid = r;
    invalid.x.pitch = std::numeric_limits<double>::quiet_NaN();
    rejected_read(invalid);
    r.observe();
    assert(r.y.wind_response.trend.flags == (OT_WIND_TREND_ACTIVE | OT_WIND_TREND_REPEAT));
    assert(r.y.wind_response.trend.samples == 7u && r.y.wind_response.trend.age_us == 5000u);

    auto gap = r;
    gap.y.flags |= OT_FRAME_GAP;
    assert(!wing::matches_wind_observation(gap.sample, gap.flight, gap.y));
    gap.x.wind_stamp.release_us += 10000u;
    gap.observe(true);
    assert((gap.y.wind_response.trend.flags & OT_WIND_TREND_RESET) &&
           gap.y.wind_response.correction_rad_s == 0.);

    r.x.wind_stamp.release_us = r.x.wind_stamp.time_us + 100000u;
    r.observe();
    assert(r.y.wind_response.correction_rad_s < 0.);
    ++r.x.wind_stamp.release_us;
    r.observe();
    assert((r.y.wind_response.trend.flags & OT_WIND_TREND_STALE) &&
           r.y.wind_response.correction_rad_s == 0. && !r.state.wind_history.samples);
    r.x.wind_stamp = {};
    r.observe();
    assert(!r.y.wind_response.trend.flags && !r.state.wind_history.last.valid);
}
} // namespace

int main()
{
    authority();
    motion();
    clocks();
}
