// SPDX-License-Identifier: GPL-3.0-or-later
// 共用舵面与不对称推力的联合力矩 / Closed-form checks at fixed collective.
#include "CombinedMoments.hpp"
#include "AxisReserve.hpp"
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using namespace opentriplex;
constexpr std::array<MomentVector, 8> signs{{
    {-1., -1., -1.},
    {1., -1., -1.},
    {-1., 1., -1.},
    {1., 1., -1.},
    {-1., -1., 1.},
    {1., -1., 1.},
    {-1., 1., 1.},
    {1., 1., 1.},
}};

struct Case {
    F11Problem p{};
    EffectorValues start{};
    StationValues up{};
    double support = 6000.;
    MomentVector floor{128., 192., 96.};

    Case()
    {
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            p.b[0][j] = up[j] = 1.;
            set(j, 1000., 1000., 1000.);
        }
        // Roll uses the ailerons. Pitch uses the sum of both tail
        // surfaces, yaw their difference. Only one tail has short travel.
        p.b[1][6] = 512.;
        p.b[1][7] = -512.;
        p.b[2][8] = p.b[2][9] = 1024.;
        p.b[3][8] = 512.;
        p.b[3][9] = -512.;
        for (unsigned j = F11_STATIONS; j < F11_EFFECTORS; ++j)
            set(j, -.25, 0., .25);
        set(8, -.125, 0., .125);
    }

    void set(unsigned j, double lo, double current, double hi)
    {
        p.lo[j] = lo;
        start[j] = current;
        p.hi[j] = hi;
    }

    auto solve() const { return combined_moments(p, start, up, support, floor); }

    auto mix(const CombinedMoments& box, const MomentVector& change) const
    {
        return mix_moments(p, start, up, support, box, change);
    }

    // Compare achieved loads on the original rows. None of the optimizer's
    // internal coordinates, target rows or interpolation weights are used.
    void check(const EffectorValues& command, const MomentVector& change) const
    {
        long double lift = 0.;
        for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
            assert(p.lo[j] <= command[j] && command[j] <= p.hi[j]);
            if (j < F11_STATIONS)
                lift += static_cast<long double>(up[j]) * command[j];
        }
        assert(lift + 1.e-8L >= support);
        for (unsigned row = 0; row < 4u; ++row) {
            long double before = 0., after = 0.;
            for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
                const long double gain = p.b[row][j];
                before += gain * start[j];
                after += gain * command[j];
            }
            const double requested = row ? change[row - 1u] : 0.;
            assert(std::abs(after - before - requested) <= (row ? 1.e-6L : 1.e-8L));
        }
    }

    EffectorValues realize(const CombinedMoments& box, const MomentVector& change) const
    {
        const auto command = mix(box, change);
        assert(command);
        check(*command, change);
        return *command;
    }
};

CombinedMoments expect(const Case& t, const std::array<double, 8>& scale, unsigned mask)
{
    const auto box = t.solve();
    assert(box && box->report.active == 1u && box->report.short_corners == mask);
    const auto& r = box->report;
    const double minimum = *std::min_element(scale.begin(), scale.end());
    assert(std::abs(r.minimum_scale - minimum) < 1.e-10);
    for (unsigned i = 0; i < 8u; ++i) {
        const auto& ray = box->corners[i];
        assert(r.scale[i] == ray.scale && ray.upper_scale >= ray.scale);
        MomentVector desired{}, endpoint{}, boundary{};
        for (unsigned axis = 0; axis < 3u; ++axis) {
            assert(r.floor_nm[axis] == t.floor[axis]);
            desired[axis] = signs[i][axis] * t.floor[axis];
            endpoint[axis] = desired[axis] * scale[i];
            boundary[axis] = desired[axis] * r.minimum_scale;
            assert(std::abs((ray.scale - scale[i]) * t.floor[axis]) < 1.e-7);
            assert((ray.upper_scale - ray.scale) * t.floor[axis] <= 1.e-6);
        }
        assert(signed_corner(t.floor, i) == desired);
        t.check(ray.command, endpoint);
        t.realize(*box, boundary);
        if (scale[i] == 0.)
            assert(ray.scale == 0. && ray.command == t.start);
    }
    assert(t.realize(*box, {}) == t.start);
    return *box;
}

void shared_tail()
{
    Case t;
    const auto single = axis_reserve(t.p, t.start, t.up, t.support);
    assert(single);
    for (unsigned axis = 0; axis < 3u; ++axis) {
        assert(single->negative[axis].available_nm > t.floor[axis]);
        assert(single->positive[axis].available_nm > t.floor[axis]);
    }
    // d8 = (pitch + 2*yaw)/2048 and d9 = (pitch - 2*yaw)/2048.
    // Equal signs need .1875 rad on surface 8. Opposite signs use 9.
    constexpr double a = 2. / 3., b = 4. / 3.;
    const auto box = expect(t, {a, a, b, b, b, b, a, a}, 0xc3u);
    const auto command = t.realize(box, {32., -64., 16.});
    assert(std::abs(command[8] + .015625) < 1.e-12);
    assert(std::abs(command[9] + .046875) < 1.e-12);
    // The symmetric box deliberately excludes some achievable requests.
    assert(!t.mix(box, {128., 0., 0.}));
    for (unsigned axis = 0; axis < 3u; ++axis) {
        const double limit = box.report.minimum_scale * t.floor[axis];
        for (const double sign : {-1., 1.}) {
            MomentVector request{};
            request[axis] = sign * limit;
            t.realize(box, request);
            request[axis] = sign * std::nextafter(limit, 0.);
            t.realize(box, request);
            request[axis] = sign * std::nextafter(limit, 1.e5);
            assert(!t.mix(box, request));
        }
    }
    // Exactly touching the travel stop satisfies the requested floor.
    t.floor = {128., 128., 64.};
    expect(t, {1., 1., 2., 2., 2., 2., 1., 1.}, 0u);
    // Both allowed endpoints in a single request, spanning seven orders
    // of magnitude. The same tail equations remain the active bounds.
    t.floor = {.01, 1.e5, 5.e4};
    constexpr double c = 128. / 1.e5, d = 256. / 1.e5;
    expect(t, {c, c, d, d, d, d, c, c}, 0xffu);
}

void trimmed_motors()
{
    Case t;
    t.set(0, 840., 900., 1030.);
    t.set(1, 920., 1100., 1120.);
    t.set(6, 0., 0., 0.);
    t.set(7, 0., 0., 0.);
    t.set(8, -.1875, .0625, .3125);
    t.set(9, -.28125, -.03125, .21875);
    t.p.b[1][0] = 1.;
    t.p.b[1][1] = -1.;
    t.up = {.25, 1.};
    t.support = 1301.;
    t.floor = {48., 64., 32.};
    // Initial roll/pitch/yaw = (-200,32,48) N m. At fixed total thrust,
    // d0 = -d1. Motor 1 limits d0 >= -20 N. Lift = 1325 - .75*d0
    // limits d0 <= 32 N. The signed roll increment is twice d0.
    constexpr double a = 40. / 48., b = 64. / 48.;
    const auto box = expect(t, {a, b, a, b, a, b, a, b}, 0x55u);
    const auto y = t.realize(box, {-36., 24., -4.});
    assert(std::abs(y[0] - 882.) < 1.e-10 && std::abs(y[1] - 1118.) < 1.e-10);
    assert(std::abs(y[8] - .0703125) < 1.e-12 && std::abs(y[9] + .015625) < 1.e-12);
    // At the support boundary, positive roll has no feasible increment.
    // The negative side remains usable in the ray solver.
    t.support = 1325.;
    t.floor[0] = 32.;
    const auto zero = expect(t, {1.25, 0., 1.25, 0., 1.25, 0., 1.25, 0.}, 0xaau);
    assert(!t.mix(zero, {-1., 0., 0.}));
    assert(!t.mix(zero, {0., 1.e-12, 0.}));
}

void damaged()
{
    const Case t;
    const auto box = t.solve();
    assert(box);
    constexpr MomentVector request{64., -48., 12.};
    t.realize(*box, request);
    const auto reject = [&](auto edit) {
        auto changed = *box;
        edit(changed);
        assert(!t.mix(changed, request));
        assert(!t.mix(changed, {}));
    };
    reject([](auto& b) { b.report.active = 0u; });
    reject([](auto& b) { b.report.short_corners ^= 1u; });
    reject([](auto& b) { b.report.minimum_scale += .01; });
    reject([](auto& b) { b.report.scale[2] -= .01; });
    reject([](auto& b) { b.report.floor_nm[2] += 1.; });
    reject([](auto& b) { b.corners[6].upper_scale = 0.; });
    reject([](auto& b) { b.corners[7].upper_scale = 1.e15; });
    // A finite gap of 1e-7 in scale is 1.92e-5 N m on the pitch axis.
    // An absolute check on the dimensionless scale would miss it.
    reject([](auto& b) { b.corners[0].upper_scale = b.corners[0].scale + 1.e-7; });
    // Positive roll lies on the active face of this interpolation. All
    // four negative-roll corners have zero weight yet still certify the box.
    reject([](auto& b) { b.corners[0].command[0] = std::numeric_limits<double>::quiet_NaN(); });
    reject([](auto& b) { b.corners[2].command[9] -= .001; });
    // This request uses corner 7. The changed surface remains in bounds
    // but produces a different pitch/yaw pair.
    reject([](auto& b) { b.corners[7].command[8] -= .001; });
    reject([](auto& b) { b.corners[7].command[0] += 1.; });
    auto changed = t;
    changed.p.b[2][8] += 1.;
    assert(!changed.mix(*box, request));
    assert(!changed.mix(*box, {}));
    changed = t;
    changed.p.hi[8] = .12;
    assert(!changed.mix(*box, request));
    assert(!changed.mix(*box, {}));
}

void invalid()
{
    const Case t;
    const auto box = t.solve();
    assert(box);
    const auto reject = [&](auto edit) {
        auto bad = t;
        edit(bad);
        assert(!bad.solve());
        assert(!bad.mix(*box, {}));
    };
    reject([](auto& c) { c.p.b[0][8] = .1; });
    reject([](auto& c) { c.p.lo[8] = .1; });
    reject([](auto& c) { c.start[1] -= 1.; });
    reject([](auto& c) { c.up[2] = 1.01; });
    reject([](auto& c) { c.support += 1.e-6; });
    for (const double value :
         {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        reject([value](auto& c) { c.support = value; });
        reject([value](auto& c) { c.p.b[3][9] = value; });
        reject([value](auto& c) { c.start[0] = value; });
        assert(!t.mix(*box, {0., value, 0.}));
    }
    for (double value : {0., -.01, std::nextafter(.01, 0.), std::nextafter(1.e5, 2.e5),
                         std::numeric_limits<double>::quiet_NaN()}) {
        auto bad = t;
        bad.floor[1] = value;
        assert(!bad.solve());
    }
}
} // namespace

int main()
{
    shared_tail();
    trimmed_motors();
    damaged();
    invalid();
}
