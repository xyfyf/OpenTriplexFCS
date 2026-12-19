// SPDX-License-Identifier: GPL-3.0-or-later
// One lane, one sensor clock, one estimator. No scheduler or aircraft model.
#include "NavigationLane.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace opentriplex
{
namespace
{
constexpr unsigned bit(unsigned group) noexcept
{
    return 1u << group;
}
constexpr Microseconds unknown_age = std::numeric_limits<Microseconds>::max();

bool between(double value, double minimum, double maximum) noexcept
{
    return value >= minimum && value <= maximum;
}

bool bounded(const NorthEastDown& vector, double magnitude) noexcept
{
    return between(vector.north, -magnitude, magnitude) &&
           between(vector.east, -magnitude, magnitude) &&
           between(vector.down, -magnitude, magnitude);
}

bool plausible(const ImuData& imu) noexcept
{
    for (unsigned axis = 0; axis < 3; ++axis) {
        if (!between(imu.a[axis], -40., 40.) || !between(imu.w[axis], -8., 8.))
            return false;
    }
    return between(imu.temp_c, -40., 85.);
}

unsigned present(const EkfInput& sample) noexcept
{
    return sample.core.valid | (sample.have_range ? bit(EKF_RANGE) : 0u) |
           (sample.have_pitot ? bit(EKF_PITOT) : 0u);
}

bool valid_pitot(const PitotReading& data) noexcept
{
    // A small negative reading near zero flow is treated as zero. Do
    // not infer forward speed by taking the absolute value of suction.
    return between(data.differential.pa, -3., 6900.) && between(data.density_kg_m3, .7, 1.5);
}

// The input window is in acquisition order. Timestamp duplicates are
// resolved per observation group. A slow auxiliary sensor cannot replace
// an IMU sample or another instrument's reading.
class ObservationWindow
{
  public:
    using History = std::array<EkfInput, NavigationLane::window_size>;
    ObservationWindow(History& history, unsigned size, NavigationReport& report) noexcept
        : samples_(history), count_(size), report_(report), now_(history[size - 1].core.imu.us)
    {
    }

    void insert(const Measurements& readings) noexcept
    {
        if (readings.barometer) {
            const auto& data = *readings.barometer;
            if (auto sample = locate(EKF_BARO, data.us)) {
                sample->core.baro = data;
                sample->core.valid |= OBS_BARO;
            }
        }
        if (readings.magnetic) {
            const auto& data = *readings.magnetic;
            if (auto sample = locate(EKF_MAG, data.us)) {
                sample->core.mag = data;
                sample->core.valid |= OBS_MAG;
            }
        }
        if (readings.gnss) {
            const auto& data = *readings.gnss;
            if (auto sample = locate(EKF_GNSS, data.local_us)) {
                sample->core.gps = data;
                // UART arrival can land between IMU epochs. Preserve the
                // receiver time-of-week and report the local alignment error.
                sample->core.gps.local_us = sample->core.imu.us;
                sample->core.valid |= OBS_GPS;
            }
        }
        if (readings.range) {
            const auto& data = *readings.range;
            if (auto sample = locate(EKF_RANGE, data.time_us)) {
                sample->range_m = data.metres;
                sample->range_us = data.time_us;
                sample->have_range = true;
            }
        }
        if (readings.pitot) {
            const auto& data = *readings.pitot;
            if (!valid_pitot(data)) {
                report_.rejected |= bit(EKF_PITOT);
                report_.reason[EKF_PITOT] = EKF_INVALID;
            } else if (auto sample = locate(EKF_PITOT, data.differential.us)) {
                sample->pitot = data.differential;
                sample->rho = data.density_kg_m3;
                sample->have_pitot = true;
            }
        }
    }

    void record(unsigned index, const EkfState& solution) noexcept
    {
        for (unsigned group = 0; group < EKF_GROUPS; ++group) {
            if (!(inserted_[index] & bit(group)))
                continue;
            report_.reason[group] = solution.reason[group];
            if (!(solution.fresh & bit(group)))
                report_.rejected |= bit(group);
        }
    }

    [[nodiscard]] bool needs_correction() const noexcept { return correct_; }

  private:
    EkfInput *locate(unsigned group, Microseconds time) noexcept
    {
        const Microseconds age = now_ - time;
        const unsigned mask = bit(group);
        if (age > NavigationLane::observation_limit_us) {
            if (age >= 0x80000000u)
                report_.unaligned |= mask;
            else
                report_.late |= mask;
            return nullptr;
        }
        unsigned index = 0;
        Microseconds best = unknown_age;
        for (unsigned i = 0; i < count_; ++i) {
            const Microseconds stamp = samples_[i].core.imu.us;
            const Microseconds difference = std::min(time - stamp, stamp - time);
            if (difference < best) {
                index = i;
                best = difference;
            }
        }
        const Microseconds tolerance =
            group == EKF_GNSS ? NavigationLane::gnss_alignment_limit_us : 0u;
        if (best > tolerance) {
            report_.unaligned |= mask;
            return nullptr;
        }
        if (present(samples_[index]) & mask) {
            report_.duplicates |= mask;
            return nullptr;
        }
        if (group == EKF_GNSS)
            report_.gnss_alignment_us = best;
        inserted_[index] |= mask;
        report_.inserted |= mask;
        if (index + 1u != count_)
            correct_ = true;
        return &samples_[index];
    }

    History& samples_;
    unsigned count_;
    NavigationReport& report_;
    Microseconds now_;
    std::array<unsigned, NavigationLane::window_size> inserted_{};
    bool correct_{};
};

Navigation to_navigation(const EkfState& state, const ImuData& imu) noexcept
{
    return {
        .time_us = state.now,
        .position_m = {state.p[0], state.p[1], state.p[2]},
        .velocity_mps = {state.v[0], state.v[1], state.v[2]},
        .attitude = {state.q[0], state.q[1], state.q[2], state.q[3]},
        .angular_rate_rad_s = {imu.w[0] - state.bg[0], imu.w[1] - state.bg[1],
                               imu.w[2] - state.bg[2]},
    };
}
} // namespace

bool NavigationLane::align(const Alignment& alignment) noexcept
{
    const auto& initial = alignment.initial;
    const auto& q = initial.attitude;
    const double norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!between(norm, .99999, 1.00001) || !bounded(initial.position_m, 5000.) ||
        !bounded(initial.velocity_mps, 100.) || !bounded(alignment.wind_mps, 30.))
        return false;

    EkfState seed{};
    if (!ot_ekf_init(&seed, &alignment.reference, initial.time_us))
        return false;
    seed.q[0] = q.w;
    seed.q[1] = q.x;
    seed.q[2] = q.y;
    seed.q[3] = q.z;
    seed.p[0] = initial.position_m.north;
    seed.p[1] = initial.position_m.east;
    seed.p[2] = initial.position_m.down;
    seed.v[0] = initial.velocity_mps.north;
    seed.v[1] = initial.velocity_mps.east;
    seed.v[2] = initial.velocity_mps.down;
#if OT_NAV_DIM == 24
    seed.wind[0] = alignment.wind_mps.north;
    seed.wind[1] = alignment.wind_mps.east;
#endif
    base_ = current_ = seed;
    used_ = expired_ = 0;
    history_ = {};
    last_pitot_.reset();
    return true;
}

bool NavigationLane::append(const Measurements& data, NavigationReport& report) noexcept
{
    // Stage all edits so a rejected correction cannot change the live state.
    History staged = history_;
    EkfState base = base_;
    unsigned size = used_;
    if (size == window_size) {
        if (!ot_ekf_step(&base, &staged[0]))
            return false;
        for (unsigned i = 1; i < size; ++i)
            staged[i - 1u] = staged[i];
        --size;
    }
    staged[size] = {};
    staged[size].core.imu = *data.imu;
    ++size;
    ObservationWindow observations(staged, size, report);
    observations.insert(data);

    const bool delayed = observations.needs_correction();
    EkfState solution = delayed ? base : current_;
    for (unsigned i = delayed ? 0u : size - 1u; i < size; ++i) {
        if (!ot_ekf_step(&solution, &staged[i]))
            return false;
        observations.record(i, solution);
    }
    if (delayed)
        report.corrected_steps = size - 1u;

    // Differential pressure is a direct observation even when the
    // estimator inhibits wind fusion at low speed or uses 22 states.
    if ((report.inserted & bit(EKF_PITOT)) &&
        (!last_pitot_ ||
         solution.now - data.pitot->differential.us < solution.now - last_pitot_->differential.us))
        last_pitot_ = data.pitot;
    if (last_pitot_ &&
        solution.now - last_pitot_->differential.us > FlightController::max_air_age_us)
        last_pitot_.reset();

    constexpr Microseconds limits[EKF_GROUPS] = {barometer_limit_us, magnetic_limit_us,
                                                 gnss_limit_us, 250000u, 250000u};
    for (unsigned group = 0; group < EKF_GROUPS; ++group) {
        const unsigned mask = bit(group);
        const auto age = solution.now - solution.seen[group];
        const bool accepted = solution.accepted[group] != 0u;
        if (!accepted || age > limits[group])
            expired_ |= mask;
        else if (solution.seen[group] != current_.seen[group] ||
                 solution.accepted[group] != current_.accepted[group])
            expired_ &= ~mask;
        report.age_us[group] = (expired_ & mask) ? unknown_age : age;
    }
    report.missing_aids = expired_ & (bit(EKF_MAG) | bit(EKF_BARO) | bit(EKF_GNSS));
    base_ = base;
    current_ = solution;
    history_ = staged;
    used_ = size;
    report.advanced = true;
    return true;
}

bool NavigationLane::air_data(const AirframeFeedback& feedback, Microseconds release,
                              AirData& output) const noexcept
{
    if (!last_pitot_ || release - last_pitot_->differential.us > FlightController::max_air_age_us)
        return false;
    NorthEastDown wind{};
    if (feedback.external_wind_mps) {
        wind = *feedback.external_wind_mps;
    } else {
#if OT_NAV_DIM == 24
        wind = {current_.wind[0], current_.wind[1], feedback.wind_down_mps};
#else
        return false;
#endif
    }
    if (!bounded(wind, 30.))
        return false;
    const double pressure = std::max(0., double(last_pitot_->differential.pa));
    const double density = last_pitot_->density_kg_m3;
    const double speed = std::sqrt(2. * pressure / density);
    if (!between(speed, 0., 100.))
        return false;
    output = {last_pitot_->differential.us, speed, density, feedback.wing_support_fraction, wind};
    return true;
}

NavigationReport NavigationLane::update(FrameNumber frame, Microseconds release,
                                        const LaneObservations& input, LaneSample& output) noexcept
{
    NavigationReport result{};
    result.reason.fill(EKF_STALE);
    result.age_us.fill(unknown_age);
    if (!current_.started)
        return result;
    if (!input.sensors.imu) {
        result.health = NavigationHealth::MissingImu;
        return result;
    }
    const auto& imu = *input.sensors.imu;
    const auto elapsed = imu.us - current_.now;
    if (elapsed < 1000u || elapsed > 10000u ||
        release - imu.us > FlightController::max_navigation_age_us) {
        result.health = NavigationHealth::InvalidEpoch;
        return result;
    }
    if (!plausible(imu)) {
        result.health = NavigationHealth::InvalidImu;
        return result;
    }
    if (!append(input.sensors, result)) {
        result.health = NavigationHealth::FilterFailure;
        return result;
    }
    if (result.missing_aids) {
        result.health = NavigationHealth::WaitingForAids;
        return result;
    }
    const auto& feedback = input.feedback;
    if (!feedback.qualified || release - feedback.time_us > FlightController::max_readback_age_us ||
        !between(feedback.wing_support_fraction, -1., 2.)) {
        result.health = NavigationHealth::FeedbackUnavailable;
        return result;
    }
    AirData air{};
    if (!air_data(feedback, release, air)) {
        result.health = NavigationHealth::AirDataUnavailable;
        return result;
    }
    output = {.qualified = true,
              .frame = frame,
              .navigation = to_navigation(current_, imu),
              .air = air,
              .readback_time_us = feedback.time_us,
              .measured = feedback.measured};
    result.health = NavigationHealth::Ready;
    return result;
}
} // namespace opentriplex
