// SPDX-License-Identifier: GPL-3.0-or-later
// One lane, one sensor clock, one estimator. No scheduler or aircraft model.
#include "NavigationLane.hpp"
#include "LocalProjection.hpp"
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

// Saturate across clock wraps. A long-dead sensor cannot become fresh
// because its 32-bit timestamp happens to match a new IMU epoch.
Microseconds older(Microseconds age, Microseconds elapsed) noexcept
{
    return age > unknown_age - elapsed ? unknown_age : age + elapsed;
}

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
template <typename History> class ObservationWindow
{
  public:
    ObservationWindow(History& history, unsigned size, NavigationReport& report) noexcept
        : samples_(history), count_(size), report_(report), now_(history[size - 1].last.core.imu.us)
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
            const Microseconds stamp = samples_[i].last.core.imu.us;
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
        if (present(samples_[index].last) & mask) {
            report_.duplicates |= mask;
            return nullptr;
        }
        if (group == EKF_GNSS)
            report_.gnss_alignment_us = best;
        inserted_[index] |= mask;
        report_.inserted |= mask;
        if (index + 1u != count_)
            correct_ = true;
        return &samples_[index].last;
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
        .specific_force_mps2 =
            BodyAxes{imu.a[0] - state.ba[0], imu.a[1] - state.ba[1], imu.a[2] - state.ba[2]},
    };
}
} // namespace

bool NavigationLane::align(const Alignment& alignment) noexcept
{
    const auto& initial = alignment.initial;
    const auto& q = initial.attitude;
    const double norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if ((alignment.imu_schedule != ImuSchedule::OnePerFrame &&
         alignment.imu_schedule != ImuSchedule::FiveAt1kHz) ||
        !between(norm, .99999, 1.00001) ||
        !bounded(initial.position_m, LocalProjection::position_limit_m) ||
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
    base_ = {.filter = seed};
    base_.age_us.fill(unknown_age);
    current_ = base_;
    imu_schedule_ = alignment.imu_schedule;
    used_ = 0;
    history_ = {};
    return true;
}

bool NavigationLane::Checkpoint::advance(const Epoch& epoch) noexcept
{
    const auto& sample = epoch.last;
    const auto elapsed = sample.core.imu.us - filter.now;
    // 高频样本逐次推进姿态和协方差。慢速辅助观测只在末次更新融合。
    // Never average rotations or apply the same aiding observation five times.
    if (epoch.earlier) {
        EkfInput substep{};
        for (const auto& reading : *epoch.earlier) {
            substep.core.imu = reading;
            if (!ot_ekf_step(&filter, &substep))
                return false;
        }
    }
    // The filter requires exact epoch equality. Keep the original UART
    // timestamp in history so alignment never makes a fix look younger.
    EkfInput aligned = sample;
    if (sample.core.valid & OBS_GPS)
        aligned.core.gps.local_us = sample.core.imu.us;
    if (!ot_ekf_step(&filter, &aligned))
        return false;

    for (unsigned group = 0; group < EKF_GROUPS; ++group) {
        if (filter.fresh & bit(group))
            age_us[group] = 0;
        else
            age_us[group] = older(age_us[group], elapsed);
    }
    if (filter.fresh & bit(EKF_GNSS)) {
        const auto early = filter.now - sample.core.gps.local_us;
        if (early <= gnss_alignment_limit_us)
            age_us[EKF_GNSS] = early;
    }

    // The 22-state filter and inhibited wind updates can still use
    // direct pressure. An innovation outlier cannot renew airspeed.
    if (sample.have_pitot) {
        const auto reason = filter.reason[EKF_PITOT];
        if (reason == EKF_OK || reason == EKF_INHIBITED || reason == EKF_UNSUPPORTED)
            pitot = PitotReading{sample.pitot, sample.rho};
    }
    if (pitot && filter.now - pitot->differential.us > FlightController::max_air_age_us)
        pitot.reset();
    // Project the accepted raw range at its own IMU epoch. A later
    // attitude or terrain estimate cannot renew the measurement.
    if (filter.fresh & bit(EKF_RANGE)) {
        const auto& q = filter.q;
        const double vertical = 1. - 2. * (q[1] * q[1] + q[2] * q[2]);
        clearance = GroundClearance{sample.range_us, sample.range_m * vertical};
    }
    if (clearance && filter.now - clearance->time_us > RotorDirector::max_range_age_us)
        clearance.reset();
    return true;
}

bool NavigationLane::append(const Measurements& data, Microseconds release,
                            NavigationReport& report) noexcept
{
    // Stage all edits so a rejected correction cannot change the live state.
    History staged = history_;
    Checkpoint base = base_;
    unsigned size = used_;
    if (size == window_size) {
        if (!base.advance(staged[0]))
            return false;
        for (unsigned i = 1; i < size; ++i)
            staged[i - 1u] = staged[i];
        --size;
    }
    staged[size] = {};
    staged[size].last.core.imu = *data.imu;
    staged[size].earlier = data.earlier_imu;
    ++size;
    ObservationWindow observations(staged, size, report);
    observations.insert(data);

    const bool delayed = observations.needs_correction();
    Checkpoint solution = delayed ? base : current_;
    for (unsigned i = delayed ? 0u : size - 1u; i < size; ++i) {
        if (!solution.advance(staged[i]))
            return false;
        observations.record(i, solution.filter);
        const unsigned steps = staged[i].earlier ? imu_samples_per_frame : 1u;
        if (i + 1u == size)
            report.inertial_samples = steps;
        else
            report.replayed_inertial_samples += steps;
    }
    if (delayed)
        report.corrected_steps = size - 1u;

    constexpr Microseconds limits[EKF_GROUPS] = {barometer_limit_us, magnetic_limit_us,
                                                 gnss_limit_us, 250000u, 250000u};
    const auto delay = release - solution.filter.now;
    for (unsigned group = 0; group < EKF_GROUPS; ++group) {
        const auto age = older(solution.age_us[group], delay);
        if (age <= limits[group])
            report.age_us[group] = age;
        else if (group == EKF_MAG || group == EKF_BARO || group == EKF_GNSS)
            report.missing_aids |= bit(group);
    }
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
    const auto& pitot = current_.pitot;
    if (!pitot || release - pitot->differential.us > FlightController::max_air_age_us)
        return false;
    NorthEastDown wind{};
    if (feedback.external_wind_mps) {
        wind = *feedback.external_wind_mps;
    } else {
        // An IMU propagation is not another independent wind observation.
        if (feedback.external_wind_time_us)
            return false;
#if OT_NAV_DIM == 24
        wind = {current_.filter.wind[0], current_.filter.wind[1], feedback.wind_down_mps};
#else
        return false;
#endif
    }
    if (!bounded(wind, 30.))
        return false;
    const double pressure = std::max(0., double(pitot->differential.pa));
    const double density = pitot->density_kg_m3;
    const double speed = std::sqrt(2. * pressure / density);
    if (!between(speed, 0., 100.))
        return false;
    output = {pitot->differential.us,         speed, density,
              feedback.wing_support_fraction, wind,  feedback.external_wind_time_us};
    return true;
}

NavigationReport NavigationLane::update(FrameNumber frame, Microseconds release,
                                        const LaneObservations& input, LaneSample& output) noexcept
{
    NavigationReport result{};
    result.reason.fill(EKF_STALE);
    result.age_us.fill(unknown_age);
    if (!current_.filter.started)
        return result;
    if (!input.sensors.imu) {
        result.health = NavigationHealth::MissingImu;
        return result;
    }
    const auto& imu = *input.sensors.imu;
    if (input.sensors.earlier_imu.has_value() != (imu_schedule_ == ImuSchedule::FiveAt1kHz)) {
        result.health = NavigationHealth::InvalidEpoch;
        return result;
    }
    const auto elapsed = imu.us - current_.filter.now;
    if (input.sensors.earlier_imu) {
        Microseconds prior = current_.filter.now;
        for (const auto& data : *input.sensors.earlier_imu) {
            if (data.us - prior != InertialSampler::sample_period_us) {
                result.health = NavigationHealth::InvalidEpoch;
                return result;
            }
            if (!plausible(data)) {
                result.health = NavigationHealth::InvalidImu;
                return result;
            }
            prior = data.us;
        }
        if (imu.us - prior != InertialSampler::sample_period_us) {
            result.health = NavigationHealth::InvalidEpoch;
            return result;
        }
    }
    if (elapsed < 1000u || elapsed > 10000u ||
        release - imu.us > FlightController::max_navigation_age_us) {
        result.health = NavigationHealth::InvalidEpoch;
        return result;
    }
    if (!plausible(imu)) {
        result.health = NavigationHealth::InvalidImu;
        return result;
    }
    if (!append(input.sensors, release, result)) {
        result.health = NavigationHealth::FilterFailure;
        return result;
    }
    if (result.missing_aids) {
        result.health = NavigationHealth::WaitingForAids;
        return result;
    }
    const auto& feedback = input.feedback;
    if (!feedback.qualified || release - feedback.time_us > FlightController::max_readback_age_us ||
        !between(feedback.wing_support_fraction, -1., 2.) || !feedback.measured.within_limits()) {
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
              .navigation = to_navigation(current_.filter, imu),
              .air = air,
              .readback_time_us = feedback.time_us,
              .measured = feedback.measured,
              .hottest_winding_c = feedback.hottest_winding_c};
    if (current_.clearance &&
        release - current_.clearance->time_us <= RotorDirector::max_range_age_us)
        output.navigation.clearance = current_.clearance;
    result.health = NavigationHealth::Ready;
    return result;
}
} // namespace opentriplex
