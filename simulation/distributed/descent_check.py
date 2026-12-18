# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent replay of the two outer-station descent experiment.

Use published OT12 proposals, the preceding physical readback and local
sensor evidence. The optional inertial extrapolation also follows measured
frames without a publication. No injected failure mask is used.
The ordinary allocation and endpoint audits still apply independently.
"""
from dataclasses import dataclass
import math

from profile13 import LANES, check_int, require
from rate_check import RateCheck

G = 9.80665
MASS = 2400.
ARMS = (-4., -1.7, -1.1, 4., 1.7, 1.1)


def _vector(values, size):
    require(type(values) is list and len(values) == size, "bad descent vector")


def _numbers(values):
    require(all(type(x) in (int, float) and -1e20 < x < 1e20 for x in values),
            "bad descent number")


def _clip(value, lo, hi):
    return min(hi, max(lo, value))


def _uniform(lane, tick, station):
    """Counter-based sensor error, with unsigned 32-bit multiplication."""
    x = (0xb7d1a683 ^ (lane+1)*0x9e3779b9 ^ (tick+1)*0x27d4eb2d ^
         (station+1)*0x146be7ab) & 0xffffffff
    for shift, factor in ((16, 0x7feb352d), (15, 0x846ca68b)):
        x = ((x ^ (x >> shift)) * factor) & 0xffffffff
    return (x ^ (x >> 16)) / 2**31 - 1.


def _feedback(previous, lane=0, tick=0, noise_n=0):
    """Apply local error to raw thrust before clipping and encoder rounding."""
    if previous is None:
        forces, angles = (MASS * G / 6.,) * 6, (0.,) * 6
    else:
        _vector(previous, 39)
        _numbers(previous[19:31])
        forces, angles = previous[19:25], previous[25:31]
    if noise_n:
        forces = [_clip(f + noise_n*_uniform(lane, tick, j), 0., 7000.)
                  for j, f in enumerate(forces)]
    thrust = tuple(math.floor(2.*f + .5) / 2. for f in forces)
    tilt = [min(math.pi/2., math.floor(20000.*a + .5) / 20000.) for a in angles]
    forward = [f * math.sin(a) for f, a in zip(thrust, tilt)]
    up = [f * math.cos(a) for f, a in zip(thrust, tilt)]
    moment = math.fsum(-arm * up[i] - (.08 if i % 2 == 0 else -.08) * forward[i]
                       for i, arm in enumerate(ARMS))
    return thrust, max(tilt), math.fsum(forward), math.fsum(up), moment


def _reference(down, speed):
    """Speed at the end of the braking interval, fixed at confirmation."""
    height = _clip(.75 - down, .25, 40.)
    # Positive root of .021*T^2 + .036*w*T = .036*H + .25.
    b, c = .036 * speed, .036 * height + .25
    root = math.sqrt(b*b + .084*c)
    time = 2.*c/(root+b) if b >= 0. else (root-b)/.042
    coast = math.sqrt(max(0., time*time - 2.*(height - speed*time)/1.55))
    return _clip(speed + 1.55*(time - coast), 1.1, 3.8)


@dataclass(frozen=True)
class _Coast:
    age: int
    down: float
    velocity: float
    accel: float


def _coast_step(prior, restarted, source, auxiliary, inertial, row):
    """Follow the height monitor independently of the publication history."""
    _vector(row, 5)
    for value, high in zip(row[:3], (1, 100, 1)):
        check_int(value, 0, high)
    _numbers(row[3:])
    check_int(source, 0, 2)
    require(type(auxiliary) in (tuple, list) and len(auxiliary) == 2, "bad coast instruments")
    _numbers(auxiliary)
    quality, accel = inertial
    state = None
    if not restarted and quality & 8:
        if source != 2:
            state = _Coast(0, *auxiliary, accel)
        elif prior is not None and prior.age < 100:
            velocity = prior.velocity + .0025*(prior.accel + accel)
            down = prior.down + .0025*(prior.velocity + velocity)
            state = _Coast(prior.age + 1, down, velocity, accel)
    if state is None:
        require(row == [0]*5, "invalid coast history retained")
    else:
        require(row[:2] == [1, state.age] and abs(row[3] - state.down) <= 1e-10
                and abs(row[4] - state.velocity) <= 1e-10, "coast estimate mismatch")
    return state


def _coast_height(position, coast):
    """Local position override, never a change to the transmitted navigation."""
    if coast and coast.age and abs(position - coast.down) > .15:
        return _clip(position, coast.down - .03, coast.down + .03)
    return None


def _demand(packet, active, reference):
    """Reconstruct the straight-route collective and body moments."""
    a, b, c, d = packet[6:10]
    roll = math.atan2(2.*(a*b + c*d), 1. - 2.*(b*b + c*c))
    pitch = math.asin(_clip(2.*(a*c - b*d), -1., 1.))
    yaw = math.atan2(2.*(a*d + b*c), 1. - 2.*(c*c + d*d))
    p, q, r = packet[10:13]
    speed_blend = _clip((packet[14] - 12.) / 20., 0., 1.)
    blend = speed_blend**2 * (3. - 2.*speed_blend)
    yaw_request = 1400.*p*q - 8700.*((1.08 + 2.72*blend)*yaw + (1.8 + 1.4*blend)*r)
    acceleration = _clip(2.*(packet[5] - reference), -2., 0.)
    force = _clip(MASS * (G + acceleration), 0., 23500.)
    sign = 1 if active == 1 else -1
    yaw_cap = (force - 21000.) * 116. / 825.
    return (force, -4800.*(36.*roll + 10.*p), -6200.*(36.*pitch + 10.*q),
            sign * min(sign*yaw_request, yaw_cap))


@dataclass(frozen=True)
class _Point:
    sent: tuple
    measured: tuple
    moment: float
    rate: float
    accel: float | None
    error: float
    speed: float
    tilt: float


def _compensated(points, station, eps):
    """Independently intersect readback intervals using fractional powers."""
    low, high = .775, .982
    for j in range(2, 8):
        end = points[j].measured[station]
        for i in range(1, j):
            start = points[i].measured[station]
            if min(start, end) <= eps:
                return False
            low = max(low, ((end-eps)/(start+eps))**(1./(j-i)))
            high = min(high, ((end+eps)/(start-eps))**(1./(j-i)))
    if low > high:
        return False
    for k in (6, 7):
        prev = points[k-1]
        reading = prev.measured[station]
        ratio = (reading/points[1].measured[station])**(1./(k-2))
        step = _clip(1. - ratio, .018, .225)
        demand = min(math.fsum(p.sent[j] for j in range(6) if j != station)
                     for p in points[k-2:k])
        other = MASS*(G-prev.accel) - reading
        expected = step*(demand-other)/MASS
        if points[k].accel - prev.accel + expected <= .015:
            return False
    return True


def _integrated(points, sustained=False, compensated=False):
    """Evaluate six complete intervals plus one older demand sample."""
    empty = (0, 0., 0.)
    if len(points) != 8 or any(p.accel is None for p in points[1:]):
        return empty
    if (any(p.speed >= 3. or p.tilt > .035 or abs(p.error) >= .150 for p in points[2:])
            or abs(math.fsum(p.error for p in points[2:])/6.) > .070):
        return empty
    eps = 50.25

    def plausible(j):
        initial = points[1].measured[j]
        lower = initial - eps
        for i in range(2, 8):
            prev, current = points[i-1], points[i]
            floor = min(points[i-2].sent[j], prev.sent[j])
            before, now = prev.measured[j], current.measured[j]
            if not (floor >= 1500. and before > 800. and current.measured[3-j] > 800.
                    and now-eps < .982*(before+eps) and now+eps > .775*(before-eps)):
                return False
            if i == 2:
                alpha = .019 if floor > before else .222
                deficit = before + alpha*(floor - before) - now
                change = current.accel - prev.accel
                if compensated:
                    gain = _clip(1. - (points[6].measured[j]/initial)**.2, .018, .225)
                    midpoint = .5*math.fsum(p.sent[r] for p in points[:2] for r in range(6) if r != j)
                    change += gain*((midpoint+before)/MASS + prev.accel - G)
                if change <= .015 and deficit <= 32. + (2.-alpha)*eps:
                    return False
            lower += (floor-lower) * (.019 if floor > lower else .222)
        final = points[7].measured[j]
        return initial - final > 2.*eps + 32. and lower - final > eps + 32.

    candidates = [j for j in (0, 3) if plausible(j)]
    if len(candidates) != 1:
        return empty
    if sustained:
        tail = [p.accel for p in points[-3:]]
        if compensated:
            if not _compensated(points, candidates[0], eps):
                return empty
        elif min(tail[2]-tail[1], tail[1]-tail[0]) <= .015:
            return empty
        other = 3-candidates[0]
        bound = points[1].measured[other] - eps
        for old, recent in zip(points[:6], points[1:7], strict=True):
            delta = min(old.sent[other], recent.sent[other]) - bound
            bound += (.222 if delta < 0 else .019)*delta
        if bound > points[-1].measured[other] + eps:
            return empty
    # Composite trapezoid. The oldest point supplies a demand only.
    moment = math.fsum(p.moment for p in points[2:7]) + .5*(points[1].moment + points[7].moment)
    return 1 << candidates[0], .005*moment/4800., points[7].rate - points[1].rate


@dataclass(frozen=True)
class _History:
    # Keep the slew anchor across gaps, separately from consecutive publications.
    last: tuple = ()
    active: int = 0
    reference: float = 0.
    window: tuple = ()
    measured: tuple = ()
    moment: float = 0.
    rate: float = 0.
    candidate: int = 0
    count: int = 0
    predicted: float = 0.
    origin_rate: float = 0.
    signed_sum: float = 0.
    points: tuple = ()

    def candidate_at(self, thrust, windowed):
        stations = []
        for j in (0, 3):
            if windowed and thrust[3-j] <= 800.:
                continue
            low = min(sent[j] for sent in self.window)
            last, now = self.measured[j], thrust[j]
            alpha = .019 if low > last else .222
            healthy = last + (low - last) * alpha
            margin = 32.
            if windowed and self.candidate != 1 << j:
                # Fixed 50 N readback allowance plus half an encoder step,
                # independent of this scenario's injected noise amplitude.
                margin += (2. - alpha) * 50.25
            if (low >= 1500. and last > 800. and .75*last < now < .99*last
                    and healthy - now > margin):
                stations.append(j)
        return 1 << stations[0] if len(stations) == 1 else 0

    def observe(self, settings, packet, feedback, inertial, row, replacement):
        thrust, tilt, forward, up, moment = feedback
        sent = tuple(packet[15:21])
        windowed = settings.windowed
        points = ()
        active, reference = self.active, self.reference
        candidate = count = used = 0
        predicted = observed = origin = residual = signed_sum = error = 0.
        valid, accel = row[3:5]
        if active:
            require(valid == accel == 0, "descent evidence after activation")
        else:
            quality, sample = inertial
            if quality & 8:
                require(valid and accel == sample, "descent inertial mismatch")
            if valid:
                require(abs(accel) < 35., "descent acceleration out of range")
                a, b, c, d = packet[6:10]
                # Down row of the body-to-NED rotation, rotor side force zero.
                down = 2.*(b*d - a*c)*forward - (1. - 2.*(b*b + c*c))*up
                error = accel - (G + down/MASS)
                residual = abs(error)
                limit = .150 if windowed else .070
                if (not settings.integrated and len(self.window) == 2 and tilt <= .035
                        and packet[14] < 3. and residual < limit):
                    candidate = self.candidate_at(thrust, windowed)
            else:
                require(accel == 0., "invalid descent accelerometer sample")
            if settings.integrated:
                point = _Point(sent, thrust, moment, packet[10], accel if valid else None,
                               error, packet[14], tilt)
                points = self.points[-7:] + (point,)
                candidate, predicted, observed = _integrated(points, settings.sustained, settings.compensated)
                count = 6 if candidate else 0
            elif candidate:
                continuing = candidate == self.candidate
                count = self.count + 1 if continuing else 1
                if windowed:
                    signed_sum = (self.signed_sum if continuing else 0.) + error
                impulse = .0025 * (moment + self.moment)
                predicted = (self.predicted if continuing else 0.) + impulse / 4800.
                # The sum of successive rate differences telescopes.
                origin = self.origin_rate if continuing else self.rate
                observed = packet[10] - origin
            if candidate:
                sign = 1 if candidate == 1 else -1
                tolerance = .0018 if settings.integrated else .0013
                if (count >= settings.confirm_frames and sign*predicted < -.0016
                        and sign*observed < -.0007 and abs(predicted - observed) < tolerance
                        and (not windowed or abs(signed_sum/count) <= .070)):
                    active = candidate
                    if settings.policy != "isolate":
                        used = int(replacement is not None)
                        position = replacement if used else packet[2]
                        reference = _reference(position, packet[5])
        require(row[:3] == [candidate, count, active], "descent decision mismatch")
        # Structural zeros are exact. Only computed observations can differ by
        # round-off, including perfect cancellations in one implementation.
        require(row[5] >= 0., "negative descent residual")
        present = (valid, candidate, candidate, reference)
        for actual, expected, live in zip(row[5:], (residual, predicted, observed, reference), present):
            require(abs(actual - expected) <= 1e-10 if live else actual == 0.,
                    "descent evidence mismatch")
        return _History(sent, active, reference, self.window[-1:] + (sent,), thrust,
                        moment, packet[10], candidate, count, predicted, origin, signed_sum, points), used

    def control(self, policy, packet, allocation, previous):
        if not self.active:
            return
        failed = 0 if self.active == 1 else 3
        require(self.last[failed] == 0., "isolated station still requested")
        if policy == "isolate":
            return
        require(all(x == 0. for x in packet[21:27]), "nonzero descent tilt")
        if policy in ("local", "endpoint"):
            require(len(previous) == 6 and all(previous[j] - 800. <= x <= previous[j] + 800.
                    for j, x in enumerate(self.last) if j != failed), "descent lane step")
        _vector(allocation, 9)
        _numbers(allocation[1:5])
        target = _demand(packet, self.active, self.reference)
        require(all(abs(actual - want) <= 1e-5 for actual, want in zip(allocation[1:5], target)),
                "descent control target mismatch")


class DescentCheck:
    """Replay each sender independently. A rejected frame commits no history."""
    def __init__(self, policy, confirm_frames=3, coast=False, noise_n=0, windowed=False,
                 integrated=False, coast_control=False, sustained=False, rate_backup=False,
                 compensated=False):
        require(policy in ("isolate", "direct", "local", "endpoint"), "bad descent policy")
        require(type(confirm_frames) is int and confirm_frames in (3, 6), "bad confirmation window")
        require(type(coast) is bool and (not coast or policy != "isolate"), "bad coast policy")
        require(type(noise_n) is int and noise_n in (0, 5, 25, 50), "bad thrust noise")
        require(type(windowed) is bool, "bad windowed descent policy")
        require(type(integrated) is bool and (not integrated or (confirm_frames == 6 and not windowed)),
                "integrated detection requires a separate six-interval window")
        require(type(coast_control) is bool and (not coast_control or coast),
                "coast control requires inertial extrapolation")
        require(type(rate_backup) is bool and (not rate_backup or coast_control),
                "rate backup requires coast control")
        self.policy = policy
        self.confirm_frames = confirm_frames
        self.noise_n = noise_n
        self.windowed = windowed
        self.integrated = integrated
        require(type(sustained) is bool and (not sustained or integrated),
                "sustained evidence requires integrated detection")
        self.sustained = sustained
        require(type(compensated) is bool and (not compensated or sustained),
                "compensation requires sustained detection")
        self.compensated = compensated
        self.coast_control = coast_control
        self.ticks = [0]*3
        self.lanes = [_History() for _ in LANES]
        self.coasts = [None]*3 if coast else None
        self.rates = [RateCheck() for _ in LANES] if rate_backup else None
        self.restarted = 0

    def frame(self, item, offers, reset, previous, auxiliary=None, rate_inputs=None):
        check_int(reset, 0, 7)
        require(type(item) is dict and type(offers) is dict and
                all(type(i) is int and i in LANES for i in offers), "bad descent inputs")
        for key in ("descent", "inertial", "allocation"):
            _vector(item.get(key), 3)
        if self.coast_control:
            _vector(item.get("coast_control"), 3)
        else:
            require("coast_control" not in item, "unexpected coast control data")
        if self.coasts is not None:
            _vector(auxiliary, 3)
            _vector(item.get("height_source"), 3)
            _vector(item.get("coast"), 3)
        else:
            require(auxiliary is None and "coast" not in item, "unexpected coast data")
        if self.rates is not None:
            _vector(item.get("rate_backup"), 3)
            _vector(rate_inputs, 3)
            _vector(item.get("status"), 3)
            check_int(item.get("frame"), 0, 27599)
        else:
            require(rate_inputs is None and "rate_backup" not in item, "unexpected rate backup data")
        if self.noise_n:
            _vector(item.get("status"), 3)
            ticks = [0 if reset & (1 << i) else self.ticks[i] for i in LANES]
            for i, code in enumerate(item["status"]):
                require(type(code) is int and code in (0, 1, 2, 3, 5) and
                        (code == 0) == (i in offers), "bad noisy lane status")
        else:
            feedback = _feedback(previous)
        updated, extrapolated, rates = [], [], []
        restarted = self.restarted | reset
        for i in LANES:
            prior = _History() if reset & (1 << i) else self.lanes[i]
            row = item["descent"][i]
            inertial = item["inertial"][i]
            if i in offers or self.coasts is not None:
                _vector(inertial, 2)
                check_int(inertial[0], 0, 15)
                _numbers(inertial[1:])
            coast = None
            if self.coasts is not None:
                coast = _coast_step(self.coasts[i], restarted & (1 << i), item["height_source"][i],
                                    auxiliary[i], inertial, item["coast"][i])
                extrapolated.append(coast)
            backup = None
            if self.rates is not None:
                source, code = item["height_source"][i], item["status"][i]
                check_int(source, 0, 2)
                require(type(code) is int and code in (0, 1, 2, 3, 5) and
                        (code == 0) == (i in offers), "bad rate backup lane status")
                data = rate_inputs[i]
                require(type(data) in (list, tuple) and len(data) == 2 and type(data[1]) is bool,
                        "bad rate backup inputs")
                primary, tracker_valid = data
                _numbers((primary,))
                if code == 5 or restarted & (1 << i):
                    rate = RateCheck()
                else:
                    quality, accel = inertial
                    tracker, doppler = auxiliary[i]
                    fresh = code in (0, 2, 3) and bool(quality & 8) and tracker_valid
                    rate = self.rates[i].advance(item["frame"], primary, doppler, tracker, accel,
                                                 fresh, source == 0 and quality == 8)
                rates.append(rate)
                if rate.ready and source == 2:
                    backup = rate.output
            if i not in offers:
                require(row is None, "unpublished descent evidence")
                if self.rates is not None:
                    rate.verify(item["rate_backup"][i], False)
                if self.coasts is not None:
                    require(item["coast"][i][2] == 0, "unpublished coast substitution")
                if self.coast_control:
                    require(item["coast_control"][i] is None, "unpublished coast control")
                updated.append(_History(prior.last, prior.active, prior.reference))
                continue
            _vector(row, 9)
            for value, high in zip(row[:4], (8, 27600, 8, 1)):
                check_int(value, 0, high)
            _numbers(row[4:])
            packet = offers[i]
            require(type(packet) in (tuple, list) and len(packet) == 31, "bad descent packet")
            _numbers(packet)
            require(all(0. <= f <= 7000. for f in packet[15:21]) and
                    all(0. <= a <= math.pi/2. for a in packet[21:27]) and
                    all(abs(v) <= .6 for v in packet[27:]), "descent effector bounds")
            if self.noise_n:
                feedback = _feedback(previous, i, ticks[i], self.noise_n)
            replacement = _coast_height(packet[2], coast)
            if backup is not None:
                # This local copy affects the confirmation reference and
                # collective only. Allocation and ballots see the original.
                packet = (*packet[:5], backup, *packet[6:])
            state, used = prior.observe(self, packet, feedback, inertial, row, replacement)
            if self.rates is not None:
                rate.verify(item["rate_backup"][i], backup is not None and bool(state.active))
            if self.coasts is not None:
                require(item["coast"][i][2] == used, "coast substitution mismatch")
            if self.coast_control:
                actual = item["coast_control"][i]
                # Once confirmed, only the one-time descent reference may use
                # this correction. The ordinary controller has no override.
                if state.active or replacement is None:
                    require(actual is None, "unexpected coast control override")
                else:
                    _numbers((actual,))
                    require(abs(actual - replacement) <= 1e-10, "coast control position mismatch")
            state.control(self.policy, packet, item["allocation"][i], prior.last)
            updated.append(state)
        self.lanes = updated
        if self.rates is not None:
            self.rates = rates
        if self.noise_n:
            # A release veto or a missing IMU sample still consumes a local tick.
            self.ticks = [ticks[i] + int(item["status"][i] != 5) for i in LANES]
        if self.coasts is not None:
            self.coasts = extrapolated
            self.restarted = restarted
