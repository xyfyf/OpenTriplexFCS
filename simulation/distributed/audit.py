# SPDX-License-Identifier: GPL-3.0-or-later
"""Stream the evidence without running any child process or using the flight library."""
import csv
import json
import math
from collections import deque
from functools import reduce
from operator import or_

from ballot import Witness, decode, edges
from descent_check import DescentCheck
from profile13 import ENDS, FIELDS, LANES, REAL, check_int, exact, require, unique

STATUS = {1: "RUNNING", 2: "GROUND", 3: "NUMERIC", 4: "HORIZON"}
KEYS = ("frame", "status", "height_source", "primary_down", "nav_down", "wire",
        "allocation", "inertial", "end", "command", "plant", "pending")


def shape(values, n):
    require(type(values) is list and len(values) == n, "wrong vector length")


def finite(values):
    require(all(type(v) in (int, float) and -1e20 < v < 1e20 and math.isfinite(v)
                for v in values), "invalid numeric field")


def mask(ids):
    return sum(1 << i for i in ids)


def effort(offer, tilt):
    """Reconstruct the allocator's model in FRD using only packet data
    and the previous quantized tilt feedback. This is the zero-CG,
    still-air controller approximation, not the actual plant wrench."""
    n, e, d = offer[3:6]
    a, b, c, f = offer[6:10]
    # Inverse quaternion rotation, preserving the controller's convention.
    u = (1-2*(c*c+f*f))*n + 2*(b*c+a*f)*e + 2*(b*f-a*c)*d
    v = 2*(b*c-a*f)*n + (1-2*(b*b+f*f))*e + 2*(c*f+a*b)*d
    w = 2*(b*f+a*c)*n + 2*(c*f-a*b)*e + (1-2*(b*b+c*c))*d
    alpha = math.atan2(w, max(1., u))
    beta = math.atan2(v, max(1., math.hypot(u, w)))
    p, q, r, density, speed = offer[10:15]
    area = 7. * density * speed * speed
    denom = 2. * max(8., speed)
    al, ar, el, er = offer[27:]
    roll = area * (.8*(al-ar) - .6*beta - 35.*p/denom)
    pitch = 1.4*area * (.22*(el+er) - .38*alpha - 9.8*q/denom)
    yaw = area * (.6*(el-er) + 1.2*beta - 22.*r/denom)
    for j, t in enumerate(offer[15:21]):
        x = (.7, .7, -1.4)[j % 3]
        y = (-4., -1.7, -1.1, 4., 1.7, 1.1)[j]
        torque = -.08 if j % 2 else .08
        angle = min(math.pi/2, math.floor(tilt[j] * 20000. + .5) / 20000.)
        up = t * math.cos(angle)
        forward = t * math.sin(angle)
        roll -= y * up + torque * forward
        pitch += x * up
        yaw += torque * up - y * forward
    return math.fsum(offer[15:21]), roll, pitch, yaw


def allocation_check(observations, offers, previous):
    shape(observations, 3)
    angles = previous[25:31] if previous else (0.,) * 6
    limited = 0
    force = moment = 0.
    for lane, data in enumerate(observations):
        if lane not in offers:
            require(data is None, "unpublished allocation")
            continue
        shape(data, 9)
        check_int(data[0], 0, 15)
        finite(data[1:])
        require(0. <= data[1] <= 42000., "invalid collective demand")
        residual = data[5:]
        actual = effort(offers[lane], angles)
        require(all(abs(target - obtained - error) <= 1e-5
                    for target, obtained, error in zip(data[1:5], actual, residual)),
                "allocation effort mismatch")
        flags = mask(j for j, value in enumerate(residual)
                     if abs(value) > (50. if j == 3 else 150.))
        require(data[0] == flags, "allocation flag mismatch")
        limited |= int(bool(flags)) << lane
        force = max(force, abs(residual[0]))
        moment = max(moment, *map(abs, residual[1:]))
    return limited, force, moment


def altitude(k):
    """Independent reconstruction of the climb and descent schedule."""
    def ramp(start, duration):
        u = max(0., min(1., (k - start) / duration))
        return (3. - 2. * u) * u * u

    return 12. * ramp(400, 2400) - 10. * ramp(23800, 2600)


class Network:
    """Reconstruct clocks, lost copies, local ages and restart histories.
    Use a sparse arrival calendar, independently of the simulator queue."""
    def __init__(self, events, latch_us=0):
        self.events = events
        self.cutoff = latch_us or 4999
        self.suspended = self.latched = 0
        self.epoch = [1] * 3
        self.sender = [0] * 3
        self.receiver = [0] * 10
        self.prior_rx = [0] * 10
        self.calendar = {}

    def step(self, k, statuses, wire):
        active = [e for e in self.events if e["start"] <= k < e["end"]]

        def affected(*kinds):
            return reduce(or_, (e["lanes"] for e in active if e["kind"] in kinds), 0)

        paused = affected("lane-pause")
        reset = affected("restart") | (self.suspended & ~paused)
        require(not reset & paused, "paused restart")
        self.suspended = paused
        self.latched = (self.latched & ~reset) | (affected("task-late", "monitor-veto") & ~paused)
        imu = affected("imu-drop")
        offers = {}
        for i in LANES:
            bit = 1 << i
            if reset & bit:
                self.sender[i] = 0
                self.epoch[i] += 1
            code = statuses[i]
            require(type(code) is int and code in (0, 1, 2, 3, 5)
                    and (code == 5) == bool(paused & bit), "lane suspension mismatch")
            require((not (imu & bit) or code in (1, 5)) and
                    (not self.latched & bit or code != 0) and
                    (code != 3 or self.latched & bit), "invalid release under fault")
            require(type(wire[i]) is str and bool(wire[i]) == (code == 0), "packet/status mismatch")
            if not code:
                offers[i] = decode(wire[i], i, self.epoch[i], k)

        # Integrated ppm in units of 1/200 microsecond per 5 ms tick.
        for src in offers:
            for path, latency in (("a", 100), ("b", 200)):
                controls = [e for e in active if e.get("path") == path and e["lanes"] & (1 << src)]
                for node in ENDS:
                    relevant = [e for e in controls if e.get("receiver", node) == node]
                    if any(e["kind"] != "delay" for e in relevant):
                        continue
                    age = latency + sum(e["extra_us"] for e in relevant)
                    require(age <= 10200, "unsupported link delay")
                    delta = age - self.sender[src] // 200
                    # First physical sampling instant at or after arrival.
                    # Older frames are rejected even if a local clock would
                    # otherwise make the packet age appear valid.
                    tick = k + (3200 + delta - self.cutoff + 4999) // 5000
                    self.calendar.setdefault(tick, []).append((node, src, k, delta, self.epoch[src]))

        seen, late = [0] * 10, [0] * 10
        self.deferred = [[] for _ in ENDS]
        for node, src, origin, delta, boot in self.calendar.pop(k, ()):
            if origin != k or not 0 <= delta + self.receiver[node] // 200 <= 200:
                late[node] += 1
                # A locally timely previous-frame copy must have arrived
                # before the frame boundary even at -1 ms clock offset.
                if origin == k - 1 and 0 <= delta + self.prior_rx[node] // 200 <= 200:
                    self.deferred[node].append((src, boot))
            else:
                seen[node] |= 1 << src
        self.prior_rx = self.receiver.copy()
        for e in active:
            if e["kind"] == "receiver-drift":
                self.receiver[e["receiver"]] += e["ppm"]
            elif e["kind"] == "lane-drift":
                for i in LANES:
                    if (e["lanes"] & ~paused) & (1 << i):
                        self.sender[i] += e["ppm"]
        require(all(abs(x) <= 200000 for x in self.sender + self.receiver), "clock overflow")
        return offers, seen, late, reset


def plant_check(k, state, frames, previous):
    shape(state, 39)
    for i, high in enumerate((frames, 4, 31)):
        check_int(state[i], 0, high)
    finite(state[3:])
    code = state[1]
    require(code in STATUS and state[0] == k + int(code != 3), "incorrect motion step")
    if code == 3:
        require(previous is None or state[2:] == previous[2:], "numeric failure changed state")
    else:
        expected = 2 if state[5] >= .75 else (4 if k + 1 == frames else 1)
        require(code == expected, "plane crossing or horizon mismatch")
    require(abs(sum(x*x for x in state[9:13]) - 1.) < 1e-9 and
            all(0 <= x <= 7000 for x in state[19:25]) and
            all(0 <= x <= math.pi/2 for x in state[25:31]) and
            all(abs(x) <= .6 for x in state[31:35]) and state[35] >= 0, "plant bounds")
    # Alpha depends on body-relative velocity and is checked by the
    # independent dynamics implementation. The other flags are local here.
    roll, pitch, yaw = state[36:39]
    require(state[2] & ~8 == (int(abs(roll) > .40) | int(abs(pitch) > .40) << 1 |
                               int(abs(yaw) > .70) << 2 | int(abs(state[8]) > 5.) << 4),
            "plant limit flags")
    return STATUS[code]


def vertical_instruments(k, active, down, speed, p, v):
    """Reconstruct corruption and independent encoder quantization from
    event starts and the last completed plant interval, outside the C++ code."""
    def ticks(kind):
        return sum((k - e["start"]) * e["mmps"] for e in active if e["kind"] == kind)

    def total(kind, field):
        return sum(e[field] for e in active if e["kind"] == kind)

    def encode(value, scale):
        return math.copysign(math.floor(abs(value) * scale + .5) / scale, value)

    primary = p + (total("down-bias", "mm") * 200 + ticks("primary-drift")) / 200000
    velocity = v + total("primary-drift", "mmps") / 1000
    displacement = total("tracker-bias", "mm") * 200 + ticks("tracker-drift")
    tracker = encode(down + displacement / 200000, 500)
    doppler = encode(speed + total("doppler-bias", "mmps") / 1000, 10000)
    return primary, velocity, tracker, doppler


class VerticalCheck:
    """One lane's reference eligibility and latched estimate divergence."""
    def __init__(self, dual=False):
        self.integral = self.last_rate = 0.
        self.position_since = self.rate_since = None
        self.unavailable = self.divergent = False
        self.history = deque(maxlen=201 if dual else 21)
        self.failures = {span: deque(maxlen=3) for span in ((20, 200) if dual else (20,))}
        self.decision = None
        self.agreement_since = None
        self.reversal_since = self.direction = None
        self.expired = False
        self.veto = False
        self.expected = 0

    def increments(self, p, d, acceleration):
        """Check chronological endpoint differences against accumulated
        trapezoids rather than recomputing the circular buffer sums in C++."""
        if acceleration is None:
            self.history.clear()
            for errors in self.failures.values():
                errors.clear()
            return 0, 0
        integrated = 0.
        if self.history:
            last = self.history[-1]
            integrated = last[3] + (last[2] + acceleration) * .0025
        self.history.append((p, d, acceleration, integrated))
        detected = recent = 0
        for span, errors in self.failures.items():
            if len(self.history) <= span:
                continue
            origin = self.history[-1-span]
            difference = integrated - origin[3]
            errors.append(mask(i for i, speed in enumerate((p, d))
                               if abs(speed - origin[i] - difference) > .045))
            if len(errors) == 3:
                detected |= errors[0] & errors[1] & errors[2]
                if span == 20:
                    recent = errors[0] & errors[1] & errors[2]
        return detected, recent

    def select(self, k, lost, measured, guard, position, velocity, tracker, doppler, accel):
        self.expected = 8 if accel is not None else 0
        if self.unavailable or lost:
            self.unavailable = True
            return 2
        if k:
            self.integral += .0025 * (doppler + self.last_rate)
        if (abs(tracker) > 250. or abs(doppler) > 15. or
                (k and abs(doppler - self.last_rate) > .03 + 35. * .005) or
                abs(tracker - self.integral) > .085):
            self.unavailable = True
            return 2
        self.last_rate = doppler
        velocity_error = abs(velocity - doppler)
        error = abs(position - self.integral)
        if measured and error > .06:
            if self.position_since is None:
                self.position_since = k
            diverging = error > .15 or k - self.position_since >= 9
        else:
            self.position_since = None
            diverging = False
        self.divergent |= diverging
        if guard:
            evidence, recent = self.increments(velocity, doppler, accel)
            self.expected |= evidence
            if evidence & 2 or (self.decision == 1 and accel is None):
                self.veto = True
            if self.decision is None:
                if measured and velocity_error > .05:
                    if self.rate_since is None:
                        self.rate_since = k
                    if k - self.rate_since >= 19:
                        self.decision = recent
                        self.direction = math.copysign(1., velocity - doppler)
                        self.veto |= recent != 1
                else:
                    self.rate_since = None
            if self.veto:
                return 2
            if self.decision == 1:
                if measured and self.direction * (velocity - doppler) < -.05:
                    if self.reversal_since is None:
                        self.reversal_since = k
                    if k - self.reversal_since >= 19:
                        self.veto = True
                        return 2
                else:
                    self.reversal_since = None
                if (measured and not evidence and velocity_error <= .05 and
                        max(error, abs(position - tracker)) <= .06):
                    if self.agreement_since is None:
                        self.agreement_since = k
                else:
                    self.agreement_since = None
                if self.agreement_since is None or k - self.agreement_since < 19:
                    self.expected |= 4
                    return 1
                self.expired = True
                self.agreement_since = self.rate_since = self.decision = None
            if self.expired:
                return 2 if diverging else 0
        if self.divergent:
            return 1 if measured and velocity_error <= .10 else 2
        return 0


class Observer:
    def __init__(self, case):
        self.network = Network(case["events"], case.get("latch_us", 0))
        self.ends = [Witness(i, case.get("gap_policy", "strict"), case.get("descent") == "endpoint")
                     for i in ENDS]
        self.coast = "coast_ms" in case
        self.rate_backup = case.get("rate_backup", False)
        require(type(self.rate_backup) is bool and
                (not self.rate_backup or ("descent" in case and case.get("coast_control") is True)),
                "rate backup requires coast control")
        self.descent = (DescentCheck(case["descent"], case.get("confirm_frames", 3), self.coast,
                                     case.get("feedback_noise_n", 0),
                                     case.get("evidence_policy") == "windowed",
                                     case.get("evidence_policy") in ("integrated", "sustained", "compensated"),
                                     case.get("coast_control", False),
                                     sustained=case.get("evidence_policy") in ("sustained", "compensated"),
                                     rate_backup=self.rate_backup,
                                     compensated=case.get("evidence_policy") == "compensated")
                        if "descent" in case else None)
        self.keys = KEYS + (("descent",) if self.descent else ()) + (("coast",) if self.coast else ())
        if case.get("coast_control"):
            self.keys += ("coast_control",)
        if self.rate_backup:
            self.keys += ("rate_backup",)
        self.height_check = case.get("height_check", False)
        self.rate_guard = case.get("rate_guard", False)
        self.inertial_guard = case.get("inertial_guard", False)
        self.checks = [VerticalCheck(case.get("dual_window", False)) for _ in LANES]
        self.prior = None
        self.frames = case["frames"]
        self.status = "RUNNING"

    def vertical(self, k, item, offers, reset):
        sources, raw, nav = item["height_source"], item["primary_down"], item["nav_down"]
        shape(sources, 3)
        shape(raw, 3)
        shape(nav, 3)
        shape(item["inertial"], 3)
        finite(raw)
        down = self.prior[5] if self.prior else 0.
        speed = self.prior[8] if self.prior else 0.
        active = [e for e in self.network.events if e["start"] <= k < e["end"]]
        measured = mask(i for i in LANES if item["status"][i] in (0, 2, 3))
        pairs = [] if self.coast else None
        rate_inputs = [] if self.rate_backup else None
        for i in LANES:
            bit = 1 << i
            shape(nav[i], 2)
            finite(nav[i])
            local = [e for e in active if e.get("lanes", 0) & bit]
            primary, v, reference, rate = vertical_instruments(k, local, down, speed, *nav[i])
            if self.coast:
                pairs.append((reference, rate))
            tracker_valid = not any(e["kind"] == "tracker-drop" for e in local)
            if self.rate_backup:
                # Only the post-injection primary speed and device validity
                # supplement the same two synchronous quantized readings.
                rate_inputs.append((v, tracker_valid))
            if measured & bit:
                require(raw[i] == primary, "primary altitude injection mismatch")
            else:
                require(nav[i][0] == nav[i][1] == raw[i] == 0., "invalid sample reported as measured")
            check_int(sources[i], 0, 2)
            shape(item["inertial"][i], 2)
            quality, accel = item["inertial"][i]
            check_int(quality, 0, 15)
            finite([accel])
            require(((self.inertial_guard and (measured & bit) and abs(accel) < 35.)
                     if quality & 8 else quality == accel == 0), "bad local acceleration")
            source = 0
            if self.height_check and item["status"][i] != 5:
                lost = (reset & bit) or not tracker_valid
                source = self.checks[i].select(k, lost, measured & bit, self.rate_guard,
                                               raw[i], v, reference, rate, accel if quality & 8 else None)
                require(quality == self.checks[i].expected, "inertial evidence mismatch")
            require(sources[i] == source, "height monitor disposition mismatch")
            if i in offers:
                want = reference if source == 1 else raw[i]
                require((offers[i][2], offers[i][5]) == (want, rate if quality & 4 else v),
                        "packet differs from chosen vertical instruments")
        if self.descent:
            self.descent.frame(item, offers, reset, self.prior, pairs, rate_inputs)
        return max((abs(raw[i] - down) for i in LANES if measured & (1 << i)), default=0.), measured

    def frame(self, k, item):
        exact(item, self.keys)
        require(type(item["frame"]) is int and k == item["frame"] and
                k < self.frames and self.status == "RUNNING", "non-contiguous or extra frame")
        shape(item["status"], 3)
        shape(item["wire"], 3)
        shape(item["end"], 10)
        shape(item["command"], 16)
        finite(item["command"])
        check_int(item["pending"], 0, 180)
        net = self.network
        offers, seen, late, reset = net.step(k, item["status"], item["wire"])
        raw_error, measured = self.vertical(k, item, offers, reset)
        limited, force, moment = allocation_check(item["allocation"], offers, self.prior)
        require(item["pending"] == sum(map(len, net.calendar.values())), "pending copy count")
        graph = edges(offers)
        ends = item["end"]
        row = {}
        for i, received in enumerate(ends):
            shape(received, 15)
            require(all(type(x) is int for x in received[:13]), "endpoint integer fields")
            finite(received[13:])
            expected = self.ends[i].decision(k, seen[i], late[i], net.epoch, offers, graph,
                                             net.deferred[i])
            require(expected == received, f"endpoint {i} disagrees with local reference")
            for column, j in (("seen", 0), ("eligible", 1), ("votes", 2), ("winner", 3),
                              ("blocked", 8), ("holds", 9), ("new_boot", 7)):
                row[f"{column}{i}"] = received[j]

        command = item["command"]
        for j, value in enumerate(command):
            node = j % 6 if j < 12 else j - 6
            require(value == self.ends[node].output[int(6 <= j < 12)], "effector wiring mismatch")
        applied = [i for i in ENDS if ends[i][2]]
        source_mix = mask(i for i in applied if ends[i][3] != ends[applied[0]][3])
        view_mix = mask(i for i in ENDS if ends[i][:4] != ends[0][:4])
        # A changed winner may still command an identical local value.
        # Compare the actual vector to every complete transmitted proposal.
        off_vector = int(bool(offers) and all(tuple(command) != a[15:] for a in offers.values()))

        state = item["plant"]
        self.status = plant_check(k, state, self.frames, self.prior)
        prior_down = self.prior[5] if self.prior else 0.
        error = max((abs(a[2] - prior_down) for a in offers.values()), default=0.)
        self.prior = state
        height_error = -state[5] - altitude(state[0])
        return dict(row, frame=k, sent=mask(offers), paused=net.suspended, reboot=reset,
                    inhibited=mask(i for i in LANES if item["status"][i] == 3),
                    applied=mask(applied), held=1023 ^ mask(applied), different_view=view_mix,
                    different_source=source_mix, off_vector=off_vector, rejected=sum(e[4] for e in ends),
                    late=sum(late), pending=item["pending"], limits=state[2], height_m=-state[5],
                    allocation_limited=limited, peak_force_residual_n=force, peak_moment_residual_nm=moment,
                    thrust_bound=mask(i for i, x in enumerate(command[:6]) if x <= 1. or x >= 6999.),
                    down_mps=state[8], roll_rad=state[36], pitch_rad=state[37],
                    tilt_rad=sum(state[25:31])/6., peak_down_error_m=error, raw_error_m=raw_error,
                    measured=measured, height_error_m=height_error, tracking_alert=int(abs(height_error) > .2),
                    revalidated=mask(i for i in ENDS if self.ends[i].revalidated),
                    primary_step=mask(i for i in LANES if item["inertial"][i][0] & 1),
                    doppler_step=mask(i for i in LANES if item["inertial"][i][0] & 2),
                    pair_used=mask(i for i in LANES if item["inertial"][i][0] & 4),
                    reference=mask(i for i in LANES if item["height_source"][i] == 1),
                    unavailable=mask(i for i in LANES if item["height_source"][i] == 2))


def audit(case, stream, output=None):
    expected = case["expect"]
    points = {p["frame"]: p["check"] for p in expected["checkpoints"]}
    witness = Observer(case)
    counts = dict.fromkeys(("held", "different_view", "different_source", "off_vector", "limits",
                            "revalidated", "reference", "unavailable", "tracking_alert",
                            "allocation_limited", "thrust_bound", "primary_step", "doppler_step",
                            "pair_used"), 0)
    first = dict.fromkeys(counts)
    longest = attempts = late = 0
    peak = height_error = step_change = 0.
    local_peak = dict.fromkeys(("initial_climb", "conversion", "descent"))
    thrust = None
    if output is not None:
        writer = csv.DictWriter(output, FIELDS, lineterminator="\n")
        writer.writeheader()
    for k, line in enumerate(stream):
        try:
            require(len(line) <= 32768, "unexpected frame size")
            item = json.loads(line, object_pairs_hook=unique)
            row = witness.frame(k, item)
            attempts += 1
            for key in counts:
                if row[key]:
                    counts[key] += 1
                    if first[key] is None:
                        first[key] = k
            peak = max(peak, row["peak_down_error_m"])
            height_error = max(height_error, abs(row["height_error_m"]))
            phase = "initial_climb" if k < 3600 else ("conversion" if k < 23800 else "descent")
            if witness.status != "NUMERIC":
                local_peak[phase] = max(local_peak[phase] or 0., abs(row["height_error_m"]))
            if thrust is not None:
                step_change = max(step_change, *(abs(x-y) for x, y in zip(thrust, item["command"][:6])))
            thrust = item["command"][:6]
            longest = max(longest, *(row[f"holds{i}"] for i in ENDS))
            late += row["late"]
            if output is not None:
                writer.writerow(row)
            for key, want in points.pop(k, {}).items():
                value = row[key]
                require(want[0] <= value <= want[1] if key in REAL else value == want,
                        f"checkpoint {key}={value} outside expectation")
        except (ValueError, TypeError, OverflowError, RecursionError) as error:
            raise ValueError(f"frame {k}: {error}") from None
    require(not points and attempts == expected["attempts"] and witness.status == expected["status"],
            "missing checkpoints or unexpected end of motion")
    return {"attempts": attempts, "status": witness.status, "frames": counts,
            "first": first, "max_hold_frames": longest, "late_copies": late,
            "peak_down_error_m": peak, "max_abs_height_error_m": height_error,
            "height_peaks_m": local_peak, "max_thrust_step_n": step_change}
