# SPDX-License-Identifier: GPL-3.0-or-later
"""Numerical cross-check for the default straight-route distributed SIL.

Python only. The coefficients and physical assumptions come from the public
F11 experiment. The rigid body uses a direction cosine matrix, vector moments
and third-order Kutta integration. Actuator trajectories are analytic.
"""
from math import asin, atan2, copysign, cos, expm1, hypot, sin, sqrt

DT = .005
DEFAULT_THRUST_TAU_MS = 45
G = 9.80665
MASS = 2400.
RHO = 1.225
HOVER_REQUEST = (MASS * G / 6.,) * 6 + (0.,) * 10
INERTIA = (4800., 6200., 8700.)
# Body FRD position in m and signed reaction arm in m at each station.
STATIONS = (
    ((.7, -4., 0.), .08), ((.7, -1.7, 0.), -.08), ((-1.4, -1.1, 0.), .08),
    ((.7, 4., 0.), -.08), ((.7, 1.7, 0.), .08), ((-1.4, 1.1, 0.), -.08),
)


def initial():
    """Body (13), specific force (3), effectors (16), pressure and RPY (4)."""
    return ((0.,) * 6 + (1., 0., 0., 0.) + (0.,) * 3 + (0., 0., -G)
            + HOVER_REQUEST + (0.,) * 4)


def follow(start, target, elapsed, tau, limit):
    """Exact first-order response under a symmetric slew-rate constraint."""
    error = target - start
    linear = max(0., abs(error) / limit - tau)
    value = start + min(linear, elapsed) * copysign(limit, error)
    if elapsed <= linear:
        return value
    return value - (target - value) * expm1((linear - elapsed) / tau)


def thrust_tau_seconds(thrust_tau_ms):
    if type(thrust_tau_ms) is not int or not 45 <= thrust_tau_ms <= 250:
        raise ValueError("thrust_tau_ms must be an integer in [45, 250]")
    return thrust_tau_ms / 1000.


def effectors(previous, command, failed, elapsed, *, thrust_tau_ms=DEFAULT_THRUST_TAU_MS):
    # The same physical time constant governs commanded changes and losses.
    thrust = -expm1(-elapsed / thrust_tau_seconds(thrust_tau_ms))
    forces = tuple(previous[i] + thrust * ((0. if failed >> i & 1 else command[i]) - previous[i])
                   for i in range(6))
    tilts = tuple(follow(previous[i], command[i], elapsed, .18, .45) for i in range(6, 12))
    surfaces = tuple(follow(previous[i], command[i], elapsed, .05, 2.5) for i in range(12, 16))
    return forces + tilts + surfaces


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y * w - z * v, z * u - x * w, x * v - y * u


def rotation(q):
    """Body-to-NED rotation, homogeneous in the quaternion at stage points."""
    a, b, c, d = q
    scale = 2. / (a*a + b*b + c*c + d*d)
    return ((1. - scale*(c*c + d*d), scale*(b*c - a*d), scale*(b*d + a*c)),
            (scale*(b*c + a*d), 1. - scale*(b*b + d*d), scale*(c*d - a*b)),
            (scale*(b*d - a*c), scale*(c*d + a*b), 1. - scale*(b*b + c*c)))


def loads(body, actual, matrix):
    """Resolve still-air aerodynamic loads and sum r x F minus reaction."""
    vn, ve, vd = body[3:6]
    u, side, w = (vn*x + ve*y + vd*z for x, y, z in zip(*matrix))
    radius = hypot(u, w)
    beta = atan2(side, max(.1, radius))
    alpha = atan2(w, u) if u > 0. else 0.
    pressure = .5 * RHO * max(0., u)**2
    area_load = pressure * 14.
    s = min(1., max(0., (abs(alpha) - .245) / .355))
    separated = 3.*s*s - 2.*s**3
    cl = min(1.2, max(-.9, .22 + 4.*alpha)) * (1. - .63*separated)
    cd = .04 + .065*cl*cl + .34*separated
    # Project the wing coefficients onto the flow direction and its normal.
    projection = area_load / radius if u > 0. else 0.
    drag = .5 * RHO * hypot(u, side, w)
    fx = projection * (cl*w - cd*u) - .95 * drag * u
    fy = -.40 * area_load * beta - 2.7 * drag * side
    fz = -projection * (cl*u + cd*w) - 2.5 * drag * w

    al, ar, el, er = actual[12:16]
    p, q, r = body[10:13]
    divisor = 2. * max(8., u)
    roll = 10. * area_load * (.08*(al-ar) - .06*beta - 3.5*p/divisor)
    pitch = 1.4 * area_load * (.22*(el+er) - .38*alpha - 9.8*q/divisor)
    yaw = 10. * area_load * (.06*(el-er) + .12*beta - 2.2*r/divisor)
    for i, (position, arm) in enumerate(STATIONS):
        forward = actual[i] * sin(actual[i+6])
        down = -actual[i] * cos(actual[i+6])
        mx, my, mz = cross(position, (forward, 0., down))
        fx += forward
        fz += down
        roll += mx - arm * forward
        pitch += my
        yaw += mz - arm * down
    return (fx, fy, fz), (roll, pitch, yaw), pressure


def rate(body, actual):
    a, b, c, d = body[6:10]
    omega = body[10:13]
    p, q, r = omega
    matrix = rotation(body[6:10])
    (fx, fy, fz), torque, _ = loads(body, actual, matrix)
    ax, ay, az = ((x*fx + y*fy + z*fz) / MASS for x, y, z in matrix)
    gyro = cross(omega, tuple(i*w for i, w in zip(INERTIA, omega)))
    angular = tuple((m-h) / i for m, h, i in zip(torque, gyro, INERTIA))
    dq = (-.5*(b*p + c*q + d*r), .5*(a*p + c*r - d*q),
          .5*(a*q + d*p - b*r), .5*(a*r + b*q - c*p))
    return body[3:6] + (ax, ay, az + G) + dq + angular


def kutta(body, start, mid, end, dt):
    """Kutta's three-stage method with an exact actuator sample at each stage."""
    k1 = rate(body, start)
    k2 = rate(tuple(x + .5*dt*u for x, u in zip(body, k1)), mid)
    k3 = rate(tuple(x + dt*(2.*v-u) for x, u, v in zip(body, k1, k2)), end)
    result = tuple(x + dt*(u + 4.*v + w)/6. for x, u, v, w in zip(body, k1, k2, k3))
    q = result[6:10]
    norm = sqrt(sum(x*x for x in q))
    return result[:6] + tuple(x / norm for x in q) + result[10:]


def in_domain(body):
    return (-5000. <= body[0] <= 10000. and max(map(abs, body[1:3])) <= 5000.
            and max(map(abs, body[3:6])) <= 120. and max(map(abs, body[10:13])) <= 4.)


def limit_mask(state):
    """Recover the five reported sample limits from the recorded state."""
    matrix = rotation(state[6:10])
    u, _, w = (sum(a*b for a, b in zip(axis, state[3:6])) for axis in zip(*matrix))
    alpha = atan2(w, u) if u > 0. else 0.
    pressure, roll, pitch, yaw = state[32:36]
    return (int(abs(roll) > .40) + 2*(abs(pitch) > .40) + 4*(abs(yaw) > .70)
            + 8*(pressure > 225. and abs(alpha) > .265) + 16*(abs(state[5]) > 5.))


def predict(previous, command, failed, substeps=2, *, latch_us=0, previous_command=None,
            thrust_tau_ms=DEFAULT_THRUST_TAU_MS, caps=None):
    """One 5 ms attempt. A delayed update needs the old target, separately
    from the actual actuator positions. None signals a body domain exit."""
    if type(substeps) is not int or substeps < 1:
        raise ValueError("expected a positive integer number of substeps")
    if type(latch_us) is not int or (latch_us != 0 and not 3200 <= latch_us < 5000):
        raise ValueError("invalid command latch time")
    if caps is not None and (not isinstance(caps, (tuple, list)) or len(caps) != 6 or
                             any(type(v) is not int or not 1 <= v <= 7000 or
                                 (v < 7000 and failed & (1 << i)) for i, v in enumerate(caps))):
        raise ValueError("invalid or conflicting thrust caps")
    if latch_us:
        if previous_command is None or len(previous_command) != 16:
            raise ValueError("missing previous command")
        segments = ((previous_command, latch_us / 1_000_000),
                    (command, (5000 - latch_us) / 1_000_000))
    else:
        segments = ((command, DT),)
    body, start = previous[:13], previous[16:32]
    for target, duration in segments:
        # Apply this frame's limits even to the prior latch. Never replace
        # the caller's request or clip the physical state instantaneously.
        if caps is not None:
            target = tuple(min(target[i], caps[i]) for i in range(6)) + tuple(target[6:])
        # Restart the analytic actuator solution at the continuous state
        # reached at the latch. The same physical losses apply to both parts.
        actual = start
        h = duration / substeps
        for j in range(substeps):
            mid = effectors(actual, target, failed, (j+.5)*h, thrust_tau_ms=thrust_tau_ms)
            end = effectors(actual, target, failed, (j+1)*h, thrust_tau_ms=thrust_tau_ms)
            body = kutta(body, start, mid, end, h)
            if not in_domain(body):
                return None
            start = end
    matrix = rotation(body[6:10])
    force, _, pressure = loads(body, start, matrix)
    rpy = (atan2(matrix[2][1], matrix[2][2]), asin(max(-1., min(1., -matrix[2][0]))),
           atan2(matrix[1][0], matrix[0][0]))
    return body + tuple(f / MASS for f in force) + start + (pressure,) + rpy
