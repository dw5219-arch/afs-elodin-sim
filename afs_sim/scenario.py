"""Pad scenarios: what happens to the rocket from board power-up to ignition.

A scenario is a script of handling events (people moving the rocket, laying it down, bumping it),
the rail it ends up on, the shake on the rail, the sensor errors and the wait before ignition.
`target_pose()` turns it into a pose the rocket is pulled toward, sampled at TARGET_HZ; the Elodin
sim follows it through a spring (see world.py), so the IMU sees physical motion.

Times are seconds since the board powered up. Board axes: +x right, +y nose, +z out of the board.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np
from scipy.signal import lfilter

TARGET_HZ = 200.0


@dataclass(frozen=True)
class Wobble:
    """Someone holding or carrying the rocket: random sway of amp_deg at around freq_hz."""

    t0: float
    t1: float
    amp_deg: float
    freq_hz: float = 1.0
    amp_m: float = 0.03


@dataclass(frozen=True)
class LayDown:
    """The rocket tipped over by angle_deg (e.g. laid on a table) from t0 to t1, ramp_s to tip."""

    t0: float
    t1: float
    angle_deg: float = 88.0
    ramp_s: float = 2.0


@dataclass(frozen=True)
class Twist:
    """The rocket turned about its long axis (e.g. lining up the rail buttons) at rate_dps
    from t0 to t1. The board stays rolled by the net angle afterwards."""

    t0: float
    t1: float
    rate_dps: float

    @property
    def angle_deg(self) -> float:
        return self.rate_dps * (self.t1 - self.t0)


@dataclass(frozen=True)
class Bump:
    """A short knock: a decaying sway of amp_deg lasting dur_s."""

    t: float
    amp_deg: float = 1.0
    dur_s: float = 1.0


@dataclass(frozen=True)
class Scenario:
    name: str
    t_ignition: float  # s after power-up
    events: tuple = ()
    rail_tilt_deg: float = 2.5  # from vertical
    rail_azimuth_deg: float = 116.0  # direction of the lean, clockwise from north
    board_roll_deg: float = 0.0  # where the board's +x faces (0 = east when vertical)
    rail_length_m: float = 1.0
    # Shake on the rail (wind, the rail flexing): filtered random sway of the held pose.
    shake_deg: float = (
        0.012  # matches Flight 1: 0.08-0.16 dps, 0.01-0.03 m/s^2 in 10 Hz rows
    )
    shake_m: float = 1.2e-4
    shake_corner_hz: float = 3.0
    # Sensor errors (measured on the board's Flight 1 and 2 pads, see README)
    gyro_bias_dps: tuple = (0.52, 0.15, -0.15)
    accel_bias_mps2: tuple = (0.0, 0.0, 0.0)
    accel_scale_err: float = -0.0047  # |accel| read 9.761 m/s^2 standing still
    baro_drift_mbar_per_h: float = 0.0  # weather
    seed: int = 0
    tags: dict = field(default_factory=dict)

    @property
    def t_end(self) -> float:
        return self.t_ignition + 75.0

    def with_(self, **kw) -> Scenario:
        return replace(self, **kw)


def flight1() -> Scenario:
    """Flight 1 (Nov 14, 2026), from its log: powered up while being handled. At 3-5 s, the end
    of the board's 5 s alignment, the rocket was twisted about its long axis at 20-26 deg/s,
    which the flown firmware took as gyro bias. Twisted back at 7-9 s and again at 14-16 s, laid
    flat around 16-42 s, on a 4.0 deg rail from ~45 s, knocked now and then until ~300 s,
    launched at 628 s."""
    bumps = [61, 71, 81, 101, 141, 151, 181, 191, 271, 291]
    return Scenario(
        name="flight1",
        t_ignition=628.3,
        rail_tilt_deg=4.0,
        events=(
            Wobble(0.0, 16.0, amp_deg=1.5, freq_hz=1.0),
            Twist(3.0, 5.0, rate_dps=-23.0),
            Twist(7.0, 9.0, rate_dps=8.0),
            Twist(14.0, 15.0, rate_dps=-34.0),
            Twist(15.0, 16.0, rate_dps=26.0),
            LayDown(16.5, 42.0, angle_deg=88.0),
            Wobble(42.0, 50.0, amp_deg=1.5, freq_hz=0.8),
            *(Bump(t, amp_deg=1.5) for t in bumps),
        ),
    )


def flight2() -> Scenario:
    """Flight 2 (Dec 5, 2026), from its log: still on a 2.5 deg rail from power-up, a few small
    knocks, launched at 478 s."""
    return Scenario(
        name="flight2",
        t_ignition=478.0,
        rail_tilt_deg=2.5,
        shake_deg=0.03,  # Flight 2's pad shook about 2.5x more than Flight 1's
        shake_m=3e-4,
        events=tuple(Bump(t, amp_deg=0.5) for t in (1, 11, 91, 101, 421, 431, 461)),
    )


PRESETS = {"flight1": flight1, "flight2": flight2}


# ---- Quaternions [x, y, z, w] (Elodin's order), numpy ----


def q_axis_angle(axis, angle):
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis, axis=-1, keepdims=True)
    angle = np.asarray(angle, float)[..., None]
    return np.concatenate([axis * np.sin(angle / 2), np.cos(angle / 2)], axis=-1)


def q_mul(a, b):
    ax, ay, az, aw = np.moveaxis(a, -1, 0)
    bx, by, bz, bw = np.moveaxis(b, -1, 0)
    return np.stack(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ],
        axis=-1,
    )


def q_from_rotvec(r):
    r = np.asarray(r, float)
    ang = np.linalg.norm(r, axis=-1)
    safe = np.where(ang > 1e-12, ang, 1.0)
    axis = r / safe[..., None]
    return np.concatenate(
        [axis * np.sin(ang / 2)[..., None], np.cos(ang / 2)[..., None]], axis=-1
    )


def rail_direction(s: Scenario) -> np.ndarray:
    th, az = np.radians(s.rail_tilt_deg), np.radians(s.rail_azimuth_deg)
    return np.array([np.sin(th) * np.sin(az), np.sin(th) * np.cos(az), np.cos(th)])


def _rail_attitude(s: Scenario, roll_rad) -> np.ndarray:
    """Body (+y nose) -> world (ENU) on the rail, the board rolled by roll_rad (scalar or [N])."""
    q_up = q_axis_angle([1, 0, 0], np.pi / 2)  # nose (+y) up, board +x east
    q_roll = q_axis_angle([0, 0, 1], roll_rad)
    u = rail_direction(s)
    tilt = np.arccos(np.clip(u[2], -1, 1))
    axis = np.cross([0, 0, 1], u) if tilt > 1e-9 else np.array([1.0, 0, 0])
    return q_mul(q_axis_angle(axis, tilt), q_mul(q_roll, q_up))


def rail_attitude(s: Scenario) -> np.ndarray:
    """Attitude on the rail at ignition: board_roll_deg plus whatever the twists left."""
    twist = sum(ev.angle_deg for ev in s.events if isinstance(ev, Twist))
    return _rail_attitude(s, np.radians(s.board_roll_deg + twist))


def _filtered_noise(rng, n, dims, corner_hz, fs):
    """White noise through a 2nd-order low-pass, scaled to unit std."""
    a = np.exp(-2 * np.pi * corner_hz / fs)
    x = rng.standard_normal((n, dims))
    for _ in range(2):
        x = lfilter([1 - a], [1, -a], x, axis=0)
    return x / x.std(axis=0)


def target_pose(s: Scenario):
    """(t, q_target[N,4], p_target[N,3]) the rocket is held toward until ignition."""
    rng = np.random.default_rng(s.seed)
    t = np.arange(0.0, s.t_ignition + 1.0, 1.0 / TARGET_HZ)
    n = len(t)
    rot = np.zeros((n, 3))  # small world-frame rotation added to the rail pose [rad]
    pos = np.zeros((n, 3))
    lay = np.zeros(n)  # lay-down angle [rad]
    lay_axis = np.array([1.0, 0.0, 0.0])
    roll = np.full(n, np.radians(s.board_roll_deg))  # about the long axis [rad]

    # Rail shake throughout (also while handled; it is small)
    rot += np.radians(s.shake_deg) * _filtered_noise(
        rng, n, 3, s.shake_corner_hz, TARGET_HZ
    )
    pos += s.shake_m * _filtered_noise(rng, n, 3, s.shake_corner_hz, TARGET_HZ)

    for ev in s.events:
        if isinstance(ev, Wobble):
            m = (t >= ev.t0) & (t < ev.t1)
            env = np.clip(
                np.minimum(t - ev.t0, ev.t1 - t) / 0.5, 0, 1
            )  # 0.5 s fade in/out
            for k in range(3):  # three incommensurate sines per axis
                f = ev.freq_hz * rng.uniform(0.6, 1.6, 3)
                ph = rng.uniform(0, 2 * np.pi, (3, 3))
                for ax in range(3):
                    w = (
                        np.radians(ev.amp_deg) / 2
                        if ax == 2
                        else np.radians(ev.amp_deg)
                    )
                    rot[m, ax] += (
                        w / 2 * env[m] * np.sin(2 * np.pi * f[ax] * t[m] + ph[k, ax])
                    )
                    pos[m, ax] += (
                        ev.amp_m
                        / 2
                        * env[m]
                        * np.sin(2 * np.pi * f[ax] * 0.7 * t[m] + ph[ax, k])
                    )
        elif isinstance(ev, LayDown):
            ramp_in = np.clip((t - ev.t0) / ev.ramp_s, 0, 1)
            ramp_out = np.clip((ev.t1 - t) / ev.ramp_s, 0, 1)
            frac = np.minimum(ramp_in, ramp_out)
            frac = 0.5 - 0.5 * np.cos(np.pi * frac)  # smooth start and stop
            lay = np.maximum(lay, np.radians(ev.angle_deg) * frac)
        elif isinstance(ev, Twist):
            # constant rate between t0 and t1, with 0.2 s smooth ramps at each end
            dur = ev.t1 - ev.t0
            ramp = min(0.2, dur / 2)
            tau = np.clip(t - ev.t0, 0, dur)
            rate = np.minimum(1.0, np.minimum(tau, dur - tau) / ramp)
            ang = np.cumsum(rate) / TARGET_HZ
            roll += np.radians(ev.angle_deg) * ang / ang[-1]
        elif isinstance(ev, Bump):
            m = (t >= ev.t) & (t < ev.t + ev.dur_s)
            tau = t[m] - ev.t
            env = np.exp(-3 * tau / ev.dur_s)
            d = rng.standard_normal(3)
            d[2] *= 0.3
            d /= np.linalg.norm(d)
            f = rng.uniform(2.0, 4.0)
            rot[m] += np.outer(
                np.radians(ev.amp_deg) * env * np.sin(2 * np.pi * f * tau), d
            )

    q_rail = _rail_attitude(s, roll)
    q = q_mul(q_from_rotvec(rot), q_mul(q_axis_angle(lay_axis, lay), q_rail))
    return t, q, pos
