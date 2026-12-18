"""The Elodin world: the AFS rocket from board power-up to landing, with its IMU and barometer.

Phases, all inside one 6DOF body (`afs`):
  held     t < ignition: a stiff spring-damper pulls the rocket to the scenario's target pose
           (handling, lay-down, knocks, rail shake) and carries its weight
  rail     from ignition until it has slid rail_length_m: held on the rail line and attitude,
           free to slide up it
  flight   thrust, drag, weathercocking; parachute CHUTE_DELAY_S after ignition; ground contact

Frames: world ENU (z up) at the pad. Body = the ICM45686's axes (+x right, +y nose, +z out of
the board), so the sensor outputs need no remapping for the flight software.
"""

import typing as ty  # no `from __future__ import annotations`: Elodin reads the type hints
from dataclasses import field

import elodin as el
import jax
import jax.numpy as jnp
import numpy as np

from . import vehicle as V
from .scenario import TARGET_HZ, Scenario, rail_attitude, rail_direction, target_pose

SIM_HZ = 1000.0

# Holder / rail springs (natural frequency, damping ratio)
HOLD_HZ, HOLD_ZETA = 4.0, 0.5
RAIL_HZ, RAIL_ZETA = 20.0, 0.7
GROUND_HZ, GROUND_ZETA = 5.0, 1.0
LANDED_REST_DEG = 115.0  # nose angle from up once lying on the ground

# ICM45686 noise (approximate datasheet values, low-noise mode), per sample at SIM_HZ.
# Note: on the real pad the shake on the rail is ~10x larger than this (see scenario shake_*).
GYRO_NOISE_DENSITY_DPS = 0.0038  # dps/sqrt(Hz)
ACCEL_NOISE_DENSITY_G = 70e-6  # g/sqrt(Hz)
BARO_NOISE_MBAR = 0.11  # per MS5611 sample at OSR256, measured on the pad
HIGHG_NOISE_G = 0.01
ACCEL_RANGE_G = 32.0
GYRO_RANGE_DPS = 2000.0


def _c(name: str, shape: tuple = (), names: str | None = None):
    meta = {"element_names": names} if names else {}
    t = el.ComponentType(el.PrimitiveType.F64, shape)
    return ty.Annotated[jax.Array, el.Component(name, t, metadata=meta)]


SimTime = _c("sim_time")
Gyro = _c("gyro", (3,), "x,y,z")  # deg/s, board axes, what the ICM45686 reports
Accel = _c("accel", (3,), "x,y,z")  # m/s^2, board axes
Pressure = _c("pressure")  # mbar
HighG = _c("high_g")  # g, KX134 |accel|
Phase = _c("phase")  # 0 held, 1 rail, 2 flight, 3 parachute


@el.dataclass
class Sensors(el.Archetype):
    sim_time: SimTime = field(default_factory=lambda: jnp.float64(0.0))
    gyro: Gyro = field(default_factory=lambda: jnp.zeros(3))
    accel: Accel = field(default_factory=lambda: jnp.zeros(3))
    pressure: Pressure = field(default_factory=lambda: jnp.float64(0.0))
    high_g: HighG = field(default_factory=lambda: jnp.float64(0.0))
    phase: Phase = field(default_factory=lambda: jnp.float64(0.0))


def _rotvec(q: el.Quaternion) -> jax.Array:
    """Rotation vector of a quaternion [x, y, z, w] (shortest way)."""
    v = q.vector()
    xyz, w = v[:3] * jnp.sign(v[3] + 1e-300), jnp.abs(v[3])
    s = jnp.linalg.norm(xyz)
    return xyz * jnp.where(
        s > 1e-9, 2.0 * jnp.arctan2(s, w) / jnp.maximum(s, 1e-12), 2.0
    )


def _attitude_spring(q, q_target, omega_w, inertia_diag, hz, zeta):
    """World torque pulling attitude q to q_target: per body axis, the same natural frequency."""
    wn = 2 * jnp.pi * hz
    q_inv = q.inverse()
    err_b = q_inv @ _rotvec(q_target * q_inv)
    omega_b = q_inv @ omega_w
    return q @ (inertia_diag * (wn**2 * err_b - 2 * zeta * wn * omega_b))


def build(s: Scenario) -> tuple[el.World, el.System]:
    motor = V.load_motor()
    t_ign = s.t_ignition
    u_rail = jnp.asarray(rail_direction(s))
    q_rail = el.Quaternion(jnp.asarray(rail_attitude(s)))

    # Scripted pose until ignition, sampled at TARGET_HZ (captured as constants)
    _, q_tab_np, p_tab_np = target_pose(s)
    q_tab, p_tab = jnp.asarray(q_tab_np), jnp.asarray(p_tab_np)
    n_tab = len(q_tab_np)

    mt, mT, mm = (jnp.asarray(a) for a in (motor.t, motor.thrust, motor.mass))
    g_vec = jnp.array([0.0, 0.0, -V.G0])
    gyro_bias = jnp.asarray(s.gyro_bias_dps)
    accel_bias = jnp.asarray(s.accel_bias_mps2)
    gyro_sigma = GYRO_NOISE_DENSITY_DPS * np.sqrt(SIM_HZ / 2)
    accel_sigma = ACCEL_NOISE_DENSITY_G * V.G0 * np.sqrt(SIM_HZ / 2)
    key0 = jax.random.key(s.seed)

    def target(t):
        x = jnp.clip(t * TARGET_HZ, 0.0, n_tab - 1.001)
        i = jnp.floor(x).astype(jnp.int32)
        f = x - i
        q = q_tab[i] * (1 - f) + q_tab[i + 1] * f
        p = p_tab[i] * (1 - f) + p_tab[i + 1] * f
        return el.Quaternion(q / jnp.linalg.norm(q)), p

    def rail_s(pos):
        return jnp.dot(pos, u_rail)

    # ---- Systems ----

    @el.system
    def clock(
        tick: el.Query[el.SimulationTick],
        dt: el.Query[el.SimulationTimeStep],
        q: el.Query[SimTime],
    ) -> el.Query[SimTime]:
        t = tick[0] * dt[0]
        return q.map(SimTime, lambda _: t)

    @el.map
    def mass_props(t: SimTime, inertia: el.Inertia) -> el.Inertia:
        m = jnp.interp(t - t_ign, mt, mm, left=mm[0], right=mm[-1])
        return el.SpatialInertia(
            m, jnp.array([V.I_TRANSVERSE, V.I_ROLL, V.I_TRANSVERSE])
        )

    @el.map
    def gravity(f: el.Force, inertia: el.Inertia) -> el.Force:
        return f + el.SpatialForce(linear=g_vec * inertia.mass())

    @el.map
    def mount(
        t: SimTime, p: el.WorldPos, v: el.WorldVel, inertia: el.Inertia, f: el.Force
    ) -> el.Force:
        m, idiag = inertia.mass(), inertia.inertia_diag()
        q, x, vl, w = p.angular(), p.linear(), v.linear(), v.angular()

        # Held: spring to the scripted pose, carrying the weight
        qt, pt = target(t)
        wh = 2 * jnp.pi * HOLD_HZ
        f_hold = m * (wh**2 * (pt - x) - 2 * HOLD_ZETA * wh * vl) - m * g_vec
        tq_hold = _attitude_spring(q, qt, w, idiag, HOLD_HZ, HOLD_ZETA)

        # Rail: stiff sideways and in attitude, pushes up only (can slide up freely)
        wr = 2 * jnp.pi * RAIL_HZ
        s_ = rail_s(x)
        sd = jnp.dot(vl, u_rail)
        x_perp, v_perp = x - s_ * u_rail, vl - sd * u_rail
        push = jnp.maximum(0.0, -(wr**2) * s_ - 2 * RAIL_ZETA * wr * sd)
        f_rail = m * (-(wr**2) * x_perp - 2 * RAIL_ZETA * wr * v_perp + push * u_rail)
        tq_rail = _attitude_spring(q, q_rail, w, idiag, RAIL_HZ, RAIL_ZETA)

        held = t < t_ign
        on_rail = (~held) & (s_ < s.rail_length_m)
        lin = jnp.where(held, f_hold, jnp.where(on_rail, f_rail, 0.0))
        tq = jnp.where(held, tq_hold, jnp.where(on_rail, tq_rail, 0.0))
        return f + el.SpatialForce(linear=lin, torque=tq)

    @el.map
    def thrust(t: SimTime, p: el.WorldPos, f: el.Force) -> el.Force:
        T = jnp.interp(t - t_ign, mt, mT, left=0.0, right=0.0)
        return f + el.SpatialForce(linear=p.angular() @ jnp.array([0.0, T, 0.0]))

    @el.map
    def aero(t: SimTime, p: el.WorldPos, v: el.WorldVel, f: el.Force) -> el.Force:
        vl, w = v.linear(), v.angular()
        spd = jnp.linalg.norm(vl)
        moving = spd > 1.0
        vhat = vl / jnp.maximum(spd, 1e-6)
        _, rho = V.isa(V.SITE_ALT_M + p.linear()[2])
        qbar = 0.5 * rho * spd**2
        drag = -qbar * V.REF_AREA_M2 * V.CD * vhat
        nose = p.angular() @ jnp.array([0.0, 1.0, 0.0])
        k = qbar * V.REF_AREA_M2 * V.CN_ALPHA * V.STABILITY_MARGIN_M
        w_perp = w - jnp.dot(w, nose) * nose
        tq = (
            k * jnp.cross(nose, vhat)
            - k * V.STABILITY_MARGIN_M / jnp.maximum(spd, 1.0) * w_perp
        )
        # parachute
        deploy = jnp.clip((t - t_ign - V.CHUTE_DELAY_S) / 0.5, 0.0, 1.0)
        chute = -0.5 * rho * spd**2 * V.CHUTE_CDA_M2 * deploy * vhat
        tq_chute = -0.05 * deploy * w
        lin = jnp.where(moving, drag + chute, 0.0)
        return f + el.SpatialForce(
            linear=lin, torque=jnp.where(moving, tq, 0.0) + tq_chute
        )

    @el.map
    def ground(
        t: SimTime, p: el.WorldPos, v: el.WorldVel, inertia: el.Inertia, f: el.Force
    ) -> el.Force:
        m = inertia.mass()
        z, vl = p.linear()[2], v.linear()
        wg = 2 * jnp.pi * GROUND_HZ
        up = jnp.maximum(0.0, m * (-(wg**2) * z - 2 * GROUND_ZETA * wg * vl[2]))
        contact = (t > t_ign + 2.0) & (z < 0.0)
        lin = jnp.where(contact, jnp.array([-3 * m * vl[0], -3 * m * vl[1], up]), 0.0)
        # A rocket can't stay standing on its nose: it topples over and comes to rest lying on
        # its side, nose LANDED_REST_DEG below horizontal (Flight 2 settled 115-135 deg from up).
        nose = p.angular() @ jnp.array([0.0, 1.0, 0.0])
        horiz = nose.at[2].set(0.0)
        hn = jnp.linalg.norm(horiz)
        horiz = jnp.where(
            hn > 1e-3, horiz / jnp.maximum(hn, 1e-9), jnp.array([1.0, 0.0, 0.0])
        )
        dip = jnp.radians(LANDED_REST_DEG - 90.0)
        rest = horiz * jnp.cos(dip) - jnp.array([0.0, 0.0, jnp.sin(dip)])
        wt = 2 * jnp.pi * 1.0
        topple = V.I_TRANSVERSE * (
            wt**2 * jnp.cross(nose, rest) - 2 * 0.7 * wt * v.angular()
        )
        tq = jnp.where(contact, topple, 0.0)
        return f + el.SpatialForce(linear=lin, torque=tq)

    @el.map
    def sensors(
        t: SimTime, p: el.WorldPos, v: el.WorldVel, a: el.WorldAccel
    ) -> tuple[Gyro, Accel, Pressure, HighG, Phase]:
        q_inv = p.angular().inverse()
        key = jax.random.fold_in(key0, jnp.round(t * SIM_HZ).astype(jnp.uint32))
        kg, ka, kp, kh = jax.random.split(key, 4)

        rate = jnp.degrees(q_inv @ v.angular())
        gyro = rate + gyro_bias + gyro_sigma * jax.random.normal(kg, (3,))

        f_true = q_inv @ (a.linear() - g_vec)  # specific force, board axes
        accel = (
            f_true * (1 + s.accel_scale_err)
            + accel_bias
            + accel_sigma * jax.random.normal(ka, (3,))
        )

        p_mbar, _ = V.isa(V.SITE_ALT_M + p.linear()[2])
        pres = (
            p_mbar
            + s.baro_drift_mbar_per_h * t / 3600
            + BARO_NOISE_MBAR * jax.random.normal(kp, ())
        )
        high_g = jnp.linalg.norm(f_true) / V.G0 + HIGHG_NOISE_G * jax.random.normal(
            kh, ()
        )

        s_ = rail_s(p.linear())
        phase = jnp.where(
            t < t_ign,
            0.0,
            jnp.where(
                s_ < s.rail_length_m,
                1.0,
                jnp.where(t < t_ign + V.CHUTE_DELAY_S, 2.0, 3.0),
            ),
        )
        return (
            jnp.clip(gyro, -GYRO_RANGE_DPS, GYRO_RANGE_DPS),
            jnp.clip(accel, -ACCEL_RANGE_G * V.G0, ACCEL_RANGE_G * V.G0),
            pres,
            high_g,
            phase,
        )

    # ---- World ----
    w = el.World()
    w.spawn(
        [
            el.Body(
                world_pos=el.SpatialTransform(
                    angular=el.Quaternion(q_tab[0]), linear=p_tab[0]
                ),
                inertia=el.SpatialInertia(
                    float(motor.mass[0]),
                    jnp.array([V.I_TRANSVERSE, V.I_ROLL, V.I_TRANSVERSE]),
                ),
            ),
            Sensors(),
        ],
        name="afs",
    )
    effectors = gravity | mount | thrust | aero | ground
    system = (
        clock
        | mass_props
        | el.six_dof(sys=effectors, integrator=el.Integrator.Rk4)
        | sensors
    )
    return w, system


def run(s: Scenario, t_end: float | None = None, show_progress: bool = False):
    """Run headless; returns the history (polars DataFrame) of everything the exporter needs."""
    w, system = build(s)
    ticks = int(round((t_end if t_end is not None else s.t_end) * SIM_HZ))
    ex = w.build(system, simulation_rate=SIM_HZ, max_ticks=ticks)
    ex.run(ticks, show_progress=show_progress)
    return ex.history(
        [
            "afs.sim_time",
            "afs.gyro",
            "afs.accel",
            "afs.pressure",
            "afs.high_g",
            "afs.phase",
            "afs.world_pos",
            "afs.world_vel",
        ]
    )
