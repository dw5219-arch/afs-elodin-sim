"""Monte Carlo: many random pad scenarios through both firmware builds.

    uv run python -m afs_sim.montecarlo -n 50            # 50 runs, 6 in parallel
    uv run python -m afs_sim.montecarlo -n 200 --workers 8
    uv run python -m afs_sim.montecarlo -n 150 --start 50                  # runs 50-199
    uv run python -m afs_sim.montecarlo --summarize results/*.csv          # combine batches

Each run draws the handling on the pad (sway, twists about the long axis at random times and rates,
lay-downs, knocks), the rail, the shake, the sensor errors and the wait before ignition. Run i always
draws the same scenario for a given --seed, so batches can be split (--start) and combined. Writes
out/mc/results_<first>-<last>.csv (one row per run and firmware). Sensor logs are kept only for runs
that failed.

A run passes if the firmware detects POWERED_ASCENT -> CRUISING -> DESCENT in that order, launch within
0.5 s after ignition (never before it), and DESCENT within 3 s of the true apogee. LANDED is reported
separately: the sim's touchdown (impact, toppling over) is not checked against real landings well
enough to judge the firmware by it.
"""

from __future__ import annotations

import argparse
import math
import os
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np
import polars as pl

from .run import EXPECTED
from .scenario import Bump, LayDown, Scenario, Twist, Wobble, flight1

ALIGN_END_S = (
    5.5  # the flown firmware learns gyro bias during the first ~5 s after power-up
)


def sample(i: int, base_seed: int = 0) -> Scenario:
    rng = np.random.default_rng([base_seed, i])
    t_ign = float(rng.uniform(120, 900))
    ev: list = []

    if rng.random() < 0.6:  # carried / held at power-up
        ev.append(
            Wobble(0.0, float(rng.uniform(3, 20)), amp_deg=float(rng.uniform(0.3, 3.0)))
        )
    for _ in range(
        rng.poisson(1.5)
    ):  # turning it about its axis (rail buttons, nose cone...)
        t0 = float(rng.uniform(0, 18))
        ev.append(
            Twist(
                t0,
                t0 + float(rng.uniform(0.5, 3.0)),
                rate_dps=float(rng.uniform(-35, 35)),
            )
        )
    if rng.random() < 0.3:  # laid down for a while
        t0 = float(rng.uniform(10, 60))
        t1 = min(t0 + float(rng.uniform(10, 60)), t_ign - 30)
        if t1 > t0 + 5:
            ev.append(LayDown(t0, t1, angle_deg=float(rng.uniform(60, 90))))
    for _ in range(rng.poisson(5)):  # knocks while waiting
        ev.append(
            Bump(
                float(rng.uniform(20, t_ign - 20)), amp_deg=float(rng.uniform(0.3, 2.5))
            )
        )

    shake = float(np.exp(rng.uniform(np.log(0.5), np.log(3.0))))  # x Flight 1's shake
    base = flight1()
    return Scenario(
        name=f"run_{i:04d}",
        t_ignition=t_ign,
        events=tuple(ev),
        rail_tilt_deg=float(rng.uniform(0, 6)),
        rail_azimuth_deg=float(rng.uniform(0, 360)),
        board_roll_deg=float(rng.uniform(0, 360)),
        shake_deg=base.shake_deg * shake,
        shake_m=base.shake_m * shake,
        gyro_bias_dps=tuple(np.add(base.gyro_bias_dps, rng.normal(0, 0.1, 3)).tolist()),
        accel_bias_mps2=tuple(rng.normal(0, 0.03, 3).tolist()),
        accel_scale_err=float(rng.normal(-0.0047, 0.002)),
        baro_drift_mbar_per_h=float(rng.uniform(-1, 1)),
        seed=int(rng.integers(2**31)),
        tags={"shake_x": shake},
    )


def twist_in_alignment(s: Scenario) -> float:
    """Largest |twist rate| [dps] that overlaps the alignment window (0 if none)."""
    rates = [
        abs(e.rate_dps) for e in s.events if isinstance(e, Twist) and e.t0 < ALIGN_END_S
    ]
    return max(rates, default=0.0)


def judge(d, s: Scenario, truth) -> str:
    """'' if the detection is right, else what went wrong."""
    launch, descent = d.at("POWERED_ASCENT"), d.at("DESCENT")
    if launch is None:
        return "no launch"
    if launch[0] < s.t_ignition:
        return f"launch {s.t_ignition - launch[0]:.1f} s early"
    if launch[0] > s.t_ignition + 0.5:
        return f"launch {launch[0] - s.t_ignition:.2f} s late"
    if d.sequence[:3] != EXPECTED[:3]:
        return "states " + ">".join(x[:4] for x in d.sequence)
    if abs(descent[0] - truth.apogee_t) > 3.0:
        return f"apogee off by {descent[0] - truth.apogee_t:+.1f} s"
    return ""


def one_run(i: int, base_seed: int, firmware: list[str], out: str) -> list[dict]:
    from .run import detect, simulate

    s = sample(i, base_seed)
    t0 = time.time()
    csv, truth = simulate(s, Path(out), verbose=False)
    rows, keep = [], False
    for fw in firmware:
        d = detect(fw, csv)
        why = judge(d, s, truth)
        keep |= bool(why)
        launch, descent = d.at("POWERED_ASCENT"), d.at("DESCENT")
        rows.append(
            {
                "run": i,
                "firmware": fw,
                "ok": not why,
                "failure": why,
                "landed": "LANDED" in d.sequence,
                "states": ">".join(d.sequence),
                "launch_dt_s": launch[0] - s.t_ignition if launch else None,
                "launch_vs_mps": launch[3] if launch else None,
                "descent_alt_m": descent[2] if descent else None,
                "true_apogee_m": truth.apogee_m,
                "pad_wait_s": s.t_ignition,
                "twist_in_align_dps": twist_in_alignment(s),
                "n_twists": sum(isinstance(e, Twist) for e in s.events),
                "laid_down": any(isinstance(e, LayDown) for e in s.events),
                "n_bumps": sum(isinstance(e, Bump) for e in s.events),
                "rail_tilt_deg": s.rail_tilt_deg,
                "shake_x": s.tags["shake_x"],
                "wall_s": time.time() - t0,
            }
        )
    if not keep:  # passing runs: drop the big CSVs
        for f in Path(out).glob(f"{s.name}*.csv"):
            f.unlink()
    return rows


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    if n == 0:
        return 0.0, 1.0
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return max(0.0, c - h), min(1.0, c + h)


def summarize(df: pl.DataFrame) -> None:
    print()
    for fw in df["firmware"].unique(maintain_order=True):
        d = df.filter(pl.col("firmware") == fw)
        n, fails = len(d), int((~d["ok"]).sum())
        lo, hi = wilson(fails, n)
        print(
            f"{fw:8s} failed {fails}/{n} runs ({100 * fails / n:.0f}%, 95% CI {100 * lo:.0f}-{100 * hi:.0f}%)"
        )
        for why, cnt in (
            d.filter(~pl.col("ok"))
            .group_by("failure")
            .len()
            .sort("len", descending=True)
            .iter_rows()
        ):
            print(f"           {cnt:3d} x {why}")
        tw = d["twist_in_align_dps"] > 3
        for label, m in (("twisted >3 dps during alignment", tw), ("not", ~tw)):
            sub = d.filter(m)
            if len(sub):
                print(
                    f"           {label:32s}: {int((~sub['ok']).sum())}/{len(sub)} failed"
                )
        landed = int(d["landed"].sum())
        print(
            f"           LANDED detected in {landed}/{n} (not part of pass/fail, see module doc)"
        )
        ok = d.filter(pl.col("ok"))
        if len(ok):
            print(
                f"           passing runs: launch +{ok['launch_dt_s'].median():.3f} s (max {ok['launch_dt_s'].max():.3f}), "
                f"apogee error {(ok['descent_alt_m'] - ok['true_apogee_m']).abs().max():.1f} m max"
            )


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("-n", type=int, default=50)
    ap.add_argument("--start", type=int, default=0, help="first run number")
    ap.add_argument(
        "--summarize",
        nargs="+",
        metavar="CSV",
        help="only combine and summarize results",
    )
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--firmware", nargs="+", default=["4af4ae6", "master"])
    args = ap.parse_args()

    if args.summarize:
        df = pl.concat([pl.read_csv(f) for f in args.summarize]).unique(
            ["run", "firmware"]
        )
        df = df.sort(["run", "firmware"])
        print(f"{df['run'].n_unique()} runs (runs {df['run'].min()}-{df['run'].max()})")
        summarize(df)
        return

    from .run import OUT, navsim

    out = OUT / "mc"
    out.mkdir(parents=True, exist_ok=True)
    for fw in args.firmware:
        navsim(fw)  # build before the workers start

    t0, rows = time.time(), []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futs = [
            pool.submit(one_run, i, args.seed, args.firmware, str(out))
            for i in range(args.start, args.start + args.n)
        ]
        for k, f in enumerate(as_completed(futs), 1):
            r = f.result()
            rows += r
            marks = " ".join(
                f"{x['firmware']}:{'ok' if x['ok'] else 'FAIL (' + x['failure'] + ')'}"
                for x in r
            )
            print(
                f"[{k:3d}/{args.n} {time.time() - t0:5.0f} s] run {r[0]['run']:4d} wait {r[0]['pad_wait_s']:4.0f} s  {marks}",
                flush=True,
            )

    df = pl.DataFrame(rows).sort(["run", "firmware"])
    path = out / f"results_{args.start:04d}-{args.start + args.n - 1:04d}.csv"
    df.write_csv(path, float_precision=4)
    print(f"\n{args.n} runs in {time.time() - t0:.0f} s -> {path}")
    summarize(df)


if __name__ == "__main__":
    os.environ.setdefault("PYTHONWARNINGS", "ignore")
    main()
