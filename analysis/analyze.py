"""
analyze.py -- LiDAR vs. Ultrasonic obstacle-avoidance results.

One independent variable (sensor type), two groups of ~30 runs on one fixed
course. Simple two-group tests, all pre-registered in docs/experiment-design.md 8.

Run on the laptop (no GPU):

    cd analysis
    python -m venv .venv && .venv\\Scripts\\activate        # Windows
    pip install -r requirements.txt
    python analyze.py ../data/runs.csv

    # smoke-test the whole pipeline before real data exists (uses the EXAMPLE
    # rows; every output is stamped SYNTHETIC PREVIEW):
    python analyze.py --demo ../data/runs.csv

    # add a sim-vs-real panel from a simulator eval CSV:
    python analyze.py --sim-baseline ../sim/results/rl_eval.csv ../data/runs.csv

Outputs: printed report, analysis/summary.md, analysis/figures/*.png
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from scipy import stats

ALPHA = 0.05
FIG_DIR = Path(__file__).parent / "figures"
SUMMARY_MD = Path(__file__).parent / "summary.md"

DEMO_BANNER = (
    "> **SYNTHETIC PREVIEW - EXAMPLE DATA, NOT REAL RESULTS.**\n"
    "> Generated with `--demo` from the placeholder rows in `data/runs.csv` to\n"
    "> exercise the pipeline. Delete this file once real runs are scored.\n"
)

# Simulator result, from docs/simulation.md ("Results").
# Deterministic controller, full domain randomisation. Used for the
# sim-vs-real panel when no --sim-baseline CSV is given. `sim/results/` is
# gitignored, so refresh these by regenerating the eval CSV and reading it back.
SIM_BASELINE = {
    "note": "stored simulator results, not a fresh run: deterministic controller, full domain randomisation (docs/simulation.md)",
    "clear_pct": {
        "hero":   {"lidar": 100.0, "ultrasonic": 100.0},  # 60 runs each, 2026-10-04
        "random": {"lidar": 98.5,  "ultrasonic": 99.5},   # 200 runs each, 2026-10-04
    },
}


def md_table(df: pd.DataFrame, index: bool = True) -> str:
    """Minimal Markdown table -- avoids the optional `tabulate` dependency."""
    d = df.reset_index() if index else df.copy()
    cols = [str(c) for c in d.columns]
    rows = [" | ".join(cols), " | ".join("---" for _ in cols)]
    for _, r in d.iterrows():
        rows.append(" | ".join(
            f"{v:.4g}" if isinstance(v, (float, np.floating)) else str(v)
            for v in r))
    return "\n".join(f"| {r} |" for r in rows)


OUTCOMES = {"cleared", "collision", "out_of_bounds", "timeout", "localization_failed",
            "interrupted"}
REQUIRED = ["run_id", "session", "sensor", "outcome", "collision", "min_clearance_cm",
            "reaction_dist_cm", "time_s", "scan_latency_ms", "battery_v_start",
            "robot_mass_g", "notes"]


def _normalise_sensor(col: pd.Series) -> pd.Series:
    """Lower-case, trimmed; the simulator's 'sonar' is the ultrasonic condition."""
    return col.astype(str).str.strip().str.lower().replace({"sonar": "ultrasonic"})


def _with_outcome(df: pd.DataFrame) -> pd.DataFrame:
    """Older simulator CSVs have no outcome column; their notes read 'rl <outcome>'."""
    if "outcome" not in df.columns and "notes" in df.columns:
        notes = df["notes"].fillna("").astype(str).str.strip()
        if len(notes) and notes.str.startswith("rl ").all():
            df = df.assign(outcome=notes.str[3:])
    return df


def load(path: str, demo: bool = False) -> pd.DataFrame:
    if not Path(path).is_file():
        sys.exit(f"No such file: {path}")
    df = _with_outcome(pd.read_csv(path))
    missing = [c for c in REQUIRED if c not in df.columns]
    if missing:
        sys.exit(f"{path} is missing column(s): {', '.join(missing)}. "
                 "Expected the header written by src/robot/run_trial.py.")
    if not demo:
        df = df[df["session"].astype(str).str.strip() != "0"]
        df = df[~df["notes"].fillna("").str.upper().str.contains("EXAMPLE")]
        if df.empty:
            sys.exit("No real data rows yet (only examples / session 0). "
                     "Collect data first, or pass --demo to preview the pipeline.")

    for c in ["lighting_lux", "battery_v_start", "robot_mass_g", "collision",
              "min_clearance_cm", "reaction_dist_cm", "time_s", "scan_latency_ms"]:
        df[c] = pd.to_numeric(df[c], errors="coerce")
    df["sensor"] = _normalise_sensor(df["sensor"])
    df["outcome"] = df["outcome"].fillna("").astype(str).str.strip().str.lower()

    bad = set(df["sensor"].unique()) - {"lidar", "ultrasonic"}
    if bad:
        sys.exit(f"Unexpected sensor labels: {bad}")
    # unscored rows would silently drop out of every test -- refuse instead
    unscored = df[df["collision"].isna() | (df["outcome"] == "")]
    if len(unscored):
        sys.exit("These runs are not scored yet (blank outcome or collision): "
                 f"{unscored['run_id'].tolist()}. Score them from the video first.")
    odd = set(df["outcome"]) - OUTCOMES
    if odd:
        sys.exit(f"Unexpected outcome labels: {odd} (expected one of {sorted(OUTCOMES)})")

    off = df[(df["battery_v_start"] < 7.2) | (df["battery_v_start"] > 8.0)]
    if len(off):
        print(f"WARNING: {len(off)} run(s) outside the 7.2-8.0 V protocol band: "
              f"{off['run_id'].tolist()}\n")
    spread = df.groupby("sensor")["robot_mass_g"].agg(lambda s: s.max() - s.min())
    if (spread > 15).any():
        print(f"WARNING: robot mass varied >15 g within a sensor group:\n{spread}\n")
    return df


def cohen_d(a: np.ndarray, b: np.ndarray) -> float:
    a, b = a[~np.isnan(a)], b[~np.isnan(b)]
    if len(a) < 2 or len(b) < 2:
        return float("nan")
    sp = np.sqrt(((len(a) - 1) * a.var(ddof=1) + (len(b) - 1) * b.var(ddof=1))
                 / (len(a) + len(b) - 2))
    return (a.mean() - b.mean()) / sp if sp > 0 else float("nan")


def rate_diff_ci(k1, n1, k2, n2, conf=0.95):
    """95% CI for p1 - p2 (Newcombe hybrid-score, simple normal approx here)."""
    p1, p2 = k1 / n1, k2 / n2
    se = np.sqrt(p1 * (1 - p1) / n1 + p2 * (1 - p2) / n2)
    z = stats.norm.ppf(1 - (1 - conf) / 2)
    return p1 - p2, p1 - p2 - z * se, p1 - p2 + z * se


def welch_ci(a, b, conf=0.95):
    a, b = a[~np.isnan(a)], b[~np.isnan(b)]
    if len(a) < 2 or len(b) < 2:
        return (float("nan"),) * 3
    diff = a.mean() - b.mean()
    se = np.sqrt(a.var(ddof=1) / len(a) + b.var(ddof=1) / len(b))
    dof = se**4 / ((a.var(ddof=1) / len(a))**2 / (len(a) - 1)
                   + (b.var(ddof=1) / len(b))**2 / (len(b) - 1))
    t = stats.t.ppf(1 - (1 - conf) / 2, dof)
    return diff, diff - t * se, diff + t * se


def continuous_test(df, col, lines, label):
    a = df.loc[df.sensor == "lidar", col].to_numpy(float)
    b = df.loc[df.sensor == "ultrasonic", col].to_numpy(float)
    a, b = a[~np.isnan(a)], b[~np.isnan(b)]
    lines.append(f"\n### {label}  (`{col}`)\n")
    if len(a) < 2 or len(b) < 2:
        lines.append("_Not enough non-blank values yet._\n")
        return
    normal = all(stats.shapiro(x).pvalue > 0.05 for x in (a, b) if len(x) >= 3)
    if normal:
        _, p = stats.ttest_ind(a, b, equal_var=False)
        test = "Welch t-test"
    else:
        _, p = stats.mannwhitneyu(a, b, alternative="two-sided")
        test = "Mann-Whitney U"
    diff, lo, hi = welch_ci(a, b)
    verdict = "REJECT H0" if p < ALPHA else "fail to reject H0"
    lines.append(
        f"| group | n | mean | SD |\n|---|--:|--:|--:|\n"
        f"| LiDAR | {len(a)} | {a.mean():.2f} | {a.std(ddof=1):.2f} |\n"
        f"| Ultrasonic | {len(b)} | {b.mean():.2f} | {b.std(ddof=1):.2f} |\n\n"
        f"{test}: p = {p:.4f} ({verdict} at alpha={ALPHA}); "
        f"mean diff (LiDAR - Ultra) = {diff:.2f} cm, 95% CI [{lo:.2f}, {hi:.2f}], "
        f"Cohen's d = {cohen_d(a, b):.2f}\n")


def _sim_clear_from_csv(path: Path) -> dict:
    """Clear-% per (course, sensor) from a simulator eval CSV.

    `cleared` is taken from the `notes` column (`rl cleared` / `rl collision` /
    `rl timeout` / `rl out_of_bounds`); `session` maps `rl_hero`->hero etc. Only
    hero/random are deploy conditions. If the CSV mixes eval configs the numbers
    will not match the published frozen result -- regenerate a clean eval first.
    """
    d = _with_outcome(pd.read_csv(path))
    d["course"] = d["session"].astype(str).str.replace("rl_", "", regex=False)
    d["sensor"] = _normalise_sensor(d["sensor"])
    d["cleared"] = d["outcome"].fillna("").astype(str).str.strip().str.lower() == "cleared"
    out = {}
    for course in ("hero", "random"):
        sub = d[d["course"] == course]
        if sub.empty:
            continue
        out[course] = {
            s: 100.0 * g["cleared"].mean()
            for s, g in sub.groupby("sensor") if s in ("lidar", "ultrasonic")
        }
    return out


def sim_baseline_block(df: pd.DataFrame, sim_path: str | None, lines: list) -> None:
    """Append a sim-vs-real panel: simulated clear-% next to the real clear-%."""
    if sim_path:
        p = Path(sim_path)
        if not p.exists():
            print(f"--sim-baseline: {p} not found; skipping the sim-vs-real panel\n")
            return
        sim = _sim_clear_from_csv(p)
        src = f"`{p.name}`"
    else:
        sim = SIM_BASELINE["clear_pct"]
        src = SIM_BASELINE["note"]

    real = {s: 100.0 * (g["outcome"] == "cleared").mean()
            for s, g in df.groupby("sensor")}

    lines.append("\n## Sim vs. real\n")
    lines.append(f"_Simulated: {src}. Real: this run. Clear-% on both sides = runs that "
                 "held the goal disc (outcome `cleared`)._\n")
    lines.append(
        "| sensor | sim `hero` clear-% | sim `random` clear-% | real clear-% |\n"
        "|---|--:|--:|--:|")
    for s in ("lidar", "ultrasonic"):
        hero = sim.get("hero", {}).get(s)
        rand = sim.get("random", {}).get(s)
        r = real.get(s)
        lines.append(
            f"| {s} | {hero:.1f} | {rand:.1f} | {r:.1f} |"
            if None not in (hero, rand, r) else
            f"| {s} | {hero if hero is None else f'{hero:.1f}'} | "
            f"{rand if rand is None else f'{rand:.1f}'} | "
            f"{r if r is None else f'{r:.1f}'} |")
    lines.append("")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv", nargs="?", default="../data/runs.csv",
                    help="runs CSV (default ../data/runs.csv)")
    ap.add_argument("--demo", action="store_true",
                    help="run on the EXAMPLE rows; stamp every output SYNTHETIC PREVIEW")
    ap.add_argument("--sim-baseline", metavar="CSV", default=None,
                    help="simulator eval CSV for the sim-vs-real panel "
                         "(else the published numbers baked into this script)")
    args = ap.parse_args()

    df = load(args.csv, demo=args.demo)
    n = df.groupby("sensor").size().to_dict()
    lines = ["# Results summary\n"]
    if args.demo:
        lines.append(DEMO_BANNER)
    lines.append(f"_n = {len(df)} runs - {n}_\n")

    # ---- H1: collisions --------------------------------------------------- #
    lines.append("## H1 - does sensor type change whether the robot hits something?\n")
    tbl = pd.crosstab(df["sensor"], df["collision"]).reindex(
        index=["lidar", "ultrasonic"], columns=[0, 1], fill_value=0)
    tbl.columns = ["clean(0)", "collision(1)"]
    lines.append(md_table(tbl) + "\n")
    n1 = int(tbl.loc["lidar"].sum()); k1 = int(tbl.loc["lidar", "collision(1)"])
    n2 = int(tbl.loc["ultrasonic"].sum()); k2 = int(tbl.loc["ultrasonic", "collision(1)"])
    if min(n1, n2) > 0 and (tbl.values.sum(axis=0) == 0).any():
        # every run in both groups ended the same way (typically: no collisions at all);
        # the rates are identical and there is nothing for a test of independence to test
        lines.append(
            f"\nLiDAR collision rate {k1}/{n1} = {k1/n1:.0%}  ·  "
            f"Ultrasonic {k2}/{n2} = {k2/n2:.0%}\n\n"
            "Every run in both groups has the same collision value, so the rates are "
            "identical and the chi-square / Fisher tests do not apply (fail to reject H0).\n")
    elif min(n1, n2) > 0:
        chi2, p_chi, _, _ = stats.chi2_contingency(tbl.values, correction=True)
        _, p_fish = stats.fisher_exact(tbl.values)
        v = np.sqrt(chi2 / tbl.values.sum())
        d, lo, hi = rate_diff_ci(k1, n1, k2, n2)
        verdict = "REJECT H0" if p_chi < ALPHA else "fail to reject H0"
        lines.append(
            f"\nLiDAR collision rate {k1}/{n1} = {k1/n1:.0%}  ·  "
            f"Ultrasonic {k2}/{n2} = {k2/n2:.0%}\n\n"
            f"chi2 (Yates) p = {p_chi:.4f}  ·  Fisher exact p = {p_fish:.4f}  ·  "
            f"Cramer's V = {v:.2f}  ->  {verdict} at alpha={ALPHA}\n\n"
            f"rate difference (Ultra - LiDAR) = {-d:.0%}, 95% CI "
            f"[{-hi:.0%}, {-lo:.0%}]\n")
    else:
        lines.append("_Need runs for both sensors._\n")

    # ---- H2: clearance & reaction distance ------------------------------- #
    lines.append("\n## H2 - clearance and reaction distance\n")
    continuous_test(df, "min_clearance_cm", lines, "Minimum clearance")
    continuous_test(df, "reaction_dist_cm", lines, "Reaction distance to the first cone")

    # ---- sim vs. real -------------------------------------------------- #
    try:
        sim_baseline_block(df, args.sim_baseline, lines)
    except Exception as e:  # noqa: BLE001
        print(f"sim-vs-real panel skipped: {e}")

    # ---- diagnostics --------------------------------------------------- #
    lines.append("\n## Diagnostics\n")
    diag = df.groupby("sensor")[["scan_latency_ms", "time_s", "battery_v_start",
                                 "robot_mass_g"]].agg(["mean", "std"]).round(2)
    diag.columns = [f"{a}_{b}" for a, b in diag.columns]
    lines.append(md_table(diag) + "\n")

    report = "\n".join(lines)
    try:
        print(report)
    except UnicodeEncodeError:  # narrow console codepage (e.g. Windows cp1252)
        print(report.encode("ascii", "replace").decode("ascii"))
    SUMMARY_MD.write_text(report, encoding="utf-8")
    print(f"\nwrote {SUMMARY_MD}")

    try:
        make_figures(df, demo=args.demo)
    except Exception as e:  # noqa: BLE001
        print(f"figure step skipped: {e}")


def make_figures(df: pd.DataFrame, demo: bool = False) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    suffix = "  [SYNTHETIC PREVIEW]" if demo else ""

    FIG_DIR.mkdir(exist_ok=True)
    order = ["lidar", "ultrasonic"]
    colors = ["#2b6cb0", "#dd6b20"]

    # collision rate
    rates = [df[df.sensor == s]["collision"].mean() for s in order]
    fig, ax = plt.subplots(figsize=(4.5, 4))
    ax.bar(order, rates, color=colors)
    ax.set_ylim(0, 1); ax.set_ylabel("collision rate")
    ax.set_title("Collision rate on the fixed course" + suffix)
    for i, r in enumerate(rates):
        ax.text(i, r + 0.02, f"{r:.0%}", ha="center")
    fig.tight_layout(); fig.savefig(FIG_DIR / "collision_rate.png", dpi=150); plt.close(fig)

    # clearance box + strip
    fig, ax = plt.subplots(figsize=(5, 4))
    data = [df[df.sensor == s]["min_clearance_cm"].dropna() for s in order]
    ax.boxplot(data, tick_labels=order, showmeans=True)
    for i, d in enumerate(data, 1):
        ax.scatter(np.random.normal(i, 0.05, len(d)), d, alpha=0.5, s=18,
                   color=colors[i - 1])
    ax.set_ylabel("min clearance (cm)")
    ax.set_title("Minimum clearance to any obstacle" + suffix)
    fig.tight_layout(); fig.savefig(FIG_DIR / "clearance.png", dpi=150); plt.close(fig)

    print(f"figures written to {FIG_DIR}")


if __name__ == "__main__":
    main()
