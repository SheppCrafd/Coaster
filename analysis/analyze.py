"""
analyze.py — LiDAR vs. Ultrasonic obstacle-avoidance results.

Runs on the laptop (no GPU needed):

    cd analysis
    python -m venv .venv && .venv\\Scripts\\activate      # Windows
    pip install -r requirements.txt
    python analyze.py ../data/runs.csv

Outputs:
    - printed summary + statistical tests
    - analysis/summary.md
    - analysis/figures/*.png

The tests here are the ones pre-registered in docs/experiment-design.md §8.
Nothing about the analysis should be changed after data collection starts.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pandas as pd
from scipy import stats

ALPHA = 0.05
ALPHA_BONF = 0.01  # 0.05 / 5 obstacle types

FIG_DIR = Path(__file__).parent / "figures"
SUMMARY_MD = Path(__file__).parent / "summary.md"


# --------------------------------------------------------------------------- #
# load & clean
# --------------------------------------------------------------------------- #
def load(path: str) -> pd.DataFrame:
    df = pd.read_csv(path)
    # drop template/pilot rows
    df = df[df["session"].astype(str).str.strip() != "0"]
    df = df[~df["notes"].fillna("").str.upper().str.contains("EXAMPLE")]
    if df.empty:
        sys.exit("No real data rows found (only examples / session 0). "
                 "Collect data first, then re-run.")

    num = ["obstacle_type", "lighting_lux", "battery_v_start", "collision",
           "min_clearance_cm", "reaction_dist_cm", "time_s", "scan_latency_ms"]
    for c in num:
        df[c] = pd.to_numeric(df[c], errors="coerce")

    df["sensor"] = df["sensor"].str.strip().str.lower()
    bad = set(df["sensor"].unique()) - {"lidar", "ultrasonic"}
    if bad:
        sys.exit(f"Unexpected sensor labels: {bad}")

    # data-quality guardrails from the protocol
    off_band = df[(df["battery_v_start"] < 7.2) | (df["battery_v_start"] > 8.0)]
    if len(off_band):
        print(f"WARNING: {len(off_band)} run(s) outside the 7.2-8.0 V battery "
              f"band — these violate the protocol:\n{off_band['run_id'].tolist()}\n")
    return df


# --------------------------------------------------------------------------- #
# helpers
# --------------------------------------------------------------------------- #
def cohen_d(a: np.ndarray, b: np.ndarray) -> float:
    a, b = a[~np.isnan(a)], b[~np.isnan(b)]
    if len(a) < 2 or len(b) < 2:
        return np.nan
    na, nb = len(a), len(b)
    sp = np.sqrt(((na - 1) * a.var(ddof=1) + (nb - 1) * b.var(ddof=1)) / (na + nb - 2))
    return (a.mean() - b.mean()) / sp if sp > 0 else np.nan


def cramers_v(chi2: float, n: int, table_shape: tuple[int, int]) -> float:
    k = min(table_shape) - 1
    return np.sqrt(chi2 / (n * k)) if n and k else np.nan


def welch_ci(a: np.ndarray, b: np.ndarray, conf: float = 0.95):
    a, b = a[~np.isnan(a)], b[~np.isnan(b)]
    if len(a) < 2 or len(b) < 2:
        return np.nan, np.nan, np.nan
    diff = a.mean() - b.mean()
    se = np.sqrt(a.var(ddof=1) / len(a) + b.var(ddof=1) / len(b))
    dof = se**4 / ((a.var(ddof=1) / len(a))**2 / (len(a) - 1)
                   + (b.var(ddof=1) / len(b))**2 / (len(b) - 1))
    t = stats.t.ppf(1 - (1 - conf) / 2, dof)
    return diff, diff - t * se, diff + t * se


# --------------------------------------------------------------------------- #
# summaries
# --------------------------------------------------------------------------- #
def descriptive(df: pd.DataFrame) -> pd.DataFrame:
    g = df.groupby(["obstacle_type", "sensor"])
    out = g.agg(
        n=("collision", "size"),
        collisions=("collision", "sum"),
        collision_rate=("collision", "mean"),
        clearance_mean=("min_clearance_cm", "mean"),
        clearance_sd=("min_clearance_cm", "std"),
        reaction_mean=("reaction_dist_cm", "mean"),
        reaction_sd=("reaction_dist_cm", "std"),
        latency_mean=("scan_latency_ms", "mean"),
    ).round(2)
    return out


# --------------------------------------------------------------------------- #
# inferential tests (pre-registered)
# --------------------------------------------------------------------------- #
def overall_collision_chi2(df: pd.DataFrame, lines: list[str]) -> None:
    tbl = pd.crosstab(df["sensor"], df["collision"])
    lines.append("### Overall: sensor x collision (2x2)\n")
    lines.append(tbl.to_markdown() + "\n")
    if tbl.shape == (2, 2) and (tbl.values.sum(axis=1) > 0).all():
        chi2, p, dofree, _ = stats.chi2_contingency(tbl, correction=True)
        v = cramers_v(chi2, tbl.values.sum(), tbl.shape)
        verdict = "REJECT H0" if p < ALPHA else "fail to reject H0"
        lines.append(f"chi2 = {chi2:.3f}, df = {dofree}, p = {p:.4f}, "
                     f"Cramer's V = {v:.3f}  ->  {verdict} at alpha={ALPHA}\n")
    else:
        lines.append("_Not enough spread (a row/column is all zeros) — "
                     "need more runs or more collisions to test._\n")


def per_obstacle_collisions(df: pd.DataFrame, lines: list[str]) -> None:
    lines.append("### Per obstacle type: collisions (Fisher's exact, 2x2)\n")
    rows = []
    for ot, sub in df.groupby("obstacle_type"):
        piv = pd.crosstab(sub["sensor"], sub["collision"])
        for s in ("lidar", "ultrasonic"):
            if s not in piv.index:
                piv.loc[s] = [0, 0]
        for c in (0, 1):
            if c not in piv.columns:
                piv[c] = 0
        piv = piv.loc[["lidar", "ultrasonic"], [0, 1]]
        table = piv.values
        try:
            oddsr, p = stats.fisher_exact(table, alternative="two-sided")
        except ValueError:
            oddsr, p = np.nan, np.nan
        rows.append({
            "obstacle": int(ot),
            "lidar_coll": int(table[0, 1]), "lidar_n": int(table[0].sum()),
            "ultra_coll": int(table[1, 1]), "ultra_n": int(table[1].sum()),
            "odds_ratio": round(oddsr, 3) if oddsr == oddsr else "NA",
            "p": round(p, 4) if p == p else "NA",
            "sig_.05": "*" if (p == p and p < ALPHA) else "",
            "sig_.01": "**" if (p == p and p < ALPHA_BONF) else "",
        })
    lines.append(pd.DataFrame(rows).to_markdown(index=False) + "\n")


def per_obstacle_clearance(df: pd.DataFrame, lines: list[str]) -> None:
    lines.append("### Per obstacle type: minimum clearance (cm)\n")
    rows = []
    for ot, sub in df.groupby("obstacle_type"):
        a = sub.loc[sub.sensor == "lidar", "min_clearance_cm"].to_numpy(float)
        b = sub.loc[sub.sensor == "ultrasonic", "min_clearance_cm"].to_numpy(float)
        a, b = a[~np.isnan(a)], b[~np.isnan(b)]
        if len(a) < 2 or len(b) < 2:
            rows.append({"obstacle": int(ot), "note": "n<2 in a group"})
            continue
        # normality check -> pick the test
        normal = True
        for x in (a, b):
            if len(x) >= 3:
                normal &= stats.shapiro(x).pvalue > 0.05
        if normal:
            tstat, p = stats.ttest_ind(a, b, equal_var=False)
            test = "Welch t"
        else:
            tstat, p = stats.mannwhitneyu(a, b, alternative="two-sided")
            test = "Mann-Whitney U"
        diff, lo, hi = welch_ci(a, b)
        rows.append({
            "obstacle": int(ot), "test": test,
            "lidar_mean": round(a.mean(), 2), "ultra_mean": round(b.mean(), 2),
            "mean_diff": round(diff, 2),
            "95%CI": f"[{lo:.1f}, {hi:.1f}]",
            "cohen_d": round(cohen_d(a, b), 2),
            "p": round(p, 4), "sig_.05": "*" if p < ALPHA else "",
        })
    lines.append(pd.DataFrame(rows).to_markdown(index=False) + "\n")


def two_way_anova(df: pd.DataFrame, lines: list[str]) -> None:
    lines.append("### Two-way ANOVA: clearance ~ sensor * obstacle_type (H2 interaction)\n")
    d = df.dropna(subset=["min_clearance_cm"]).copy()
    if d["obstacle_type"].nunique() < 2 or d["sensor"].nunique() < 2:
        lines.append("_Need >=2 obstacle types and both sensors._\n")
        return
    try:
        import statsmodels.formula.api as smf
        from statsmodels.stats.anova import anova_lm
        d["obstacle_type"] = d["obstacle_type"].astype("category")
        model = smf.ols("min_clearance_cm ~ C(sensor) * C(obstacle_type)", data=d).fit()
        tbl = anova_lm(model, typ=2).round(4)
        lines.append(tbl.to_markdown() + "\n")
        inter = tbl.loc["C(sensor):C(obstacle_type)", "PR(>F)"]
        verdict = ("interaction is significant — the sensor gap DOES depend on "
                   "obstacle type (supports H2)") if inter < ALPHA else \
                  "no significant interaction detected"
        lines.append(f"Interaction p = {inter:.4f}  ->  {verdict}\n")
    except Exception as e:  # noqa: BLE001
        lines.append(f"_ANOVA skipped: {e}_\n")


# --------------------------------------------------------------------------- #
# figures
# --------------------------------------------------------------------------- #
def figures(df: pd.DataFrame) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    FIG_DIR.mkdir(exist_ok=True)
    obstacles = sorted(df["obstacle_type"].dropna().unique())
    x = np.arange(len(obstacles))
    w = 0.38
    colors = {"lidar": "#2b6cb0", "ultrasonic": "#dd6b20"}

    # 1. collision rate
    fig, ax = plt.subplots(figsize=(7, 4))
    for i, s in enumerate(("lidar", "ultrasonic")):
        rates = [df[(df.obstacle_type == o) & (df.sensor == s)]["collision"].mean()
                 for o in obstacles]
        ax.bar(x + (i - 0.5) * w, rates, w, label=s, color=colors[s])
    ax.set_xticks(x); ax.set_xticklabels([f"#{int(o)}" for o in obstacles])
    ax.set_ylabel("collision rate"); ax.set_ylim(0, 1)
    ax.set_title("Collision rate by obstacle type"); ax.legend()
    fig.tight_layout(); fig.savefig(FIG_DIR / "collision_rate.png", dpi=150)
    plt.close(fig)

    # 2. mean clearance +/- SD
    fig, ax = plt.subplots(figsize=(7, 4))
    for i, s in enumerate(("lidar", "ultrasonic")):
        means, sds = [], []
        for o in obstacles:
            v = df[(df.obstacle_type == o) & (df.sensor == s)]["min_clearance_cm"]
            means.append(v.mean()); sds.append(v.std())
        ax.bar(x + (i - 0.5) * w, means, w, yerr=sds, capsize=3,
               label=s, color=colors[s])
    ax.set_xticks(x); ax.set_xticklabels([f"#{int(o)}" for o in obstacles])
    ax.set_ylabel("min clearance (cm)")
    ax.set_title("Minimum clearance by obstacle type (mean +/- SD)"); ax.legend()
    fig.tight_layout(); fig.savefig(FIG_DIR / "clearance.png", dpi=150)
    plt.close(fig)

    # 3. interaction plot
    fig, ax = plt.subplots(figsize=(7, 4))
    for s in ("lidar", "ultrasonic"):
        means = [df[(df.obstacle_type == o) & (df.sensor == s)]["min_clearance_cm"].mean()
                 for o in obstacles]
        ax.plot(x, means, "o-", label=s, color=colors[s])
    ax.set_xticks(x); ax.set_xticklabels([f"#{int(o)}" for o in obstacles])
    ax.set_ylabel("mean min clearance (cm)")
    ax.set_title("Sensor x obstacle interaction"); ax.legend()
    fig.tight_layout(); fig.savefig(FIG_DIR / "interaction.png", dpi=150)
    plt.close(fig)

    print(f"figures written to {FIG_DIR}")


# --------------------------------------------------------------------------- #
def main() -> None:
    path = sys.argv[1] if len(sys.argv) > 1 else "../data/runs.csv"
    df = load(path)

    lines: list[str] = ["# Results summary\n",
                        f"_n = {len(df)} runs, "
                        f"{df['sensor'].value_counts().to_dict()}_\n"]

    lines.append("## Descriptive statistics\n")
    lines.append(descriptive(df).to_markdown() + "\n")

    lines.append("## Pre-registered tests\n")
    overall_collision_chi2(df, lines)
    per_obstacle_collisions(df, lines)
    per_obstacle_clearance(df, lines)
    two_way_anova(df, lines)

    lines.append("## Scan latency (diagnostic)\n")
    lat = df.groupby("sensor")["scan_latency_ms"].agg(["mean", "std", "count"]).round(1)
    lines.append(lat.to_markdown() + "\n")

    report = "\n".join(lines)
    print(report)
    SUMMARY_MD.write_text(report, encoding="utf-8")
    print(f"\nwrote {SUMMARY_MD}")

    try:
        figures(df)
    except Exception as e:  # noqa: BLE001
        print(f"figure step skipped: {e}")


if __name__ == "__main__":
    main()
