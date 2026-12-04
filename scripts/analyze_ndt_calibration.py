"""Analyze successful NDT distance samples and estimate a linear calibration curve."""
from pathlib import Path
import re
import statistics
from collections import defaultdict


ROOT = Path(__file__).resolve().parents[1]
MEASUREMENTS = ROOT / "Messungen"
DISTANCE_PATTERN = re.compile(r"\bdistance=(\d+) mm\b")
REFERENCE_PATTERN = re.compile(r"(\d+)cm")


def reference_cm(path: Path) -> int | None:
    match = REFERENCE_PATTERN.search(str(path))
    return int(match.group(1)) if match else None


def median_iqr_filtered(values: list[int]) -> list[int]:
    if len(values) < 4:
        return values
    values = sorted(values)
    q1 = statistics.median(values[:len(values) // 2])
    q2 = statistics.median(values[(len(values) + 1) // 2:])
    iqr = q2 - q1
    if iqr == 0:
        iqr = max(100, statistics.median(values) * 0.10)
    lower = q1 - 1.5 * iqr
    upper = q2 + 1.5 * iqr
    return [value for value in values if lower <= value <= upper]


def largest_consistent_cluster(run_medians: list[float]) -> list[float]:
    """Keep the densest run cluster and reject independent outlier runs."""
    if len(run_medians) < 2:
        return run_medians
    best = []
    for seed in run_medians:
        cluster = [
            value for value in run_medians
            if abs(value - seed) <= max(300.0, abs(seed) * 0.15)
        ]
        if len(cluster) > len(best):
            best = cluster
        elif len(cluster) == len(best) and len(cluster) >= 2:
            best = cluster if statistics.median(cluster) < statistics.median(best) else best
    return best


def main() -> None:
    samples = defaultdict(list)
    run_samples = defaultdict(list)
    for path in MEASUREMENTS.rglob("*.txt"):
        cm = reference_cm(path)
        if cm is None:
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        raw_values = [int(raw) for raw in DISTANCE_PATTERN.findall(text)]
        filtered = median_iqr_filtered(
            [value for value in raw_values if 0 < value <= 20000]
        )
        if filtered:
            run_samples[cm].append(filtered)

        for raw in raw_values:
            value = int(raw)
            if 0 < value <= 20000:
                samples[cm].append(value)

    if len(samples) < 2:
        raise SystemExit("Need at least two reference distances")

    usable = {}
    for cm in sorted(samples):
        run_medians = [statistics.median(values) for values in run_samples[cm]]
        cluster = largest_consistent_cluster(run_medians)
        if len(cluster) < 2:
            print(f"{cm:3d} cm: rejected (no consistent pair of runs)")
            continue
        pooled = []
        for values, median in zip(run_samples[cm], run_medians):
            if median in cluster:
                pooled.extend(values)
        if len(pooled) < 20:
            continue
        median = statistics.median(pooled)
        usable[cm] = median
        print(f"{cm:3d} cm: usable median={median:.0f} mm, "
              f"runs={len(cluster)}, filtered_samples={len(pooled)}")

    if not usable:
        raise SystemExit("No usable reference clusters")

    print("\nPiecewise calibration points:")
    for cm in sorted(usable):
        print(f"  {{{usable[cm]:.0f}f, {cm * 10}f}},")


if __name__ == "__main__":
    main()
