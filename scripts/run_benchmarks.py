#!/usr/bin/env python3
"""Multi-scenario benchmark runner & matplotlib chart generator for I2SE Ex3."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.allocators import AllocatorFactory
from src.core import SimulationConfig
from src.generator import RequestGenerator
from src.simulator import Simulator

SCENARIOS = [
    ("morning_up_peak", "Morning Up-Peak"),
    ("evening_down_peak", "Evening Down-Peak"),
    ("mixed_interfloor", "Mixed Inter-Floor"),
    ("stress_test", "Skyscraper Stress Test"),
]

ALLOCATORS = [
    ("fcfs", "FCFS", "#64748b"),
    ("nearest", "NearestCar", "#ef4444"),
    ("scan_look", "ScanLook", "#f59e0b"),
    ("smart", "SmartDD-MCT", "#0ea5e9"),
]

IMAGES_DIR = ROOT / "docs" / "images"
RESULTS_JSON = ROOT / "docs" / "benchmark_results.json"


def _apply_style() -> None:
    plt.rcParams.update(
        {
            "figure.facecolor": "#ffffff",
            "axes.facecolor": "#f8fafc",
            "axes.edgecolor": "#cbd5e1",
            "axes.grid": True,
            "grid.color": "#e2e8f0",
            "grid.linestyle": "--",
            "grid.alpha": 0.8,
            "font.size": 10.5,
            "axes.titlesize": 12.5,
            "axes.titleweight": "bold",
            "axes.labelsize": 10.5,
            "legend.frameon": True,
            "legend.facecolor": "#ffffff",
            "legend.edgecolor": "#cbd5e1",
        }
    )


def run_all_benchmarks() -> dict:
    """Execute all allocators across all 4 benchmark scenarios and produce charts."""
    IMAGES_DIR.mkdir(parents=True, exist_ok=True)
    _apply_style()

    all_results: dict = {}
    wait_distributions: dict[str, dict[str, list[float]]] = {}

    for scen_key, scen_label in SCENARIOS:
        cfg_path = ROOT / "config" / f"{scen_key}.json"
        cfg = SimulationConfig.from_json(cfg_path)
        calls = RequestGenerator(cfg).generate()

        all_results[scen_key] = {
            "label": scen_label,
            "num_requests": len(calls),
            "building": cfg.building.name,
            "floors": f"{cfg.building.min_floor}..{cfg.building.max_floor}",
            "num_elevators": len(cfg.elevators),
            "allocators": {},
        }
        wait_distributions[scen_key] = {}

        print(f"\n[benchmark] Scenario: {scen_label} ({len(calls)} calls)")
        for alg_key, alg_label, _ in ALLOCATORS:
            alloc = AllocatorFactory.create(alg_key, config=cfg)
            sim = Simulator(config=cfg, allocator=alloc, dt=0.1)
            sim.load_requests(calls)
            res = sim.run()
            m = res.metrics

            all_results[scen_key]["allocators"][alg_key] = m.to_dict()
            wait_distributions[scen_key][alg_key] = m.wait_times
            print(
                f"  {alg_label:12s} | Wait={m.avg_wait_time:5.2f}s (p95={m.p95_wait_time:5.2f}s) "
                f"| Journey={m.avg_journey_time:5.2f}s | Stops={m.total_stops:4d} "
                f"| Floors={m.total_floors_traveled:6.1f}"
            )

    RESULTS_JSON.write_text(json.dumps(all_results, indent=2), encoding="utf-8")
    _plot_wait_and_journey(all_results)
    _plot_stops_energy(all_results)
    _plot_wait_distribution(all_results, wait_distributions)
    print(f"\n[benchmark] Saved raw JSON to {RESULTS_JSON}")
    print(f"[benchmark] Generated charts in {IMAGES_DIR}")
    return all_results


def _plot_wait_and_journey(results: dict) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(14.5, 5.4), dpi=160)
    x = np.arange(len(SCENARIOS))
    n_alg = len(ALLOCATORS)
    width = 0.80 / n_alg
    offsets = (np.arange(n_alg) - (n_alg - 1) / 2.0) * width
    labels = [lbl for _, lbl in SCENARIOS]

    for panel_idx, (metric_key, title, ylabel) in enumerate(
        [
            ("avg_wait_time", "Average Waiting Time by Scenario (Lower is Better)", "Avg Waiting Time (s)"),
            ("avg_journey_time", "Average Total Journey Time by Scenario (Lower is Better)", "Avg Total Journey Time (s)"),
        ]
    ):
        ax = axes[panel_idx]
        for idx, (alg_key, alg_label, color) in enumerate(ALLOCATORS):
            vals = [results[sk]["allocators"][alg_key][metric_key] for sk, _ in SCENARIOS]
            bars = ax.bar(x + offsets[idx], vals, width, label=alg_label, color=color, edgecolor="#0f172a", linewidth=0.55)
            for bar, v in zip(bars, vals):
                ax.text(
                    bar.get_x() + bar.get_width() / 2.0,
                    v + max(vals) * 0.015,
                    f"{v:.1f}",
                    ha="center",
                    va="bottom",
                    fontsize=7.6,
                    fontweight="bold",
                    color="#0f172a",
                )
        ax.set_title(title, pad=10)
        ax.set_ylabel(ylabel)
        ax.set_xticks(x)
        ax.set_xticklabels(labels, rotation=10, ha="right")
        ax.set_ylim(0, ax.get_ylim()[1] * 1.15)
        ax.legend(loc="upper left", ncol=2)

    fig.tight_layout()
    fig.savefig(IMAGES_DIR / "wait_and_journey_comparison.png", bbox_inches="tight")
    plt.close(fig)


def _plot_stops_energy(results: dict) -> None:
    fig, ax = plt.subplots(figsize=(11.2, 5.1), dpi=160)
    x = np.arange(len(SCENARIOS))
    n_alg = len(ALLOCATORS)
    width = 0.80 / n_alg
    offsets = (np.arange(n_alg) - (n_alg - 1) / 2.0) * width
    labels = [lbl for _, lbl in SCENARIOS]

    for idx, (alg_key, alg_label, color) in enumerate(ALLOCATORS):
        vals = [results[sk]["allocators"][alg_key]["total_stops"] for sk, _ in SCENARIOS]
        bars = ax.bar(x + offsets[idx], vals, width, label=alg_label, color=color, edgecolor="#0f172a", linewidth=0.55)
        for bar, v in zip(bars, vals):
            ax.text(
                bar.get_x() + bar.get_width() / 2.0,
                v + 7,
                f"{v}",
                ha="center",
                va="bottom",
                fontsize=8.2,
                fontweight="bold",
                color="#0f172a",
            )

    ax.set_title("Total Elevator Stops by Scenario — Energy & Mechanical Wear Proxy (Lower is Better)", pad=12)
    ax.set_ylabel("Total Service Stops")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylim(0, ax.get_ylim()[1] * 1.15)
    ax.legend(loc="upper left", ncol=2)

    fig.tight_layout()
    fig.savefig(IMAGES_DIR / "stops_energy_comparison.png", bbox_inches="tight")
    plt.close(fig)


def _plot_wait_distribution(results: dict, wait_dists: dict[str, dict[str, list[float]]]) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(14.5, 5.4), dpi=160)

    # Panel 1: 95th Percentile Waiting Time (Tail-Latency / Anti-Starvation)
    ax0 = axes[0]
    x = np.arange(len(SCENARIOS))
    n_alg = len(ALLOCATORS)
    width = 0.80 / n_alg
    offsets = (np.arange(n_alg) - (n_alg - 1) / 2.0) * width
    labels = [lbl for _, lbl in SCENARIOS]
    for idx, (alg_key, alg_label, color) in enumerate(ALLOCATORS):
        vals = [results[sk]["allocators"][alg_key]["p95_wait_time"] for sk, _ in SCENARIOS]
        bars = ax0.bar(x + offsets[idx], vals, width, label=alg_label, color=color, edgecolor="#0f172a", linewidth=0.55)
        for bar, v in zip(bars, vals):
            ax0.text(
                bar.get_x() + bar.get_width() / 2.0,
                v + 3,
                f"{v:.0f}s",
                ha="center",
                va="bottom",
                fontsize=7.6,
                fontweight="bold",
                color="#0f172a",
            )
    ax0.set_title("95th Percentile Waiting Time — Tail Latency Bound", pad=10)
    ax0.set_ylabel("p95 Waiting Time (s)")
    ax0.set_xticks(x)
    ax0.set_xticklabels(labels, rotation=10, ha="right")
    ax0.set_ylim(0, ax0.get_ylim()[1] * 1.15)
    ax0.legend(loc="upper left", ncol=2)

    # Panel 2: Empirical CDF of Waiting Times on Skyscraper Stress Test
    ax1 = axes[1]
    stress_waits = wait_dists["stress_test"]
    for alg_key, alg_label, color in ALLOCATORS:
        arr = np.sort(np.array(stress_waits[alg_key], dtype=float))
        cdf = np.arange(1, len(arr) + 1) / len(arr) * 100.0
        ax1.plot(arr, cdf, label=alg_label, color=color, linewidth=2.3)
    ax1.axhline(95.0, color="#64748b", linestyle=":", linewidth=1.2, label="95th Percentile")
    ax1.set_title("Waiting Time Empirical CDF — Skyscraper Stress Test (454 Calls)", pad=10)
    ax1.set_xlabel("Passenger Waiting Time (seconds)")
    ax1.set_ylabel("Cumulative % of Passengers Served")
    ax1.set_xlim(0, min(220, float(np.percentile(stress_waits["fcfs"], 97))))
    ax1.set_ylim(0, 102)
    ax1.legend(loc="lower right")

    fig.tight_layout()
    fig.savefig(IMAGES_DIR / "wait_time_distribution.png", bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    run_all_benchmarks()
