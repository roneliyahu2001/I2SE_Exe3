"""JSON-driven Non-Homogeneous Poisson Process (NHPP) elevator request generator."""

from __future__ import annotations

import csv
import math
import random
from pathlib import Path

from src.core.config import SensorConfig, SimulationConfig
from src.core.models import CallRequest


class RequestGenerator:
    """Generates reproducible, time-based destination-dispatch request streams from JSON config.

    Uses the Lewis-Shedler thinning algorithm for exact Non-Homogeneous Poisson arrivals
    supporting configurable rush-hour surge windows and realistic floor distributions.
    """

    def __init__(self, config: SimulationConfig) -> None:
        self.config: SimulationConfig = config

    def _active_rate_and_pattern(self, t: float) -> tuple[float, str]:
        """Return instantaneous arrival rate (calls/sec) and traffic pattern at time t."""
        gen = self.config.generator
        base_rate_per_sec = gen.request_rate_per_min / 60.0
        rate = base_rate_per_sec
        pattern = gen.traffic_pattern

        for win in gen.rush_hour_windows:
            if win.start_sec <= t <= win.end_sec:
                rate = base_rate_per_sec * win.rate_multiplier
                if win.pattern:
                    pattern = win.pattern
                break

        return rate, pattern

    def _is_servable(self, src: int, target: int) -> bool:
        """Check whether at least one configured elevator serves both src and target."""
        return any(
            e.min_floor <= src <= e.max_floor and e.min_floor <= target <= e.max_floor
            for e in self.config.elevators
        )

    def _sample_endpoints(self, pattern: str, rng: random.Random) -> tuple[int, int]:
        """Sample a realistic, servable (src, target) floor pair for the active traffic pattern."""
        b = self.config.building
        lobby = b.lobby_floor
        all_floors = list(range(b.min_floor, b.max_floor + 1))
        upper_floors = [f for f in all_floors if f > lobby]
        lower_or_lobby = [f for f in all_floors if f <= lobby]

        if not upper_floors:
            upper_floors = [f for f in all_floors if f != lobby]
        if not lower_or_lobby:
            lower_or_lobby = [b.min_floor]

        def pick_lobby_origin() -> int:
            if len(lower_or_lobby) > 1 and rng.random() < 0.15:
                non_lobby = [f for f in lower_or_lobby if f != lobby]
                return rng.choice(non_lobby)
            return lobby

        def pick_upper_clustered() -> int:
            # Slight realistic concentration on popular mid/upper office floors
            return rng.choice(upper_floors)

        for _ in range(50):
            u = rng.random()
            if pattern == "up_peak":
                if u < 0.82:
                    src = pick_lobby_origin()
                    target = pick_upper_clustered()
                elif u < 0.92:
                    src = rng.choice(upper_floors)
                    target = pick_lobby_origin()
                else:
                    src = rng.choice(all_floors)
                    target = rng.choice(all_floors)
            elif pattern == "down_peak":
                if u < 0.82:
                    src = pick_upper_clustered()
                    target = pick_lobby_origin()
                elif u < 0.92:
                    src = pick_lobby_origin()
                    target = rng.choice(upper_floors)
                else:
                    src = rng.choice(all_floors)
                    target = rng.choice(all_floors)
            elif pattern == "interfloor":
                if u < 0.78:
                    src = rng.choice(all_floors)
                    target = rng.choice(all_floors)
                elif u < 0.89:
                    src = pick_lobby_origin()
                    target = rng.choice(upper_floors)
                else:
                    src = rng.choice(upper_floors)
                    target = pick_lobby_origin()
            elif pattern == "stress":
                if u < 0.42:
                    src = pick_lobby_origin()
                    target = pick_upper_clustered()
                elif u < 0.78:
                    src = pick_upper_clustered()
                    target = pick_lobby_origin()
                else:
                    src = rng.choice(all_floors)
                    target = rng.choice(all_floors)
            else:  # mixed
                if u < 0.40:
                    src = pick_lobby_origin()
                    target = pick_upper_clustered()
                elif u < 0.75:
                    src = pick_upper_clustered()
                    target = pick_lobby_origin()
                else:
                    src = rng.choice(all_floors)
                    target = rng.choice(all_floors)

            if src != target and self._is_servable(src, target):
                return src, target

        # Guaranteed fallback
        e0 = self.config.elevators[0]
        return e0.min_floor, e0.max_floor

    def _sample_weight(self, rng: random.Random) -> float:
        """Sample realistic passenger weight in kg clamped to human bounds."""
        s = self.config.sensors
        w = rng.gauss(s.avg_passenger_weight_kg, s.passenger_weight_std_kg)
        return round(max(40.0, min(135.0, w)), 1)

    def generate(self) -> list[CallRequest]:
        """Generate chronologically sorted destination-dispatch requests."""
        gen = self.config.generator
        rng = random.Random(gen.random_seed)

        base_rate_per_sec = gen.request_rate_per_min / 60.0
        max_multiplier = max(
            [1.0] + [w.rate_multiplier for w in gen.rush_hour_windows]
        )
        lambda_max = base_rate_per_sec * max_multiplier
        if lambda_max <= 0:
            return []

        calls: list[CallRequest] = []
        t = 0.0
        call_id = 1

        while t < gen.duration_sec:
            # Exponential inter-arrival step for upper-bound homogeneous Poisson process
            u_exp = max(1e-12, rng.random())
            t += -math.log(u_exp) / lambda_max
            if t > gen.duration_sec:
                break

            inst_rate, pattern = self._active_rate_and_pattern(t)
            if rng.random() <= (inst_rate / lambda_max):
                src, target = self._sample_endpoints(pattern, rng)
                weight = self._sample_weight(rng)
                calls.append(
                    CallRequest(
                        call_id=call_id,
                        time=round(t, 3),
                        src=src,
                        target=target,
                        weight_kg=weight,
                    )
                )
                call_id += 1

        calls.sort(key=lambda c: (c.time, c.call_id))
        return calls

    @staticmethod
    def save_csv(calls: list[CallRequest], path: str | Path) -> Path:
        """Write requests strictly in `time,src,target` CSV format."""
        out_path = Path(path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        sorted_calls = sorted(calls, key=lambda c: (c.time, c.call_id))
        with out_path.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.writer(fh)
            writer.writerow(["time", "src", "target"])
            for c in sorted_calls:
                writer.writerow([f"{c.time:.3f}", c.src, c.target])
        return out_path

    @staticmethod
    def load_csv(
        path: str | Path,
        sensor_cfg: SensorConfig | None = None,
        seed: int = 42,
        config: SimulationConfig | None = None,
    ) -> list[CallRequest]:
        """Load and Fail-Fast validate a `time,src,target` CSV file into sorted CallRequest objects.

        If `config` is supplied, validates floor bounds, elevator shaft eligibility,
        and load-cell weight feasibility immediately upon load.
        """
        in_path = Path(path)
        s_cfg = sensor_cfg or (config.sensors if config is not None else SensorConfig())
        rng = random.Random(seed)
        calls: list[CallRequest] = []

        with in_path.open("r", newline="", encoding="utf-8") as fh:
            reader = csv.DictReader(fh)
            required = {"time", "src", "target"}
            if not reader.fieldnames or not required.issubset(set(reader.fieldnames)):
                raise ValueError(
                    f"Request CSV {in_path} must contain header columns: time,src,target"
                )

            for idx, row in enumerate(reader, start=1):
                try:
                    t = float(row["time"])
                    src = int(row["src"])
                    target = int(row["target"])
                except (TypeError, ValueError) as exc:
                    raise ValueError(
                        f"Malformed row #{idx} in {in_path}: {row}"
                    ) from exc

                if t < 0.0:
                    raise ValueError(f"Row #{idx} in {in_path}: negative call time {t}")
                if src == target:
                    raise ValueError(
                        f"Row #{idx} in {in_path}: src ({src}) cannot equal target ({target})"
                    )

                w = round(
                    max(40.0, min(135.0, rng.gauss(s_cfg.avg_passenger_weight_kg, s_cfg.passenger_weight_std_kg))),
                    1,
                )

                if config is not None:
                    b = config.building
                    if not (b.min_floor <= src <= b.max_floor and b.min_floor <= target <= b.max_floor):
                        raise ValueError(
                            f"Row #{idx} in {in_path}: floors ({src} -> {target}) out of "
                            f"building bounds [{b.min_floor}, {b.max_floor}]"
                        )
                    eligible = [
                        e
                        for e in config.elevators
                        if e.min_floor <= src <= e.max_floor
                        and e.min_floor <= target <= e.max_floor
                    ]
                    if not eligible:
                        raise ValueError(
                            f"Row #{idx} in {in_path}: no elevator serves {src} -> {target}"
                        )
                    max_allowed_weight = max(e.max_weight_kg for e in eligible)
                    if w > max_allowed_weight:
                        raise ValueError(
                            f"Row #{idx} in {in_path}: passenger weight {w} kg exceeds "
                            f"max eligible elevator capacity {max_allowed_weight} kg"
                        )

                calls.append(
                    CallRequest(
                        call_id=idx,
                        time=t,
                        src=src,
                        target=target,
                        weight_kg=w,
                    )
                )

        calls.sort(key=lambda c: (c.time, c.call_id))
        return calls
