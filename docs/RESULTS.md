# Experimental Benchmarks, Results & Analytical Conclusion

## 1. Experimental Setup

All four allocation strategies—**`FCFS`** (Baseline 0: classic FIFO dedicated trips), **`NearestCar`** (Baseline 1), **`ScanLook`** (Baseline 2), and **`SmartDD-MCT`** (Primary Online Marginal Total-Journey-Time & Destination-Grouping Allocator)—were evaluated under identical seeded passenger arrival streams, identical 5-state cabin kinematics (`DOOR_OPEN` dwell included, phantom full-cabin door stops eliminated), and identical stochastic infrared door-obstruction models across four building scenarios (`dt = 0.1s`, 100% call completion across all 16 runs).

Reproduce all numbers and charts at any time with:

```bash
python scripts/run_benchmarks.py
```

Raw machine-readable results are stored in [benchmark_results.json](benchmark_results.json).

---

## 2. Quantitative Results Summary

| Scenario (Calls) | Allocator | Avg Wait (s) | p95 Wait (s) | Max Wait (s) | Avg Ride (s) | Avg Journey (s) | Total Stops | Floors Traveled |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Morning Up-Peak** (319) | `FCFS` | 86.83 | 189.48 | 240.14 | 41.06 | 127.88 | 329 | 2,003.0 |
| *Meridian Tower, 20F, 4 cars* | `NearestCar` | 65.19 | 195.64 | 271.11 | 33.64 | 98.83 | 349 | 1,448.0 |
| | `ScanLook` | 61.75 | 181.88 | 358.02 | 33.09 | 94.85 | 355 | 1,317.0 |
| | **`SmartDD-MCT`** | **18.34** | **39.59** | **63.87** | 33.15 | **51.49** | **302** | 1,583.6 |
| **Evening Down-Peak** (305) | `FCFS` | 65.86 | 149.70 | 254.14 | 28.20 | 94.06 | 319 | 2,004.0 |
| *Meridian Tower, 20F, 4 cars* | `NearestCar` | 25.16 | 73.89 | 131.84 | 33.50 | 58.66 | 333 | 1,155.0 |
| | `ScanLook` | 29.33 | 71.93 | 198.34 | 35.70 | 65.03 | 335 | 1,141.0 |
| | **`SmartDD-MCT`** | **14.04** | **29.69** | **40.65** | **16.96** | **31.01** | **298** | 1,706.1 |
| **Mixed Inter-Floor** (222) | `FCFS` | 51.88 | 120.04 | 162.36 | 32.88 | 84.76 | 288 | 1,754.0 |
| *Meridian Tower, 20F, 4 cars* | `NearestCar` | 20.00 | 62.27 | 106.48 | 32.82 | 52.82 | 300 | 1,116.0 |
| | `ScanLook` | 26.47 | 90.43 | 114.98 | 30.71 | 57.18 | 304 | 1,125.0 |
| | **`SmartDD-MCT`** | **13.51** | **31.46** | **46.10** | **20.05** | **33.55** | **273** | 1,582.3 |
| **Skyscraper Stress** (454) | `FCFS` | 79.17 | 202.30 | 295.49 | 40.16 | 119.33 | 428 | 2,820.0 |
| *Hyperion Tower, 25F, 5 cars* | `NearestCar` | 61.71 | 200.42 | 414.88 | 40.33 | 102.04 | 465 | 2,140.0 |
| | `ScanLook` | 53.61 | 178.71 | 298.73 | 39.85 | 93.46 | 479 | 1,710.4 |
| | **`SmartDD-MCT`** | **15.88** | **33.20** | **47.65** | **25.63** | **41.50** | **401** | 2,096.0 |

### Relative Gains of `SmartDD-MCT` vs. Baselines

| Scenario | Avg Wait vs. FCFS / Nearest / ScanLook | Avg Journey vs. FCFS / Nearest / ScanLook | Total Stops vs. FCFS / Nearest / ScanLook |
| :--- | :---: | :---: | :---: |
| **Morning Up-Peak** | **-78.9%** / **-71.9%** / **-70.3%** | **-59.7%** / **-47.9%** / **-45.7%** | **-8.2%** / **-13.5%** / **-14.9%** |
| **Evening Down-Peak** | **-78.7%** / **-44.2%** / **-52.1%** | **-67.0%** / **-47.1%** / **-52.3%** | **-6.6%** / **-10.5%** / **-11.0%** |
| **Mixed Inter-Floor** | **-74.0%** / **-32.5%** / **-49.0%** | **-60.4%** / **-36.5%** / **-41.3%** | **-5.2%** / **-9.0%** / **-10.2%** |
| **Skyscraper Stress** | **-79.9%** / **-74.3%** / **-70.4%** | **-65.2%** / **-59.3%** / **-55.6%** | **-6.3%** / **-13.8%** / **-16.3%** |

---

## 3. Visual Performance Analysis

### 3.1 Average Waiting Time & Total Journey Time

![Average Waiting Time and Total Journey Time Comparison](images/wait_and_journey_comparison.png)

### 3.2 Total Service Stops (Energy & Mechanical Wear Proxy)

![Total Elevator Stops Comparison](images/stops_energy_comparison.png)

### 3.3 Tail-Latency Fairness (p95 Wait Time & Empirical CDF)

![Waiting Time Distribution and p95 Tail Latency](images/wait_time_distribution.png)

---

## 4. Analytical Discussion & Tradeoffs

1. **Textbook Baseline Hierarchy (`FCFS < NearestCar < ScanLook << SmartDD-MCT`)**:
   - `FCFS` (dedicated sequential trips without ride-sharing) incurs massive waiting queues (`51.9s–86.8s`) and heavy empty shaft travel (`1,754–2,820` floors).
   - `NearestCar` and `ScanLook` cut travel distance via directional ride-sharing, but without destination grouping every car still makes scattered stops across all floors (`300–479` stops).
   - `SmartDD-MCT` beats **all three baselines on every single metric** (Avg Wait, p95 Wait, Max Wait, Avg Journey, and Total Stops) across all four scenarios—slashing waiting time by **70.4%–79.9%** and total journey time by **55.6%–65.2%** under the 454-call Skyscraper Stress Test.

2. **Elimination of Passenger Starvation (Tail Latency)**:
   - On the 454-call stress test, `SmartDD-MCT` serves **100% of passengers in under 47.7 seconds** (`p95 = 33.2s`), compared to `178.7s` (`ScanLook`), `200.4s` (`NearestCar`), and `202.3s` (`FCFS`). Accounting accurately for active `DOOR_OPENING`/`DOOR_OPEN` cycles and quadratic anti-starvation aging prevents tail-latency spikes during surge windows.

3. **Impact of Thrashing-Free Idle Parking & Phantom-Stop Prevention**:
   - Anchoring the closest idle car to the lobby and computing dispersion zones strictly from fixed total fleet size (`len(building.elevators)`) eliminated mixed-traffic idle ping-pong completely—cutting `SmartDD-MCT` floors traveled by **19.2%** on Morning Up-Peak (`1,959.9 -> 1,583.6`), **9.4%** on Mixed Inter-Floor (`1,746.5 -> 1,582.3`), and **11.5%** on Skyscraper Stress (`2,368.6 -> 2,096.0`, even lower than `NearestCar` and `FCFS`).
   - Preventing full cabins from opening doors when nobody is alighting eliminates wasted motor/door cycles across all allocators.

4. **Embedded ESP32 Latency & Protocol Efficiency**:
   - In C++17 (`esp32/src/allocator.cpp`), `SmartDD-MCT` executes in **~100–280 $\mu\text{s}$ per call** on an ESP32 @ 240 MHz.
   - The upgraded BLE GATT protocol (`I:`, `E:`, `S:`, `A:`) keeps every write strictly under **120 bytes** with a persistent `BleakClient` session and live per-call state synchronization, matching WiFi TCP decision quality over low-energy Bluetooth.

---

## 5. Conclusion

Combining **online marginal-cost route insertion**, **destination grouping**, **active door-cycle cost modeling**, **load-cell capacity enforcement without phantom stops**, **quadratic anti-starvation aging**, and **thrashing-free fleet-zone idle parking** reduces waiting times by **32%–80%**, total journey times by **36%–67%**, and elevator stops by **5%–16%** relative to classic `FCFS`, `NearestCar`, and `ScanLook` dispatchers—while fitting seamlessly on an ESP32 microcontroller behind a clean SOLID OOP architecture.
