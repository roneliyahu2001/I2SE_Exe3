# Problem Definition: Online Destination-Dispatch Elevator Allocation

## 1. Domain Overview

Modern high-rise buildings replace legacy two-button hall-call panels (`UP`/`DOWN`) with **Destination Dispatch Control Systems (DDCS)**. Rather than pressing a direction button and waiting blindly, each passenger enters their **destination floor** at a lobby kiosk, RFID badge reader, or mobile app *before* boarding. The allocation controller immediately assigns a specific elevator cabin $e \in \mathcal{E}$ to serve that passenger, enabling intelligent **destination grouping**—clustering passengers traveling to identical or adjacent floors into the same cabin to eliminate redundant intermediate stops.

This document formally defines the **Online Destination-Dispatch Elevator Allocation Problem** modeled and solved in `I2SE_Exe3`.

---

## 2. Formal System Model

### 2.1 Building & Elevator Fleet

- **Building**: Defined by a contiguous integer floor range $\mathcal{F} = [F_{\min}, F_{\max}] \subset \mathbb{Z}$ with a designated main lobby floor $F_{\text{lobby}} \in \mathcal{F}$.
- **Elevator Fleet**: A finite set of $M$ possibly **heterogeneous** smart elevators $\mathcal{E} = \{0, 1, \dots, M-1\}$. Each elevator $e \in \mathcal{E}$ is characterized by:
  - Service range $[f_{\min}^{(e)}, f_{\max}^{(e)}] \subseteq \mathcal{F}$ (supporting express or zoned shafts).
  - Nominal travel speed $v_e > 0$ (floors per second).
  - Acceleration / start overhead $t_{\text{start}}^{(e)} \ge 0$ (seconds) and deceleration / leveling overhead $t_{\text{stop}}^{(e)} \ge 0$ (seconds).
  - Door opening duration $t_{\text{open}}^{(e)} \ge 0$ and closing duration $t_{\text{close}}^{(e)} \ge 0$ (seconds).
  - Hard passenger capacity $C_e \in \mathbb{N}^+$ (persons) and load-cell weight limit $W_e^{\max} > 0$ (kg).
  - Initial parked floor $f_0^{(e)} \in [f_{\min}^{(e)}, f_{\max}^{(e)}]$.

### 2.2 Online Request Stream

Passengers arrive online over a simulation horizon $[0, T]$ as an ordered sequence of destination-dispatch calls:

$$
\mathcal{R} = \left\{ r_i = (t_i, s_i, d_i, w_i) \;\middle|\; i = 1, \dots, N \right\}
$$

where:
- $t_i \in \mathbb{R}_{\ge 0}$ is the call arrival timestamp (monotonically non-decreasing: $t_1 \le t_2 \le \dots \le t_N$).
- $s_i \in \mathcal{F}$ is the origin (source) floor and $d_i \in \mathcal{F}$ is the target (destination) floor, with $s_i \neq d_i$.
- $w_i > 0$ is the passenger's actual mass (kg), sensed upon boarding by the cabin load cell.

**Strict Online Constraint (No Lookahead)**: At time $t$, the allocation engine observes only calls $\{r_j \in \mathcal{R} : t_j \le t\}$ and the current telemetry of all elevators. Future calls $\{r_k : t_k > t\}$ are strictly hidden. Once assigned, the elevator ID $a(r_i) \in \mathcal{E}$ is displayed immediately to the passenger on the kiosk and is immutable (standard DDCS commitment guarantee).

---

## 3. Kinematics & Sensor Physics

### 3.1 Floor-to-Floor Travel Kinematics

For elevator $e$ moving from floor $f_a$ to floor $f_b$ ($f_a \neq f_b$), the travel time is:

$$
\tau_{\text{move}}(e, f_a, f_b) = t_{\text{start}}^{(e)} + \frac{|f_b - f_a|}{v_e} + t_{\text{stop}}^{(e)}
$$

If the cabin is already in motion in the same direction and passes/continues toward a newly inserted stop without reversing, the start overhead is already paid. At every scheduled stop, the door service time is:

$$
\tau_{\text{door}}(e) = t_{\text{open}}^{(e)} + t_{\text{close}}^{(e)} + \Delta_{\text{obs}}
$$

where $\Delta_{\text{obs}} \ge 0$ is a stochastic door-obstruction hold penalty triggered with probability $p_{\text{obs}}$ by the infrared door-curtain sensor.

### 3.2 Real-Time Cabin Sensors

Each smart elevator continuously exposes a `SensorReadings` telemetry packet:
1. **Shaft Position Encoder**: Continuous cabin position $p_e(t) \in [f_{\min}^{(e)}, f_{\max}^{(e)}]$.
2. **Tachometer / Speed Sensor**: Instantaneous signed velocity $\dot{p}_e(t) \in [-v_e, +v_e]$ (floors/sec).
3. **Floor-Mounted Load Cell**: Total cabin weight $W_e(t) = \sum_{r \in \text{onboard}(e, t)} w_r \le W_e^{\max}$ and load utilization ratio $W_e(t) / W_e^{\max}$.
4. **Infrared Door Curtain Sensor**: Boolean obstruction flag triggering safe door reopen/hold behavior.
5. **Tri-Axial Accelerometer (Vibration / Health Sensor)**: RMS cabin vibration in $g$-force (nominal baseline during cruise, spikes on acceleration/braking or mechanical anomaly).

---

## 4. Optimization Objective & Metrics

For each completed request $r_i = (t_i, s_i, d_i)$, let:
- $t_i^{\text{pick}}$ be the exact timestamp when the assigned elevator opens its doors at $s_i$ and boards passenger $r_i$.
- $t_i^{\text{drop}}$ be the exact timestamp when the assigned elevator arrives and opens its doors at $d_i$ to disembark passenger $r_i$.

We define three fundamental passenger-centric timing metrics:

| Metric | Formula | Meaning |
| :--- | :--- | :--- |
| **Waiting Time** | $W_i = t_i^{\text{pick}} - t_i$ | Lobby/hall waiting time until boarding |
| **Ride Time** | $R_i = t_i^{\text{drop}} - t_i^{\text{pick}}$ | In-cabin travel time including intermediate stops |
| **Total Journey Time** | $J_i = t_i^{\text{drop}} - t_i = W_i + R_i$ | End-to-end door-to-door completion time |

### 4.1 Primary Objective Function

Minimize the mean weighted passenger journey time across all $N$ calls, placing heightened weight on hall waiting time (which passengers perceive as ~1.5x more costly than in-cabin ride time) plus tail-latency fairness:

$$
\min \; \mathcal{Z} = \frac{1}{N} \sum_{i=1}^{N} \left( \alpha \, W_i + \beta \, J_i \right) + \gamma \, S_{\text{total}}
$$

where $\alpha = 0.6$, $\beta = 1.0$, and $\gamma$ penalizes unnecessary stops $S_{\text{total}}$ (capturing both energy draw and ride smoothness).

### 4.2 Secondary Evaluation Metrics

1. **Average Waiting Time** ($\bar{W}$) and **Average Total Journey Time** ($\bar{J}$).
2. **95th Percentile Waiting Time** ($W_{p95}$) and **Maximum Waiting Time** ($W_{\max}$, starvation bound).
3. **Total Elevator Stops** ($S_{\text{total}}$) — primary mechanical wear and energy consumption proxy (each start/stop cycle draws peak motor current).
4. **Throughput & Completion Rate** — 100% of calls must be served within finite horizon.
5. **Embedded Compute Latency** ($\mu\text{s}$ per allocation on ESP32).

---

## 5. Hard Constraints & Invariants

Every valid execution of the system must strictly uphold the following invariants:

1. **Completeness**: Every incoming call $r_i \in \mathcal{R}$ is assigned to a valid elevator $e \in \mathcal{E}$ whose range covers both endpoints: $f_{\min}^{(e)} \le s_i, d_i \le f_{\max}^{(e)}$.
2. **Causality**: For every passenger $r_i$, $t_i \le t_i^{\text{pick}} < t_i^{\text{drop}}$.
3. **Capacity & Load Safety**: At every instant $t$ and for every elevator $e$:
   $$|\text{onboard}(e, t)| \le C_e \quad \text{and} \quad W_e(t) \le W_e^{\max}$$
   If an arriving cabin reaches capacity or weight limit, waiting passengers safely defer until space is available rather than overloading the cabin.
4. **Shaft Boundaries**: For all $t, e$: $f_{\min}^{(e)} \le p_e(t) \le f_{\max}^{(e)}$.
5. **Physical Trajectory Consistency**: Every logged stop event $(t, f, e)$ corresponds to an actual physical stop of cabin $e$ at floor $f$ with velocity $0$ and doors opening.
6. **Zero Future Leakage**: Allocation decision $a(r_i)$ depends strictly on system state at $t = t_i$.
