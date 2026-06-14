# FLEX-DEPOT: Deep Research Explanation

> A guided, original walkthrough of the open-source **FLEX-DEPOT** framework
> (Brödel et al., TUM) — what it computes, how the code is structured, what the
> results mean, and how it connects to battery-ageing modelling for electric
> trucks in vehicle-to-grid (V2G) revenue analysis.
>
> This document is written as teaching material for a motivated master's student
> who already understands Li-ion basics (state-of-charge, state-of-health) but is
> new to electricity-market optimization. Every explanation here is an original
> synthesis written after reading the full source tree and running the example;
> nothing is copied from the README or the paper.

---

## 1. What Problem Does This Solve?

A logistics depot that operates a fleet of **battery-electric heavy-duty trucks**
is, from the power grid's point of view, a large and *controllable* electrical
load. Trucks arrive, plug in, sit idle for hours, and must leave in the morning
with enough charge for their routes. Between "plugged in now" and "must be full
by departure" there is enormous freedom in *when* the energy is actually drawn —
and, if the chargers are bidirectional, freedom to *push energy back* to the grid.

That freedom has monetary value. Wholesale electricity prices change every 15
minutes; they are negative in some hours and spike in others. A depot that can
shift its charging into cheap hours, and sell stored energy back during expensive
hours, earns money for doing something it had to do anyway (charge the trucks).
This is **flexibility commercialization**.

The hard part is that this freedom is *constrained from every direction at once*:

- **Physically** — by how much power each charger and the grid connection can
  pass, by how much energy the fleet's batteries can hold, and by the requirement
  that every truck is charged enough before it departs.
- **By the markets** — you cannot trade a given delivery quarter-hour at any
  moment you like. Each market *closes* (its "gate") before delivery, after which
  your position is frozen. The day-ahead market closes the day before; the
  intraday market stays open until minutes before delivery.
- **By uncertainty and timing** — decisions made now (e.g. a day-ahead bid) bind
  you later, even though more information (better intraday prices, updated truck
  schedules) arrives in between.

FLEX-DEPOT is a simulation-and-optimization framework that answers, quarter-hour
by quarter-hour: **given the fleet's aggregated flexibility and the rules of the
markets, what is the most profitable schedule of buying, selling, and physically
charging/discharging — and how much money does it make?** It is, in effect, a
digital trading-and-dispatch desk for an electric-truck depot.

---

## 2. Who Built It and Where?

FLEX-DEPOT was created by **Marcel Brödel** (M.Sc.) at the **Institute of
Automotive Technology (Lehrstuhl für Fahrzeugtechnik, "FTM")**, Department of
Mobility Systems Engineering, **Technical University of Munich (TUM)**. The
accompanying scientific article —

> Brödel, M., Park, W.-H., Rosner, P., Lienkamp, M.,
> *"FLEX-DEPOT: An open-source framework for multi-market flexibility
> commercialization of a logistics depot incorporating electric trucks,"*
> Energy Informatics (Springer Nature), 2026, **under review** —

is co-authored with members of the same group, including **Markus Lienkamp**, who
leads the chair. The software is released under the permissive **Apache-2.0**
licence and is intended both as a research artifact and as a reusable tool.

The work sits inside a broader TUM-FTM research line on **multi-use optimization
of electric heavy-duty truck depots** (the group has published related work such
as *"Multi-Use Optimization of a Depot for Battery-Electric Heavy-Duty Trucks"*).
FLEX-DEPOT is the market-facing piece of that programme: it takes the depot's
*physical* flexibility as an input and turns it into *financial* outcomes across
electricity markets. (See §10 for related literature.)

---

## 3. Core Technical Approach

There are four ideas that, taken together, define how FLEX-DEPOT works:
a **rolling-horizon MPC** loop, an **LP/MILP optimization** at its core, the
**flexibility-band** abstraction, and an explicit **market structure** with gate
closures and imbalance settlement. We take them one at a time.

### 3.1 Rolling Horizon MPC

**Model Predictive Control (MPC)** is a control strategy borrowed from process
engineering. Instead of solving one giant optimization over an entire week, MPC
repeatedly solves a *shorter* look-ahead problem, applies only the *first* action,
then slides the window forward and re-solves with updated information. This is the
"receding-horizon" or "rolling-horizon" principle.

In FLEX-DEPOT this loop lives in `workflows/mpc_workflow.py` and runs once per
simulation timestep (15 minutes in the example). At each step `i`:

1. **Define the window.** Look forward a *day-ahead horizon* (`da_horizon_hours`,
   48 h in the example → 192 quarter-hours). This window is the optimizer's field
   of view.
2. **Slice the inputs.** Take the price series, the flexibility bands, and (if
   enabled) the imbalance prices for that window.
3. **Build activity masks.** Determine, for each delivery quarter-hour in the
   window, which markets are still *open* to trade given that the current wall-clock
   time is the start of step `i` (see §3.4).
4. **Solve** the optimization problem over the window (§3.2).
5. **Apply only the first decision.** The physical dispatch of the *current*
   quarter-hour is recorded; the rest of the window is discarded as a plan.
6. **Commit market positions at gate closure.** If a market's gate closes between
   this step and the next, the optimized position for the affected delivery slots
   is *frozen* (written into `committed_positions`) — it can no longer change in
   future re-solves. This is the mechanism that turns a "plan" into a binding trade.
7. **Roll the energy state forward.** The fleet's aggregated energy level `E` after
   this quarter-hour becomes the initial condition `E0` for the next solve.
8. **Repeat** until the simulation horizon is exhausted.

Why bother with this instead of one big optimization? Because it faithfully
reproduces how a real trader operates: you commit to the day-ahead market a day in
advance under one set of information, and then *re-optimize* against the intraday
market as delivery approaches, working around the commitments you already made.
The receding horizon is what makes the gate-closure logic meaningful.

### 3.2 MILP/LP Formulation

The mathematical heart of the project is the Pyomo model
`opt/model.py :: flexibility_commercialization`. **Pyomo** is a Python library for
declaring optimization models symbolically; it then hands the model to an external
solver (Gurobi commercial, or **CBC** open-source — this run used CBC). The model
is a **Mixed-Integer Linear Program (MILP)** or a plain **Linear Program (LP)**
depending on one setting (explained below).

**Decision variables** (defined on the decision index `T = 0..N-1`):

| Symbol | Meaning |
|---|---|
| `p_ch[t] ≥ 0` | physical import (charging) power, kW |
| `p_dis[t] ≥ 0` | physical export (discharging) power, kW |
| `p_net[t]` | net power, `= p_ch[t] − p_dis[t]`, kW |
| `p_market[mk, t]` | signed position in market `mk` (>0 buy, <0 sell), kW |
| `E[s]` | aggregated energy state on `S = 0..N` (N+1 points), kWh |
| `p_imb_pos/neg[t]` | optional imbalance volumes (only in pass 2) |

**Constraints** (the physics and the market coupling):

- **Net power definition:** `p_net = p_ch − p_dis`. Splitting into non-negative
  charge/discharge parts is what lets the model apply separate efficiencies and a
  per-kWh throughput (degradation) cost.
- **Power band:** `P_lower[t] ≤ p_net[t] ≤ P_upper[t]` — the aggregated fleet can
  only draw/inject within its instantaneous power envelope (§3.3).
- **Grid limit:** `−grid_limit ≤ p_net[t] ≤ grid_limit` — a symmetric hard cap on
  the depot's grid connection.
- **Energy dynamics:** `E[t+1] = E[t] + η_c·p_ch[t]·Δt − (1/η_d)·p_dis[t]·Δt`.
  This is a standard storage balance with round-trip efficiency. (In the example
  both efficiencies are 1.0, so the storage is loss-free.)
- **Energy band:** `E_lower[s] ≤ E[s] ≤ E_upper[s]` — the aggregated state of
  charge must stay inside the fleet's time-varying energy envelope (§3.3).
- **Market balance:** in each quarter-hour, the sum of all market positions equals
  the physical net power: `Σ_mk p_market[mk,t] (+ imbalance) = p_net[t]`. You can
  only physically do what you have contracted to do.
- **Gate-closure commitment:** if a delivery slot is closed for market `mk`, then
  `p_market[mk,t]` is *fixed* to its previously committed value.
- **Soft terminal condition:** a penalty on the deviation of the final energy state
  from a target (the mid-point of the energy band at the horizon end), so the
  optimizer doesn't selfishly drain the "battery" right before the window ends.

**The objective** (maximize, in EUR over the window):

```
maximize   Σ_mk Σ_t [ −price[mk,t] · p_market[mk,t] · Δt ]      ← market cashflow
         + (imbalance cashflow, pass 2 only)
         − Σ_mk Σ_t [ fee[mk] · |p_market[mk,t]| · Δt ]          ← transaction fees
         − c_deg · Σ_t (p_ch[t] + p_dis[t]) · Δt                  ← cycling/degradation cost
         − c_imb_vol · Σ_t (imbalance volume)                     ← imbalance penalty
         − w_term · |E[N] − E_target|                             ← terminal deviation
```

Note the sign convention: **buying** (`p_market > 0`) costs money (negative
cashflow), **selling** (`p_market < 0`) earns money. So the optimizer naturally
buys when prices are low and sells when they are high — classic energy arbitrage —
but only to the extent the flexibility bands and market gates permit.

**LP vs MILP — the `virtual_arbitrage` switch.** A subtle modelling problem: with
fees on *absolute* traded volume, the optimizer could "cheat" by simultaneously
buying and selling the same quarter-hour across two markets to manufacture
artificial volume, or by charging and discharging at once to exploit efficiencies.

- If `virtual_arbitrage = True`, the model stays a pure **LP** and merely tracks
  absolute volume with two inequalities per market (`|x| = max(x, −x)`), accepting
  that offsetting positions across markets are allowed.
- If `virtual_arbitrage = False` (the example default), the model introduces a
  **binary** variable `u_state[t]` per timestep — "import mode" or "export mode" —
  and **Big-M** constraints that forbid simultaneous import and export. Crucially,
  the Big-M constant is *not* an arbitrary huge number; it is the physically
  feasible maximum power taken from the flexibility band itself
  (`P_ch_max`, `P_dis_max`). Tight Big-M values keep the LP relaxation close to the
  integer solution, so the MILP solves quickly and stably.

### 3.3 Flexibility Bands Concept

This is the conceptual keystone of the whole framework, and the single most
important idea to connect to a battery-ageing thesis.

A real depot is messy: dozens of trucks, each with its own battery, its own
arrival/departure times, its own SoC needs, its own charger. Modelling each truck
explicitly inside a market optimizer would be enormous and brittle. FLEX-DEPOT
instead **aggregates the entire fleet + charging infrastructure into a single
"virtual battery"** described by two time-varying envelopes:

- A **power band** `[Power_lower_kW, Power_upper_kW]` — at each quarter-hour, the
  most the aggregate can *export* (lower, negative) and the most it can *import*
  (upper, positive). When no trucks are plugged in, both collapse to 0.
- An **energy band** `[Capacity_lower_kWh, Capacity_upper_kWh]` — at each instant,
  the minimum and maximum aggregate energy content consistent with every truck
  meeting its departure requirement. The "width" of this band is the fleet's
  *temporal* freedom to store energy.

These bands are read from a CSV (`data/flexibility/vb_bounds_example.csv`) and are
treated by the optimizer as *given* hard constraints. The optimizer never sees an
individual truck; it only sees the band. As long as `p_net` stays inside the power
band and `E` stays inside the energy band, any schedule is — by construction —
physically realizable by *some* feasible disaggregation back onto the real trucks.

Think of the band as the **feasible operating envelope** of the fleet. A wide band
means lots of flexibility (and lots of revenue potential); a narrow band means the
fleet is heavily constrained and there is little money to be made. The bands are
the *interface* between the physical/vehicle world and the market/optimization
world — and that interface is precisely where a battery-ageing model would plug in
(see §7).

In this run the power band reaches ±4,125 kW and the energy band spans roughly
−3,170 to +1,810 kWh; the optimized `p_net` and `E` ride the inside of these
envelopes, hugging the upper edge when energy is cheap and the lower edge when it
is expensive (visible in the dispatch figure, §6).

### 3.4 Market Structure (DA, ID, Imbalance)

FLEX-DEPOT models the European short-term electricity markets in a stylized but
faithful way (`market/` and `trading_rules.py`):

- **Day-Ahead (DA).** A once-per-day auction for each quarter-hour of the following
  day. Its **gate closes** at a fixed clock time on the previous day
  (`gate_closure_hour = 12:00`, `closes_previous_day = true`). After noon on day
  D−1, none of day D's DA positions can change. DA prices are typically the
  cheapest "baseline" energy and the anchor of the strategy.
- **Intraday (ID).** A continuous market that stays open until shortly before
  delivery (`offset_minutes_before_delivery = 5`, i.e. tradable until T−5 min).
  Because it closes *much* later than DA, the ID market is where the depot
  *adjusts* its position as fresh information arrives — fixing up the day-ahead
  plan and capturing short-term price swings. In the example results the ID market
  carries the bulk of the trading activity.
- **Imbalance / reBAP settlement.** "reBAP" is the German single balancing-energy
  price. In reality, any deviation between your contracted position and your actual
  delivery is settled at the imbalance price. In FLEX-DEPOT, imbalance is used as a
  **feasibility fallback**, not a profit centre (see two-pass logic below). It has
  separate positive and negative prices and a large per-kWh penalty
  (`1000 €/kWh`) so the optimizer only ever touches it when it has no other choice.

**The two-pass solve.** Each MPC step first attempts a solve *without* imbalance
(`PASS1`). If that problem is infeasible — e.g. committed positions plus the
flexibility band leave no feasible schedule — and imbalance is enabled, the step
re-solves *with* imbalance variables active (`PASS2`). The heavy penalty means
PASS2 finds the *least-bad* deviation rather than an exploit. In the example run,
PASS1 was infeasible for the first 16 quarter-hours (the fleet's band starts at
zero — no trucks connected yet — while the initial energy state is non-trivial),
so the imbalance fallback kept the simulation feasible and is highlighted in the
output. This is realistic: at the very edges of the horizon the depot sometimes
*must* settle a small imbalance.

---

## 4. Repository Architecture

### 4.1 Layer-by-Layer Breakdown

The codebase is organized as clean, single-responsibility layers under
`src/flex_dep_opt/`. Data flows downward (config → IO → workflow → optimization)
and results flow back up (optimization → postprocessing → plots/CSV).

| Layer | Package | Responsibility |
|---|---|---|
| **Configuration** | `config/` | Single YAML entry point: horizons, enabled markets, solver, trading rules, asset parameters. `load_settings.py` reads it. |
| **Input / Output** | `io/` | Parse, timezone-align, and validate price CSVs (`prices_io.py`) and flexibility-band CSVs (`flexibility_io.py`); write results (`results_io.py`). This layer fails *loudly* on bad data (NaNs, duplicate timestamps, inconsistent bands). |
| **Workflow** | `workflows/` | Orchestration. `mpc_workflow.py` runs the rolling-horizon loop; `postprocessing_workflow.py` turns raw dispatch into metrics and plots. |
| **Optimization** | `opt/` | `model.py` builds the Pyomo MILP/LP; `solve.py` selects/checks the solver, sets options, solves, and extracts the dispatch DataFrame. |
| **Domain** | `domain/` | `depot.py` — a small dataclass holding the depot's physical parameters (efficiencies, grid limit) with validation. |
| **Market** | `market/` | Market price containers (`dayahead.py`, `intraday.py`) and the *single source of truth* for gate-closure timing and tradability masks (`trading_rules.py`). |
| **Postprocessing** | `post/` | `metrics.py` computes cashflows, aggregates, and KPIs; `plots.py` builds the interactive Plotly figures. |

### 4.2 Key Files and What They Do

- **`opt/model.py`** — *the* file. Declares every variable, constraint and the
  objective. If you want to change the physics or add a market, you change this.
- **`workflows/mpc_workflow.py`** — the receding-horizon driver: windowing,
  masks, two-pass solve, gate-closure commitment, state roll-forward, result export.
- **`market/trading_rules.py`** — computes `gate_closure_timestamp(market, τ, cfg)`
  and the per-step tradability masks. Both the optimizer's constraints and the
  commit logging use this one function, so they can never disagree.
- **`opt/solve.py`** — abstracts Gurobi vs CBC, verifies solver availability, maps
  generic options (time limit, MIP gap, threads) to each solver's dialect, and
  raises a clean `RuntimeError` on infeasibility (which the workflow catches to
  trigger PASS2).
- **`io/flexibility_io.py`** — reads and validates the band CSV; enforces
  `lower ≤ upper` for both power and energy, tz-awareness, and completeness over
  the required time index.
- **`post/metrics.py` & `post/plots.py`** — convert the signed dispatch into
  per-step cashflows (`cashflow = −price · p · Δt`), market aggregates, KPIs, and
  two Plotly reports.

### 4.3 Data Flow Diagram (Mermaid)

```mermaid
flowchart TD
    subgraph IN["Inputs (CSV + YAML)"]
        Y["settings.yaml<br/>horizons, markets, solver"]
        DA["prices_DA.csv"]
        ID["prices_IDC.csv"]
        IMB["prices_reBAP_pos/neg.csv"]
        VB["vb_bounds.csv<br/>power + energy flexibility bands"]
    end

    Y --> CFG[Configuration Layer]
    DA --> IOL[IO Layer: parse / align / validate]
    ID --> IOL
    IMB --> IOL
    VB --> IOL

    CFG --> WF
    IOL --> WF

    subgraph WF["MPC Workflow (rolling horizon, per 15-min step)"]
        W1["Slice window<br/>(DA horizon)"] --> W2["Build gate-closure<br/>activity masks"]
        W2 --> W3["Build Pyomo model"]
        W3 --> W4{"PASS1 solve<br/>(no imbalance)"}
        W4 -- feasible --> W6["Apply 1st decision"]
        W4 -- infeasible --> W5["PASS2 solve<br/>(imbalance fallback)"]
        W5 --> W6
        W6 --> W7["Commit positions<br/>at gate closure"]
        W7 --> W8["Roll energy state E forward"]
        W8 -->|next step| W1
    end

    W3 -.->|build / solve| OPT["Optimization Layer<br/>MILP/LP + CBC/Gurobi"]
    OPT -.->|dispatch| W4

    WF --> RES["dispatch.csv + commit.csv"]
    RES --> POST["Postprocessing Layer<br/>metrics + KPIs"]
    POST --> PLOTS["Plotly HTML<br/>dispatch + cashflows"]
    POST --> KPI["kpis.csv + cashflow.csv"]
```

---

## 5. How to Run It — Step-by-Step

The following was executed end-to-end on Linux with **Python 3.11** and the
open-source **CBC** solver (no Gurobi licence required).

```bash
# 1) Clone the upstream project
git clone https://github.com/marcelbroedel/flex-depot
cd flex-depot

# 2) Create and activate a virtual environment
python3 -m venv .venv
. .venv/bin/activate
python -m pip install --upgrade pip

# 3) Install the package and its dependencies
pip install -e .

# 4) Provide a solver
#    Option A (open-source): CBC
#      Debian/Ubuntu:  apt-get install coinor-cbc
#      conda:          conda install -c conda-forge coincbc
#    Option B (faster, academic licence): Gurobi
#      pip install gurobipy==<your_version>
#    Verify Pyomo sees it:
python -c "import pyomo.environ as pyo; print(pyo.SolverFactory('cbc').available())"

# 5) Point the config at the available solver
#    In settings_example.yaml set:  simulation.solver: "cbc"   (or "gurobi")

# 6) Run the example: simulation then postprocessing
python -m flex_dep_opt run-sim  --config src/flex_dep_opt/config/settings_example.yaml
python -m flex_dep_opt run-post --config src/flex_dep_opt/config/settings_example.yaml
#    (equivalently: bash run_example.sh)
```

Outputs are written to a timestamped folder under `results/`:

- `dispatch.csv` — the realized quarter-hourly schedule (power, energy, positions).
- `commit.csv` — the audit trail of *when* each market position was committed.
- `cashflow.csv`, `kpis.csv` — postprocessed financials.
- `dispatch.html`, `cashflow.html` — interactive Plotly reports.

**Practical notes from the run.** The example simulates 5 days at 15-minute
resolution (480 steps) over a 48-hour rolling horizon. With CBC it completed in
about **2.5 minutes**. Two `settings` keys matter most when reproducing:
`simulation.solver` (set to `cbc` here) and `optimization.virtual_arbitrage`
(left `false`, so the model is a MILP with the no-simultaneous-import/export
binary). Gurobi would solve the same problem faster, but CBC is entirely
sufficient for the example scale.

---

## 6. What the Output Looks Like (Visualizations)

The postprocessing layer produces two Plotly reports. Static renders of the actual
example run are included in this repository under `images/`.

### Dispatch report — `images/dispatch.png`

![Dispatch report](images/dispatch.png)

Four stacked, time-aligned panels:

1. **Market Prices** — DA and ID price curves (€/MWh). Note the volatility: the
   spread between cheap and expensive quarter-hours is exactly the arbitrage the
   depot harvests.
2. **Power Flexband** — the grey band is `[P_lower, P_upper]`; the green line is
   the optimized `p_net`. Watch how `p_net` rides the *top* of the band (maximum
   charging) during cheap hours and dips toward the *bottom* (discharging/export)
   during expensive ones — and collapses to zero when no trucks are connected.
3. **Energy Flexband** — the grey band is `[E_lower, E_upper]`; the green line is
   the aggregate energy state `E`. It fills up when energy is cheap and draws down
   when energy is valuable, always staying inside the envelope.
4. **Market Positions** — signed DA (blue) and ID (orange) positions per
   quarter-hour; buys point up, sells point down. The shaded region at the start
   marks where the imbalance (reBAP) fallback was used.

### Cashflow report — `images/cashflow.png`

![Cashflow report](images/cashflow.png)

- **Cashflows per timestep** — per-market profit/loss bars.
- **Cumulative Profit** — the running total; its monotone upward staircase is the
  headline result.
- **Two sunbursts** — traded *energy volume* and *cash* split by market and by
  buy/sell side, showing at a glance that the **intraday** market dominates
  activity here.
- **KPI table** — the numbers from this exact run:

| KPI | Value |
|---|---|
| Gross profit | **€2,532.6** |
| Trading profit (before fees/imbalance) | €2,827.9 |
| Trading fees | −€295.3 |
| Imbalance cost | €0.0 |
| Number of committed trades | 119 |
| Net energy volume | 360.0 kWh |
| Sell volume | 22,693.9 kWh |
| Buy volume | 22,333.9 kWh |

The interpretation: over five days the depot bought ≈22.3 MWh and sold ≈22.7 MWh
(a near energy-neutral "round trip" — it ends roughly where it started, as the
terminal condition encourages), and the *price difference* between when it bought
and when it sold netted **≈€2.5k of gross profit after €295 of fees**. The
imbalance cost is zero because the fallback was only ever used to restore
feasibility, never to take a position.

---

## 7. Connection to Battery Ageing & Your Thesis

This is the section most relevant to a thesis on **battery-ageing modelling for
trucks in V2G / revenue analysis**. The short version: *FLEX-DEPOT deliberately
stops exactly where your thesis begins.* It treats the flexibility bands as an
exogenous input and never models a single cell. Battery ageing is the physics that
*generates* those bands — and that quietly *erodes* them over a battery's life.

### 7.1 How Battery Ageing Impacts Flexibility Bands

Recall (§3.3) that the **energy band width** and the **power band width** *are* the
fleet's flexibility, and flexibility *is* the revenue. Now overlay battery ageing:

- **Capacity fade (loss of usable energy)** narrows the **energy band**. A truck
  battery that has lost 15–20% of its capacity to calendar + cycle ageing can store
  less energy, so the gap between "minimum charge needed for tomorrow's route" and
  "maximum the pack can hold" shrinks. Less room to time-shift energy ⇒ less
  arbitrage ⇒ less revenue. In FLEX-DEPOT terms, `Capacity_upper_kWh −
  Capacity_lower_kWh` literally gets smaller as state-of-health (SOH) declines.
- **Power fade / impedance growth** narrows the **power band**. As internal
  resistance rises with age, sustained high-rate charge/discharge becomes both less
  efficient and more thermally/degradation-costly, so a realistic operator derates
  power for aged packs. That tightens `[P_lower, P_upper]` and removes the depot's
  ability to provide the fastest, most valuable power swings.
- **Ageing is *path-dependent* and *chemistry-dependent*.** This is the crucial
  feedback loop the current model omits. Every kWh of throughput the optimizer
  schedules *causes* future ageing, which *shrinks* future bands, which *reduces*
  future revenue. And the strength of that loop depends on chemistry: literature
  on V2G ageing finds **LFP** packs are comparatively sensitive to *cycle* ageing
  (more cycling ⇒ more capacity loss), whereas **NMC** ageing is often dominated by
  calendar/SEI growth, so moderate extra V2G throughput can sometimes be nearly
  "free" — and in some duty cycles even slows net degradation relative to sitting
  at high SoC. A truck depot picking a chemistry, and an operating policy, faces
  exactly this trade-off.

FLEX-DEPOT already contains the *hook* for this: the objective includes a
**`cycling_cost_eur_per_kwh` (degradation) term** penalizing throughput
(`c_deg · Σ(p_ch + p_dis)·Δt`). In the example it is a flat €0.02/kWh — a crude,
constant, chemistry-blind proxy for "wear cost." A serious ageing model is exactly
what turns this flat constant into a state-, rate-, temperature-, and
chemistry-dependent cost.

### 7.2 Where an Ageing Model Plugs Into This Framework

There are two clean, complementary insertion points, and they map onto the two
roles ageing plays (band generation vs. wear cost):

1. **Band generation (upstream of the optimizer).** The flexibility-band CSV is
   produced *outside* FLEX-DEPOT today. An ageing model belongs here: given each
   truck's current SOH (capacity + resistance), its schedule, and a charging model,
   compute SOH-adjusted per-truck envelopes and aggregate them into the
   `vb_bounds.csv`. Concretely: scale `Capacity_upper_kWh` by usable-capacity
   retention `Q(SOH)`, and clip `Power_*` by a resistance-derived rate limit
   `P_max(SOH, SoC, T)`. No change to the optimizer is needed — you simply feed it
   *aged* bands, and the revenue impact of ageing falls out directly.

2. **Wear cost (inside the objective).** Replace the constant `c_deg` with a
   **marginal degradation cost** `c_deg(SoC, C-rate, T, chemistry)` evaluated per
   timestep. Because the objective is linear, the clean way to keep the LP/MILP
   tractable is a **piecewise-linear** marginal-ageing curve (e.g. higher cost at
   high SoC and high C-rate). This makes the optimizer *aware* that aggressive
   cycling is genuinely expensive, so it trades off arbitrage revenue against
   battery-life consumption — the core economic question of V2G.

### 7.3 Suggested Thesis Extension: Integrating an NMC/LFP Truck Battery-Ageing Model into FLEX-DEPOT

A concrete, defensible thesis contribution would be a **closed feedback loop**
between ageing and flexibility, built on top of FLEX-DEPOT:

1. **Pick/port an ageing model** for heavy-duty cells — a semi-empirical
   capacity-and-resistance-fade model with separate **calendar** (function of SoC,
   temperature, time) and **cycle** (function of depth-of-discharge, C-rate,
   throughput) terms, parameterized for **NMC** and for **LFP** so the two
   chemistries can be compared head-to-head.
2. **SOH → bands.** Implement an aggregator that maps a fleet SOH distribution to
   SOH-adjusted power/energy bands (insertion point #1).
3. **Marginal ageing cost → objective.** Linearize the model's instantaneous
   degradation into a piecewise-linear `c_deg(·)` and substitute it for the flat
   constant (insertion point #2).
4. **Long-horizon co-simulation.** Run FLEX-DEPOT month after month, after each
   period feeding the realized throughput/SoC trajectory back into the ageing model
   to update SOH, then regenerating next month's bands. This closes the loop and
   lets you quantify, over a multi-year horizon, **how revenue decays as the fleet
   ages** and **how much lifetime each euro of arbitrage actually costs.**
5. **Comparative study.** Report, for NMC vs LFP: cumulative arbitrage revenue,
   SOH trajectory, "revenue per equivalent full cycle," and the SOH at which V2G
   participation stops being economically worthwhile. This directly answers the
   thesis question of how battery ageing shapes the *revenue case* for truck V2G,
   and it does so on a published, reproducible, open-source backbone.

The payoff of building on FLEX-DEPOT rather than from scratch is that the *hard*
parts — realistic multi-market trading, gate closures, rolling-horizon commitment,
and imbalance settlement — are already correct and tested. Your novel contribution
(the ageing physics and its economic coupling) slots into two well-defined
interfaces.

---

## 8. Interesting Findings & Critique

**What is genuinely well done:**

- **The band abstraction is elegant and decoupling.** By separating "how flexible
  is the fleet?" (bands) from "how do we monetize it?" (optimizer), the framework
  is modular and extensible — and, as §7 shows, perfectly positioned for an ageing
  study.
- **Gate closures are modelled honestly.** A single source of truth
  (`gate_closure_timestamp`) governs both the optimizer's constraints and the
  commitment audit trail, so the simulation cannot accidentally "look into the
  future" of a closed market. This is the kind of detail that separates a credible
  market model from a naive one.
- **The two-pass imbalance fallback is pragmatic.** Rather than crash on
  infeasibility, the model degrades gracefully to a penalized imbalance settlement —
  which is also what a real balancing-responsible party must do.
- **Tight Big-M from physics.** Using band-derived power limits as the Big-M
  constant (instead of an arbitrary large number) is a small but professional touch
  that keeps the MILP numerically well-behaved.

**Honest limitations (most are explicitly on the roadmap):**

- **Perfect foresight within the horizon.** The optimizer sees *true* future prices
  and bands inside its window — there is no price forecast, no forecast error, and
  no trade-acceptance uncertainty. Real intraday liquidity is finite; not every bid
  clears. Reported profits are therefore an *optimistic upper bound*.
- **No price impact / infinite liquidity.** The depot is a price-taker that can
  transact any volume at the quoted price. A large fleet would move the market.
- **Degradation is a flat constant.** As discussed at length in §7, `c_deg` is
  chemistry-blind and state-independent — the single biggest opportunity for the
  battery-ageing thesis.
- **Bands are exogenous and static per run.** They are read from a CSV and never
  updated by what the optimizer actually does — there is no feedback from operation
  to future flexibility. (Again: the thesis hook.)
- **Limited market set.** Only DA and ID spot plus imbalance. Reserve and frequency
  markets (FCR, aFRR), where much V2G revenue actually lives, are not yet modelled
  (they are on the roadmap).
- **Fees are simplistic.** A flat €/kWh; per-trade fees are still a roadmap item.

None of these are flaws so much as a clearly-drawn scope boundary — and several of
them are *exactly* the gaps a follow-on thesis is meant to fill.

---

## 9. What More Can Be Done (Roadmap + Extensions)

From the project's own `ROADMAP.md` and the analysis above:

**On the authors' roadmap:**
- **Per-trade transaction fees** (replacing the flat €/kWh) — short term.
- **Additional markets:** day-ahead *auction*, **FCR** and **aFRR** balancing
  markets — these are where significant flexibility revenue typically sits.
- **Uncertainty:** stochastic flex-band forecasts, price forecasts, and
  trade-acceptance probabilities — moving from perfect foresight to realistic
  decision-making under uncertainty.
- **Regional generalization** beyond the German/European market design (US, China).

**Natural research extensions (beyond the roadmap):**
- **Battery-ageing feedback loop** (this is the headline thesis contribution — §7):
  SOH-dependent bands + state/rate/chemistry-dependent marginal degradation cost +
  long-horizon co-simulation, compared across NMC and LFP.
- **Thermal and charger-efficiency models** feeding the bands, since both power
  capability and ageing are strongly temperature-dependent.
- **Endogenous band generation** from an explicit truck-scheduling layer, closing
  the loop between routing/operations and market flexibility.
- **Risk-aware objectives** (e.g. CVaR) once uncertainty is introduced, to value
  the *robustness* of a schedule and not only its expected profit.
- **Battery degradation as a constraint, not just a cost** — e.g. a hard cap on
  equivalent full cycles per year to guarantee a warranty-compatible lifetime,
  then measuring the revenue sacrificed to honour it.

---

## 10. Key References & Related Literature

**Primary sources (the framework itself):**

- Brödel, M., Park, W.-H., Rosner, P., Lienkamp, M. *FLEX-DEPOT: An open-source
  framework for multi-market flexibility commercialization of a logistics depot
  incorporating electric trucks.* Energy Informatics, Springer Nature, 2026 (under
  review). Software: <https://github.com/marcelbroedel/flex-depot> (mirror of the
  institute repository at <https://github.com/TUMFTM>).
- The repository's own `README.md`, `ROADMAP.md`, and `CITATION.cff`.

**Closely related (same TUM-FTM research line on electric-truck depots):**

- *Multi-Use Optimization of a Depot for Battery-Electric Heavy-Duty Trucks* —
  TUM-FTM work on combining charging, on-site generation/storage, and grid services
  for truck depots.
  <https://www.researchgate.net/publication/378511585_Multi-Use_Optimization_of_a_Depot_for_Battery-Electric_Heavy-Duty_Trucks>

**Context on depot/fleet flexibility and its grid value:**

- *On the Potential of Electrified Supply Chains to Provide Long Duration Demand
  Flexibility.* <https://arxiv.org/pdf/2505.05982>
- *The value of flexibility of commercial electric vehicle fleets in the redispatch
  of congested transmission grids.* ScienceDirect.
  <https://www.sciencedirect.com/science/article/pii/S0360544225000271>
- *Truck Depot Charging* — Transport & Environment.
  <https://www.transportenvironment.org/uploads/files/TE_truck-depot-charging_final-report.pdf>

**Battery ageing under V2G — directly relevant to the thesis (§7):**

- *Vehicle-to-grid impact on battery degradation and estimation of V2G economic
  compensation.* Applied Energy / ScienceDirect.
  <https://www.sciencedirect.com/science/article/pii/S0306261924019299>
- *Quantifying the degradation cost of frequent fast charging across multiple
  electric vehicle battery chemistries.* Journal of Power Sources / ScienceDirect.
  <https://www.sciencedirect.com/science/article/abs/pii/S0378775325013886>
- *Extra Throughput versus Days Lost in load-shifting V2G services: influence of
  the dominant degradation mechanism.* <https://arxiv.org/html/2408.02139>
- *DriVe2X — Battery degradation assessment (D6.1).*
  <https://drive2x.eu/wp-content/uploads/2026/02/DriVe2X_D6_1_Battery_degradation_assessment.pdf>

**Tooling:**

- Pyomo (optimization modelling): <https://pyomo.readthedocs.io/en/stable/>
- COIN-OR CBC (open-source MILP solver): <https://github.com/coin-or/Cbc>
- Gurobi (commercial solver, free academic licence): <https://www.gurobi.com/>

---

*Prepared as an independent study of the FLEX-DEPOT framework. All explanations are
original synthesis based on a full reading of the source code and a reproduced
example run (Python 3.11, CBC solver). Figures in `images/` were generated from
that run.*
