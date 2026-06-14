# UnderstandingMarcel

A deep-dive study of **[FLEX-DEPOT](https://github.com/marcelbroedel/flex-depot)** —
the open-source framework by Marcel Brödel et al. (TUM, Institute of Automotive
Technology) for multi-market flexibility commercialization of a logistics depot
running battery-electric trucks.

## Contents

- **[EXPLANATION.md](EXPLANATION.md)** — a comprehensive, original explanation of
  the research problem, the rolling-horizon MPC + MILP/LP model, the flexibility-band
  concept, the market structure (day-ahead / intraday / imbalance), the repository
  architecture, how to run it, what the results mean, an honest critique, and — most
  importantly — **how battery ageing connects to this framework** for a thesis on
  battery-ageing modelling in electric-truck V2G/revenue analysis.
- **images/** — static renders of the two Plotly reports from a reproduced example
  run (Python 3.11, open-source CBC solver):
  - `images/dispatch.png` — prices, power/energy flexbands, and market positions.
  - `images/cashflow.png` — per-step cashflows, cumulative profit, and KPIs.

## Reproduced run at a glance

The 5-day, 15-minute example (DA + ID markets, imbalance fallback, MILP mode) was
run with CBC and produced a **gross profit of ≈ €2,532** over 119 committed trades,
with the intraday market carrying most of the activity. Full numbers and figures are
in [EXPLANATION.md](EXPLANATION.md).

## Credit

All credit for FLEX-DEPOT itself goes to its authors at TUM. This repository is an
independent explanatory companion, not affiliated with the original project.
FLEX-DEPOT is licensed under Apache-2.0.
