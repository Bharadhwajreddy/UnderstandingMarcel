# HANDOVER

Continuity log for the FLEX-DEPOT study task.

## Step 1 — Environment & clone (DevOps)
- **Done:** Verified network access; Python 3.11.15 available. Cloned upstream
  `https://github.com/marcelbroedel/flex-depot`. Installed COIN-OR **CBC**
  (`coinor-cbc`, /usr/bin/cbc) as the open-source solver; **Gurobi not used**.
  Created `.venv`, ran `pip install -e .` (exit 0).
- **Key decision:** Used CBC instead of Gurobi (no licence needed). Created a
  `settings_cbc.yaml` variant with `simulation.solver: "cbc"`.
- **Errors/resolution:** None blocking. CBC confirmed available to Pyomo.

## Step 2 — Run the example (DevOps)
- **Done:** Ran `run-sim` then `run-post` on the example config (5 days, 15-min,
  480 steps, 48 h rolling horizon). Completed in ~144 s.
- **Result:** Gross profit ≈ €2,532.6; 119 trades; intraday-dominated; imbalance
  (reBAP) fallback used for the first 16 steps where the fleet band starts at zero.
- **Errors/resolution:** Early `PASS1 infeasible` warnings are expected — the
  two-pass imbalance fallback (PASS2) handles them by design.

## Step 3 — Research reading (Analyst)
- **Done:** Read README, ROADMAP, CITATION, and the full `src/flex_dep_opt/` tree
  (model, workflows, market rules, IO, postprocessing). Web-searched the
  publication and related V2G battery-ageing / NMC-vs-LFP literature.

## Step 4 — Documentation (Writer)
- **Done:** Wrote `EXPLANATION.md` (all 10 required sections, valid Mermaid data-flow
  diagram, >300-word battery-ageing/thesis section with concrete insertion points).
  Added `README.md`. Rendered the two Plotly reports to `images/` via kaleido.
- **Key decision:** Pushed to the user's repo `Bharadhwajreddy/UnderstandingMarcel`
  on branch `main` (repo was empty). No PR opened (not requested; empty repo needed
  an initial commit on main).

## Step 5 — Publish (Publisher)
- **Done:** Committed and pushed `EXPLANATION.md`, `README.md`, `HANDOVER.md`, and
  `images/` to `main`.

## Security note
- The provided GitHub PAT was used only for git push and is **not** stored in any
  committed file (remote URL was stripped of the token). The user was advised to
  rotate the token since it was shared in chat.
