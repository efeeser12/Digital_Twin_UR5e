# Digital Twin-Based Robotic Cell – Mechatronics Groundwork (Semester 1)

MATLAB code for the mechatronics part of the Capstone project *Digital Twin-Based Energy and Cycle-Time Optimization of an Industrial Robotic Cell*.
It models a UR5e pick-and-place cell and produces a catalog of trajectory candidates. Each candidate has its cycle time, energy, peak joint loads and a feasibility flag. The optimization team uses this catalog in its MILP model.

**Requirements:** MATLAB with **Robotics System Toolbox** (`loadrobot`, `inverseKinematics`, `inverseDynamics`, `quinticpolytraj`, `trapveltraj`, `checkCollision`).

---

## Quick start

1. Open MATLAB in the repository root.
2. In `main.m`, set the scenario: `scenario = "A";` (compact cell) or `scenario = "B";` (wide cell).
3. Run `main.m`. Run it once for each scenario.
4. *(Optional)* After the optimization team sends `catalog/secilen_konfigurasyonlar.csv`, run `week11_replay.m`.

Every number used by the code (robot limits, cell layout, candidate levels, motor parameters) is defined in **`params.m`**. Change parameters there only.

---

## Folder structure

```
params.m                 all parameters, scenarios A/B
main.m                   runs the full pipeline for one scenario
kinematics/              task points, IK, layout, scenario B search
trajectory/              trajectory timing and generation
dynamics/                payload, inverse dynamics, energy, cycle simulation
feasibility/             physical feasibility checks F01–F07
catalog/                 catalog generation, summary, full-cycle replay
data/                    generated .mat/.csv files (created by the scripts)
figures/                 generated figures (created by the scripts)
```

---

## 1. Files needed for the results

These files produce the catalog and dataset that the optimization team uses.

### Scripts called by `main.m` (in this order)

| Script | What it does | Output |
|---|---|---|
| `kinematics/cell_check.m` | Solves IK for the four task poses (pick/place and their approach points). Checks joint limits, singularity and table collision, and plots the cell. | `data/task_points_<S>.mat`, `figures/cell_layout_<S>.png` |
| `trajectory/week8_trajectory_test.m` | **Required despite its name.** Its first block defines the via points of operations O1–O3 and saves them; the rest of the file is a test (see section 2). | `data/operations_<S>.mat`, `figures/week8_trajectory_O2_<S>.png` |
| `dynamics/week9_electrical.m` | Computes the energy breakdown of one reference cycle (quintic, v = 0.7, a = 1.0, 2 kg) and the average power, for a sanity check against the datasheet. **Not used by the catalog.** | console table, `figures/week9_energy_<S>.png` |
| `catalog/run_all.m` | **Main result.** Evaluates 3 operations × 3 payloads × 12 candidates = 108 trajectories, computes time, energy, peak loads and feasibility, and writes the catalog. | `catalog/catalog_v2_<S>.csv`, `catalog/waits_v2_<S>.csv`, `data/dataset_v2_<S>.csv/.mat` |
| `catalog/week10_summary.m` | Summarizes the catalog (feasible count, failure codes) and plots duration vs. motion energy. Reporting only. | console summary, `figures/week10_time_energy_<S>.png` |

### Functions used by the pipeline

| Function | Purpose |
|---|---|
| `params.m` | All parameters and the A/B scenario definitions. |
| `trajectory/compute_duration.m` | Minimum synchronized duration of a move from the velocity/acceleration limits (quintic or trapezoid). |
| `trajectory/build_operation.m` | Samples (100 Hz) the joint trajectory of one operation through its via points. |
| `dynamics/add_payload.m` | Adds the gripper and the part to the flange as one rigid body. |
| `dynamics/inv_dynamics.m` | Joint torques: rigid body + rotor inertia + Coulomb/viscous friction. |
| `dynamics/compute_energy.m` | Mechanical, copper-loss, controller and total electrical power and energy. |
| `feasibility/check_feasibility.m` | Feasibility checks: F01 position, F02 velocity, F03 acceleration, F04 torque (> 0.8·τmax), F05 singularity, F06 payload, F07 table collision. |
| `dynamics/simulate_cycle.m` | Full cycle (O1 → wait → O2 → wait → O3) with the same candidate for all operations. Used by `week9_electrical.m`. |
| `dynamics/replay_cycle.m` | Full cycle with a different candidate per operation. Used by `week11_replay.m`. |

### Replay of the optimizer's selections

| Script | What it does | Input → Output |
|---|---|---|
| `catalog/week11_replay.m` | Runs each configuration selected by the MILP as one continuous cycle and compares T, E_motion and E_elec with the catalog sums (target ≤ 5 %). Needs `main.m` to be run for **both** scenarios first. | `catalog/secilen_konfigurasyonlar.csv` → `catalog/replay_sablon_filled.csv`, `catalog/replay_check.csv` |

### Main outputs (interface to the optimization team)

- `catalog/catalog_v2_<S>.csv`: one row per candidate (`op_id, cand_id, traj_type, v_lvl, a_lvl, load_kg, T_s, E_mech_Wh, E_mechPos_Wh, E_motion_Wh, E_elec_Wh, feasible, reason, tau/qd/qdd_peak_j1..6, scenario, version`)
- `catalog/waits_v2_<S>.csv`: energy of the grasp and release waits
- `data/dataset_v2_<S>.csv/.mat`: full time series (q, qd, qdd, τ, power) of every candidate

---

## 2. Test and verification scripts (not used for the results)

These scripts check that the models are correct. They do not change the catalog. Each one can run on its own after `cell_check.m` has been run for the same scenario.

| Script | What it tests |
|---|---|
| `dynamics/week5_inertia.m` | Writes the link mass/inertia table from the URDF (`data/inertia_table.csv`) and shows how the gravity torque at the pick pose changes with payload (0/2/4 kg). |
| `dynamics/week6_dynamics_test.m` | **Test 1:** static pose gives τ = g(q). **Test 2:** M·q̈ + C·q̇ + g matches `inverseDynamics`. **Test 3:** M(q) is symmetric and positive definite. **Test 4:** forward dynamics returns the same acceleration. **Test 5:** shoulder torque grows with payload. **Test 6:** sample pick → place motion with torque and friction plots. |
| `dynamics/week7_work_energy.m` | Work–energy check: without friction, ∫Στ·q̇ dt equals the potential energy change ΔV for rest-to-rest motions (error ≈ 0 %). With friction, the difference equals the friction loss (> 0). |
| `trajectory/week8_trajectory_test.m` *(after the first block)* | **Test 1:** every trajectory starts and ends at rest (q̇ = q̈ = 0) at the correct via points. **Test 2:** every candidate stays within the velocity and acceleration limits, and the duration table is printed. |
| `kinematics/scenario_b_search.m` | Design study used once to choose the Scenario B place point. It sweeps candidate points and checks reachability, manipulability, static load and the torque ratio of a mild and an aggressive candidate. The chosen point is already set in `params.m`. |

---

## Notes

- `<S>` in file names is the scenario (`A` or `B`).
- The test scripts and `main.m` overwrite their own output files on every run; old versions are not kept.
- Parameter sources are marked in `params.m`: `[DS]` datasheet, `[LIT]` literature (Clochiatti et al., *Robotica*, 2024), `[DD]` design decision, `[AS]` assumption.
