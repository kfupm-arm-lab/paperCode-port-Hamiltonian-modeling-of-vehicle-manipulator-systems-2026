# Supplementary MATLAB Code - Port-Hamiltonian Modeling of Vehicle-Manipulator Systems: An Inertially-Decoupled Formulation on Principal Bundles

This repository contains the MATLAB code accompanying the paper: R. Rashad, Port-Hamiltonian Modeling of Vehicle-Manipulator Systems: An Inertially-Decoupled Formulation on Principal Bundles (2026) in *Applied Mathematical Modeling*. It
reproduces the numerical experiments reported in the *Simulations* section of
the manuscript, where the standard Lagrangian dynamics are compared against the
inertially-decoupled port-Hamiltonian model for a planar two-link VMS.

The Lagrangian model is generated numerically with MATLAB's Robotics System
Toolbox (RST); the port-Hamiltonian model is derived symbolically using an
extension of the [Modern Robotics](https://github.com/NxRLab/ModernRobotics)
library (bundled here).

---

## 1. Requirements

- **MATLAB** R2021b or newer (the GUI uses `datestr`/`now`; newer releases also work).
- **Symbolic Math Toolbox** — for the symbolic pH derivation (`diff`, `subs`, `simplify`).
- **Robotics System Toolbox** — for the `rigidBodyTree` model, `forwardDynamics`,
  `centerOfMass`, and the GUI visualization.
- Bundled dependencies (no separate install needed):
  - `ModernRobotics-master/packages/MATLAB/mr` — SE(3)/so(3) utilities.
  - `helper-functions/` — project helper functions.

> All scripts assume MATLAB's **current folder is this directory**
> (`pH_VMS_supp_MATLAB_code/`), because relative paths such as `data/…` and
> `figures/…` are used throughout.

---

## 2. Folder structure

```
pH_VMS_supp_MATLAB_code/
├── Tutorial_1.mlx            Interactive notebook: symbolic pH model derivation
├── Tutorial_2.mlx            Interactive notebook: RST model + GUI walkthrough
├── VMS_gui_ode45.m           Interactive GUI to simulate the Lagrangian (RST) model
├── pH_VMS_comparison.m       Re-simulates the pH model and plots the comparison figures
├── data/                     Recorded simulation histories (.mat) + saved symbolic model
│   ├── tutorial_1.mat        Symbolic matrices: M_b, M_bm, M_m, params, q_sym
│   └── simulation_history_*.mat
├── figures/                  Output figures (.png and .eps) produced by the comparison script
├── helper-functions/         Project helper functions (subs_struct, screw_axis, …)
└── ModernRobotics-master/    Bundled Modern Robotics library
```

---

## 3. Quick start

1. Open MATLAB and `cd` into this folder:
   ```matlab
   cd('path/to/pH_VMS_supp_MATLAB_code')
   ```
2. Run the comparison script to regenerate the figures from the recorded data:
   ```matlab
   pH_VMS_comparison
   ```
   The script adds `ModernRobotics-master/packages/MATLAB/mr` and
   `helper-functions/` to the path automatically, loads a recorded scenario from
   `data/`, re-simulates the pH model, and saves the comparison plots into
   `figures/`.

---

## 4. The two interactive tutorials

The `.mlx` Live Scripts provide a guided, narrated walkthrough and are the
recommended entry point.

- **`Tutorial_1.mlx`** — symbolically derives the VMS kinematics and dynamic matrices (base inertia `M_b`, coupling `M_bm`,
  manipulator inertia `M_m`). The resulting symbolic matrices and numeric parameters are
  saved to `data/tutorial_1.mat` and are used directly by
  `pH_VMS_comparison.m`.

- **`Tutorial_2.mlx`** — builds the `rigidBodyTree` representation of the planar
  two-link VMS with the Robotics System Toolbox and demonstrates the interactive
  GUI used to produce the Lagrangian reference trajectories.

To open them:
```matlab
open Tutorial_1.mlx
open Tutorial_2.mlx
```

---

## 5. Generating new Lagrangian (reference) data — `VMS_gui_ode45`

`VMS_gui_ode45(robot, mode)` opens an interactive GUI that integrates the
Lagrangian dynamics with `ode45` (fixed step `dt = 0.01 s`).

```matlab
% `robot` is the rigidBodyTree built in Tutorial_2.mlx
VMS_gui_ode45(robot, '2d');   % '2d' = planar VMS, '3d' = spatial VMS
```

In the GUI you set:
- initial base pose and joint angles,
- initial joint velocities `qd0` (e.g. `[5 -5]`),
- external joint torques `tau` (e.g. `[10 -10]`),
- final simulation time.

Pressing **Simulate** runs the integration and **automatically saves** the full
state history to a timestamped file:
```
data/simulation_history_YYYYMMDD_HHMMSS.mat
```
This file stores `tVec`, `dt`, `config_history`, `twist_history`, `ext_forces`,
and the GUI plotting histories — exactly the variables that
`pH_VMS_comparison.m` expects.

---

## 6. Reproducing the paper figures — `pH_VMS_comparison`

`pH_VMS_comparison.m` performs the core comparison:

1. Loads the symbolic model (`data/tutorial_1.mat`) and a recorded scenario
   (`data/simulation_history_*.mat`).
2. **Post-processes the Lagrangian run** into the pH momentum coordinates
   `p_hat`, `pi_hat` (using the diffeomorphism of Eq. *diffeomorphism_phi*).
3. **Re-simulates the port-Hamiltonian model** from the same initial state using
   an explicit Euler integrator with the same `dt = 0.01 s`.
4. Overlays the two solutions (Lagrangian = solid, pH = dashed) and saves the
   figures to `figures/`.

### Selecting a scenario

Near the top of the script, choose the scenario to load:

```matlab
scenario = 'simulation_history_20260625_150329'; % Scenario 1
% scenario = 'simulation_history_20260625_150158'; % Scenario 2
runSimulation = true;   % true: regenerate pH histories and append them to the .mat
```

- Set `runSimulation = true` to (re)compute the pH trajectories and append them
  to the scenario file.
- Set `runSimulation = false` to only re-plot already-stored results (faster).

### Output files

For the selected `scenario`, the script writes both `.png` and `.eps` versions:

```
figures/<scenario>_q_comparison.{png,eps}        % joint trajectories q(t)
figures/<scenario>_p_hat_comparison.{png,eps}    % base locked momentum p_hat(t)
figures/<scenario>_pi_hat_comparison.{png,eps}   % manipulator momentum pi_hat(t)
```

---

## 7. Mapping code outputs to `simulations.tex`

The two scenarios in the manuscript correspond to the recorded data files as
follows:

| Manuscript scenario | Description | Data file |
|---|---|---|
| **Scenario 1** (Fig. `sc1_2x2_results`) | Shifted base `ξx = -1 m`, initial joint velocities `qd = (5, -5)` rad/s, zero applied torque (free motion under non-zero initial momentum). | `data/simulation_history_20260625_150329.mat` |
| **Scenario 2** (Fig. `sc2_2x2_results`) | Start from rest with zero momentum, constant joint torques `tau = (10, -10)` Nm (momentum-conservation demonstration). | `data/simulation_history_20260625_150158.mat` |


### Step-by-step to reproduce both figure sets

```matlab
cd('path/to/pH_VMS_supp_MATLAB_code')

% --- Scenario 1 ---
% In pH_VMS_comparison.m set:
%   scenario = 'simulation_history_20260625_150329';
%   runSimulation = true;
pH_VMS_comparison

% --- Scenario 2 ---
% In pH_VMS_comparison.m set:
%   scenario = 'simulation_history_20260625_150158';
%   runSimulation = true;
pH_VMS_comparison
```

Then collect the `q`, `p_hat`, and `pi_hat` comparison figures from `figures/`
and place/rename them as the `results_sc1_*` and `results_sc2_*` files used by
the LaTeX source.

---

## 8. Generating new scenarios

1. Build the `robot` model (run `Tutorial_2.mlx`).
2. Launch the GUI: `VMS_gui_ode45(robot, '2d')`.
3. Set the initial conditions / torques, run **Simulate** — this writes a new
   `data/simulation_history_*.mat`.
4. Put that file name into the `scenario` variable of `pH_VMS_comparison.m` and
   run it to obtain the Lagrangian-vs-pH comparison figures.

---

## 9. License

The bundled Modern Robotics library retains its original license; see
[ModernRobotics-master/LICENSE](ModernRobotics-master/LICENSE).
