# SCE 562: Intelligent Systems and Control — Term Project (Term 261)

## Reproduction and Critical Evaluation of ANFIS-PID Trajectory Tracking Control for a 6-DOF Quadcopter UAV

**Author:** Afsah Hyder (Student ID: `g202620400`)  
**Institution:** Department of Systems Engineering, King Fahd University of Petroleum and Minerals (KFUPM)  
**Reference Paper:** M. A. Baharuddin et al., *“Design and Simulation of ANFIS-PID for Trajectory Tracking Control of a Quadcopter UAV,”* Jurnal Kejuruteraan, vol. 38, no. 4, pp. 1757–1771, July 2026.

---

## 1. Software and Toolbox Requirements

- **MATLAB release:** `MATLAB R2026a`
- **Required toolboxes:**
  - `Simulink`
  - `Fuzzy Logic Toolbox`
- **Solver configuration** (preconfigured inside the `.slx` files):
  - **Type:** Fixed-step
  - **Solver:** `ode4` (fourth-order Runge–Kutta)
  - **Step size:** `0.01` seconds

---

## 2. Repository and File Structure

| File name | Description |
| :--- | :--- |
| `quadcopter_model_org_Training.slx` | Baseline Pure PID 6-DOF quadcopter Simulink model with `To Workspace` logging blocks (`p_x`, `i_x`, `d_x`, ..., `d_psi`) for offline data collection and baseline closed-loop comparison (`simout`, `refout`). |
| `prepare_anfis_data.m` | Preprocesses raw Simulink `timeseries` outputs from `out` into 18 formatted `[e, de/dt, u_PID]` training matrices (`data_x_p` through `data_psi_d`). |
| `train_anfis_models.m` | Initializes 18 Takagi–Sugeno fuzzy controllers using `genfisOptions('GridPartition')` with seven Gaussian membership functions per input and linear consequents, trains each controller offline using `anfis` for 200 epochs, and exports `trained_quad_anfis.mat`. |
| `trained_quad_anfis.mat` | Pretrained workspace archive containing all 18 converged `sugfis` controllers (`fis_x_p` through `fis_psi_d`). |
| `quadcopter_model_org.slx` | Main closed-loop ANFIS-PID Simulink model implementing the cascaded guidance controller, 18 parallel Takagi–Sugeno fuzzy blocks, altitude output scaling (`alpha_z = 0.2`), and actuator torque saturation (`[-10, 10] N·m`). |
| `evaluate_trajectories.m` | One-click master evaluation script. It loads `trained_quad_anfis.mat`, runs both Pure PID and ANFIS-PID, generates 3D and 2D trajectory-tracking plots, and prints rise time, settling time, percentage overshoot, and ITAE metrics. |

---

## 3. Quick-Start Execution Guide

Because `trained_quad_anfis.mat` is included in the archive, the ANFIS training pipeline does not need to be rerun to reproduce the closed-loop results.

1. Open `MATLAB R2026a` and set the **Current Folder** to the extracted project directory.
2. Open `evaluate_trajectories.m` and click **Run**, or enter the following command in the MATLAB Command Window:

   ```matlab
   evaluate_trajectories
   ```

3. The script will automatically:

   - Load all 18 trained fuzzy inference systems from `trained_quad_anfis.mat`.
   - Simulate the **Pure PID baseline** using `quadcopter_model_org_Training.slx`.
   - Simulate the **ANFIS-PID controller** using `quadcopter_model_org.slx`.
   - Render side-by-side **3D trajectory** and **2D top-down flight-envelope** figures.
   - Print the formatted rise time (`TR`), settling time (`TS`), percentage overshoot (`OP`), and ITAE metrics in the Command Window.

---

## 4. Full From-Scratch Reproduction Pipeline (Optional)

To regenerate the training dataset and retrain all 18 ANFIS controllers:

1. **Collect training data:** Open `quadcopter_model_org_Training.slx`, use `StopTime = 150` with the Published PID gains, and run the simulation so that the simulation output object `out` contains the logged signals.
2. **Format the training matrices:** Run `prepare_anfis_data.m` to extract `data_x_p` through `data_psi_d`.
3. **Train the 18 ANFIS controllers:** Run `train_anfis_models.m`. This overwrites `trained_quad_anfis.mat` with the newly trained controllers.
4. **Evaluate closed-loop performance:** Run `evaluate_trajectories.m`. For the single-lap circular benchmark, use `StopTime = 25`.

---

## 5. Switching Between Benchmark Trajectories

The project supports the five benchmark trajectories reported in Table 2 of the reference paper: **Circular**, **Helical**, **Lemniscate**, **Square**, and **Zigzag**.

1. Open the `Reference` subsystem inside both `quadcopter_model_org.slx` and `quadcopter_model_org_Training.slx`.
2. Update the four reference channels (`Xd`, `Yd`, `Zd`, and `psid`) using the equations or waypoints documented in Section IV-B of the project report.
3. Save both models using `Ctrl + S`.
4. Update `traj_name` and `stop_time` at the top of `evaluate_trajectories.m` using the appropriate values:

   | Trajectory | `stop_time` (s) |
   | :--- | ---: |
   | Circular | `25` |
   | Helical | `60` |
   | Lemniscate | `60` |
   | Square | `120` |
   | Zigzag | `160` |

5. Run `evaluate_trajectories.m`.

---

## 6. Key Reproduction Adjustments Documented in the Report

- **Torque saturation (`[-10, 10] N·m`):** Saturation was added to `U2`, `U3`, and `U4` before the `RotorSpeed` and `Rotational` subsystems. This prevented the `Int_dphi` numerical divergence produced by the large initial position error.

- **Altitude ANFIS-output scaling (`alpha_z = 0.2`):** Scaling was applied to the three fuzzy outputs inside `Controller/PIDz`. This mitigated the effective gain increase caused by adding the learned ANFIS branches in parallel with the conventional PID branches and reduced vertical takeoff overshoot from `94.94%` to `4.77%`.

- **ANFIS input-Mux interpretation:** In the reproduced model, the proportional ANFIS blocks receive `[e(t), de/dt]`. Figure 11 of the reference paper appears to show `[e(t), e(t)]`; this is treated as an apparent diagram discrepancy rather than a confirmed error in the authors' implementation.

---

## 7. Reproduced Evaluation Outputs

For each selected trajectory, `evaluate_trajectories.m` produces:

- A 3D reference-versus-response trajectory plot.
- A 2D top-down flight-envelope plot.
- A quantitative Pure PID versus ANFIS-PID comparison using:
  - Rise time (`TR`).
  - Settling time (`TS`), where meaningful.
  - Percentage overshoot (`OP`).
  - Integral of Time-weighted Absolute Error (`ITAE`).

For continuously varying horizontal references, a conventional step-response settling time is not meaningful. In these cases, the script may report `NaN`; this does not indicate that the simulation failed.

---

## 8. Notes on Reproducibility

- Run both controllers with identical trajectory definitions, initial conditions, solver settings, and simulation times.
- Do not add an external gravity-feedforward term unless the controller and ANFIS training convention are modified consistently. Adding `+mg` to the supplied trained controller changes its operating point and may cause instability.
- The supplied ANFIS controllers were trained offline using PID-generated data. Retraining is required if the controller structure, input convention, or operating range is changed substantially.
- The Square and Zigzag trajectories contain sharp direction changes that are outside the smooth sinusoidal training distribution. Their results should therefore be interpreted as generalization tests.

---

## 9. Reference

M. A. Baharuddin et al., “Design and Simulation of ANFIS-PID for Trajectory Tracking Control of a Quadcopter UAV,” *Jurnal Kejuruteraan*, vol. 38, no. 4, pp. 1757–1771, July 2026.

