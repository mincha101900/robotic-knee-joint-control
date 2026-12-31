# Physics-Based Modeling and PD Control of a Simplified Robotic Knee Joint

**A Python-based numerical study of rigid-body dynamics, feedback control, model uncertainty, and actuator torque limits.**

## Project Overview

This project models a simplified robotic knee joint as a single-degree-of-freedom (1-DOF) rigid rod rotating in a vertical plane. The equation of motion is derived using Euler–Lagrange mechanics and integrated numerically in Python.

The study investigates passive oscillation, viscous damping, conventional PD control, gravity-compensated PD control, sensitivity to errors in estimated lower-leg mass, and the effects of motor torque saturation.

**Scope:** All results are from numerical simulations of a simplified model; no physical robot or human-subject experiment was conducted.

## Research Objectives

- Derive the joint dynamics from kinetic and potential energy.
- Verify the passive model using conservation of mechanical energy.
- Examine energy dissipation caused by viscous damping.
- Compare conventional PD control with model-based gravity compensation.
- Quantify tracking error, overshoot, settling time, and RMS motor torque.
- Assess sensitivity to mass-estimation error and actuator torque limits.

## Physical Model

The thigh is fixed, and the lower leg is modeled as a uniform rigid rod hinged at the knee. Positive joint angles are measured from the vertically downward direction.

| Parameter | Symbol | Value |
|---|---|---:|
| Lower-leg mass | `m` | 3.5 kg |
| Lower-leg length | `L` | 0.42 m |
| Gravitational acceleration | `g` | 9.81 m/s² |
| Knee-axis moment of inertia | `I = mL²/3` | 0.2058 kg·m² |
| Viscous damping coefficient | `b` | 0.05 N·m·s/rad |
| Desired joint angle | `theta_d` | 30° |

The damping coefficient is **assumed**, not estimated from experimental measurements. The model neglects the foot, muscles, ligaments, sensor noise, and actuator dynamics.

### Equation of Motion

The Euler–Lagrange formulation, with an added viscous damping term, gives

```math
I\ddot{\theta} = \tau_m - \frac{mgL}{2}\sin\theta - b\dot{\theta}
```

where `theta` is the knee angle, `tau_m` is the applied motor torque, and `b` is the viscous damping coefficient. The undamped passive model uses `tau_m = 0` and `b = 0`.

## Controller Design

### Conventional PD Control

```math
\tau_m = K_p(\theta_d-\theta)-K_d\dot{\theta}
```

Because gravity acts on the joint, conventional PD control generally needs a nonzero position error to generate the torque required at a nonzero target angle.

### Gravity-Compensated PD Control

```math
\tau_m = K_p(\theta_d-\theta)-K_d\dot{\theta}+\frac{mgL}{2}\sin\theta
```

With accurate model parameters and sufficient available motor torque, the gravity-compensation term cancels the gravitational load in the closed-loop model.

## Simulation Results

### 1. Passive Dynamics and Energy Conservation

The undamped joint exchanges kinetic and potential energy while maintaining nearly constant total mechanical energy. Over the five-second simulation, the maximum absolute relative energy error was approximately **7.77 × 10⁻⁷%**.

![Kinetic, potential, and total energy during passive motion](figures/energy_conservation.png)

### 2. Viscous Damping

Adding viscous damping reduces the oscillation amplitude as mechanical energy is dissipated.

![Passive knee-joint motion with viscous damping](figures/damped_motion.png)

### 3. Conventional PD vs. Gravity Compensation

With `Kp = 20` and `Kd = 2`, conventional PD control settles near **22.20°**, about **7.80° below** the 30° target. The gravity-compensated controller settles at **30°** under nominal conditions.

![Conventional and gravity-compensated PD responses](figures/gravity_compensation.png)

### 4. Controller Performance Comparison

Three controller configurations were evaluated using the same simplified robotic knee-joint model.

| Performance metric | Conventional PD | Gravity PD (Kd=2) | Gravity PD (Kd=5) |
|---|---:|---:|---:|
| Steady-state angle (deg) | 22.1965 | 30.0000 | 30.0000 |
| Absolute tracking error (deg) | 7.8035 | ≈ 0 | ≈ 0 |
| Refined peak angle (deg) | 27.0669 | 34.7683 | 30.0000 |
| Final-value overshoot (%) | 21.9425 | 15.8943 | 0.0000 |
| Time-integrated RMS torque (N·m) | 2.803676 | 3.617234 | 3.499732 |

**Key findings:**

- Conventional PD control exhibits a steady-state tracking error due to uncompensated gravitational torque.
- Gravity compensation eliminates the nominal steady-state error under the assumed ideal model parameters.
- Increasing the derivative gain from 2 to 5 eliminates overshoot in the gravity-compensated system.
- Gravity-compensated control requires greater RMS motor torque than conventional PD control under the tested conditions.

The overshoot percentages are measured relative to each controller's final equilibrium angle, not necessarily the 30° target. In particular, conventional PD control does not exceed the target angle despite exhibiting a 21.9425% final-value overshoot.

Peak angles were refined using dense-output interpolation and angular-velocity zero crossings. RMS motor torque was estimated by numerical time integration over the 0–5 s simulation interval.

## Mass Uncertainty Analysis

The sensitivity of the gravity-compensated PD controller to mass-estimation errors was investigated by varying the actual lower-leg mass from 3.0 kg to 5.0 kg while keeping the controller's estimated mass fixed at 3.5 kg.

The actual mass affects both gravitational torque and the joint's moment of inertia, whereas the gravity-compensation term continues to use the nominal mass estimate.

### Simulation Results

| Actual mass (kg) | Equilibrium angle (deg) | Signed tracking error (deg) |
|---|---:|---:|
| 3.0 | 31.5437 | −1.5437 |
| 3.5 | 30.0000 | 0.0000 |
| 4.0 | 28.5880 | +1.4120 |
| 4.5 | 27.2937 | +2.7063 |
| 5.0 | 26.1047 | +3.8953 |

Signed tracking error is defined as the desired angle minus the equilibrium angle. All five simulated responses satisfied the notebook's steady-state checks and agreed with the calculated static equilibria.

### Linearized Equilibrium Analysis

At equilibrium, the proportional feedback torque balances the gravitational torque mismatch:

```math
K_p(\theta_d-\theta_{\mathrm{eq}})
=
(m_{\mathrm{actual}}-m_{\mathrm{estimated}})
\frac{gL}{2}\sin\theta_{\mathrm{eq}}.
```

Defining the mass-estimation error as \(\Delta m=m_{\mathrm{actual}}-m_{\mathrm{estimated}}\) and the signed tracking error as \(e=\theta_d-\theta_{\mathrm{eq}}\), a first-order approximation gives

$$
e\approx
\frac{\Delta m(gL/2)\sin\theta_d}
{K_p+\Delta m(gL/2)\cos\theta_d}.
$$

The linearized model closely matched the numerical simulations. The maximum absolute difference between simulated and predicted tracking-error magnitudes was **0.00866450°** over the tested mass range.

### Interpretation of Asymmetric Errors

Equal positive and negative mass-estimation errors do not necessarily produce equal tracking-error magnitudes.

For example, an error of −0.5 kg produced a signed tracking error of −1.5437°, whereas an error of +0.5 kg produced +1.4120°. Their absolute magnitudes differ by approximately **0.1317°**.

This asymmetry is explained by the effective restoring stiffness in the first-order approximation:

```math
K_{\mathrm{eff}}
=
K_p+\Delta m\frac{gL}{2}\cos\theta_d.
```

At the tested target angle of 30°, a positive mass-estimation error increases this effective stiffness, while a negative error decreases it. Consequently, the tracking-error magnitude depends on both the magnitude and sign of the mass-estimation error.

The asymmetry is already present in the linearized relationship and therefore cannot be attributed exclusively to higher-order nonlinear effects.

### Numerical and Analytical Comparison

![Mass uncertainty analysis with linearized prediction residuals](figures/report/figure_04_mass_uncertainty.png)

The upper panel compares simulated absolute tracking errors with the linearized predictions. The lower panel shows the prediction residuals, demonstrating close agreement between the numerical simulation and the first-order approximation.


## Actuator Torque Saturation

Actuator torque saturation was investigated by limiting the delivered motor torque while allowing the gravity-compensated PD controller to calculate its unconstrained torque request.

The delivered torque is defined as

```math
\tau_m = \mathrm{clip}\left(
\tau_{\mathrm{req}},
-\tau_{\max},
+\tau_{\max}
\right)
```

Two symmetric torque limits, ±5 N·m and ±3 N·m, were examined.

### 1. Moderate Saturation: ±5 N·m

The motor torque required to maintain the 30° target under nominal conditions is approximately **3.6052 N·m**. Therefore, a ±5 N·m actuator can provide sufficient steady-state torque to reach and hold the target.

| Performance metric | No saturation | ±5 N·m limit |
|---|---:|---:|
| Final angle | 30.0000° | 30.0000° |
| Interpolated 2% settling time | 0.84685 s | 0.85881 s |
| Steady-state tracking error | ≈ 0° | ≈ 0° |

The actuator initially remains at its positive torque limit until approximately **0.04336 s**.

Although the torque constraint changes the transient response, both configurations eventually reach the same target. The settling-time increase is approximately **11.96 ms**.

![Joint angle and requested versus delivered motor torque under the 5 Nm limit](figures/report/figure_05_torque_saturation.png)

The figure compares the joint-angle responses and shows the distinction between requested and delivered motor torque.

### 2. Severe Saturation: ±3 N·m

A ±3 N·m motor cannot maintain the 30° target because the required holding torque exceeds the actuator limit.

At the positive saturated equilibrium, the maximum delivered motor torque balances the gravitational load:

```math
\tau_{\max}=\frac{mgL}{2}\sin\theta_{\mathrm{eq}}.
```

The resulting equilibrium angle is

```math
\theta_{\mathrm{eq}}
=\sin^{-1}\left(\frac{\tau_{\max}}{mgL/2}\right)
\approx 24.586627^\circ.
```

| Metric | Result |
|---|---:|
| Theoretical equilibrium angle | 24.586627° |
| Simulated angle at 80 s | 24.586684° |
| Absolute angle difference | 0.000057° |
| Angular velocity at 80 s | −2.23 × 10⁻⁵ rad/s |
| Steady-state criterion over the final 1 s | Passed |

### 3. Torque Saturation History

The ±3 N·m simulation exhibits three distinct operating intervals.

| Time interval | Actuator state |
|---|---|
| 0–0.097198 s | Positive saturation |
| 0.097198–0.553063 s | Unsaturated |
| 0.553063–80 s | Positive saturation |

After approximately **0.553063 s**, the actuator remains positively saturated throughout the remainder of the 80-second simulation.

Near the final equilibrium, the controller requests approximately **4.8896 N·m**, while the actuator delivers only **3 N·m**.

During sustained saturation, the delivered motor torque is fixed at its limit. Consequently, the controller's derivative-feedback term cannot independently modify the delivered torque. The assumed physical viscous damping remains active and contributes to the gradual decay of oscillations.

### 4. Long-Term Convergence

The 40-second simulation did not satisfy the specified steady-state criterion. Extending the simulation to 80 seconds confirmed convergence toward the theoretical saturated equilibrium within the adopted numerical threshold.

![Long-term convergence under severe torque saturation](figures/report/figure_06_long_term_convergence.png)

These results demonstrate that actuator torque limits can alter both transient performance and the achievable equilibrium angle. When available motor torque is insufficient to balance gravity at the desired position, nominal gravity compensation cannot eliminate the resulting tracking error.


## Tools and Libraries

- Python 3
- NumPy
- SciPy (`solve_ivp`, `brentq`)
- SymPy
- Matplotlib
- JupyterLab

## Repository Structure

```text
robotic-knee-joint-control/
├── notebooks/
│   └── robotic_knee_dynamics_pd_control_v2.ipynb
├── figures/
│   ├── energy_conservation.png
│   ├── damped_motion.png
│   ├── gravity_compensation.png
│   ├── derivative_gain_comparison.png
│   ├── mass_uncertainty.png
│   └── torque_saturation.png
├── README.md
└── .gitignore
```

## How to Run

1. Clone the repository and enter the notebook folder:

   ```bash
   git clone https://github.com/mincha101900/robotic-knee-joint-control.git
   cd robotic-knee-joint-control/notebooks
   ```

   *For a private repository, cloning requires an account with access.*

2. Install the Python packages:

   ```bash
   python -m pip install numpy scipy sympy matplotlib jupyterlab
   ```

3. Start JupyterLab:

   ```bash
   jupyter lab
   ```

4. Open `robotic_knee_dynamics_pd_control_v2.ipynb` and run the cells sequentially from the top.

The notebook uses relative paths such as `../figures` when exporting images. Launch JupyterLab from the `notebooks` folder, or adjust those paths for your working directory.

## Technical Report

A detailed technical report is available, including the mathematical derivation, controller performance comparison, mass-uncertainty analysis, actuator torque saturation, numerical methods, and discussion of model limitations.

**[Download the Technical Report (PDF)](Robotic_Knee_Joint_Technical_Report.pdf)**

The report documents the numerical results associated with the reference Notebook revision `15daa64a8f9eeb59fb2e314b707f60d4d54cdab0`.

## Numerical Methods and Reproducibility

### Numerical Integration

The equations of motion were numerically integrated using `scipy.integrate.solve_ivp` with the default **RK45** method, an adaptive explicit Runge–Kutta method of order 5(4).

| Numerical setting | Value |
|---|---|
| Integration method | RK45 |
| Relative tolerance (`rtol`) | `1e-9` |
| Absolute tolerance (`atol`) | `1e-11` |
| Standard simulation interval | 0–5 s |
| Extended simulation intervals | 0–40 s and 0–80 s |
| Standard output sampling interval | 0.01 s |
| Initial joint angle | 0° |
| Initial angular velocity | 0 rad/s |

The solver tolerances control local numerical integration errors and do not independently guarantee global solution accuracy.

### Refined Performance Metrics

To improve measurement accuracy beyond the sampled simulation output, the following methods were implemented:

- **Peak angle and overshoot:** Dense-output interpolation combined with `scipy.optimize.brentq` to locate angular-velocity zero crossings.
- **Settling time:** The final crossing of the ±2% target-angle tolerance band was refined using continuous solution interpolation and root finding.
- **RMS motor torque:** The squared torque was integrated numerically over the 0–5 s interval using 5,001 evaluation points and the trapezoidal rule.
- **Mass uncertainty:** Simulated equilibrium angles were compared against static equilibrium calculations and a first-order analytical approximation.
- **Torque saturation:** Saturation transitions were identified by locating the crossings of the requested torque and the actuator limits.
- **Long-term convergence:** Extended simulations were used to verify steady-state behavior under the ±3 N·m torque limit.

### Reproducing the Results

The complete simulation workflow is available in the Jupyter Notebook:

[Open the simulation notebook](notebooks/robotic_knee_dynamics_pd_control_v2.ipynb)

For an immutable reference to the model and numerical analyses documented in this project, use the following notebook revision:

`15daa64a8f9eeb59fb2e314b707f60d4d54cdab0`

[View the reference revision](https://github.com/mincha101900/robotic-knee-joint-control/commit/15daa64a8f9eeb59fb2e314b707f60d4d54cdab0)

The README may evolve independently of this notebook revision. Exact dependency versions have not been pinned, so reproducing the results on another environment may require compatible Python package versions.

All results represent **numerical verification of an assumed physical model**, not experimental validation against a physical robotic knee joint.

## Limitations and Future Work

This is a simplified numerical model rather than an experimentally validated robotic knee. Its assumptions include one rotational degree of freedom, a uniform-rod lower leg, ideal state measurements, and instantaneous commanded motor torque (subject to saturation where specified). The damping coefficient was selected as a modeling assumption.

Potential extensions include experimental parameter identification, non-ideal actuator dynamics, more realistic friction and sensor models, multi-degree-of-freedom leg dynamics, and robust or adaptive control methods.

## Conclusion

This project combines rigid-body dynamics, numerical integration, and feedback control to study a simplified robotic knee joint. The simulations show that model-based gravity compensation removes nominal steady-state tracking error, while mass-estimation errors and actuator torque limits reveal practical limitations of the controller.
