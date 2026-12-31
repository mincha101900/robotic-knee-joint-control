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

The actual lower-leg mass was varied while the controller continued to use a fixed mass estimate of **3.5 kg**. Both the actual gravitational torque and moment of inertia change with actual mass.

| Actual mass | Simulated angle at 5 s | Absolute tracking error |
|---|---:|---:|
| 3.0 kg | 31.5437° | 1.5437° |
| 3.5 kg | 30.0000° | 0.0000° |
| 4.0 kg | 28.5880° | 1.4120° |
| 4.5 kg | 27.2937° | 2.7063° |
| 5.0 kg | 26.1047° | 3.8953° |

These simulated responses satisfy the notebook's steady-state checks and agree with their calculated static equilibria. The results demonstrate that mass-estimation error can leave a residual tracking error even with gravity compensation.

![Absolute steady-state tracking error across actual lower-leg masses](figures/mass_uncertainty.png)

## Actuator Torque Saturation

The motor torque was constrained using symmetric saturation limits while the controller continued to request gravity-compensated PD torque.

### ±5 N·m limit

The controller can still reach the 30° target because the torque required to hold that angle is approximately **3.6052 N·m**. Sampled settling time changes from **0.85 s** without saturation to **0.86 s** with the ±5 N·m limit.

![Joint-angle response with and without torque saturation](figures/torque_saturation.png)

### ±3 N·m limit

A motor limited to ±3 N·m cannot hold the 30° target. On the positive saturated equilibrium branch, the gravitational load balances the maximum available positive motor torque:

```math
3 = \frac{mgL}{2}\sin\theta_{\mathrm{eq}}
```

Therefore,

```math
\theta_{\mathrm{eq}} = \sin^{-1}\!\left(\frac{\tau_{\max}}{mgL/2}\right) \approx 24.5866^\circ
```

| Metric | Result |
|---|---:|
| Theoretical equilibrium angle | 24.586627° |
| Simulated angle at 80 s | 24.586684° |
| Absolute angle difference at 80 s | 0.000057° |
| Angular velocity at 80 s | −2.23 × 10⁻⁵ rad/s |
| Steady-state test over the final 1 s | Passed |

The 40-second response did **not** meet the notebook's steady-state criterion; extending the simulation to 80 seconds confirmed that the response satisfies it. This illustrates the slow convergence that can occur under sustained torque saturation.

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

## Limitations and Future Work

This is a simplified numerical model rather than an experimentally validated robotic knee. Its assumptions include one rotational degree of freedom, a uniform-rod lower leg, ideal state measurements, and instantaneous commanded motor torque (subject to saturation where specified). The damping coefficient was selected as a modeling assumption.

Potential extensions include experimental parameter identification, non-ideal actuator dynamics, more realistic friction and sensor models, multi-degree-of-freedom leg dynamics, and robust or adaptive control methods.

## Conclusion

This project combines rigid-body dynamics, numerical integration, and feedback control to study a simplified robotic knee joint. The simulations show that model-based gravity compensation removes nominal steady-state tracking error, while mass-estimation errors and actuator torque limits reveal practical limitations of the controller.
