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
