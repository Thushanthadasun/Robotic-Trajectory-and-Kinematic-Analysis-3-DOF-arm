#  3-DOF Robotic Manipulator Simulation

## 🎯 Overview

This project presents a comprehensive MATLAB-based simulation of a **3-Degree-of-Freedom (3-DOF) Robotic Manipulator** with complete kinematic analysis. The robot tracks a circular trajectory in 3D space while providing real-time visualization of joint positions, velocities, and end-effector motion.

### Key Highlights:
- ✅ **Analytical Inverse Kinematics** - Closed-form solution for real-time control
- ✅ **Smooth Trajectory Planning** - Cubic polynomial time scaling
- ✅ **Real-Time Visualization** - 3D animation with state monitoring
- ✅ **Professional Graphics** - Publication-ready visualizations
- ✅ **Infinite Loop Operation** - Continuous demonstration mode

---

## 🚀 Features

- **Forward Kinematics Engine** using Denavit-Hartenberg (D-H) convention
- **Inverse Kinematics Solver** with reachability verification
- **Cubic Polynomial Trajectory Generation** for smooth motion
- **Real-Time Joint Velocity Computation**
- **3D Robot Visualization** with gradient-colored links
- **Simultaneous Multi-Plot Display**:
  - Joint position profiles
  - Joint velocity profiles
  - 3D workspace trajectory
- **Infinite Loop Animation** for demonstrations
- **Professional Color Scheme** suitable for presentations

---

## 🧮 Mathematical Theory

### Forward Kinematics

Forward kinematics maps joint angles **θ = [θ₁, θ₂, θ₃]ᵀ** to end-effector position **P = [x, y, z]ᵀ**.

#### D-H Parameter Table

| Joint | aᵢ₋₁ | αᵢ₋₁ | dᵢ  | θᵢ  |
|-------|------|------|-----|-----|
| 1     | 0    | 0°   | L₁  | θ₁* |
| 2     | 0    | 90°  | 0   | θ₂* |
| 3     | L₂   | 0°   | 0   | θ₃* |

*Variable joint angles

#### End-Effector Position Equations
```
x = L₂·cos(θ₂)·cos(θ₁) + L₃·cos(θ₂ + θ₃)·cos(θ₁)

y = L₂·cos(θ₂)·sin(θ₁) + L₃·cos(θ₂ + θ₃)·sin(θ₁)

z = L₁ + L₂·sin(θ₂) + L₃·sin(θ₂ + θ₃)
```

---

### Inverse Kinematics

Given desired position **P = [x, y, z]ᵀ**, compute joint angles **θ = [θ₁, θ₂, θ₃]ᵀ**.

#### Step 1: Base Joint (θ₁)
```
θ₁ = atan2(y, x)
```

Projects the target onto the XY plane and computes base rotation.

#### Step 2: Planar Projection
```
r = √(x² + y²)           # Radial distance
z' = z - L₁              # Height above base
```

#### Step 3: Elbow Joint (θ₃) - Law of Cosines
```
D = (r² + z'² - L₂² - L₃²) / (2·L₂·L₃)

θ₃ = atan2(√(1 - D²), D)
```

**Reachability Condition:** `|D| ≤ 1`

#### Step 4: Shoulder Joint (θ₂)
```
θ₂ = atan2(z', r) - atan2(L₃·sin(θ₃), L₂ + L₃·cos(θ₃))
```

---

### Trajectory Planning

#### Cubic Polynomial Time Scaling

Ensures smooth motion with zero velocity at start and end:
```
s(t) = 3(t/T)² - 2(t/T)³        t ∈ [0, T]
```

**Boundary Conditions:**
- `s(0) = 0`, `ṡ(0) = 0` → Starts from rest
- `s(T) = 1`, `ṡ(T) = 0` → Ends at rest

#### Velocity Profile
```
ṡ(t) = (6t/T²)(1 - t/T)
```

Creates an S-curve velocity profile - industry standard for smooth motion.

#### Circular Path Definition
```
x(φ) = 0.4 m              (constant)
y(φ) = 0.5 + 0.4·cos(φ)   (circle center + radius)
z(φ) = 1.0 + 0.4·sin(φ)   (circle center + radius)

φ(t) = s(t)·2π            (path parameter)
```

---

### Velocity Analysis

Joint velocities computed using **backward finite difference**:
```
θ̇ᵢ(k) ≈ [θᵢ(k) - θᵢ(k-1)] / Δt
```

Where `Δt = 0.05` seconds (20 Hz sampling rate).

---




| Parameter | Value | Description |
|-----------|-------|-------------|
| **Base Link (L₁)** | 1.0 m | Vertical base height |
| **Upper Arm (L₂)** | 0.5 m | Shoulder to elbow |
| **Forearm (L₃)** | 0.5 m | Elbow to end-effector |
| **Total Reach** | ~2.0 m | Maximum workspace radius |
| **Degrees of Freedom** | 3 | θ₁, θ₂, θ₃ |
| **Trajectory Type** | Circular | YZ-plane, R = 0.4 m |
| **Cycle Time** | 30 s | One complete circle |
| **Update Rate** | 20 Hz | Real-time control |

### Joint Ranges
```
θ₁ ∈ [-π, π]         → Base rotation (360°)
θ₂ ∈ [-π/2, π/2]     → Shoulder joint
θ₃ ∈ [0, π]          → Elbow joint (elbow-up configuration)
