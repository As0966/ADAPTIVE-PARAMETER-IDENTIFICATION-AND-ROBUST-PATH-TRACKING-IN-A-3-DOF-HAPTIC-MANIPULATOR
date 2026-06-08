# Adaptive Parameter Identification and Robust Path Tracking in a 3-DOF Haptic Manipulator

> **A Comparative Analysis of PID, SMC, and DCAL Controllers Under Harmonic Perturbations**

[![Status: Accepted for Publication](https://img.shields.io/badge/Status-Accepted%20for%20Publication-brightgreen?style=flat-square)](https://github.com/As0966/ADAPTIVE-PARAMETER-IDENTIFICATION-AND-ROBUST-PATH-TRACKING-IN-A-3-DOF-HAPTIC-MANIPULATOR)
[![MATLAB/Simulink](https://img.shields.io/badge/MATLAB-Simulink-FF6600?style=flat-square&logo=mathworks)](https://www.mathworks.com/)
[![Platform: Touch Haptic Device](https://img.shields.io/badge/Platform-Touch%20Haptic%20Device-4A90D9?style=flat-square)](https://www.3dsystems.com/haptics-devices/touch)
[![DOF: 3-DOF](https://img.shields.io/badge/System-3--DOF%20Manipulator-9B59B6?style=flat-square)]()
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow?style=flat-square)](LICENSE)

---

<div align="center">

**Bayisa Ligaba JANKA¹ &nbsp;·&nbsp; Kamil ÇETİN¹˒²˒***

¹ Department of Electrical and Electronics Engineering, İzmir Katip Çelebi University, İzmir, Türkiye  
² Smart Factory Systems Application and Research Center (AFSUAM), İzmir Katip Çelebi University

*Corresponding author: kamil.cetin@ikcu.edu.tr*

</div>

---

## 📄 Abstract

A **Desired Compensation Adaptive Law (DCAL)**-based controller is developed for trajectory tracking of a 3-DOF Touch haptic manipulator under harmonic disturbances. Conventional PID and Sliding Mode Control (SMC) strategies face limitations in achieving both high tracking accuracy and haptic transparency in nonlinear, configuration-dependent systems.

The proposed DCAL framework introduces **real-time adaptive parameter identification**, enabling dynamic compensation of inertia variations and external perturbations. Evaluated against PID and SMC under a **2 Hz harmonic disturbance**, DCAL achieves:

- ✅ Lowest ITAE of **5.007 rad·s²**
- ✅ Total RMS tracking error of **0.0044 rad**
- ✅ Reduced RMS torque of **0.0609 Nm**

> **Key finding:** Real-time adaptive parameter identification significantly improves tracking accuracy, disturbance rejection, and haptic transparency in nonlinear robotic systems.

**Keywords:** 3-DOF Manipulator · Desired Compensation Adaptive Law · Parameter Identification · PID · Sliding Mode Control · Trajectory Tracking

---

## 🏗️ System Architecture

![Control Architecture](docs/architecture.png)

```
                    ┌──────────────────────────┐
                    │   Reference Trajectory    │
                    │       θd(t), θ̇d, θ̈d     │
                    └────────────┬─────────────┘
                                 │
          ┌──────────────────────▼──────────────────────┐
          │          Controller Selection                │
          │   ┌─────────┐  ┌─────────┐  ┌──────────┐   │
          │   │   PID   │  │   SMC   │  │  DCAL ⭐ │   │
          │   │ Kp·e +  │  │τeq +    │  │Yd·φ̂ +   │   │
          │   │ Kd·ė +  │  │Kr·sgn(r)│  │Kv·r+Kp·e│   │
          │   │ Ki·∫e   │  │         │  │φ̂̇=Γ·Yd·r│   │
          │   └────┬────┘  └────┬────┘  └────┬─────┘   │
          └────────┼────────────┼─────────────┼─────────┘
                   └────────────┼─────────────┘
                                │ τ
          ┌─────────────────────▼───────────────────────┐
          │        3-DOF Touch Haptic Manipulator        │
          │   M(θ)θ̈ + C(θ,θ̇)θ̇ + G(θ) = τ + d(t)    │
          │            d(t) = 2 Hz Harmonic              │
          └─────────────────────┬───────────────────────┘
                                │ θ, θ̇ (measured)
                                └──────────► Error feedback
```

---

## 📐 Mathematical Formulation

### Dynamic Model (Euler-Lagrange)

```
M(θ)θ̈ + C(θ,θ̇)θ̇ + G(θ) = τ
```

| Symbol | Description |
|---|---|
| `M(θ)` | Configuration-dependent inertia matrix (3×3) |
| `C(θ,θ̇)` | Coriolis and centripetal matrix (3×3) |
| `G(θ)` | Gravity vector (3×1) |
| `τ` | Generalized joint torque vector |

### Kinematic Model (D-H Convention)

```
x = −s₁(L₁c₂ + L₂s₃)
y =  L₁s₂ − L₂c₃ + L₃
z =  c₁(L₁c₂ + L₂s₃) − L₄
```

Link lengths: **L₁ = L₂ = 0.135 m** · Offsets: **L₃ = 0.025 m**, **L₄ = 0.170 m**

### Tracking Error Definitions

```
e  = θd − θ          (position error)
ė  = θ̇d − θ̇         (velocity error)
r  = ė + λe          (auxiliary filtered tracking error, λ > 0)
```

---

## 🧠 Control Methodologies

### 1. PID — Baseline Controller

```
τ = Kp·e + Kd·ė + Ki·∫e dt
```

Model-independent. Simple to implement. Performance degrades under strong nonlinearities and harmonic disturbances.

---

### 2. Sliding Mode Control (SMC)

```
τ = τeq + Kr·sgn(r)
τeq = Kp·e + Kd·ė          (equivalent control)
```

Sliding surface defined on the auxiliary tracking error `r`. Robust against bounded uncertainties but may introduce chattering at high gain.

---

### 3. Desired Compensation Adaptive Law (DCAL) ⭐

```
τ = Yd(θd, θ̇d, θ̈d)·φ̂ + Kv·r + Kp·e + Ka·‖e‖²·r
```

**Adaptive update law** (online parameter estimation):

```
φ̂̇ = −Γ · Ydᵀ · r
```

**Why DCAL?**
- Uses **desired** (smooth, noise-free) trajectories in the regressor `Yd` — avoids acceleration measurement noise
- Estimates **10 grouped dynamic parameters** `φ = [k₁, …, k₁₀]ᵀ` online from zero initial conditions
- Lyapunov-stable: guarantees bounded tracking error under bounded disturbances
- Linearity-in-parameters: `M(θ)θ̈ + C(θ,θ̇)θ̇ + G(θ) = Yd(θd,θ̇d,θ̈d)·φ`

---

## 🔬 Device Specifications

| Property | Value |
|---|---|
| Mass of device | 1.8 kg |
| Apparent mass at tip | 45 g |
| Maximum exertable force | 3.3 N |
| Continuous exertable force | 0.88 N |
| Workspace | ~160 × 120 × 70 mm |
| Position resolution | 0.055 mm |
| Backdrive friction | 0.26 N |
| Link lengths (L₁, L₂) | 0.135 m each |
| Base offsets (L₃, L₄) | 0.025 m, 0.170 m |

### Identified Dynamic Parameters

| Parameter | Value | Unit |
|---|---|---|
| k₁ | 0.0028 | kg·m² |
| k₂ | 0.0015 | kg·m² |
| k₃ | 0.0009 | kg·m² |
| k₄ | 0.0012 | kg·m² |
| k₅ | 0.0007 | kg·m² |
| k₆ | 0.0004 | kg·m² |
| k₇ | 0.0002 | kg·m² |
| k₈ | 0.0450 | N·m/rad |
| k₉ | 0.0120 | N·m/rad |
| k₁₀ | 0.0450 | N·m/rad |

---

## 📊 Results

### Overall Performance (2 Hz Harmonic Disturbance)

| Controller | Total RMSE (rad) | ITAE (rad·s²) | RMS Torque (Nm) | Peak Torque (Nm) |
|---|---|---|---|---|
| PID | 0.0076 | 9.035 | 0.0721 | — |
| SMC | 0.0058 | 6.017 | 0.0698 | 0.1193 |
| **DCAL** ⭐ | **0.0044** | **5.007** | **0.0609** | **0.1175** |

### Joint-Level Breakdown (DCAL)

| Joint | Description | RMSE (rad) | RMS Torque (Nm) |
|---|---|---|---|
| Joint 1 | High inertia, horizontal rotation | 0.0044 | 0.0629 |
| Joint 2 | Gravity-dominant, elevation | 0.0034 | 0.0660 |
| Joint 3 | Sensitive to high-frequency disturbance | 0.0051 | — |

> **Note:** Maximum DCAL torque at Joint 2 (0.1175 Nm) remains within the safe device limit of 0.12 Nm, confirming efficient actuator utilization without compromising safety.

### Performance Improvement over PID (DCAL)

| Metric | Improvement |
|---|---|
| RMSE reduction | **42.1%** (0.0076 → 0.0044 rad) |
| ITAE reduction | **44.6%** (9.035 → 5.007 rad·s²) |
| Torque reduction | **15.5%** (0.0721 → 0.0609 Nm) |

---

## 🗂️ Repository Structure

```
.
├── Touch_Haptic_Adaptive_DCAL_Disturbance_RT.slx   # DCAL Simulink model ⭐
├── Touch_Haptic_Adaptive_IARC_RT.slx               # IARC Simulink model
├── Touch_Haptic_Adaptive_Robust_Control.slx         # Robust control model
├── Touch_Haptic_PDC_Disturbance_RT.slx             # PDC Simulink model
├── Touch_Haptic_PIDC_Disturbance_RT.slx            # PID-C Simulink model
├── Touch_Haptic_RC_Disturbance_RT.slx              # RC Simulink model
├── DCAL_Results.csv                                 # DCAL tracking data
├── DCAL_Torque_Results.csv                          # DCAL torque data
├── PID_Results.csv                                  # PID tracking data
├── PID_Torque_Results.csv                           # PID torque data
├── RC_Results.csv                                   # RC tracking data
├── RC_Torque_Results.csv                            # RC torque data
├── ARC_Results.csv                                  # ARC comparison data
├── IRAC_Results.csv                                 # IRAC comparison data
├── PDC_Results.csv                                  # PDC comparison data
├── rms_error.m                                      # MATLAB metrics script
├── rms_torque.m                                     # MATLAB torque analysis
├── docs/
│   └── architecture.png                             # System architecture diagram
└── README.md
```

---

## 🚀 Getting Started

### Prerequisites

- **MATLAB R2021b** or later
- **Simulink** + Real-Time toolbox
- **Touch (PHANToM Omni) Haptic Device** with OpenHaptics SDK 3.4+

### Running the Simulation

```matlab
% 1. Open the DCAL model (recommended)
open('Touch_Haptic_Adaptive_DCAL_Disturbance_RT.slx')

% 2. Set simulation duration (seconds)
%    Default: 30s to capture steady-state adaptive behavior

% 3. Run simulation
sim('Touch_Haptic_Adaptive_DCAL_Disturbance_RT')

% 4. Compute performance metrics
run('rms_error.m')
run('rms_torque.m')
```

### Reproducing the Comparative Results

```matlab
% PID baseline
open('Touch_Haptic_PIDC_Disturbance_RT.slx'); sim(...)

% SMC
open('Touch_Haptic_RC_Disturbance_RT.slx'); sim(...)

% DCAL (best performer) ⭐
open('Touch_Haptic_Adaptive_DCAL_Disturbance_RT.slx'); sim(...)
```

All results CSVs are pre-generated and available for direct analysis without running Simulink.

### Analyzing the CSV Data

```matlab
% Load DCAL results
dcal = readtable('DCAL_Results.csv');
pid  = readtable('PID_Results.csv');
rc   = readtable('RC_Results.csv');

% Plot joint tracking error comparison
figure; hold on;
plot(pid.time, pid.joint1_error, 'r--', 'DisplayName', 'PID')
plot(rc.time,  rc.joint1_error,  'b-.',  'DisplayName', 'SMC')
plot(dcal.time, dcal.joint1_error, 'g-', 'LineWidth', 2, 'DisplayName', 'DCAL')
xlabel('Time (s)'); ylabel('Error (rad)');
title('Joint 1 Tracking Error — 2 Hz Harmonic Disturbance');
legend; grid on;
```

---

## 📚 Citation

If you use this code or data in your research, please cite:

```bibtex
@article{janka2025dcal,
  author    = {Bayisa Ligaba JANKA and Kamil {\c{C}}ET{\.I}N},
  title     = {Adaptive Parameter Identification and Robust Path Tracking
               in a 3-DOF Haptic Manipulator: A Comparative Analysis
               Under Harmonic Perturbations},
  journal   = {(Accepted for Publication)},
  year      = {2025},
  note      = {Department of Electrical and Electronics Engineering,
               {\.I}zmir Katip {\c{C}}elebi University}
}
```

---

## 📖 Key References

1. F. L. Lewis, D. M. Dawson, and C. T. Abdallah, *Robot Manipulator Control: Theory and Practice*, 2nd ed. Marcel Dekker, 2004. *(DCAL framework)*
2. A. Jarillo-Silva et al., "PHANTOM OMNI Haptic Device: Kinematic and Manipulability," *CERMA*, 2009. *(Device modeling)*
3. M. C. Cavusoglu, D. Feygin, and F. Tendick, "A Critical Study of the Mechanical and Electrical Properties of the PHANTOM Haptic Interface," *Presence*, 2002. *(Device characterization)*
4. V. I. Utkin, "Sliding Mode Control Design Principles and Applications to Electric Drives," *IEEE Trans. Industrial Electronics*, 1993. *(SMC)*
5. D. Galeli and K. Çetin, "Comparative Analysis of PID and Sliding Mode Control for a 3-DoF RRR Robot Arm," *Celal Bayar Univ. J. Science*, 2025. *(Related work)*

---

## 🤝 Contributing

This is an active research repository. Contributions and discussions are welcome:

1. Fork the repository
2. Create a feature branch: `git checkout -b feature/your-contribution`
3. Open a Pull Request

Questions → [Open an Issue](../../issues)

---

## 👥 Authors

**Bayisa Ligaba JANKA** — Investigation, Data Curation, Writing (Original Draft & Review)  
*M.Sc. Candidate, Electrical & Electronics Engineering, İzmir Katip Çelebi University*  
📧 bayisaligaba965@gmail.com · GitHub: [@As0966](https://github.com/As0966)

**Kamil ÇETİN** *(Corresponding Author)* — Conceptualization, Supervision, Methodology, Investigation, Writing (Review)  
*Associate Professor, Department of EEE & AFSUAM, İzmir Katip Çelebi University*  
📧 kamil.cetin@ikcu.edu.tr

---

## 📄 License

MIT License — see [LICENSE](LICENSE).

---

<div align="center">

**Adaptive Control · Haptic Robotics · İzmir Katip Çelebi University**

*Accepted for Publication — 2025*

[⭐ Star this repo](../../stargazers) · [🐛 Report an issue](../../issues)

</div>
