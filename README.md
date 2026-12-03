# Adaptive Parameter Identification and Robust Path Tracking in a 3-DOF Haptic Manipulator

> **A Comparative Analysis Under Harmonic Perturbations — PID vs. SMC vs. DCAL**

[![Published](https://img.shields.io/badge/Status-Published%20Dec%202026-brightgreen?style=flat-square)](https://dergipark.org.tr/en/pub/konjes/article/1893056)
[![DOI](https://img.shields.io/badge/DOI-10.36306%2Fkonjes.1893056-blue?style=flat-square)](https://doi.org/10.36306/konjes.1893056)
[![Journal](https://img.shields.io/badge/Journal-Konya%20J.%20Eng.%20Sci.%2014(4)-1f6feb?style=flat-square)](https://dergipark.org.tr/en/pub/konjes)
[![PDF](https://img.shields.io/badge/Paper-PDF-red?style=flat-square&logo=adobeacrobatreader)](https://dergipark.org.tr/en/download/article-file/5736083)
[![MATLAB/Simulink](https://img.shields.io/badge/MATLAB-Simulink-FF6600?style=flat-square&logo=mathworks)](https://www.mathworks.com/)
[![License: Apache 2.0](https://img.shields.io/badge/Code%20License-Apache%202.0-yellow?style=flat-square)](LICENSE)

This repository contains the Simulink models, analysis scripts and result data for the paper:

> **B. L. Janka and K. Çetin**, "Adaptive Parameter Identification and Robust Path Tracking in a 3-DOF Haptic Manipulator: A Comparative Analysis Under Harmonic Perturbations," *Konya Journal of Engineering Sciences*, vol. 14, no. 4, pp. 2638–2660, 2026. doi: [10.36306/konjes.1893056](https://doi.org/10.36306/konjes.1893056)

📄 **Read the paper:** [Article page (DergiPark)](https://dergipark.org.tr/en/pub/konjes/article/1893056) · [Full-text PDF](https://dergipark.org.tr/en/download/article-file/5736083)

---

<div align="center">

**Bayisa Ligaba JANKA¹** [![ORCID](https://img.shields.io/badge/ORCID-0009--0009--0510--0944-A6CE39?style=flat-square&logo=orcid&logoColor=white)](https://orcid.org/0009-0009-0510-0944)
&nbsp;·&nbsp;
**Kamil ÇETİN¹˒²˒\*** [![ORCID](https://img.shields.io/badge/ORCID-0000--0003--1029--5626-A6CE39?style=flat-square&logo=orcid&logoColor=white)](https://orcid.org/0000-0003-1029-5626)

¹ Department of Electrical and Electronics Engineering, İzmir Katip Çelebi University, İzmir, Türkiye  
² Smart Factory Systems Application and Research Center (AFSUAM), İzmir Katip Çelebi University

\*Corresponding author: kamil.cetin@ikcu.edu.tr

| Submitted | Accepted | Published |
|:---:|:---:|:---:|
| 20 Feb 2026 | 5 Jun 2026 | 3 Dec 2026 |

</div>

---

## 📄 Abstract

A **Desired Compensation Adaptive Law (DCAL)**-based controller is developed for trajectory tracking of a 3-DOF Touch haptic manipulator under harmonic disturbances. Conventional PID and Sliding Mode Control (SMC) strategies face limitations in achieving both high tracking accuracy and haptic transparency in nonlinear, configuration-dependent systems.

The proposed DCAL framework introduces **real-time adaptive parameter identification**, enabling dynamic compensation of inertia variations and external perturbations. Evaluated against PID and SMC under a **2 Hz harmonic disturbance**, DCAL achieves:

- ✅ Lowest total ITAE of **5.007 rad·s²**
- ✅ Total RMS tracking error of **0.0044 rad**
- ✅ Total RMS torque of **0.0609 Nm**

> **Key finding:** Real-time adaptive parameter identification significantly improves tracking accuracy, disturbance rejection, and haptic transparency in nonlinear robotic systems.

**Keywords:** 3-DOF Manipulator · Desired Compensation Adaptive Law · Parameter Identification · PID · Sliding Mode Control · Trajectory Tracking

---

## 🏗️ System Architecture

![Control Architecture](docs/architecture.png)

```
                    ┌──────────────────────────┐
                    │   Reference Trajectory   │
                    │      θd(t), θ̇d, θ̈d      │
                    └────────────┬─────────────┘
                                 │
          ┌──────────────────────▼──────────────────────┐
          │             Controller Selection            │
          │   ┌─────────┐  ┌─────────┐  ┌──────────┐    │
          │   │   PID   │  │   SMC   │  │  DCAL ⭐ │    │
          │   │ Kp·e +  │  │τeq +    │  │Yd·φ̂ +    │    │
          │   │ Kd·ė +  │  │Kr·sgn(r)│  │Kv·r+Kp·e │    │
          │   │ Ki·∫e   │  │         │  │φ̂̇=Γ·Yd·r │    │
          │   └────┬────┘  └────┬────┘  └────┬─────┘    │
          └────────┼────────────┼────────────┼──────────┘
                   └────────────┼────────────┘
                                │ τ
          ┌─────────────────────▼───────────────────────┐
          │        3-DOF Touch Haptic Manipulator       │
          │    M(θ)θ̈ + C(θ,θ̇)θ̇ + G(θ) = τ + d(t)       │
          │       d(t) = 0.0135·[sin4πt, cos4πt,        │
          │                sin4πt]ᵀ Nm  (2 Hz)          │
          └─────────────────────┬───────────────────────┘
                                │ θ, θ̇ (measured)
                                └──────────► Error feedback
```

---

## 📐 Mathematical Formulation

### Dynamic Model (Euler–Lagrange)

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
ė  = θ̇d − θ̇          (velocity error)
r  = ė + λe          (filtered tracking error, λ > 0)
```

### Harmonic Disturbance (Eq. 26 in the paper)

```
τ_dist(t) = 0.0135 · [ sin(4πt), cos(4πt), sin(4πt) ]ᵀ  Nm     (2 Hz)
```

---

## 🧠 Control Methodologies

### 1. PID — Baseline Controller

```
τ = Kp·e + Kd·ė + Ki·∫e dt
```

Model-independent and simple to implement. Performance degrades under strong nonlinearities and harmonic disturbances.

### 2. Sliding Mode Control (SMC)

```
τ = τeq + Kr·sgn(r)
τeq = Kp·e + Kd·ė          (equivalent control)
```

Sliding surface defined on the filtered tracking error `r`. Robust against bounded uncertainties but may introduce chattering at high gain.

### 3. Desired Compensation Adaptive Law (DCAL) ⭐

```
τ = Yd(θd, θ̇d, θ̈d)·φ̂ + Kv·r + Kp·e + Ka·‖e‖²·r
```

**Adaptive update law** (online parameter estimation):

```
φ̂̇ = −Γ · Ydᵀ · r
```

**Why DCAL?**
- Uses **desired** (smooth, noise-free) trajectories in the regressor `Yd`, avoiding acceleration-measurement noise
- Estimates **10 grouped dynamic parameters** `φ = [k₁, …, k₁₀]ᵀ` online, starting from `φ̂(0) = 0`
- All estimates settle within about **0.75 s** (±5 % criterion)
- Lyapunov-stable: guarantees bounded tracking error under bounded disturbances
- Linearity in parameters: `M(θ)θ̈ + C(θ,θ̇)θ̇ + G(θ) = Y(·)·φ`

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

### Nominal Plant Parameters (Table 3)

These are the nominal values used in the simulation plant. DCAL treats them as **unknown** and estimates them online from zero initial conditions.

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

## 📊 Results (2 Hz Harmonic Disturbance)

### Tracking Error — Table 4

| Controller | Joint 1 RMSE | Joint 2 RMSE | Joint 3 RMSE | **Total RMSE (rad)** | **Total ITAE (rad·s²)** |
|---|---|---|---|---|---|
| PID | 0.0053 | 0.0096 | 0.0072 | 0.0076 | 9.035 |
| SMC | 0.0050 | 0.0065 | 0.0060 | 0.0058 | 6.017 |
| **DCAL** ⭐ | **0.0044** | **0.0034** | **0.0051** | **0.0044** | **5.007** |

### Control Effort — Table 5 (Nm)

| Controller | RMS J1 | RMS J2 | RMS J3 | **RMS Total** | **Peak** |
|---|---|---|---|---|---|
| PID | 0.0545 | 0.0779 | 0.0675 | 0.0666 | 0.1199 |
| SMC | 0.0768 | 0.0923 | 0.0648 | 0.0780 | 0.1193 |
| **DCAL** ⭐ | 0.0629 | 0.0660 | 0.0538 | **0.0609** | **0.1175** |

> The peak DCAL torque (0.1175 Nm, Joint 2) stays below the 0.12 Nm device limit, so the accuracy gain comes without exceeding safe actuator effort.

### Relative Improvement of DCAL (computed from Tables 4–5)

| Metric | vs. PID | vs. SMC |
|---|---|---|
| Total RMSE | **−42.1 %** | **−24.1 %** |
| Total ITAE | **−44.6 %** | **−16.8 %** |
| Total RMS torque | **−8.6 %** | **−21.9 %** |

---

## 🗂️ Repository Structure

```
.
├── Touch_Haptic_Adaptive_DCAL_Disturbance_RT.slx   # DCAL Simulink model ⭐ (paper)
├── Touch_Haptic_PIDC_Disturbance_RT.slx            # PID Simulink model (paper)
├── Touch_Haptic_RC_Disturbance_RT.slx              # SMC / robust control model (paper)
├── Touch_Haptic_Adaptive_IARC_RT.slx               # Extra: IARC model (not in paper)
├── Touch_Haptic_Adaptive_Robust_Control.slx        # Extra: adaptive robust model (not in paper)
├── Touch_Haptic_PDC_Disturbance_RT.slx             # Extra: PD model (not in paper)
├── DCAL_Results.csv, DCAL_Torque_Results.csv       # DCAL RMS error / torque summaries
├── PID_Results.csv,  PID_Torque_Results.csv        # PID  RMS error / torque summaries
├── RC_Results.csv,   RC_Torque_Results.csv         # SMC  RMS error / torque summaries
├── ARC_Results.csv, IRAC_Results.csv, PDC_Results.csv   # Extra controllers (not in paper)
├── rms_error.m                                     # RMS tracking-error analysis + export
├── rms_torque.m                                    # RMS / peak torque analysis + export
├── docs/architecture.png                           # System architecture diagram
├── CITATION.cff                                    # Citation metadata (GitHub "Cite this repository")
└── LICENSE                                         # Apache 2.0 (code)
```

The `*_Results.csv` files are **summary tables** (per-joint and total RMS values), produced by `rms_error.m` / `rms_torque.m`. The paper's Tables 4 and 5 are the reference values. `DCAL_Torque_Results.csv` holds the published Table 5 values (4 decimals).

---

## 🚀 Getting Started

### Prerequisites

- **MATLAB R2021b** or later with **Simulink**
- For hardware runs: **Touch (PHANToM Omni) haptic device** with OpenHaptics SDK 3.4+ and a real-time Simulink setup

### Running a Model

```matlab
% Open and run the DCAL model (repeat with the PID and RC models for the comparison)
open('Touch_Haptic_Adaptive_DCAL_Disturbance_RT.slx')
sim('Touch_Haptic_Adaptive_DCAL_Disturbance_RT')
```

### Computing the Metrics

Both scripts read a logged `.mat` file (time in the first row/column, then the three joint signals). Save the error or torque signal from the model to a `.mat` file, then set the file and controller names at the top of the script:

```matlab
% in rms_error.m
filename = 'e_DCAL.mat';  controller_name = 'DCAL';

% in rms_torque.m
filename = 'tau_DCAL.mat'; controller_name = 'DCAL';
```

`rms_error.m` discards the first 1 s and `rms_torque.m` the first 2 s (transient), then each writes a `<controller>_Results.csv` / `<controller>_Torque_Results.csv` and prints a LaTeX table.

### Comparing the Saved Results

```matlab
ctrl = {'PID','RC','DCAL'};  names = {'PID','SMC','DCAL'};
total = zeros(1,3);
for i = 1:3
    T = readtable([ctrl{i} '_Results.csv']);
    total(i) = T.RMS_Error(strcmp(T.Component,'Total'));
end
bar(categorical(names), total); ylabel('Total RMS error (rad)'); grid on
title('Tracking error under 2 Hz harmonic disturbance')
```

---

## 📚 Citation

If you use this code or data, please cite the paper:

```bibtex
@article{janka2026dcal,
  author  = {Janka, Bayisa Ligaba and {\c{C}}etin, Kamil},
  title   = {Adaptive Parameter Identification and Robust Path Tracking in a
             3-{DOF} Haptic Manipulator: A Comparative Analysis Under
             Harmonic Perturbations},
  journal = {Konya Journal of Engineering Sciences},
  volume  = {14},
  number  = {4},
  pages   = {2638--2660},
  year    = {2026},
  doi     = {10.36306/konjes.1893056},
  url     = {https://dergipark.org.tr/en/pub/konjes/article/1893056}
}
```

**APA:** Janka, B. L., & Çetin, K. (2026). Adaptive parameter identification and robust path tracking in a 3-DOF haptic manipulator: A comparative analysis under harmonic perturbations. *Konya Journal of Engineering Sciences, 14*(4), 2638–2660. https://doi.org/10.36306/konjes.1893056

You can also use the **"Cite this repository"** button on the right side of the GitHub page (from `CITATION.cff`).

---

## 💰 Funding

This work was supported by the İzmir Katip Çelebi University Scientific Research Projects Coordination Unit, project no. **2026-TYL-FEBE-0001**.

---

## 📖 Key References

1. F. L. Lewis, D. M. Dawson, and C. T. Abdallah, *Robot Manipulator Control: Theory and Practice*, 2nd ed. Marcel Dekker, 2004. *(DCAL framework)*
2. A. Jarillo-Silva et al., "PHANTOM OMNI Haptic Device: Kinematic and Manipulability," *CERMA*, 2009. *(Device modeling)*
3. M. C. Cavusoglu, D. Feygin, and F. Tendick, "A Critical Study of the Mechanical and Electrical Properties of the PHANTOM Haptic Interface," *Presence*, 2002. *(Device characterization)*
4. V. I. Utkin, "Sliding Mode Control Design Principles and Applications to Electric Drives," *IEEE Trans. Industrial Electronics*, 1993. *(SMC)*
5. D. Galeli and K. Çetin, "Comparative Analysis of PID and Sliding Mode Control for a 3-DoF RRR Robot Arm," *Celal Bayar Univ. J. Science*, 2025. *(Related work)*

---

## 👥 Authors

**Bayisa Ligaba JANKA** — Investigation, Data Curation, Writing (Original Draft & Review)  
*M.Sc. Candidate, Electrical & Electronics Engineering, İzmir Katip Çelebi University*  
📧 bayisaligaba965@gmail.com · GitHub: [@As0966](https://github.com/As0966) · ORCID: [0009-0009-0510-0944](https://orcid.org/0009-0009-0510-0944)

**Kamil ÇETİN** *(Corresponding Author)* — Conceptualization, Supervision, Methodology, Investigation, Writing (Review)  
*Associate Professor, Department of EEE & AFSUAM, İzmir Katip Çelebi University*  
📧 kamil.cetin@ikcu.edu.tr · ORCID: [0000-0003-1029-5626](https://orcid.org/0000-0003-1029-5626)

Questions or issues → [open an issue](../../issues).

---

## 📄 License

The **code, models and data** in this repository are released under the **Apache License 2.0** — see [LICENSE](LICENSE).  
The **published article** is © the authors / Konya Journal of Engineering Sciences and is distributed by the journal under its own terms; please obtain it from the [journal page](https://dergipark.org.tr/en/pub/konjes/article/1893056).

---

<div align="center">

**Adaptive Control · Haptic Robotics · İzmir Katip Çelebi University**

*Published in Konya Journal of Engineering Sciences, 2026 · [doi:10.36306/konjes.1893056](https://doi.org/10.36306/konjes.1893056)*

</div>
