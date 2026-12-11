# 2R Planar Link with Forward Kinematics using TF2 and RViz Animation

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue.svg)](https://docs.ros.org/en/humble/)
[![Hardware: ESP32 + PCA9685](https://img.shields.io/badge/Hardware-ESP32_%2B_PCA9685-purple.svg)]()
[![Course: SM3012](https://img.shields.io/badge/Course-SM3012_CPPS-indigo.svg)]()
[![Institution: IIITDM Jabalpur](https://img.shields.io/badge/IIITDM-Jabalpur-orange.svg)]()
[![CAD: SolidWorks 2022](https://img.shields.io/badge/CAD-SolidWorks_2022-red.svg)](https://www.solidworks.com/)
[![Kinematics: Verified](https://img.shields.io/badge/FK_%26_IK_Verification-100%25_Passed-brightgreen.svg)]()
[![License: BSD-3-Clause](https://img.shields.io/badge/License-BSD_3--Clause-green.svg)](https://opensource.org/licenses/BSD-3-Clause)

> **Course Project — SM3012: Advanced Cyber Physical Production System**  
> **Indian Institute of Information Technology, Design and Manufacturing, Jabalpur (IIITDM Jabalpur)**  
> **Instructor:** Dr. Sunil Agrawal  
> **Project Report (Google Docs):** [View Full Project Report](https://docs.google.com/document/d/10rBgmVPRZCaGOituZioqYQI6k3B94rmXdRZ6zdVj4GQ/edit)

---

## 👥 Group 5 Details

| Student Name | Roll Number | Institute Email ID | Contributions |
| :--- | :---: | :--- | :--- |
| **Nallimilli Sarath Pavan Kumar Reddy** | `24BSM040` | `24bsm040@iiitdmj.ac.in` | Group Leader • SolidWorks CAD Redesign, URDF, ROS 2 TF2 Verifier & Hardware Integration |
| **Palthi Anji** | `24BSM041` | `24bsm041@iiitdmj.ac.in` | Member • Kinematic Modeling, Launch Integration, Hardware Testing & Documentation |

---

## 📌 Project Overview & Dual-Subsystem Architecture

This project implements a two-part cyber-physical robotic manipulator framework combining a **custom SolidWorks + ROS 2 Humble 2R planar digital twin** with an **ESP32 + PCA9685 physical hardware testbed**:

1. **Subsystem A — 2R Planar Inspection Arm Digital Twin (`twoplanar_arm`, ROS 2 Humble):**  
   A custom-redesigned **2-degree-of-freedom (2R) planar inspection arm** operating strictly in the horizontal **$XY$ plane** ($L_1 = 0.500\text{ m}$, $L_2 = 0.300\text{ m}$, elevation $z_{EE} = 0.141\text{ m}$) with a rigidly fixed optical probe (`tool_link`), featuring single-solid-body **SolidWorks 2022 CAD** modeling, **URDF** inertias, **20 Hz RViz2 sinusoidal animation**, and automated **TF2** verification within $< 1\times 10^{-6}\text{ m}$.
2. **Subsystem B — Physical Multi-DOF Servo Hardware Testbed (`hardware_esp32_arm/`):**  
   An **ESP32 DevKit + PCA9685 16-channel PWM driver** physical **4-DOF + 1-Gripper (`R-3R`)** robotic arm executing smooth trajectory interpolation (`esp_code.ino`), analytical 3D Forward/Inverse Kinematics (`kinematics.py`, verified across **500/500** configurations with `0.000000 m` error), `3.5 cm` self-collision safety, live Tkinter FK/IK GUIs (`test_FK_ui.py`, `test_IK_ui.py`), and optional MediaPipe hand-tracking control (`arm_controller.py`).

> **Scope & Transparency Note:** Since the custom $0.500\text{ m} + 0.300\text{ m}$ horizontal inspection arm was not physically fabricated, an available COTS 4-DOF + gripper vertical servo manipulator kit ($L_0 = 12.0\text{ cm}, L_1 = 19.0\text{ cm}, L_2 = 13.5\text{ cm}, L_3 = 14.5\text{–}16.5\text{ cm}$) serves as the physical hardware implementation testbed alongside the custom ROS 2 digital twin. `hardware_esp32_arm/` includes a `COLCON_IGNORE` marker so `colcon build` builds the ROS 2 package cleanly at the repository root.

![2R Planar Inspection Arm Preview](preview.png)

---

## 📐 Forward Kinematics Formulation & Verification

### 1. Subsystem A: 2R Planar Digital Twin (`twoplanar_arm`)
* **Link Lengths**: $L_1 = 0.500\text{ m}$, $L_2 = 0.300\text{ m}$
* **Joints**: `joint1` (Shoulder, revolute about $+Z$, $[-\pi, +\pi]$), `joint2` (Elbow, revolute about $+Z$, $[-\pi, +\pi]$), `joint3` (Tool link, `fixed`)
* **Workspace**: Planar annulus $r \in [0.200, 0.800]\text{ m}$ at $z_{EE} = 0.085 + 0.032 + 0.024 = 0.141\text{ m}$

$$\begin{aligned}
x_{EE} &= L_1 \cos(q_1) + L_2 \cos(q_1 + q_2) \\
y_{EE} &= L_1 \sin(q_1) + L_2 \sin(q_1 + q_2) \\
z_{EE} &= 0.141\text{ m}
\end{aligned}$$

| Test Case | Joint Angles $(q_1, q_2)$ | Expected $(X, Y)$ | Calculated FK $(X, Y)$ | Observed Error | Status |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **Case 1: Home Reach** | $(0, 0)\text{ rad}$ | $(0.8000, 0.0000)\text{ m}$ | $(0.800000, 0.000000)$ | $0.00\times 10^0\text{ m}$ | **PASS** |
| **Case 2: 90° Shoulder** | $(\pi/2, 0)\text{ rad}$ | $(0.0000, 0.8000)\text{ m}$ | $(0.000000, 0.800000)$ | $4.90\times 10^{-17}\text{ m}$ | **PASS** |
| **Case 3: 90° Elbow** | $(0, \pi/2)\text{ rad}$ | $(0.5000, 0.3000)\text{ m}$ | $(0.500000, 0.300000)$ | $0.00\times 10^0\text{ m}$ | **PASS** |

### 2. Subsystem B: Physical Hardware Testbed (`hardware_esp32_arm`)
* **Electronics**: ESP32 DevKit (`Wire.begin(21, 18)`) $\to$ PCA9685 (`0x40`, $50\text{ Hz}$, `150–600` PWM counts) + external $5\text{ V}$ supply
* **Channels & Limits**: `CH0 Base` ($20^\circ\text{–}180^\circ$), `CH1 Shoulder` ($0^\circ\text{–}120^\circ$), `CH2 Elbow` ($0^\circ\text{–}155^\circ$), `CH3 Wrist` ($0^\circ\text{–}160^\circ$), `CH4 Gripper` ($0^\circ\text{–}65^\circ$)
* **Calibrated Geometry (`kinematics.py`)**: $L_0 = 0.120\text{ m}$, $L_1 = 0.190\text{ m}$, $L_2 = 0.135\text{ m}$, $L_3(s_4) = 0.165 - ((65 - s_4)/65)\times 0.020\text{ m}$
* **Observed Sweep Verification**: `POSE_HOME`, `POSE_STAND`, `POSE_SIT` + **500/500** workspace configurations passed (`Maximum Position Error: 0.000000 m`), with 3.5 cm non-adjacent link self-collision checking. *(Note: `hardware_esp32_arm/README.md` lists nominal reference measurements $12.5/18.5/14.5\text{ cm}$ and `SCL=GPIO22`, whereas active calibrated code in `kinematics.py` and `esp_code.ino` uses $12.0/19.0/13.5\text{ cm}$ and `Wire.begin(21, 18)`.)*

### 3. Precision, PWM Quantization & Calibration Discrepancy Analysis
Because Subsystem A (`twoplanar_arm`: `0.500 m + 0.300 m` horizontal 2R arm) and Subsystem B (`hardware_esp32_arm`: 4-DOF spatial ESP32 testbed) are distinct kinematic chains and no physical ruler measurements were recorded, [`hardware_esp32_arm/firmware_discrepancy_analysis.py`](hardware_esp32_arm/firmware_discrepancy_analysis.py) evaluates **deterministic code-derived discrepancies** without fabricated hardware numbers:
* **Subsystem A (2R URDF vs. Analytic Float64 & Discrete Sensitivity)**: URDF 4×4 transforms match exact FK within `4.90e-17 m`; applying hypothetical `0.4°` (PCA9685-scale) and `1.0°` discrete joint steps across the `20 Hz` sinusoidal sweep introduces `1.365 mm` (max `3.613 mm`) and `3.517 mm` (max `8.957 mm`) planar deviation respectively.
* **Subsystem B (Hardware FK vs. `esp_code.ino` PWM, Dynamic Gripper & Calibration)**: Integer-degree rounding plus Arduino `map(angle, 0, 180, 150, 600)` PCA9685 truncation causes `0.950 mm` (`POSE_HOME`), `1.222 mm` (`POSE_STAND`), `0.000 mm` (`POSE_SIT`, even angles), and **Mean `3.039 mm` / p95 `6.277 mm` / Max `9.049 mm`** across 500 continuous poses; opening `s4 = 0°` on `POSE_STAND` adds a `20.000 mm` wrist offset (`21.090 mm` total), while calibrated links resolve a **`19.885 mm`** mean workspace offset relative to nominal README dimensions.

![2R and ESP32 Precision, Quantization and Calibration Analysis](docs/hw_sim_discrepancy_analysis.png)

---

## 🔄 System Architecture & Execution Workflow

```mermaid
flowchart LR
    subgraph Sim["Subsystem A: 2R Planar Digital Twin (ROS 2 Humble)"]
      CAD["SolidWorks 2022 CAD<br/>4 Parts + 7 Mates"] -->|SW2URDF| URDF["twoplanar_arm.urdf<br/>+ 4 Binary STL Meshes"]
      URDF -->|robot_description| RSP["robot_state_publisher"]
      GUI["joint_state_publisher_gui"] -->|/joint_states| RSP
      SINE["sine_wave_joint_publisher (20 Hz)"] -->|/joint_states| RSP
      VERIF["forward_kinematics_verifier"] -->|/joint_states| RSP
      RSP -->|/tf & /tf_static| RVIZ["RViz2 Animation"]
      RSP -->|/tf & /tf_static| VERIF
    end
    subgraph HW["Subsystem B: Physical Hardware Testbed (ESP32)"]
      UI["test_FK_ui.py / test_IK_ui.py<br/>/ arm_controller.py"] -->|kinematics.py| COLL["FK / IK + 3.5 cm<br/>Self-Collision Check"]
      COLL -->|Serial 115200 baud| ESP["esp_code.ino (ESP32)"]
      ESP -->|I2C 0x40 PWM| PCA["PCA9685 -> 5 Servos"]
    end
```

---

## 🛠️ SolidWorks CAD Redesign & Part Specifications

The 2R digital twin was redesigned in **SolidWorks 2022 SP1.0** to guarantee single continuous solid bodies (`GetBodies2` confirmed $0$ disjoint bodies) and explicit reference geometry for SW2URDF:
* `cad/base.SLDPRT` (`Axis1`, `base-cs`), `cad/link1.SLDPRT` (`Axis1`, `Elbow Plane`, `Axis2`, `Coordinate System1`), `cad/link2.SLDPRT` (`Axis1`, `Wrist Plane`, `Axis2`, `l2ref`), `cad/toollink.SLDPRT` (`Axis1`, `tool-cs`).
* **Assembly (`cad/twoplanar_arm.SLDASM`)**: `base-1` Fixed, `link1-1` and `link2-1` Movable, governed by 7 mates (`Coincident1–3`, `Distance1–3` at $0.085\text{ m}, 0.032\text{ m}, 0.024\text{ m}$, and `Parallel1` locking `tool_link` orientation).

| Part Render | Dimensions, Inertias & Features | CAD Files |
| :---: | :--- | :---: |
| <img src="cad/base.png" alt="Base Part" width="210"/> | **Base Bedplate & Bearing Column (`base_link`)**<br>• $240 \times 240\text{ mm}$ bedplate (4× M10 holes), $\varnothing 140\text{ mm}$ column, $\varnothing 160\text{ mm}$ bearing flange<br>• Mass: $1.7348\text{ kg}$, CoM: $(0, 0, 0.0262)\text{ m}$, $Z = 0.085\text{ m}$ | [`base.SLDPRT`](cad/base.SLDPRT)<br>[`base.STEP`](cad/base.STEP) |
| <img src="cad/link1.png" alt="Link 1 Part" width="210"/> | **Link 1 Arm (`link1`, $L_1 = 0.500\text{ m}$)**<br>• $500\text{ mm}$ reach along $+X$, thickness $32\text{ mm}$, shoulder & elbow hubs, tapered web with 2 pockets<br>• Mass: $1.0908\text{ kg}$, CoM: $(0.2222, 0, 0.0143)\text{ m}$ | [`link1.SLDPRT`](cad/link1.SLDPRT)<br>[`link1.STEP`](cad/link1.STEP) |
| <img src="cad/link2.png" alt="Link 2 Part" width="210"/> | **Link 2 Forearm (`link2`, $L_2 = 0.300\text{ m}$)**<br>• $300\text{ mm}$ reach along $+X$, thickness $28\text{ mm}$, wrist mount + $\varnothing 4\text{ mm}$ dowel, tapered web with 2 pockets<br>• Mass: $0.3811\text{ kg}$, CoM: $(0.0832, 0, 0.0120)\text{ m}$ | [`link2.SLDPRT`](cad/link2.SLDPRT)<br>[`link2.STEP`](cad/link2.STEP) |
| <img src="cad/toollink.png" alt="Tool Link Part" width="210"/> | **Tool Link Inspection Probe (`tool_link`)**<br>• Rigidly fixed inspection nozzle (total length $65\text{ mm}$, $\varnothing 44\text{ mm}$ body, $\varnothing 24\text{ mm}$ lens barrel)<br>• Mass: $0.0732\text{ kg}$, CoM: $(0, 0, 0.0135)\text{ m}$, Total $Z = 0.141\text{ m}$ | [`toollink.SLDPRT`](cad/toollink.SLDPRT)<br>[`toollink.STEP`](cad/toollink.STEP) |

---

## 📦 Repository Structure & File Explanations

```text
twoplanar_arm_redesign/
├── package.xml                              # ROS 2 Humble package manifest (Format 3)
├── setup.py                                 # ament_python installation & entry points
├── setup.cfg                                # Console script installation path mapping
├── CMakeLists.txt                           # Legacy ROS 1 Catkin build config (SW2URDF reference)
├── README.md                                # Project, CAD, ROS 2 & hardware documentation
├── preview.png                              # High-resolution SolidWorks assembly render
├── resource/twoplanar_arm                   # ament_index package marker file
├── cad/                                     # Native SolidWorks 2022 & neutral STEP AP214 CAD assets
├── config/joint_names_twoplanar_arm.yaml    # Joint controller naming map
├── docs/hw_sim_discrepancy_analysis.png     # Deterministic quantization & calibration plots
├── launch/
│   ├── display.launch.py                    # ROS 2 interactive RViz2 + GUI joint sliders
│   ├── animate.launch.py                    # ROS 2 continuous 20 Hz sinusoidal sweep
│   ├── verify_fk.launch.py                  # ROS 2 automated TF2 vs analytic FK verifier
│   ├── display.launch                       # Legacy ROS 1 XML display launch (SW2URDF)
│   └── gazebo.launch                        # Legacy ROS 1 XML Gazebo Classic spawn launch (SW2URDF)
├── meshes/                                  # Binary STL visual & collision meshes (SI meters)
├── rviz/twoplanar_arm.rviz                  # Pre-configured RViz2 layout (RobotModel + TF)
├── twoplanar_arm/                           # ROS 2 Python source package
│   ├── __init__.py
│   ├── sine_wave_joint_publisher.py         # 20 Hz sinusoidal JointState publisher node
│   ├── forward_kinematics_verifier.py       # TF2 lookup vs Analytic FK verification node
│   └── test_fk_standalone.py                # Zero-dependency offline FK & URDF test script
├── urdf/
│   ├── twoplanar_arm.urdf                   # Production URDF with SolidWorks inertia tensors
│   └── twoplanar_arm.csv                    # SW2URDF configuration & mapping matrix
└── hardware_esp32_arm/                      # Physical ESP32 + PCA9685 hardware suite
    ├── COLCON_IGNORE                        # Prevents colcon from scanning hardware folder
    ├── Arm.txt                              # Servo angle limits and HOME/STAND/SIT poses
    ├── README.md                            # Hardware kinematics & electronics guide
    ├── firmware_discrepancy_analysis.py     # Deterministic quantization & calibration plots
    ├── kinematics.py                        # 3D FK, analytical IK & 3.5 cm self-collision checker
    ├── test_FK_ui.py                        # Tkinter FK visualization & ESP32 serial UI
    ├── test_IK_ui.py                        # Tkinter IK target solver, parity check & serial UI
    ├── esp_code/esp_code.ino                # ESP32 + PCA9685 5-servo PWM controller firmware
    └── arm_hand_tracker/                    # MediaPipe hand-tracking + ESP32-CAM GUI
```

### Legacy ROS 1 Reference Files
* [`CMakeLists.txt`](CMakeLists.txt), [`launch/display.launch`](launch/display.launch), and [`launch/gazebo.launch`](launch/gazebo.launch) were auto-generated by SolidWorks-to-URDF (`sw_urdf_exporter`), which targets **ROS 1 (Catkin / Melodic / Noetic)** and **Gazebo Classic**. They are unused during ROS 2 `colcon` (`ament_python`) builds and are retained as migration baselines and Gazebo Classic model-spawning references.

---

## 💻 Software Dependencies & Execution Guide

### 1. Standalone Kinematics Checks (Zero ROS Dependencies — Any OS)
```bash
# Verify 2R planar FK & URDF structure
python twoplanar_arm/test_fk_standalone.py

# Verify ESP32 hardware FK/IK parity across 500 configurations
python hardware_esp32_arm/kinematics.py

# Regenerate deterministic precision, PWM quantization & calibration plots
python hardware_esp32_arm/firmware_discrepancy_analysis.py
```

### 2. ROS 2 Humble Build & Simulation (Ubuntu 22.04)
```bash
sudo apt update && sudo apt install -y \
  ros-humble-robot-state-publisher ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui ros-humble-tf2-ros \
  ros-humble-rviz2 python3-colcon-common-extensions

mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/ninja967/2R-planar-link-with-forward-kinematics-using-TF2-and-rviz-animation.git twoplanar_arm

cd ~/ros2_ws
colcon build --symlink-install --packages-select twoplanar_arm
source /opt/ros/humble/setup.bash && source install/setup.bash

# Mode 1: Interactive RViz2 + GUI joint sliders
ros2 launch twoplanar_arm display.launch.py

# Mode 2: Continuous 20 Hz sinusoidal sweep animation
ros2 launch twoplanar_arm animate.launch.py

# Mode 3: Automated TF2 vs analytic FK verification (plus missing-joint boundary check)
ros2 launch twoplanar_arm verify_fk.launch.py

# Optional live TF2 / topic inspection
ros2 run tf2_ros tf2_echo base_link tool_link
ros2 topic echo /joint_states
```

### 3. Hardware Control & Vision GUIs (Optional ESP32 Host)
Flash [`hardware_esp32_arm/esp_code/esp_code.ino`](hardware_esp32_arm/esp_code/esp_code.ino) using Arduino IDE (`Adafruit PWM Servo Driver Library`), connect over USB serial (`115200` baud), and launch:
```bash
pip install -r hardware_esp32_arm/arm_hand_tracker/requirements.txt
python hardware_esp32_arm/test_FK_ui.py
python hardware_esp32_arm/test_IK_ui.py
python hardware_esp32_arm/arm_hand_tracker/arm_controller.py
```

---

## 🛡️ Boundary & Failure Handling

* **ROS 2 Missing Joint Protection & Timestamp-Matched TF2 Lookup**: `forward_kinematics_verifier.py` uses a two-phase timestamp-matched `lookup_transform(..., expected_stamp)` check (plus `if rclpy.ok(): rclpy.shutdown()` clean exit guard), and `test_missing_joint_state_boundary()` publishes `['joint1']` without `'joint2'`, confirming `robot_state_publisher` does not assume invalid defaults.
* **ROS 2 Joint Limit Guard**: `sine_wave_joint_publisher.py` bounds motion to $q_1 \in [-1.0, +1.0]\text{ rad}$, $q_2 \in [-1.2, +1.2]\text{ rad}$ (safely within $[-\pi, +\pi]\text{ rad}$).
* **Hardware Self-Collision & PWM Hold**: `kinematics.py` enforces $d_{\min} \ge 3.5\text{ cm}$ between non-adjacent links (`J0–J1` vs `J2–J3`), while `esp_code.ino` constrains angles (`constrain`) and refreshes PWM every `100 ms` (`holdServos`) to prevent servo droop.

---

## 📚 References & License

* [ROS 2 Humble Documentation (`robot_state_publisher`, `tf2_ros`, `rviz2`)](https://docs.ros.org/en/humble/)
* [SolidWorks to URDF Exporter (`sw_urdf_exporter`)](https://wiki.ros.org/sw_urdf_exporter)
* Adafruit PWM Servo Driver (PCA9685) & Arduino-ESP32 Core
* John J. Craig, *Introduction to Robotics: Mechanics and Control* (4th Ed., Pearson, 2017)
* Course Material: **SM3012 — Advanced Cyber Physical Production System**, Dr. Sunil Agrawal, IIITDM Jabalpur
* **License**: BSD-3-Clause
