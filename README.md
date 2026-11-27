# 2R Planar Link with Forward Kinematics using TF2 and RViz Animation

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue.svg)](https://docs.ros.org/en/humble/)
[![Course: SM3012](https://img.shields.io/badge/Course-SM3012_CPPS-indigo.svg)]()
[![Institution: IIITDM Jabalpur](https://img.shields.io/badge/IIITDM-Jabalpur-orange.svg)]()
[![CAD: SolidWorks 2022](https://img.shields.io/badge/CAD-SolidWorks_2022-red.svg)](https://www.solidworks.com/)
[![Kinematics: 3/3 Passed](https://img.shields.io/badge/FK_Verification-100%25_Passed-brightgreen.svg)]()
[![License: BSD-3-Clause](https://img.shields.io/badge/License-BSD_3--Clause-green.svg)](https://opensource.org/licenses/BSD-3-Clause)

> **Course Project — SM3012: Advanced Cyber Physical Production System**  
> **Indian Institute of Information Technology, Design and Manufacturing, Jabalpur (IIITDM Jabalpur)**  
> **Instructor:** Dr. Sunil Agrawal  
> **Project Report (Google Docs):** [View Full Project Report](https://docs.google.com/document/d/10rBgmVPRZCaGOituZioqYQI6k3B94rmXdRZ6zdVj4GQ/edit)

---

## 👥 Group 5 Details

| Student Name | Roll Number | Institute Email ID | Contributions |
| :--- | :---: | :--- | :--- |
| **Nallimilli Sarath Pavan Kumar Reddy** | `24BSM040` | `24bsm040@iiitdmj.ac.in` | Group Leader • SolidWorks CAD Redesign, URDF Export, ROS 2 Nodes, TF2 Verifier |
| **Palthi Anji** | `24BSM041` | `24bsm041@iiitdmj.ac.in` | Member • Forward Kinematics Formulation, Launch Integration, Documentation |

---

## 📌 Project Overview, Objectives & Scope

The robotic system is a **2-degree-of-freedom (2R) planar inspection arm** operating strictly in the horizontal **$XY$ plane** at a constant end-effector elevation, equipped with a rigidly fixed optical inspection probe. The project establishes a complete **cyber-physical digital-twin pipeline** from **SolidWorks 2022 CAD modeling** and **SW2URDF export** to **ROS 2 Humble TF2 kinematic broadcasting**, **20 Hz RViz2 animation**, and **automated analytical forward kinematics (FK) verification**.

![2R Planar Inspection Arm Preview](preview.png)

### Problem Statement & Objectives
Auto-generated CAD-to-URDF packages commonly suffer from disjoint solid bodies, poorly defined joint axes, unit mismatches, and legacy ROS 1 Catkin configurations that do not run directly under ROS 2 Humble. This project resolves those gaps by:
1. Redesigning every link in **SolidWorks 2022 SP1.0** as a single continuous solid body with explicit reference axes, planes, coordinate systems, and deterministic assembly mates.
2. Exporting an accurate SI-unit URDF (`twoplanar_arm.urdf`) with true CAD mass properties, moments of inertia, and binary STL meshes.
3. Implementing a modular **ROS 2 Humble (`ament_python`)** package supporting interactive slider inspection (`display.launch.py`), continuous 20 Hz sinusoidal sweep animation (`animate.launch.py`), and automated TF2-vs-analytic FK validation (`verify_fk.launch.py`).
4. Providing a **zero-dependency standalone test script** (`test_fk_standalone.py`) that verifies analytical kinematics and URDF XML structure on any OS without requiring ROS installed.

> **Scope Note:** This implementation focuses exclusively on CAD modeling, URDF definition, ROS 2 TF2 simulation, and mathematical verification (physical hardware fabrication is out of scope).

### Key Kinematic Dimensions & Design Parameters
* **Link 1 Length ($L_1$)**: $0.500\text{ m}$ (Shoulder pivot `joint1` to elbow pivot `joint2` along $+X$)
* **Link 2 Length ($L_2$)**: $0.300\text{ m}$ (Elbow pivot `joint2` to wrist/tool interface `joint3` along $+X$)
* **Joint 1 (Shoulder)**: Revolute about **$Z$-axis** (`axis xyz="0 0 1"`), limits $[-\pi, +\pi]\text{ rad}$, effort $50.0\text{ N}\cdot\text{m}$, velocity $\pi\text{ rad/s}$
* **Joint 2 (Elbow)**: Revolute about **$Z$-axis** (`axis xyz="0 0 1"`), limits $[-\pi, +\pi]\text{ rad}$, effort $30.0\text{ N}\cdot\text{m}$, velocity $\pi\text{ rad/s}$
* **Joint 3 (Tool Link)**: **Rigidly Fixed** (`type="fixed"`), $0$ relative DOFs to `link2`
* **Motion Plane & Workspace**: Planar annular workspace $r \in [|L_1 - L_2|, L_1 + L_2] = [0.200, 0.800]\text{ m}$ at elevation $z_{EE} = 0.141\text{ m}$
* **Animation Update Frequency**: $20\text{ Hz}$ (`timer_period = 0.05 s`)

---

## 📐 Forward Kinematics Formulation & Verification

Given shoulder angle $q_1$ and elbow angle $q_2$ (in radians) rotating about the vertical $+Z$ axis, the forward kinematics for the end-effector tool origin `tool_link` relative to `base_link` is:

$$\begin{aligned}
x_{EE} &= L_1 \cos(q_1) + L_2 \cos(q_1 + q_2) \\
y_{EE} &= L_1 \sin(q_1) + L_2 \sin(q_1 + q_2) \\
z_{EE} &= z_{\text{joint1}} + z_{\text{joint2}} + z_{\text{joint3}} = 0.085 + 0.032 + 0.024 = 0.141\text{ m}
\end{aligned}$$

### Acceptance Criteria & Verification Results

Both `forward_kinematics_verifier.py` (live ROS 2 TF2 lookup) and `test_fk_standalone.py` (offline math + URDF XML check) validate the end-effector coordinates across three canonical test cases with tolerance $< 1\times 10^{-6}\text{ m}$:

| Test Case | Joint Angles $(q_1, q_2)$ | Expected $(X, Y)$ | Calculated FK $(X, Y)$ | Observed Error | Status |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **Case 1: Home Reach** | $(0, 0)\text{ rad}$ | $(0.8000, 0.0000)\text{ m}$ | $(0.800000, 0.000000)$ | $0.00\times 10^0\text{ m}$ | **PASS** |
| **Case 2: 90° Shoulder** | $(\pi/2, 0)\text{ rad}$ | $(0.0000, 0.8000)\text{ m}$ | $(0.000000, 0.800000)$ | $4.90\times 10^{-17}\text{ m}$ | **PASS** |
| **Case 3: 90° Elbow** | $(0, \pi/2)\text{ rad}$ | $(0.5000, 0.3000)\text{ m}$ | $(0.500000, 0.300000)$ | $0.00\times 10^0\text{ m}$ | **PASS** |

---

## 🔄 System Architecture & Execution Workflow

```mermaid
flowchart LR
    CAD["SolidWorks 2022 CAD<br/>4 Parts + 7 Mates"] -->|SW2URDF| URDF["twoplanar_arm.urdf<br/>+ 4 Binary STL Meshes"]
    URDF -->|robot_description| RSP["robot_state_publisher"]
    URDF -->|XML Check| STANDALONE["test_fk_standalone.py<br/>(Zero-ROS Verifier)"]
    GUI["joint_state_publisher_gui<br/>(display.launch.py)"] -->|/joint_states| RSP
    SINE["sine_wave_joint_publisher<br/>20 Hz (animate.launch.py)"] -->|/joint_states| RSP
    VERIF["forward_kinematics_verifier<br/>(verify_fk.launch.py)"] -->|/joint_states| RSP
    RSP -->|/tf & /tf_static| RVIZ["RViz2 Visualization<br/>RobotModel + TF Tree"]
    RSP -->|/tf & /tf_static| VERIF
```

### Complete Initialization-to-Output Workflow
1. **Build & Registration (`colcon build`)**: `colcon` reads `package.xml` (Format 3) and `setup.py`, installs Python console scripts (`sine_wave_joint_publisher`, `forward_kinematics_verifier`, `test_fk_standalone`) into `lib/twoplanar_arm/`, and installs `launch/`, `urdf/`, `meshes/`, `rviz/`, `config/`, and `cad/` into `share/twoplanar_arm/`.
2. **Launch & URDF Loading**: Running any `*.launch.py` reads `urdf/twoplanar_arm.urdf` into the `robot_description` parameter of `robot_state_publisher`, which immediately broadcasts the static transform `link2 -> tool_link` (`joint3`) on `/tf_static`.
3. **Joint State Publishing**: One of three publishers streams `sensor_msgs/msg/JointState` for `['joint1', 'joint2']` on `/joint_states`:
   - `joint_state_publisher_gui` for manual slider positioning;
   - `sine_wave_joint_publisher` at **20 Hz** ($q_1 = 1.0\sin(0.5t)$, $q_2 = 1.2\cos(0.8t)$);
   - `forward_kinematics_verifier` stepping sequentially through the 3 acceptance poses and an incomplete `['joint1']` boundary packet.
4. **TF2 Broadcasting & RViz2 / Verifier Output**: `robot_state_publisher` evaluates the forward kinematics tree and publishes `base_link -> link1 -> link2` over `/tf`. RViz2 renders the STL meshes and coordinate frames, while `forward_kinematics_verifier` queries `base_link -> tool_link` via `tf2_ros.Buffer.lookup_transform` and prints the pass/fail error table.

---

## 🛠️ SolidWorks CAD Redesign & Part Specifications

The robot was redesigned in **SolidWorks 2022 SP1.0** to guarantee single continuous solid bodies (`GetBodies2` confirmed $0$ disjoint bodies), proper bearing interfaces, and explicit reference geometry for SW2URDF:

### Explicit Reference Geometry & Assembly Mates (`cad/twoplanar_arm.SLDASM`)
* `cad/base.SLDPRT`: Reference Axis `Axis1` (collinear with $+Z$ shoulder axis), Coordinate System `base-cs`
* `cad/link1.SLDPRT`: Reference Axis `Axis1`, Reference Plane `Elbow Plane` ($X = 0.500\text{ m}$), Reference Axis `Axis2`, Coordinate System `Coordinate System1`
* `cad/link2.SLDPRT`: Reference Axis `Axis1`, Reference Plane `Wrist Plane` ($X = 0.300\text{ m}$), Reference Axis `Axis2`, Coordinate System `l2ref`
* `cad/toollink.SLDPRT`: Reference Axis `Axis1`, Coordinate System `tool-cs`
* **Assembly Mobility & 7 Mates**: `base-1` is **Fixed**; `link1-1` and `link2-1` are **Unfixed / Movable** governed by:
  - `Coincident1`: Base `Axis1` $\leftrightarrow$ Link1 `Axis1` ($Z$ shoulder rotation)
  - `Distance1`: Elevation offset $0.085\text{ m}$
  - `Coincident2`: Link1 `Axis2` $\leftrightarrow$ Link2 `Axis1` ($Z$ elbow rotation)
  - `Distance2`: Elevation offset $0.032\text{ m}$
  - `Coincident3`: Link2 `Axis2` $\leftrightarrow$ ToolLink `Axis1`
  - `Distance3`: Elevation offset $0.024\text{ m}$
  - `Parallel1`: Link2 `Top Plane` $\parallel$ ToolLink `Top Plane` (**Rigid rotation lock** matching URDF `type="fixed"`)

### Individual Part Designs & Engineering Data

| Part Render | Dimensions, Inertias & Features | CAD Files |
| :---: | :--- | :---: |
| <img src="cad/base.png" alt="Base Part" width="220"/> | **Base Bedplate & Bearing Column (`base_link`)**<br>• $240 \times 240\text{ mm}$ bedplate with 4× M10 holes on $\pm 95\text{ mm}$ pattern<br>• $\varnothing 140\text{ mm}$ pedestal column ($H = 75\text{ mm}$), $\varnothing 160\text{ mm}$ bearing flange (8-bolt $\varnothing 130\text{ mm}$ PCD)<br>• Mass: $1.7348\text{ kg}$, CoM: $(0, 0, 0.0262)\text{ m}$, $Z$-elevation: $0.085\text{ m}$ | [`base.SLDPRT`](cad/base.SLDPRT)<br>[`base.STEP`](cad/base.STEP) |
| <img src="cad/link1.png" alt="Link 1 Part" width="220"/> | **Link 1 Arm (`link1`, $L_1 = 0.500\text{ m}$)**<br>• Center-to-center reach: $500\text{ mm}$ along $+X$, thickness $32\text{ mm}$<br>• $\varnothing 130\text{ mm}$ shoulder hub (6-bolt $\varnothing 95\text{ mm}$ PCD), $\varnothing 110\text{ mm}$ elbow hub (4× NEMA 23)<br>• Tapered structural web ($70\to 54\text{ mm}$) with dual weight-reduction pockets<br>• Mass: $1.0908\text{ kg}$, CoM: $(0.2222, 0, 0.0143)\text{ m}$ | [`link1.SLDPRT`](cad/link1.SLDPRT)<br>[`link1.STEP`](cad/link1.STEP) |
| <img src="cad/link2.png" alt="Link 2 Part" width="220"/> | **Link 2 Forearm (`link2`, $L_2 = 0.300\text{ m}$)**<br>• Center-to-center reach: $300\text{ mm}$ along $+X$, thickness $28\text{ mm}$<br>• $\varnothing 100\text{ mm}$ elbow hub (6-bolt $\varnothing 70\text{ mm}$ PCD), $\varnothing 70\text{ mm}$ wrist mount (4× M5 + $\varnothing 4\text{ mm}$ dowel)<br>• Tapered structural web with dual weight-reduction pockets<br>• Mass: $0.3811\text{ kg}$, CoM: $(0.0832, 0, 0.0120)\text{ m}$ | [`link2.SLDPRT`](cad/link2.SLDPRT)<br>[`link2.STEP`](cad/link2.STEP) |
| <img src="cad/toollink.png" alt="Tool Link Part" width="220"/> | **Tool Link Inspection Probe (`tool_link`)**<br>• Rigidly fixed inspection sensor nozzle (total length $65\text{ mm}$)<br>• $\varnothing 70\text{ mm}$ mounting flange (4× M5 on $\varnothing 45\text{ mm}$ PCD)<br>• $\varnothing 44\text{ mm}$ sensor housing ($35\text{ mm}$) + $\varnothing 24\text{ mm}$ objective lens barrel ($20\text{ mm}$)<br>• Mass: $0.0732\text{ kg}$, CoM: $(0, 0, 0.0135)\text{ m}$, Total $Z = 0.141\text{ m}$ | [`toollink.SLDPRT`](cad/toollink.SLDPRT)<br>[`toollink.STEP`](cad/toollink.STEP) |

---

## 📦 Repository Structure & File Explanations

```text
twoplanar_arm_redesign/
├── package.xml                              # ROS 2 Humble package manifest (Format 3)
├── setup.py                                 # ament_python installation & entry points
├── setup.cfg                                # Console script installation path mapping
├── CMakeLists.txt                           # Legacy ROS 1 Catkin build config (SW2URDF reference)
├── README.md                                # Project, CAD, ROS 2 & submission documentation
├── preview.png                              # High-resolution SolidWorks assembly render
├── resource/
│   └── twoplanar_arm                        # ament_index package marker file
├── cad/                                     # Native SolidWorks 2022 & neutral STEP AP214 CAD assets
│   ├── base.SLDPRT / base.STEP / base.png
│   ├── link1.SLDPRT / link1.STEP / link1.png
│   ├── link2.SLDPRT / link2.STEP / link2.png
│   ├── toollink.SLDPRT / toollink.STEP / toollink.png
│   └── twoplanar_arm.SLDASM / twoplanar_arm.STEP
├── config/
│   └── joint_names_twoplanar_arm.yaml       # Joint controller naming map
├── launch/
│   ├── display.launch.py                    # ROS 2 interactive RViz2 + GUI joint sliders
│   ├── animate.launch.py                    # ROS 2 continuous 20 Hz sinusoidal sweep
│   ├── verify_fk.launch.py                  # ROS 2 automated TF2 vs analytic FK verifier
│   ├── display.launch                       # Legacy ROS 1 XML display launch (SW2URDF)
│   └── gazebo.launch                        # Legacy ROS 1 XML Gazebo Classic spawn launch (SW2URDF)
├── meshes/                                  # Binary STL visual & collision meshes (SI meters)
│   ├── base_link.STL
│   ├── link1.STL
│   ├── link2.STL
│   └── tool_link.STL
├── rviz/
│   └── twoplanar_arm.rviz                   # Pre-configured RViz2 layout (RobotModel + TF)
├── twoplanar_arm/
│   ├── __init__.py                          # Python package initializer
│   ├── sine_wave_joint_publisher.py         # 20 Hz sinusoidal JointState publisher node
│   ├── forward_kinematics_verifier.py       # TF2 lookup vs Analytic FK verification node
│   └── test_fk_standalone.py                # Zero-dependency offline FK & URDF test script
└── urdf/
    ├── twoplanar_arm.urdf                   # Production URDF with SolidWorks inertia tensors
    └── twoplanar_arm.csv                    # SW2URDF configuration & mapping matrix
```

### Python Source Files (`.py`)
* [`twoplanar_arm/sine_wave_joint_publisher.py`](twoplanar_arm/sine_wave_joint_publisher.py): Defines `SineWaveJointPublisher(Node)`. Runs a `0.05 s` (`20 Hz`) timer (`timer_callback`) publishing `sensor_msgs/JointState` to `/joint_states` with $q_1(t) = 1.0\sin(0.5t)$, $q_2(t) = 1.2\cos(0.8t)$, and analytical angular velocities $\dot{q}_1(t) = 0.5\cos(0.5t)$, $\dot{q}_2(t) = -0.96\sin(0.8t)$.
* [`twoplanar_arm/forward_kinematics_verifier.py`](twoplanar_arm/forward_kinematics_verifier.py): Defines `analytic_fk(q1, q2)` and `ForwardKinematicsVerifier(Node)`. Cycles through the 3 benchmark poses at `1.0 s` intervals, publishes to `/joint_states`, looks up `base_link -> tool_link` via `tf2_ros.Buffer` (`0.5 s` timeout), checks Euclidean error against `< 1e-6 m`, executes `test_missing_joint_state_boundary()` (publishing `['joint1']` without `joint2`), and prints the final verification table via `finalize_verification()`.
* [`twoplanar_arm/test_fk_standalone.py`](twoplanar_arm/test_fk_standalone.py): Defines `forward_kinematics(q1, q2)` and `run_tests()`. Runs without ROS on any OS, validating all 3 poses and parsing `urdf/twoplanar_arm.urdf` with `xml.etree.ElementTree` to verify joint types, rotation axes, and origin offsets.
* [`launch/display.launch.py`](launch/display.launch.py), [`launch/animate.launch.py`](launch/animate.launch.py), [`launch/verify_fk.launch.py`](launch/verify_fk.launch.py): Python ROS 2 `LaunchDescription` scripts loading `twoplanar_arm.urdf` into `robot_state_publisher` and starting the respective GUI slider / 20 Hz publisher / TF2 verifier and `rviz2` nodes.
* [`setup.py`](setup.py) & [`setup.cfg`](setup.cfg): `ament_python` packaging configuration installing shared directories (`launch`, `urdf`, `meshes`, `rviz`, `config`, `cad`) and registering the three console script entry points.

### XML, URDF & Configuration Files
* [`urdf/twoplanar_arm.urdf`](urdf/twoplanar_arm.urdf): Defines links `base_link` ($1.7348\text{ kg}$), `link1` ($1.0908\text{ kg}$), `link2` ($0.3811\text{ kg}$), and `tool_link` ($0.0732\text{ kg}$) with full inertia tensors, visual/collision STL paths, RGBA materials (`dark_slate_gray`, `industrial_blue`, `satin_stainless`), and joints `joint1` (`revolute`, Z-axis, `0 0 0.085`), `joint2` (`revolute`, Z-axis, `0.500 0 0.032`), and `joint3` (`fixed`, `0.300 0 0.024`).
* [`urdf/twoplanar_arm.csv`](urdf/twoplanar_arm.csv): Exported SW2URDF table mapping SolidWorks assembly components (`base-1`, `link1-1`, `link2-1`, `toollink-1`), coordinate systems, axis names, inertial properties, and joint parameters.
* [`package.xml`](package.xml): Format 3 ROS 2 package manifest declaring `ament_python` build tool, group maintainers, and runtime dependencies (`rclpy`, `sensor_msgs`, `geometry_msgs`, `robot_state_publisher`, `joint_state_publisher`, `joint_state_publisher_gui`, `tf2_ros`, `rviz2`, `launch`, `launch_ros`).
* [`config/joint_names_twoplanar_arm.yaml`](config/joint_names_twoplanar_arm.yaml) & [`rviz/twoplanar_arm.rviz`](rviz/twoplanar_arm.rviz): Controller joint name list (`['', 'joint1', 'joint2']`) and RViz2 preset (Orbit camera, `base_link` fixed frame, $0.1\text{ m}$ XY grid, `RobotModel`, `TF` axes/names).

### Legacy ROS 1 Files (Retained for Reference & Backward Compatibility)
* [`CMakeLists.txt`](CMakeLists.txt), [`launch/display.launch`](launch/display.launch), and [`launch/gazebo.launch`](launch/gazebo.launch): Generated automatically by the **SolidWorks-to-URDF (`sw_urdf_exporter`)** plugin, which targets **ROS 1 (Catkin / Melodic / Noetic)** and **Gazebo Classic**. They are unused during ROS 2 Humble `colcon build` (`ament_python`), but are intentionally retained as:
  1. A **migration baseline** documenting the original ROS 1 Catkin export prior to upgrading to ROS 2 Humble Python launches;
  2. A **backward-compatible ROS 1 / Gazebo Classic template** preserving `base_link -> base_footprint` static transform and `gazebo_ros/spawn_model` arguments for future physics simulation extensions.

---

## 💻 Software Dependencies & Installation

### System Requirements
* **ROS 2 Mode**: Ubuntu 22.04 LTS + **ROS 2 Humble Hawksbill**
* **Standalone Mode**: Python $\ge 3.8$ (Windows, macOS, or Linux — zero external libraries required)
* **CAD Viewing/Editing (Optional)**: SolidWorks 2022+ (`.SLDPRT`/`.SLDASM`) or any STEP AP214 viewer (`.STEP`)

### Install ROS 2 Humble Dependencies (Ubuntu 22.04)
```bash
sudo apt update && sudo apt install -y \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-tf2-ros \
  ros-humble-rviz2 \
  python3-colcon-common-extensions
```

---

## 🚀 Step-by-Step Build & Execution Guide

### 1. Standalone Mathematical & URDF Test (Zero Dependencies — Any OS)
Verify the analytical forward kinematics and parse `urdf/twoplanar_arm.urdf` without ROS installed:
```bash
python twoplanar_arm/test_fk_standalone.py
```

### 2. Clone & Build Package in ROS 2 Workspace (Ubuntu 22.04)
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/ninja967/2R-planar-link-with-forward-kinematics-using-TF2-and-rviz-animation.git twoplanar_arm

cd ~/ros2_ws
colcon build --symlink-install --packages-select twoplanar_arm
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### 3. Interactive Visualization with GUI Sliders
Open the arm model in RViz2 and adjust joint angles $q_1, q_2$ manually via slider controls:
```bash
ros2 launch twoplanar_arm display.launch.py
```

### 4. Continuous 20 Hz Sinusoidal Inspection Sweep (RViz2 Animation)
Launch continuous sinusoidal motion on `/joint_states` at $20\text{ Hz}$ with live TF2 visualization:
```bash
ros2 launch twoplanar_arm animate.launch.py
```

### 5. Automated 3-Case TF2 vs. Forward Kinematics Verification
Run the TF2 verifier node, query `base_link` $\to$ `tool_link`, validate missing-joint rejection, and print the comparison table:
```bash
ros2 launch twoplanar_arm verify_fk.launch.py
```

### 6. Useful Runtime Diagnostic Commands (Optional Second Terminal)
```bash
# Inspect live end-effector TF2 transform relative to base_link
ros2 run tf2_ros tf2_echo base_link tool_link

# Monitor published joint positions and analytical velocities
ros2 topic echo /joint_states
```

---

## 🛡️ Boundary & Failure Handling

* **Missing Joint State Protection**: `forward_kinematics_verifier.py` executes `test_missing_joint_state_boundary()` by publishing an incomplete `JointState` containing `['joint1']` without `'joint2'`, confirming `robot_state_publisher` does not assume invalid defaults or broadcast corrupted transforms.
* **Joint Limit Guard**: Sinusoidal animation commands in `sine_wave_joint_publisher.py` are strictly bounded to $q_1 \in [-1.0, +1.0]\text{ rad}$ and $q_2 \in [-1.2, +1.2]\text{ rad}$, maintaining a safe margin inside the URDF hardware limits $[-\pi, +\pi]\text{ rad}$.

---

## 📚 References & License

* [ROS 2 Humble Documentation (`robot_state_publisher`, `tf2_ros`, `rviz2`)](https://docs.ros.org/en/humble/)
* [SolidWorks to URDF Exporter (`sw_urdf_exporter`)](https://wiki.ros.org/sw_urdf_exporter)
* John J. Craig, *Introduction to Robotics: Mechanics and Control* (4th Ed., Pearson, 2017)
* Course Material: **SM3012 — Advanced Cyber Physical Production System**, Dr. Sunil Agrawal, IIITDM Jabalpur
* **License**: BSD-3-Clause
