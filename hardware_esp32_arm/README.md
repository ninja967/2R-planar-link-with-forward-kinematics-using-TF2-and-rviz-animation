# 🦾 4-DOF Robotic Arm: Kinematics & Hardware Architecture

A comprehensive technical reference manual and kinematic specification guide for the **4-DOF + 1-Gripper Robotic Arm**, powered by an **ESP32**, **PCA9685 16-Channel PWM driver**, and **MediaPipe Hand-Tracking Vision**.

---

## 📑 Table of Contents

1. [System Overview & Kinematic Architecture](#1-system-overview--kinematic-architecture)
2. [Physical Link Dimensions](#2-physical-link-dimensions)
3. [Electronics & Servo Channel Mapping](#3-electronics--servo-channel-mapping)
4. [Physical Servo Limits & Motion Directions](#4-physical-servo-limits--motion-directions)
5. [Kinematic Angle Transformations](#5-kinematic-angle-transformations)
6. [Forward Kinematics (FK)](#6-forward-kinematics-fk)
7. [Analytical Inverse Kinematics (IK)](#7-analytical-inverse-kinematics-ik)
8. [Calibrated Predefined Hardware Poses](#8-calibrated-predefined-hardware-poses)
9. [Self-Collision Prevention Engine](#9-self-collision-prevention-engine)
10. [Hardware Calibration Checklist](#10-hardware-calibration-checklist)

---

## 1. System Overview & Kinematic Architecture

The robot is a **4-DOF serial manipulator with an active end-effector claw (R-3R configuration)**.

```
          Z (Height)
          ▲
          │                          [J3: Elbow Pivot]
          │                               o───────────── L2 (14.5 cm) ─────────────o [J4: Wrist Pivot]
          │                              /                                          \
          │                             /                                            \ L3 (14.0–17.0 cm)
          │                 L1 (18.5 cm)                                              \
          │                           /                                                [Tool Tip / TCP]
          │                          /
          │            [J2: Shoulder]
          │               o
          │               │
          │               │ L0 (12.5 cm)
          │               │
    ──────┴───────────────┴─────────────────────────────────────────────────────────────► R (Radial Reach)
                        (0,0) [J1: Base Yaw Pivot]
```

### Kinematic Chain Hierarchy

```mermaid
graph TD
    BasePlate["Ground Mounting Plate (Z=0)"] -->|"L0 = 12.5 cm (Fixed Height)"| J1["Joint 1: Base Yaw (s0)<br/>Rotation about vertical Z axis"]
    J1 -->|"Shoulder Pivot Point"| J2["Joint 2: Shoulder Pitch (s1)<br/>Planar elevation axis"]
    J2 -->|"Link 1: Upper Arm (L1 = 18.5 cm)"| J3["Joint 3: Elbow Pitch (s2)<br/>Relative pitch axis"]
    J3 -->|"Link 2: Forearm (L2 = 14.5 cm)"| J4["Joint 4: Wrist Pitch (s3)<br/>Relative pitch axis"]
    J4 -->|"Link 3: Tool Link (L3 = 14.0-17.0 cm)"| TCP["End Effector Tool Tip (TCP)<br/>Gripper Jaw Claw (s4)"]
```

Because **Joints 2, 3, and 4 all rotate around parallel horizontal axes**, the arm functions mathematically as a **3-link planar manipulator** operating within a vertical plane, while **Joint 1 (Base)** swivels that vertical plane around the world $Z$ axis.

---

## 2. Physical Link Dimensions

| Link | Parameter | Length (Metric) | Length (cm) | Description |
| :--- | :---: | :---: | :---: | :--- |
| **Base Height** | $L_0$ | $0.125\text{ m}$ | $12.5\text{ cm}$ | Distance from ground mounting surface to Shoulder pivot center |
| **Upper Arm** | $L_1$ | $0.185\text{ m}$ | $18.5\text{ cm}$ | Distance from Shoulder pivot center to Elbow pivot center |
| **Forearm** | $L_2$ | $0.145\text{ m}$ | $14.5\text{ cm}$ | Distance from Elbow pivot center to Wrist pivot center |
| **End-Effector** | $L_3$ | $0.140 \dots 0.170\text{ m}$ | $14.0 \dots 17.0\text{ cm}$ | Wrist pivot center to Gripper jaw tip (dynamic with aperture) |

### Dynamic Gripper Equation
$$L_3(s_4) = 14.0 + \left(\frac{65.0 - s_4}{65.0}\right) \times 3.0\text{ cm}$$

* At $s_4 = 65^\circ$ (Closed / HOME): $L_3 = 14.0\text{ cm}$
* At $s_4 = 0^\circ$ (Open): $L_3 = 17.0\text{ cm}$

### Work Envelope Limits
* **Maximum Radial Reach ($R_\text{max}$):** $L_1 + L_2 + L_{3,\text{max}} \approx 18.5 + 14.5 + 17.0 = \mathbf{50.0\text{ cm}}$
* **Maximum Vertical Reach ($Z_\text{max}$):** $L_0 + L_1 + L_2 + L_{3,\text{max}} \approx 12.5 + 18.5 + 14.5 + 17.0 = \mathbf{62.5\text{ cm}}$

---

## 3. Electronics & Servo Channel Mapping

* **Host Microcontroller:** ESP32 DevKit (GPIO 21 $\to$ SDA, GPIO 22 $\to$ SCL)
* **PWM Driver:** PCA9685 16-Channel 12-bit PWM I2C module (`0x40`)
* **Servo Frequency:** $50\text{ Hz}$ ($20\text{ ms}$ period)
* **Pulse Mapping:** $150 \dots 600$ counts (maps linearly to $0^\circ \dots 180^\circ$)
* **Power Supply:** External dedicated $5\text{V}$ high-current DC supply with common ground

```
   ┌──────────────┐                  ┌────────────────────────┐
   │    ESP32     │                  │   PCA9685 PWM DRIVER   │
   │              │  I2C (SDA=21)    │                        │
   │              ├─────────────────►│  CH 0  ──► Base Servo  │
   │              │  I2C (SCL=22)    │  CH 1  ──► Shoulder    │
   │              ├─────────────────►│  CH 2  ──► Elbow       │
   │              │  GND             │  CH 3  ──► Wrist       │
   │              ├─────────────────►│  CH 4  ──► Gripper     │
   └──────────────┘                  └───────────▲────────────┘
                                                 │ 5V External
                                            ┌────┴────────────┐
                                            │ 5V Servo Supply │
                                            └─────────────────┘
```

---

## 4. Physical Servo Limits & Motion Directions

From [Arm.txt](Arm.txt) and [esp_code.ino](esp_code/esp_code.ino):

| PCA9685 Channel | Joint Name | Physical Range | Hardware Reference Points |
| :---: | :--- | :---: | :--- |
| **0** | **Base ($s_0$)** | **$20^\circ \dots 180^\circ$** | **$20^\circ$ = Left**, **$90^\circ$ = Centre**, **$180^\circ$ = Right** |
| **1** | **Shoulder ($s_1$)** | **$0^\circ \dots 120^\circ$** | **$0^\circ$ = Up**, **$120^\circ$ = Down** |
| **2** | **Elbow ($s_2$)** | **$0^\circ \dots 155^\circ$** | **$0^\circ$ = Up**, **$155^\circ$ = Down** |
| **3** | **Wrist ($s_3$)** | **$0^\circ \dots 160^\circ$** | **$0^\circ$ = Up**, **$160^\circ$ = Down** |
| **4** | **Gripper ($s_4$)** | **$0^\circ \dots 65^\circ$** | **$0^\circ$ = Open**, **$65^\circ$ = Closed** |

---

## 5. Kinematic Angle Transformations
 
From [test_FK_ui.py](test_FK_ui.py), the physical servo angles $(s_0, s_1, s_2, s_3)$ map to internal model deviations $(m_1, m_2, m_3)$ relative to the home resting state (`ELBOW_HOME = 155`, `WRIST_HOME = 140`):

$$\begin{aligned}
m_1 &= s_1 \\
m_2 &= 155.0 - s_2 \\
m_3 &= 140.0 - s_3
\end{aligned}$$

These map to planar joint angles $(t_0, t_1, t_2, t_3)$ via:

$$\begin{aligned}
t_0 &= \text{radians}(s_0) && \text{[Base Yaw: direct azimuth]} \\
t_1 &= \text{radians}(60.0 + m_1) = \text{radians}(60.0 + s_1) && \text{[Shoulder Pitch]} \\
t_2 &= \text{radians}(110.0 - m_2) = \text{radians}(s_2 - 45.0) && \text{[Elbow Pitch]} \\
t_3 &= \text{radians}(50.0 - m_3) = \text{radians}(s_3 - 90.0) && \text{[Wrist Pitch]}
\end{aligned}$$

$$\text{wrist\_angle} = t_1 + t_2 + t_3 \quad (\text{Global End-Effector Pitch Angle})$$

### Inverse Transformation (Joint Angle $\to$ Physical Servo Command):

$$\begin{aligned}
s_0 &= \text{degrees}(t_0) \\
s_1 &= (\text{degrees}(t_1) \pmod{360.0}) - 60.0 \\
s_2 &= 45.0 + \text{wrap\_to\_180}(\text{degrees}(t_2)) \\
s_3 &= 90.0 + \text{wrap\_to\_180}(\text{degrees}(t_3))
\end{aligned}$$

---

## 6. Forward Kinematics (FK)

Given servo inputs $(s_0, s_1, s_2, s_3)$ and gripper aperture $s_4$:

### Step 1: Calculate Planar Arm Projection

$$\begin{aligned}
r &= L_1 \cos(t_1) + L_2 \cos(t_1 + t_2) + L_3 \cos(\text{wrist\_angle}) \\
z &= L_0 + L_1 \sin(t_1) + L_2 \sin(t_1 + t_2) + L_3 \sin(\text{wrist\_angle})
\end{aligned}$$

### Step 2: Calculate World 3D Cartesian Coordinates

$$\begin{aligned}
X &= r \cos(t_0) \\
Y &= r \sin(t_0) \\
Z &= z \\
\text{Pitch} &= \text{degrees}(\text{wrist\_angle}) = \text{degrees}(t_1 + t_2 + t_3)
\end{aligned}$$

### Joint Cartesian Positions in Space

$$\begin{aligned}
\mathbf{P}_\text{base} &= [0,\; 0,\; 0] \\
\mathbf{P}_\text{shoulder} &= [0,\; 0,\; L_0] \\
\mathbf{P}_\text{elbow} &= [L_1 \cos(t_1) \cos(t_0),\; L_1 \cos(t_1) \sin(t_0),\; L_0 + L_1 \sin(t_1)] \\
\mathbf{P}_\text{wrist} &= [\mathbf{P}_{\text{elbow},X} + L_2 \cos(t_1 + t_2) \cos(t_0),\; \mathbf{P}_{\text{elbow},Y} + L_2 \cos(t_1 + t_2) \sin(t_0),\; \mathbf{P}_{\text{elbow},Z} + L_2 \sin(t_1 + t_2)] \\
\mathbf{P}_\text{tip} &= [X,\; Y,\; Z]
\end{aligned}$$

---

## 7. Analytical Inverse Kinematics (IK)

Given desired Cartesian target position $(X, Y, Z)$ and desired end-effector pitch angle $\phi = \text{radians}(\text{pitch\_deg})$:

### Step 1: Base Angle ($s_0$)
$$t_0 = \text{atan2}(Y, X) \implies s_0 = \text{degrees}(t_0)$$

### Step 2: Wrist Center Decoupling
Calculate radial distance $r$ and subtract the tool length $L_3$:
$$r = X \cos(t_0) + Y \sin(t_0) = \sqrt{X^2 + Y^2}$$
$$r_w = r - L_3 \cos(\phi)$$
$$z_w = Z - L_0 - L_3 \sin(\phi)$$

### Step 3: Law of Cosines for Elbow Angle ($t_2$)
$$D = \frac{r_w^2 + z_w^2 - L_1^2 - L_2^2}{2 L_1 L_2}$$

* If $|D| > 1.0$: The coordinate lies **outside the reachable workspace**.
* Otherwise, two solutions exist (Elbow-up and Elbow-down):
  $$t_2 = \pm \arccos(D)$$

### Step 4: Shoulder Angle ($t_1$) and Wrist Angle ($t_3$)
$$t_1 = \text{atan2}(z_w, r_w) - \text{atan2}(L_2 \sin(t_2),\; L_1 + L_2 \cos(t_2))$$
$$t_3 = \phi - t_1 - t_2$$

### Step 5: Convert Back to Physical Servo Signals
$$\begin{aligned}
s_0 &= \text{degrees}(t_0) \\
s_1 &= (\text{degrees}(t_1) \pmod{360.0}) - 60.0 \\
s_2 &= 45.0 + \text{wrap\_to\_180}(\text{degrees}(t_2)) \\
s_3 &= 90.0 + \text{wrap\_to\_180}(\text{degrees}(t_3))
\end{aligned}$$

Then filter solutions through the physical hardware limits ($20 \le s_0 \le 180$, $0 \le s_1 \le 120$, $0 \le s_2 \le 155$, $0 \le s_3 \le 160$) and select the minimal joint travel cost:
$$\text{Cost} = \sum_{i=0}^3 |s_i - s_{i,\text{current}}|$$

---

## 8. Calibrated Predefined Hardware Poses

From [Arm.txt](Arm.txt) verified against [test_FK_ui.py](test_FK_ui.py):

| Pose Name | Base ($s_0$) | Shoulder ($s_1$) | Elbow ($s_2$) | Wrist ($s_3$) | Gripper ($s_4$) | Cartesian Tip Coordinates | Tip Pitch |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`HOME`** | $90^\circ$ | $0^\circ$ | $155^\circ$ | $140^\circ$ | $65^\circ$ | $X=0.0\text{ cm},\; Y=-15.8\text{ cm},\; Z=+22.0\text{ cm}$ | $+220.0^\circ$ |
| **`STAND`** | $90^\circ$ | $20^\circ$ | $80^\circ$ | $160^\circ$ | $0^\circ$ | $X=0.0\text{ cm},\; Y=-19.9\text{ cm},\; Z=+42.4\text{ cm}$ | $+185.0^\circ$ |
| **`SIT`** | $90^\circ$ | $110^\circ$ | $130^\circ$ | $10^\circ$ | $65^\circ$ | $X=0.0\text{ cm},\; Y=-35.9\text{ cm},\; Z=+2.9\text{ cm}$ | $+175.0^\circ$ |

---

## 9. Self-Collision Prevention Engine

To prevent the robotic arm end-effector and forearm from colliding into its base or shoulder bracket, [test_FK_ui.py](test_FK_ui.py#L38-L106) implements a 3D non-adjacent line segment distance calculation:

```
  J0 (Base) ──────────────► J1 (Shoulder)   [Segment 1: Base Link]
             ▲
             │ Distance d >= 3.5 cm (Safe Clearance)
             ▼
  J2 (Elbow) ──────────────► J3 (Tool Tip)   [Segment 2: Forearm & Hand]
```

* **Tested Segment 1:** $P_1 = (0, L_0)$ to $P_2 = (X_1, Z_1)$ (Base to Shoulder)
* **Tested Segment 2:** $P_3 = (X_2, Z_2)$ to $P_4 = (X_3, Z_3)$ (Forearm to Gripper Tip)
* **Collision Safety Threshold:** $\mathbf{d_\text{min} = 3.5\text{ cm}}$ ($0.035\text{ m}$)
* If $d < 3.5\text{ cm}$, the motion planner rejects the trajectory and displays `⚠ COLLISION HAZARD`.

---

## 10. Hardware Calibration Checklist

Before operating the autonomous hand tracker, confirm these mechanical alignment checkpoints on your physical robot:

- [ ] **Base Zeroing:** When sending `base 90`, the arm must point straight forward along the table axis.
- [ ] **Base Swivel Direction:** Sending `base 180` rotates the arm to the **Right**, while `base 20` rotates to the **Left**.
- [ ] **Shoulder Upright Limit:** Sending `shoulder 0` raises Link 1 to its highest vertical angle.
- [ ] **Power Decoupling:** Never power the 5 servos directly from the ESP32 $5\text{V}$ pin; use an external $5\text{V}/4\text{A}+$ power supply with a shared GND.
- [ ] **PCA9685 Address:** Ensure the I2C address solder pads are default (`0x40`).

---

*Authored for the Robotic Arm Vision & Telemetry Controller Suite.*
