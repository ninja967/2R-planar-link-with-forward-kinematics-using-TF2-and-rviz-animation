# 🤖 Robotic Arm – Hand Tracking Controller

A premium Tkinter GUI that lets your robotic arm **follow your hand** in real-time.

---

## Architecture

```
Webcam ──► MediaPipe Hand Detection ──► Angle Mapping ──► Serial (ESP32 + PCA9685)
                                                     └──► Slider UI update

ESP32-CAM HTTP stream ──► End-Effector feed in GUI
```

---

## Servo Angle Mapping (from Arm.txt)

| Joint    | Min | Max | Mapped from |
|----------|-----|-----|-------------|
| Base     |  20 | 180 | Wrist X position (left↔right) |
| Shoulder |   0 | 120 | Wrist Y position (up↕down) |
| Elbow    |   0 | 155 | Index finger base height relative to wrist |
| Wrist    |   0 | 160 | Palm roll (index MCP ↔ pinky MCP height diff) |
| Gripper  |   0 |  65 | Thumb-index pinch distance |

---

## Running

```bash
cd arm_hand_tracker
pip install -r requirements.txt
python3 arm_controller.py
```

---

## GUI Usage

1. **Connect serial port** – select your ESP32's `/dev/ttyUSBx` port and click CONNECT
2. **Open Webcam** – enter webcam index (0 for built-in) and click OPEN CAMERA
3. **ESP32-CAM** – configured default URL is `http://10.199.47.109` (click CONNECT ESP-CAM)
4. **Preset Poses** – send HOME / STAND / SIT at any time
5. **Manual sliders** – drag individual joint sliders when tracking is OFF
6. **START TRACKING** – arm follows your hand live

---

## ESP32-CAM Setup Tips

- Running `CameraWebServer` on `http://10.199.47.109`
- Video feeds support both MJPEG stream and `/capture` high-resolution snapshots automatically

---

## Smoothing

The **EMA α slider** controls responsiveness vs. stability:
- Low α (≈0.05) → very smooth but laggy
- High α (≈0.8) → fast but jittery

**Send Rate (Hz)** controls how often serial commands go out (1–30 Hz).
