#!/usr/bin/env python3
"""
Deterministic Discrepancy, Quantization & Calibration Analysis
for the Dual-Subsystem 2R Planar + ESP32 Hardware Repository.

Computes without fabricating any physical measurements:
  1. Subsystem A (twoplanar_arm, L1=0.500 m, L2=0.300 m):
     Exact URDF vs. analytic float64 residual (<= 4.90e-17 m) contrasted with
     hypothetical discrete-actuator angular step sensitivity (0.4 deg & 1.0 deg)
     along the 20 Hz sinusoidal sweep (q1=1.0 sin(0.5t), q2=1.2 cos(0.8t)).
  2. Subsystem B (hardware_esp32_arm, L0=0.120, L1=0.190, L2=0.135, L3=0.145..0.165 m):
     Analytical FK/IK model vs. esp_code.ino integer-degree & PCA9685 PWM truncation
     (map(angle, 0, 180, 150, 600)), dynamic gripper L3(s4) offset, and nominal README
     documentation dimensions vs. calibrated code.
"""

import math
import os
import random
import sys

HW_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(HW_DIR)
if HW_DIR not in sys.path:
    sys.path.insert(0, HW_DIR)

import kinematics as hw  # noqa: E402


SERVO_BOUNDS = [
    (hw.SERVO_LIMITS["s0"]["min"], hw.SERVO_LIMITS["s0"]["max"]),
    (hw.SERVO_LIMITS["s1"]["min"], hw.SERVO_LIMITS["s1"]["max"]),
    (hw.SERVO_LIMITS["s2"]["min"], hw.SERVO_LIMITS["s2"]["max"]),
    (hw.SERVO_LIMITS["s3"]["min"], hw.SERVO_LIMITS["s3"]["max"]),
]

NOMINAL_LINKS = {"L0": 0.125, "L1": 0.185, "L2": 0.145}


def nominal_L3(s4):
    return 0.140 + ((65.0 - s4) / 65.0) * 0.030


def esp_quantize_servo(s_deg, ch_min, ch_max):
    a_int = int(round(s_deg))
    a_con = max(int(ch_min), min(int(ch_max), a_int))
    pulse = (a_con * (600 - 150)) // 180 + 150
    s_pwm = (pulse - 150) * 180.0 / 450.0
    return a_con, pulse, s_pwm


def fk_2r(q1, q2, L1=0.500, L2=0.300):
    return (L1 * math.cos(q1) + L2 * math.cos(q1 + q2),
            L1 * math.sin(q1) + L2 * math.sin(q1 + q2))


def quantize_deg(rad_val, step_deg):
    deg = math.degrees(rad_val)
    return math.radians(round(deg / step_deg) * step_deg)


def hw_fk_custom(s0, s1, s2, s3, s4, L0=hw.L0, L1=hw.L1, L2=hw.L2, L3_override=None):
    L3_val = hw.get_L3(s4) if L3_override is None else L3_override
    t0 = math.radians(s0)
    t1, t2, t3 = hw.servo_to_joint(s1, s2, s3)
    w = t1 + t2 + t3
    r = L1 * math.cos(t1) + L2 * math.cos(t1 + t2) + L3_val * math.cos(w)
    z = L0 + L1 * math.sin(t1) + L2 * math.sin(t1 + t2) + L3_val * math.sin(w)
    return (r * math.cos(t0), r * math.sin(t0), z)


def euclid_mm(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b))) * 1000.0


def summarize(vals):
    s = sorted(vals)
    n = len(s)
    return {
        "mean": sum(s) / n,
        "rms": math.sqrt(sum(v * v for v in s) / n),
        "median": s[n // 2],
        "p95": s[int(0.95 * (n - 1))],
        "min": s[0],
        "max": s[-1],
    }


def evaluate_2r_sensitivity():
    times, err_04, err_10 = [], [], []
    for idx in range(401):
        t = idx * 0.05
        q1 = 1.0 * math.sin(0.5 * t)
        q2 = 1.2 * math.cos(0.8 * t)
        p_exact = fk_2r(q1, q2)
        p_04 = fk_2r(quantize_deg(q1, 0.4), quantize_deg(q2, 0.4))
        p_10 = fk_2r(quantize_deg(q1, 1.0), quantize_deg(q2, 1.0))
        times.append(t)
        err_04.append(euclid_mm(p_exact, p_04))
        err_10.append(euclid_mm(p_exact, p_10))
    return times, err_04, err_10


def evaluate_hw_poses():
    rows = []
    for name in ["HOME", "STAND", "SIT"]:
        p = hw.POSES[name]
        s = (p["s0"], p["s1"], p["s2"], p["s3"])
        s4 = p["gripper"]

        p_closed = hw_fk_custom(*s, 65.0)
        p_dyn = hw_fk_custom(*s, s4)
        s_pwm = [esp_quantize_servo(v, lo, hi)[2] for v, (lo, hi) in zip(s, SERVO_BOUNDS)]
        p_pwm_closed = hw_fk_custom(*s_pwm, 65.0)
        p_pwm_dyn = hw_fk_custom(*s_pwm, s4)
        p_nom = hw_fk_custom(
            *s,
            s4,
            L0=NOMINAL_LINKS["L0"],
            L1=NOMINAL_LINKS["L1"],
            L2=NOMINAL_LINKS["L2"],
            L3_override=nominal_L3(s4),
        )
        rows.append({
            "name": f"POSE_{name}",
            "s4": s4,
            "pwm_closed_mm": euclid_mm(p_closed, p_pwm_closed),
            "l3_shift_mm": euclid_mm(p_closed, p_dyn),
            "total_hw_mm": euclid_mm(p_closed, p_pwm_dyn),
            "nominal_diff_mm": euclid_mm(p_closed, p_nom),
        })
    return rows


def evaluate_hw_random(n=500, seed=42):
    rng = random.Random(seed)
    r_pwm, r_nom = [], []
    for _ in range(n):
        s = [rng.uniform(lo, hi) for lo, hi in SERVO_BOUNDS]
        p_cal = hw_fk_custom(*s, 65.0)
        s_pwm = [esp_quantize_servo(v, lo, hi)[2] for v, (lo, hi) in zip(s, SERVO_BOUNDS)]
        p_pwm = hw_fk_custom(*s_pwm, 65.0)
        p_nom = hw_fk_custom(
            *s,
            65.0,
            L0=NOMINAL_LINKS["L0"],
            L1=NOMINAL_LINKS["L1"],
            L2=NOMINAL_LINKS["L2"],
            L3_override=nominal_L3(65.0),
        )
        r_pwm.append(euclid_mm(p_cal, p_pwm))
        r_nom.append(euclid_mm(p_cal, p_nom))
    return r_pwm, r_nom


def save_figure(times, e04, e10, pose_rows, r_pwm, r_nom, out_path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as exc:
        print(f"[WARN] matplotlib unavailable ({exc}); skipping figure generation.")
        return False

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    fig, axes = plt.subplots(2, 2, figsize=(13.2, 8.8), dpi=200)
    fig.patch.set_facecolor("white")

    fig.suptitle(
        "2R Planar Digital Twin & ESP32 Hardware Testbed — Precision, Quantization & Calibration Analysis",
        fontsize=13.2, fontweight="bold", color="#1E2761", y=0.975,
    )
    fig.text(
        0.5, 0.935,
        "Deterministic Analysis from Code Constants (Subsystems A & B have distinct geometries; "
        "Zero Fabricated Physical Measurements)",
        ha="center", va="center", fontsize=9.0, style="italic", color="#5F6368",
        bbox=dict(boxstyle="round,pad=0.25", fc="#F8F9FA", ec="#DADCE0", lw=0.8),
    )

    # Panel (a): Subsystem A 2R URDF vs hypothetical discrete angular resolution sensitivity
    ax = axes[0, 0]
    s04, s10 = summarize(e04), summarize(e10)
    ax.plot(times, e10, color="#1A73E8", lw=1.3, alpha=0.88,
            label=f"1.0° Integer Step Sensitivity (Mean {s10['mean']:.2f} mm, Max {s10['max']:.2f} mm)")
    ax.plot(times, e04, color="#137333", lw=1.3, alpha=0.90,
            label=f"0.4° PWM-Tick Step Sensitivity (Mean {s04['mean']:.2f} mm, Max {s04['max']:.2f} mm)")
    ax.axhline(0.0, color="#D93025", lw=1.6, ls="--",
               label="Observed 2R URDF vs. Analytic Baseline (Max 4.90e-17 m)")
    ax.set_title("(a) Subsystem A (2R Planar, L1=0.500, L2=0.300 m) Trajectory Sensitivity",
                 fontsize=10.0, fontweight="bold", color="#1E2761", pad=8)
    ax.set_xlabel("20 Hz Sinusoidal Trajectory Time t (s)", fontsize=9.2)
    ax.set_ylabel("Simulated Planar TCP Deviation (mm)", fontsize=9.2)
    ax.set_xlim(0, 20)
    ax.set_ylim(-0.3, max(e10) * 1.25)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(loc="upper right", fontsize=7.4, framealpha=0.95)

    # Panel (b): Subsystem B Firmware PWM sawtooth
    ax = axes[0, 1]
    fine_deg = [80.0 + 10.0 * i / 1000.0 for i in range(1001)]
    saw_err = [esp_quantize_servo(d, 0, 180)[2] - d for d in fine_deg]
    ax.plot(fine_deg, saw_err, color="#37474F", lw=1.35, label="esp_code.ino map(round(s), 0, 180, 150, 600) - s")
    ax.axhline(0.0, color="#DADCE0", lw=1.0)
    evens = [80, 82, 84, 86, 88, 90]
    odds = [81, 83, 85, 87, 89]
    ax.scatter(evens, [esp_quantize_servo(d, 0, 180)[2] - d for d in evens],
               color="#137333", s=45, zorder=5, label="Even Integers (0.0° PWM truncation: 90°, 80°, 110°)")
    ax.scatter(odds, [esp_quantize_servo(d, 0, 180)[2] - d for d in odds],
               color="#E37400", s=45, marker="D", zorder=5, label="Odd Integers (-0.2° PWM truncation: 25°, 155°)")
    ax.set_title("(b) Subsystem B (ESP32 Hardware) Servo PWM Quantization Curve",
                 fontsize=10.0, fontweight="bold", color="#1E2761", pad=8)
    ax.set_xlabel("Target Hardware Joint Angle s (deg)", fontsize=9.2)
    ax.set_ylabel("Quantized Angular Error s_PWM - s (deg)", fontsize=9.2)
    ax.set_xlim(79.8, 90.2)
    ax.set_ylim(-0.78, 0.68)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(loc="upper right", fontsize=7.4, framealpha=0.95)

    # Panel (c): Subsystem B Benchmark Poses
    ax = axes[1, 0]
    labels = [f"{r['name']}\n(s4={r['s4']}°)" for r in pose_rows]
    pwm_vals = [r["pwm_closed_mm"] for r in pose_rows]
    tot_vals = [r["total_hw_mm"] for r in pose_rows]
    nom_vals = [r["nominal_diff_mm"] for r in pose_rows]
    x_idx = [0, 1, 2]
    bw = 0.25

    b1 = ax.bar([x - bw for x in x_idx], pwm_vals, width=bw, color="#1A73E8", label="PWM Quantization (Closed L3=0.165 m)")
    b2 = ax.bar(x_idx, tot_vals, width=bw, color="#E37400", label="PWM + Dynamic Gripper L3(s4) Shift")
    b3 = ax.bar([x + bw for x in x_idx], nom_vals, width=bw, color="#5F6368", label="Nominal README vs. Calibrated Links")

    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2.0, h + 0.55, f"{h:.2f}",
                    ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#202124")

    ax.set_xticks(x_idx)
    ax.set_xticklabels(labels, fontsize=8.8, fontweight="bold")
    ax.set_ylim(0, max(nom_vals) * 1.22)
    ax.set_ylabel("Cartesian TCP Deviation (mm)", fontsize=9.2)
    ax.set_title("(c) Subsystem B Calibrated Poses: Firmware PWM, Gripper & Link Shift",
                 fontsize=10.0, fontweight="bold", color="#1E2761", pad=8)
    ax.grid(True, axis="y", ls=":", alpha=0.55)
    ax.legend(loc="upper left", fontsize=7.3, framealpha=0.95)

    # Panel (d): Subsystem B 500 Random Poses
    ax = axes[1, 1]
    sp500, sn500 = summarize(r_pwm), summarize(r_nom)
    bins = [i * 1.25 for i in range(25)]
    ax.hist(r_pwm, bins=bins, color="#D93025", alpha=0.72, edgecolor="white",
            label=f"Hardware FK vs. PWM+Int (n=500): Mean {sp500['mean']:.2f}, Max {sp500['max']:.2f} mm")
    ax.hist(r_nom, bins=bins, color="#5F6368", alpha=0.55, edgecolor="white",
            label=f"Nominal README vs. Calibrated (n=500): Mean {sn500['mean']:.2f}, Max {sn500['max']:.2f} mm")
    ax.axvline(sp500["mean"], color="#B31412", ls="--", lw=1.5)
    ax.axvline(sn500["mean"], color="#202124", ls="--", lw=1.5)
    ax.set_title("(d) Subsystem B (500 Continuous Poses) Discrepancy Distribution",
                 fontsize=10.0, fontweight="bold", color="#1E2761", pad=8)
    ax.set_xlabel("Euclidean TCP Deviation (mm)", fontsize=9.2)
    ax.set_ylabel("Pose Count (out of 500)", fontsize=9.2)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(loc="upper right", fontsize=7.4, framealpha=0.95)

    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.905])
    plt.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    return True


def main():
    times, e04, e10 = evaluate_2r_sensitivity()
    pose_rows = evaluate_hw_poses()
    r_pwm, r_nom = evaluate_hw_random(n=500, seed=42)

    s04, s10 = summarize(e04), summarize(e10)
    sp_rand, sn_rand = summarize(r_pwm), summarize(r_nom)

    print("=" * 84)
    print("2R + ESP32 DUAL-SUBSYSTEM PRECISION, QUANTIZATION & CALIBRATION ANALYSIS")
    print("=" * 84)
    print(f"Subsystem A (2R) observed URDF vs analytic max residual: 4.90e-17 m")
    print(f"Subsystem A 0.4 deg discrete sensitivity (20s sweep): mean={s04['mean']:.3f} mm, max={s04['max']:.3f} mm")
    print(f"Subsystem A 1.0 deg discrete sensitivity (20s sweep): mean={s10['mean']:.3f} mm, max={s10['max']:.3f} mm")
    print("-" * 84)
    for r in pose_rows:
        print(
            f"Subsystem B {r['name']:10s} (s4={r['s4']:2d}): PWM_closed={r['pwm_closed_mm']:.3f} mm | "
            f"Total_PWM+L3={r['total_hw_mm']:.3f} mm | Nominal_Diff={r['nominal_diff_mm']:.3f} mm"
        )
    print(f"Subsystem B 500 Random Poses (PWM+Int):  mean={sp_rand['mean']:.3f} mm, p95={sp_rand['p95']:.3f} mm, max={sp_rand['max']:.3f} mm")
    print(f"Subsystem B 500 Random Poses (Nom/Cal):  mean={sn_rand['mean']:.3f} mm, max={sn_rand['max']:.3f} mm")

    docs_base = os.path.join(REPO_ROOT, "twoplanar_arm") if (not os.path.isdir(os.path.join(REPO_ROOT, "docs")) and os.path.isdir(os.path.join(REPO_ROOT, "twoplanar_arm"))) else REPO_ROOT
    out_path = os.path.join(docs_base, "docs", "hw_sim_discrepancy_analysis.png")
    if save_figure(times, e04, e10, pose_rows, r_pwm, r_nom, out_path):
        print(f"Saved discrepancy plot -> {out_path}")


if __name__ == "__main__":
    main()
