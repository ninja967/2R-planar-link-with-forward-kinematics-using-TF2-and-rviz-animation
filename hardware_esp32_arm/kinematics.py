import math

# ============================================================
# PHYSICAL LINK LENGTHS (meters)  [from test_FK_ui.py]
# ============================================================

L0 = 0.12  # Base height to shoulder axis (12 cm)
L1 = 0.19  # Upper arm length (19 cm)
L2 = 0.135  # Forearm length (13.5 cm)

# Hardware baseline references from test_FK_ui.py / Arm.txt
ELBOW_HOME = 155
WRIST_HOME = 140
GRIPPER_HOME = 65  # 0 = open, 65 = closed


def get_L3(gripper_servo=GRIPPER_HOME):
    """
    Dynamic gripper length based on gripper servo aperture.
    At GRIPPER_HOME (65, closed) -> 16.5 cm
    At 0 (open)                  -> 14.5 cm
    """
    mg = GRIPPER_HOME - gripper_servo
    return 0.165 - (mg / float(GRIPPER_HOME)) * 0.020


# ============================================================
# DEG/RAD & ANGLE HELPERS
# ============================================================

def deg2rad(x):
    return math.radians(x)


def rad2deg(x):
    return math.degrees(x)


def wrap_to_180(angle_deg):
    return (angle_deg + 180.0) % 360.0 - 180.0


# ============================================================
# PHYSICAL SERVO LIMITS (from Arm.txt & test_FK_ui.py)
# ============================================================
# Base:     20 deg (left) to 180 deg (right), 90 deg (centre)
# Shoulder:  0 deg (up)   to 120 deg (down)
# Elbow:     0 deg (up)   to 155 deg (down)
# Wrist:     0 deg (up)   to 160 deg (down)
# Gripper:   0 deg (open) to  65 deg (close)

SERVO_LIMITS = {
    "s0": {"min": 20.0, "max": 180.0, "name": "base"},
    "s1": {"min":  0.0, "max": 120.0, "name": "shoulder"},
    "s2": {"min":  0.0, "max": 155.0, "name": "elbow"},
    "s3": {"min":  0.0, "max": 160.0, "name": "wrist"},
    "gripper": {"min": 0.0, "max": 65.0, "name": "gripper"},
}

POSES = {
    "HOME":  {"s0": 90, "s1":   0, "s2": 155, "s3": 140, "gripper": 65},
    "STAND": {"s0": 90, "s1":  25, "s2":  80, "s3": 160, "gripper":  0},
    "SIT":   {"s0": 90, "s1": 110, "s2": 130, "s3":  10, "gripper": 65},
}

EPS = 0.5  # 0.5 degree boundary tolerance for numerical rounding and physical servo deadband


def valid_servos(s0, s1, s2, s3):
    return (
        SERVO_LIMITS["s0"]["min"] - EPS <= s0 <= SERVO_LIMITS["s0"]["max"] + EPS and
        SERVO_LIMITS["s1"]["min"] - EPS <= s1 <= SERVO_LIMITS["s1"]["max"] + EPS and
        SERVO_LIMITS["s2"]["min"] - EPS <= s2 <= SERVO_LIMITS["s2"]["max"] + EPS and
        SERVO_LIMITS["s3"]["min"] - EPS <= s3 <= SERVO_LIMITS["s3"]["max"] + EPS
    )


# ============================================================
# SERVO <-> JOINT CONVERSIONS (EXACT CALIBRATION FROM test_FK_ui.py)
# ============================================================
# m1 = s1_servo
# m2 = ELBOW_HOME - s2_servo
# m3 = WRIST_HOME - s3_servo
# t1 = radians(60 + m1)
# t2 = radians(110 - m2) = radians(s2_servo - 45)
# t3 = radians(50 - m3)  = radians(s3_servo - 90)

def servo_to_joint(s1_servo, s2_servo, s3_servo):
    m1 = s1_servo
    m2 = ELBOW_HOME - s2_servo
    m3 = WRIST_HOME - s3_servo
    t1 = deg2rad(60.0 + m1)
    t2 = deg2rad(110.0 - m2)
    t3 = deg2rad(50.0 - m3)
    return t1, t2, t3


def joint_to_servo(t1, t2, t3):
    s1 = (rad2deg(t1) % 360.0) - 60.0
    s2 = 45.0 + wrap_to_180(rad2deg(t2))
    s3 = 90.0 + wrap_to_180(rad2deg(t3))
    return round(s1, 3), round(s2, 3), round(s3, 3)


# ============================================================
# SEGMENT DISTANCE & COLLISION ENGINE [from test_FK_ui.py]
# ============================================================

def segment_distance(p1, p2, p3, p4):
    def dot(a, b): return a[0]*b[0] + a[1]*b[1]
    def sub(a, b): return (a[0]-b[0], a[1]-b[1])
    def norm(a):   return math.sqrt(dot(a, a))

    u = sub(p2, p1)
    v = sub(p4, p3)
    w = sub(p1, p3)

    a = dot(u, u)
    b = dot(u, v)
    c = dot(v, v)
    d = dot(u, w)
    e = dot(v, w)

    D = a*c - b*b
    if D < 1e-8:
        sc = 0.0
        tc = 0.0
    else:
        sc = (b*e - c*d) / D
        tc = (a*e - b*d) / D

    sc = max(0.0, min(1.0, sc))
    tc = max(0.0, min(1.0, tc))

    dp = (
        w[0] + sc*u[0] - tc*v[0],
        w[1] + sc*u[1] - tc*v[1]
    )
    return norm(dp)


def check_collision(s0, s1, s2, s3):
    """
    Evaluates self-collision between non-adjacent arm links (J0-J1 vs J2-J3).
    Threshold is 3.5 cm (0.035 m).
    """
    t1, t2, t3 = servo_to_joint(s1, s2, s3)

    # Base to Shoulder
    J0 = (0.0, L0)
    x1 = L1 * math.cos(t1)
    z1 = L0 + L1 * math.sin(t1)
    J1 = (x1, z1)

    # Forearm
    x2 = x1 + L2 * math.cos(t1 + t2)
    z2 = z1 + L2 * math.sin(t1 + t2)
    J2 = (x2, z2)

    # Wrist to Tool tip
    L3_val = 0.140
    wrist_angle = t1 + t2 + t3
    x3 = x2 + L3_val * math.cos(wrist_angle)
    z3 = z2 + L3_val * math.sin(wrist_angle)
    J3 = (x3, z3)

    MIN_DIST = 0.035  # 3.5 cm in meters
    return segment_distance(J0, J1, J2, J3) < MIN_DIST


# ============================================================
# FORWARD KINEMATICS [matching test_FK_ui.py]
# ============================================================

def fk(s0_servo, s1_servo, s2_servo, s3_servo, gripper_servo=GRIPPER_HOME):
    t0 = deg2rad(s0_servo)
    t1, t2, t3 = servo_to_joint(s1_servo, s2_servo, s3_servo)

    L3 = get_L3(gripper_servo)
    wrist_angle = t1 + t2 + t3

    r = L1 * math.cos(t1) + L2 * math.cos(t1 + t2) + L3 * math.cos(wrist_angle)
    z = L0 + L1 * math.sin(t1) + L2 * math.sin(t1 + t2) + L3 * math.sin(wrist_angle)

    x = r * math.cos(t0)
    y = r * math.sin(t0)

    pitch = rad2deg(wrist_angle)

    return {
        "x": x,
        "y": y,
        "z": z,
        "pitch": pitch,
        "r": r,
        "collision": check_collision(s0_servo, s1_servo, s2_servo, s3_servo)
    }


# ============================================================
# COST FUNCTION
# ============================================================

def solution_cost(sol, current):
    return (
        abs(sol["s0"] - current[0]) +
        abs(sol["s1"] - current[1]) +
        abs(sol["s2"] - current[2]) +
        abs(sol["s3"] - current[3])
    )


# ============================================================
# INVERSE KINEMATICS
# ============================================================

def ik(x, y, z, pitch_deg, gripper_servo=GRIPPER_HOME):
    solutions = []
    L3 = get_L3(gripper_servo)
    phi = deg2rad(pitch_deg)

    t0 = math.atan2(y, x)
    if t0 < 0:
        t0 += math.pi

    r = x * math.cos(t0) + y * math.sin(t0)
    rw = r - L3 * math.cos(phi)
    zw = z - L0 - L3 * math.sin(phi)

    D = (rw * rw + zw * zw - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    if abs(1.0 - abs(D)) < 1e-8:
        D = round(D)

    EPS_D = 1e-6
    if D < -1.0 - EPS_D or D > 1.0 + EPS_D:
        return []

    D = max(-1.0, min(1.0, D))

    # Elbow up and elbow down candidates
    for t2 in [math.acos(D), -math.acos(D)]:
        t1 = math.atan2(zw, rw) - math.atan2(L2 * math.sin(t2), L1 + L2 * math.cos(t2))
        t3 = phi - t1 - t2

        s0 = round(rad2deg(t0), 3)
        s1, s2, s3 = joint_to_servo(t1, t2, t3)

        if valid_servos(s0, s1, s2, s3):
            s0_c = max(SERVO_LIMITS["s0"]["min"], min(SERVO_LIMITS["s0"]["max"], s0))
            s1_c = max(SERVO_LIMITS["s1"]["min"], min(SERVO_LIMITS["s1"]["max"], s1))
            s2_c = max(SERVO_LIMITS["s2"]["min"], min(SERVO_LIMITS["s2"]["max"], s2))
            s3_c = max(SERVO_LIMITS["s3"]["min"], min(SERVO_LIMITS["s3"]["max"], s3))
            solutions.append({
                "s0": round(s0_c, 3),
                "s1": round(s1_c, 3),
                "s2": round(s2_c, 3),
                "s3": round(s3_c, 3),
                "collision": check_collision(s0_c, s1_c, s2_c, s3_c)
            })

    return solutions


# ============================================================
# CHOOSE BEST SOLUTION
# ============================================================

def best_solution(x, y, z, pitch_deg, current_servos, gripper_servo=GRIPPER_HOME):
    sols = ik(x, y, z, pitch_deg, gripper_servo)
    if len(sols) == 0:
        return None

    safe_sols = [s for s in sols if not s.get("collision", False)]
    candidate_list = safe_sols if safe_sols else sols

    best = candidate_list[0]
    best_cost = solution_cost(best, current_servos)

    for sol in candidate_list[1:]:
        c = solution_cost(sol, current_servos)
        if c < best_cost:
            best_cost = c
            best = sol

    return best


# ============================================================
# TEST SUITE
# ============================================================

if __name__ == "__main__":
    print("\n=======================================================")
    print("Testing Predefined Hardware Poses [Calibrated test_FK_ui.py]")
    print("=======================================================")

    for pose_name, p_angles in POSES.items():
        s0, s1, s2, s3, g = p_angles["s0"], p_angles["s1"], p_angles["s2"], p_angles["s3"], p_angles["gripper"]
        pose_fk = fk(s0, s1, s2, s3, g)
        sol = best_solution(pose_fk["x"], pose_fk["y"], pose_fk["z"], pose_fk["pitch"], (s0, s1, s2, s3), g)
        status = "PASSED" if sol is not None else "FAILED"
        print(f"Pose {pose_name:5s} ({s0:3d}, {s1:3d}, {s2:3d}, {s3:3d}, {g:2d}) -> Tip: X={pose_fk['x']*100:5.1f}cm, Y={pose_fk['y']*100:5.1f}cm, Z={pose_fk['z']*100:5.1f}cm | Pitch={pose_fk['pitch']:5.1f}° -> IK: {status}")

    print("\n=======================================================")
    print("Physical Workspace Sweep Validation (500 Configurations)")
    print("=======================================================")

    failed = 0
    total = 0
    max_pos_error = 0.0

    for s0 in [20, 60, 90, 135, 180]:
        for s1 in [0, 30, 60, 90, 120]:
            for s2 in [0, 50, 100, 155]:
                for s3 in [0, 45, 90, 135, 160]:
                    total += 1
                    curr = (s0, s1, s2, s3)
                    p = fk(*curr)
                    sol = best_solution(p["x"], p["y"], p["z"], p["pitch"], curr)

                    if sol is None:
                        failed += 1
                        continue

                    p2 = fk(sol["s0"], sol["s1"], sol["s2"], sol["s3"])
                    pos_err = math.sqrt(
                        (p["x"] - p2["x"])**2 +
                        (p["y"] - p2["y"])**2 +
                        (p["z"] - p2["z"])**2
                    )
                    max_pos_error = max(max_pos_error, pos_err)
                    if pos_err > 1e-4:
                        failed += 1

    print("\n====================")
    print(f"TOTAL TESTS : {total}")
    print(f"PASSED      : {total - failed}")
    print(f"FAILED      : {failed}")
    print("====================")
    print(f"Maximum Position Error : {max_pos_error:.6f} m")
