/*
  ESP32 + PCA9685 robotic arm - poses with live tuning
  Serial Monitor: 115200 baud, line ending "Newline"

  POSE COMMANDS
    home | stand | sit        -> move the whole arm to that pose

  TUNING MODE
    tune home | tune stand | tune sit
        -> moves the arm to that pose and enters tuning mode for it
    Then set any joint by typing its name and an angle, e.g.:
        base 90
        shoulder 20
        elbow 80
        wrist 160
        gripper 0
        (short forms work too: b, s, e, w, g)
    The new angle is saved into that pose (in RAM) immediately.
    show   -> prints all three poses, ready to paste into the code
    exit   -> leave tuning mode

  OTHER
    right | centre | left     -> base only
    open | close              -> gripper only

  Values set in tuning mode are lost on reset - use "show" and paste the
  printed arrays into POSE_HOME / POSE_STAND / POSE_SIT below.

  Library: "Adafruit PWM Servo Driver Library"
  Wiring: ESP32 SDA=GPIO21, SCL=GPIO22 -> PCA9685 SDA/SCL
          External 5V supply -> PCA9685 V+ (common GND with ESP32)
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define SERVO_FREQ 50
#define SERVOMIN   150     // pulse count for 0 deg   (tune for your servos)
#define SERVOMAX   600     // pulse count for 180 deg (tune for your servos)
#define STEP_DELAY 15      // ms per degree -> higher = slower

// ---------- PCA9685 channels (change to match your wiring) ----------
enum { BASE = 0, SHOULDER = 1, ELBOW = 2, WRIST = 3, GRIPPER = 4 };
const int NUM_SERVOS = 5;
const char* servoName[NUM_SERVOS] = { "base", "shoulder", "elbow", "wrist", "gripper" };

// ---------- Limits ----------
// BASE:     right = 180, centre = 90, left = 20
// SHOULDER: up = 0, down = 120
// ELBOW:    up = 0, down = 155
// WRIST:    up = 0, down = 160
// GRIPPER:  open = 0, close = 65
const int minAngle[NUM_SERVOS] = { 0,   0,   0,   0,  0 };
const int maxAngle[NUM_SERVOS] = { 180, 120, 155, 160, 65 };

// ---------- Poses: {BASE, SHOULDER, ELBOW, WRIST, GRIPPER} ----------
// Not const - tuning mode edits these at runtime.
int POSE_HOME[NUM_SERVOS]  = { 90,   0, 155, 140, 65 };
int POSE_STAND[NUM_SERVOS] = { 90,  25,  80, 160,  0 };
int POSE_SIT[NUM_SERVOS]   = { 90, 110, 130,  10, 65 };

int currentAngle[NUM_SERVOS];

// Hold-position keepalive: re-assert PWM every HOLD_INTERVAL_MS so servos
// never lose torque between commands (PCA9685 keeps pulsing its last value,
// but this guards against any edge-case limp/idle behaviour).
unsigned long lastHoldMs = 0;
const unsigned long HOLD_INTERVAL_MS = 100;  // re-write PWM every 100 ms

// Tuning state
bool  tuneMode = false;
int*  tunePose = nullptr;
const char* tuneName = "";

void writeServo(int ch, int angle) {
  int pulse = map(angle, 0, 180, SERVOMIN, SERVOMAX);
  pwm.setPWM(ch, 0, pulse);
}

// Re-assert current PWM on every servo so they maintain full holding torque
// even when idle between commands.
void holdServos() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    writeServo(i, currentAngle[i]);
  }
}

// Move all servos to target angles together, 1 degree per step
void moveTo(const int target[NUM_SERVOS]) {
  int goal[NUM_SERVOS];
  int maxDiff = 0;

  for (int i = 0; i < NUM_SERVOS; i++) {
    goal[i] = constrain(target[i], minAngle[i], maxAngle[i]);
    int diff = abs(goal[i] - currentAngle[i]);
    if (diff > maxDiff) maxDiff = diff;
  }

  int startAngle[NUM_SERVOS];
  for (int i = 0; i < NUM_SERVOS; i++) startAngle[i] = currentAngle[i];

  // Every servo moves in the same number of steps (maxDiff), so all of them
  // start together AND finish together. Servos with a smaller distance
  // simply move slower. Direction (increment / decrement) is automatic.
  for (int step = 1; step <= maxDiff; step++) {
    for (int i = 0; i < NUM_SERVOS; i++) {
      int a = startAngle[i] + (long)(goal[i] - startAngle[i]) * step / maxDiff;
      if (a != currentAngle[i]) {
        currentAngle[i] = a;
        writeServo(i, a);
      }
    }
    delay(STEP_DELAY);
  }
}

// Move a single servo (others stay where they are)
void moveSingle(int ch, int angle) {
  int target[NUM_SERVOS];
  for (int i = 0; i < NUM_SERVOS; i++) target[i] = currentAngle[i];
  target[ch] = angle;
  moveTo(target);
}

void printPose(const char* name, const int pose[NUM_SERVOS]) {
  Serial.print(name);
  Serial.print(" = { ");
  for (int i = 0; i < NUM_SERVOS; i++) {
    Serial.print(pose[i]);
    if (i < NUM_SERVOS - 1) Serial.print(", ");
  }
  Serial.println(" }");
}

void showPoses() {
  Serial.println("Paste these into the code:");
  printPose("int POSE_HOME[NUM_SERVOS] ", POSE_HOME);
  printPose("int POSE_STAND[NUM_SERVOS]", POSE_STAND);
  printPose("int POSE_SIT[NUM_SERVOS]  ", POSE_SIT);
}

// Returns servo index for a joint name, or -1
int jointFromName(const String& n) {
  if (n == "base"     || n == "b") return BASE;
  if (n == "shoulder" || n == "s") return SHOULDER;
  if (n == "elbow"    || n == "e") return ELBOW;
  if (n == "wrist"    || n == "w") return WRIST;
  if (n == "gripper"  || n == "g") return GRIPPER;
  return -1;
}

void enterTune(int* pose, const char* name) {
  tuneMode = true;
  tunePose = pose;
  tuneName = name;
  Serial.print("-> moving to ");
  Serial.println(name);
  moveTo(pose);
  Serial.print("TUNING ");
  Serial.print(name);
  Serial.println(": type e.g. 'elbow 120'. 'show' to print, 'exit' to leave.");
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 18);
  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  delay(10);

  // Assume the arm starts at HOME and set the servos there
  for (int i = 0; i < NUM_SERVOS; i++) {
    currentAngle[i] = POSE_HOME[i];
    writeServo(i, currentAngle[i]);
  }

  Serial.println("Commands: home, stand, sit | tune home/stand/sit | show | exit");
  Serial.println("          right, centre, left | open, close");
}

void loop() {
  // ── Periodic hold: re-write PWM to all servos so they never go limp ──
  unsigned long now = millis();
  if (now - lastHoldMs >= HOLD_INTERVAL_MS) {
    holdServos();
    lastHoldMs = now;
  }

  if (!Serial.available()) return;

  String line = Serial.readStringUntil('\n');
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;

  // split into first word and the rest
  String cmd = line;
  String arg = "";
  int sp = line.indexOf(' ');
  if (sp > 0) {
    cmd = line.substring(0, sp);
    arg = line.substring(sp + 1);
    arg.trim();
  }

  // ----- pose commands (also leave tuning mode) -----
  if (cmd == "home" || cmd == "stand" || cmd == "sit") {
    tuneMode = false;
    Serial.print("-> ");
    Serial.println(cmd);
    if      (cmd == "home")  moveTo(POSE_HOME);
    else if (cmd == "stand") moveTo(POSE_STAND);
    else                     moveTo(POSE_SIT);
    Serial.println("Done.");
    return;
  }

  // ----- move ALL servos in parallel: "a 90 20 80 160 0" -----
  if (cmd == "a" || cmd == "all") {
    tuneMode = false;
    int target[NUM_SERVOS];
    int count = sscanf(arg.c_str(), "%d %d %d %d %d",
                       &target[0], &target[1], &target[2], &target[3], &target[4]);
    if (count == 5) {
      Serial.print("-> all ");
      for (int i = 0; i < NUM_SERVOS; i++) {
        Serial.print(target[i]);
        if (i < NUM_SERVOS - 1) Serial.print(" ");
      }
      Serial.println();
      moveTo(target);
      Serial.println("Done.");
    } else {
      Serial.println("Use: a <base> <shoulder> <elbow> <wrist> <gripper>");
    }
    return;
  }

  // ----- enter tuning mode -----
  if (cmd == "tune") {
    if      (arg == "home")  enterTune(POSE_HOME,  "HOME");
    else if (arg == "stand") enterTune(POSE_STAND, "STAND");
    else if (arg == "sit")   enterTune(POSE_SIT,   "SIT");
    else Serial.println("Use: tune home | tune stand | tune sit");
    return;
  }

  if (cmd == "show") { showPoses(); return; }

  if (cmd == "exit") {
    tuneMode = false;
    Serial.println("Left tuning mode.");
    return;
  }

  // ----- joint command: "<joint> <angle>" (works anytime, saves to pose in tune mode) -----
  int joint = jointFromName(cmd);
  if (joint >= 0) {
    if (arg.length() == 0) {
      Serial.print(servoName[joint]);
      Serial.print(" is at ");
      Serial.println(currentAngle[joint]);
      return;
    }
    int angle = constrain(arg.toInt(), minAngle[joint], maxAngle[joint]);
    Serial.print(servoName[joint]);
    Serial.print(" -> ");
    Serial.println(angle);
    moveSingle(joint, angle);

    if (tuneMode) {
      tunePose[joint] = angle;               // save into the pose being tuned
      Serial.print("Saved in ");
      Serial.print(tuneName);
      Serial.println(". Type 'show' to print all poses.");
    }
    return;
  }

  // ----- simple base / gripper shortcuts -----
  if      (cmd == "right")  { moveSingle(BASE, 180); }
  else if (cmd == "centre" || cmd == "center") { moveSingle(BASE, 90); }
  else if (cmd == "left")   { moveSingle(BASE, 20); }
  else if (cmd == "open")   { moveSingle(GRIPPER, 0); }
  else if (cmd == "close")  { moveSingle(GRIPPER, 65); }
  else {
    Serial.println("Unknown command.");
    return;
  }
  Serial.println("Done.");
}