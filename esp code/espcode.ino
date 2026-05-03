#include <ESP32Servo.h>
#include <math.h>

#define SERVO_X_PIN   18
#define SERVO_Y_PIN   19

#define CENTER_X_DEG  98
#define CENTER_Y_DEG  65

#define MIN_ANGLE     0
#define MAX_ANGLE     180

#define STEPS         40
#define STEP_DELAY    2

Servo servoX;
Servo servoY;

float coordX = 0.0;
float coordY = 0.0;

void setup() {
  Serial.begin(115200);
  delay(500);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servoX.setPeriodHertz(50);
  servoY.setPeriodHertz(50);
  servoX.attach(SERVO_X_PIN, 500, 2400);
  servoY.attach(SERVO_Y_PIN, 500, 2400);

  // Explicitly write physical center angles immediately after attach
  delay(100);
  servoX.write(CENTER_X_DEG);
  delay(50);
  servoY.write(CENTER_Y_DEG);
  delay(500); // give servos time to physically reach center

  Serial.println("\n=== ESP32 Servo Tracker Ready ===");
  Serial.print("Servos centered → X:");
  Serial.print(CENTER_X_DEG);
  Serial.print("deg  Y:");
  Serial.print(CENTER_Y_DEG);
  Serial.println("deg");
  printHelp();
  printStatus();
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() == 0) return;

    String cmdUpper = cmd;
    cmdUpper.toUpperCase();

    if (cmdUpper == "STATUS") { printStatus(); return; }

    if (cmdUpper == "RESET") {
      // Write physical angles directly first for instant response
      servoX.write(CENTER_X_DEG);
      servoY.write(CENTER_Y_DEG);
      coordX = 0.0;
      coordY = 0.0;
      Serial.println(">> Centered (0,0) → X:98deg Y:60deg");
      printStatus();
      return;
    }

    if (cmd.charAt(0) == 'T' || cmd.charAt(0) == 't') {
      parseAndMove(cmd.substring(1), true);
      return;
    }

    parseAndMove(cmd, false);
  }
}

void parseAndMove(String cmd, bool instant) {
  cmd.replace("(", "");
  cmd.replace(")", "");
  cmd.replace(" ", "");

  int commaIdx = cmd.indexOf(',');
  if (commaIdx == -1) { Serial.println("ERROR: Use (x,y)"); return; }

  String xStr = cmd.substring(0, commaIdx);
  String yStr = cmd.substring(commaIdx + 1);

  if (!isValidNumber(xStr) || !isValidNumber(yStr)) {
    Serial.println("ERROR: Invalid numbers");
    return;
  }

  float tx = xStr.toFloat();
  float ty = yStr.toFloat();

  tx = constrain(tx, -50.0, 50.0);
  ty = constrain(ty, -50.0, 50.0);

  // Center offset: coord 0,0 always maps to CENTER_X_DEG, CENTER_Y_DEG
  float xDeg = CENTER_X_DEG - tx;
  float yDeg = CENTER_Y_DEG - ty;

  if (xDeg < MIN_ANGLE || xDeg > MAX_ANGLE ||
      yDeg < MIN_ANGLE || yDeg > MAX_ANGLE) {
    Serial.println("WARNING: Out of physical range");
    return;
  }

  if (instant) {
    servoX.write((int)xDeg);
    servoY.write((int)yDeg);
    coordX = tx;
    coordY = ty;
  } else {
    moveSmooth(tx, ty);
    Serial.print(">> ("); Serial.print(tx);
    Serial.print(", "); Serial.print(ty); Serial.println(")");
    printStatus();
  }
}

void moveSmooth(float targetX, float targetY) {
  float fromXdeg = CENTER_X_DEG - coordX;
  float fromYdeg = CENTER_Y_DEG - coordY;
  float toXdeg   = CENTER_X_DEG - targetX;
  float toYdeg   = CENTER_Y_DEG - targetY;

  for (int i = 1; i <= STEPS; i++) {
    float t    = (1.0 - cos(PI * i / STEPS)) / 2.0;
    float xDeg = fromXdeg + t * (toXdeg - fromXdeg);
    float yDeg = fromYdeg + t * (toYdeg - fromYdeg);
    servoX.write((int)xDeg);
    servoY.write((int)yDeg);
    delay(STEP_DELAY);
  }

  servoX.write((int)toXdeg);
  servoY.write((int)toYdeg);
  coordX = targetX;
  coordY = targetY;
}

bool isValidNumber(String str) {
  if (str.length() == 0) return false;
  int start = (str.charAt(0) == '-') ? 1 : 0;
  if (start == (int)str.length()) return false;
  for (int i = start; i < (int)str.length(); i++) {
    if (!isDigit(str.charAt(i)) && str.charAt(i) != '.') return false;
  }
  return true;
}

void printStatus() {
  Serial.println("─────────────────────");
  Serial.print("  Coord  : ("); Serial.print(coordX);
  Serial.print(", "); Serial.print(coordY); Serial.println(")");
  Serial.print("  X servo: "); Serial.print((int)(CENTER_X_DEG - coordX)); Serial.println("deg");
  Serial.print("  Y servo: "); Serial.print((int)(CENTER_Y_DEG - coordY)); Serial.println("deg");
  Serial.println("─────────────────────");
}

void printHelp() {
  Serial.println("Commands:");
  Serial.println("  (x,y)   -> smooth move");
  Serial.println("  T(x,y)  -> instant move (Python tracker)");
  Serial.println("  RESET   -> center at (0,0)");
  Serial.println("  STATUS  -> show position");
}
