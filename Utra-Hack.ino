#include <Servo.h>
#include <string.h>   // for strcmp

// =======================================================
//                    PIN DEFINITIONS
// =======================================================

// ===== Motor pins (L298N) =====
const int ENA = 5;
const int ENB = 6;
const int IN1 = 1;   // NOTE: D1 conflicts with USB Serial TX
const int IN2 = 2;
const int IN3 = 3;
const int IN4 = 4;

// ===== Color sensor (TCS3200) =====
const int out = 0;   // NOTE: D0 conflicts with USB Serial RX
const int s0  = 9;
const int s1  = 10;
const int s2  = 12;
const int s3  = 13;

// ===== Ultrasonic sensor (Trig/Echo) =====
const int US_ECHO = A0;
const int US_TRIG = A1;

// =======================================================
//                 COLOR DETECTION (RAW RGB)
// =======================================================
int Red = 0, Blue = 0, Green = 0;  // RGB pulse widths

void GetColors() {
  // RED
  digitalWrite(s2, LOW);
  digitalWrite(s3, LOW);
  Red = pulseIn(out, digitalRead(out) == HIGH ? LOW : HIGH, 50000UL);
  delay(10);

  // BLUE
  digitalWrite(s3, HIGH);
  Blue = pulseIn(out, digitalRead(out) == HIGH ? LOW : HIGH, 50000UL);
  delay(10);

  // GREEN
  digitalWrite(s2, HIGH);
  Green = pulseIn(out, digitalRead(out) == HIGH ? LOW : HIGH, 50000UL);
  delay(10);
}

// =======================================================
//                 MOTOR CONTROL (YOUR MAPPING)
// =======================================================
void setMotorA(int pwm, bool forward) {
  pwm = constrain(pwm, 0, 255);
  analogWrite(ENA, pwm);

  if (forward) { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); }
  else         { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
}

void setMotorB(int pwm, bool forward) {
  pwm = constrain(pwm, 0, 255);
  analogWrite(ENB, pwm);

  if (forward) { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); }
  else         { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); }
}

// Signed drive: + = forward, - = backward
void driveLR(int left, int right) {
  bool aFwd = (left >= 0);
  bool bFwd = (right >= 0);

  int aPWM = constrain(abs(left),  0, 255);
  int bPWM = constrain(abs(right), 0, 255);

  setMotorA(aPWM, aFwd);
  setMotorB(bPWM, bFwd);
}

void motorsStop() {
  driveLR(0, 0);
}

// Spin helper
const int SPIN_SPEED = 70;
void spinRight(int sp) { driveLR(+sp, -sp); }
void spinLeft(int sp)  { driveLR(-sp, +sp); }

// =======================================================
//                 SERVO + BLUE STRIPE LOGIC
// =======================================================
Servo myServo;
const int SERVO_PIN = 11;

const int SERVO_CENTER_DEG = 90;
const int SERVO_OFFSET_DEG = 60;

bool nextServoIsPlus = true;                  // toggles action each blue
unsigned long lastBlueActionMs = 0;
const unsigned long BLUE_COOLDOWN_MS = 10000; // 10 seconds
bool blueLatched = false;

// =======================================================
//                 ULTRASONIC (cm)
// =======================================================
float readUltrasonicCm() {
  digitalWrite(US_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG, LOW);

  unsigned long us = pulseIn(US_ECHO, HIGH, 30000UL);
  if (us == 0) return 999.0f;

  return us / 58.2f;
}

// =======================================================
//         ROAD TYPES / LINE DETECTION (for PID + AVOID)
// =======================================================
enum LineType {
  LINE_RED = 0,
  LINE_GREEN = 1,
  LINE_BLACK = 2
};

LineType curLine = LINE_RED;
unsigned long lastLineUpdate = 0;

// If (R+G+B) is large => darker surface.
const int BLACK_LINE_SUM_THRESH = 45;

// Nearest-reference classifier
const char* detectColorName() {
  auto dist2 = [](int r, int g, int b, int rr, int gg, int bb) -> long {
    long dr = (long)r - rr;
    long dg = (long)g - gg;
    long db = (long)b - bb;
    return dr*dr + dg*dg + db*db;
  };

  struct Ref { const char* name; int r,g,b; };

  const Ref refs[] = {
    // White + intersections
    {"White",  3,  4,  3},
    {"White",  6,  6,  6},   // black/white intersect
    {"White",  5,  5,  5},   // green/white intersect
    {"White",  4,  7,  6},   // red/white intersect

    // Main colors
    {"Green", 18,  9, 15},
    {"Red",    5, 20, 15},
    {"Blue",  16,  9,  5},

    // Dark surfaces -> treat as Black
    {"Black", 32, 36, 32},
    {"Black", 32, 36, 31},
    {"Black",  9, 13, 13},   // brown
    {"Black", 16, 21, 20},   // brown/black intersect
  };

  long bestD = 0x7FFFFFFF;
  const char* bestName = "Black";

  for (unsigned i = 0; i < sizeof(refs)/sizeof(refs[0]); i++) {
    long d = dist2(Red, Green, Blue, refs[i].r, refs[i].g, refs[i].b);
    if (d < bestD) {
      bestD = d;
      bestName = refs[i].name;
    }
  }

  const long MAX_MATCH_D2 = 120;
  if (bestD > MAX_MATCH_D2) return "Black";

  return bestName;
}

bool isRedDetected() {
  return strcmp(detectColorName(), "Red") == 0;
}

bool isGreenDetected() {
  return strcmp(detectColorName(), "Green") == 0;
}

bool isBlueDetected() {
  // IMPORTANT: avoid confusing "Blue" with "Black"
  return strcmp(detectColorName(), "Blue") == 0;
}

// For "Black", use threshold to avoid treating brown as black line
bool isBlackLineDetected() {
  const char* c = detectColorName();
  if (strcmp(c, "Black") != 0) return false;
  int sum = Red + Green + Blue;
  return (sum >= BLACK_LINE_SUM_THRESH);
}

bool isCurrentLineDetected() {
  if (curLine == LINE_RED)   return isRedDetected();
  if (curLine == LINE_GREEN) return isGreenDetected();
  return isBlackLineDetected();
}

void updateLineType() {
  unsigned long now = millis();

  if (isRedDetected()) {
    curLine = LINE_RED;
    lastLineUpdate = now;
  } else if (isGreenDetected()) {
    curLine = LINE_GREEN;
    lastLineUpdate = now;
  } else if (isBlackLineDetected()) {
    curLine = LINE_BLACK;
    lastLineUpdate = now;
  }
}

// Stop 3s, then turn servo while still stopped (10s min between actions)
void handleBlueStripeEvent() {
  unsigned long now = millis();
  if (now - lastBlueActionMs < BLUE_COOLDOWN_MS) return;

  motorsStop();
  delay(3000);

  // NOTE: keeping your current behavior (plus offset, then 0)
  // If you want +offset then -offset alternating, tell me and I'll change it.
  int target = SERVO_CENTER_DEG + (nextServoIsPlus ? SERVO_OFFSET_DEG : 0);
  target = constrain(target, 0, 180);
  myServo.write(target);

  delay(400);

  nextServoIsPlus = !nextServoIsPlus;
  lastBlueActionMs = now;
}

// =======================================================
//     INTERSECTION CONTROL LOGIC (BLACK->(RED/GREEN))
// =======================================================
enum RouteStage {
  STAGE_FIRST_INTERSECTION = 0,   // first time: force LEFT to RED after first GREEN
  STAGE_SECOND_INTERSECTION = 1,  // second time: force LEFT to GREEN when on BLACK
  STAGE_DONE = 2
};
RouteStage routeStage = STAGE_FIRST_INTERSECTION;

const unsigned long INTERSECTION_COOLDOWN_MS = 3000;
unsigned long lastIntersectionMs = 0;

enum TurnTarget {
  TARGET_NONE = 0,
  TARGET_RED,
  TARGET_GREEN
};
TurnTarget turnTarget = TARGET_NONE;

bool greenLatch2 = false;
bool blackLatch2 = false;

// =======================================================
//           OBSTACLE AVOID: 90° RIGHT THEN ARC UNTIL LINE
// =======================================================
enum Mode {
  MODE_PID = 0,
  MODE_AVOID_TURN90 = 1,
  MODE_AVOID_ARC = 2,
  MODE_INTERSECTION_TURN = 3
};

Mode mode = MODE_PID;

const float OBSTACLE_ENTER_CM = 15.0f;
const float OBSTACLE_EXIT_CM  = 22.0f;
bool obstacleArmed = true;

const int ARC_OUTER = 50;
const int ARC_INNER = 45;

const unsigned long AVOID_TIMEOUT_MS  = 7000;
const unsigned long AVOID_TURN90_MS   = 700;
const unsigned long AVOID_MIN_ARC_MS  = 2000;

unsigned long avoidStart = 0;

void avoidanceStep(float distCm) {
  unsigned long now = millis();

  if (mode == MODE_AVOID_TURN90) {
    spinLeft(SPIN_SPEED);

    if (now - avoidStart >= AVOID_TURN90_MS) {
      mode = MODE_AVOID_ARC;
      avoidStart = now;
    }

    Serial.print(now); Serial.print(",");
    Serial.print(Red); Serial.print(",");
    Serial.print(Green); Serial.print(",");
    Serial.print(Blue); Serial.print(",");
    Serial.print(distCm, 1); Serial.print(",");
    Serial.print((int)curLine); Serial.print(",");
    Serial.println("AVOID_TURN90");
    return;
  }

  driveLR(ARC_OUTER, ARC_INNER);

  bool minArcDone = (now - avoidStart) >= AVOID_MIN_ARC_MS;

  if (minArcDone && isCurrentLineDetected()) {
    mode = MODE_PID;
    return;
  }

  if (now - avoidStart > AVOID_TIMEOUT_MS) {
    mode = MODE_PID;
    return;
  }

  Serial.print(now); Serial.print(",");
  Serial.print(Red); Serial.print(",");
  Serial.print(Green); Serial.print(",");
  Serial.print(Blue); Serial.print(",");
  Serial.print(distCm, 1); Serial.print(",");
  Serial.print((int)curLine); Serial.print(",");
  Serial.println("AVOID_ARC");
}

// =======================================================
//                 PID LINE FOLLOW (ONE SENSOR)
// =======================================================
float G_TARGET_RED_WHITE    = 7.0f;
float G_TARGET_GREEN_WHITE  = 5.0f;
float G_TARGET_BLACK_WHITE  = 6.0f;
float G_TARGET_BLACK_BROWN  = 21.0f;

float getCurrentGTarget() {
  if (curLine == LINE_RED)   return G_TARGET_RED_WHITE;
  if (curLine == LINE_GREEN) return G_TARGET_GREEN_WHITE;

  const char* c = detectColorName();
  if (strcmp(c, "White") == 0) return G_TARGET_BLACK_WHITE;
  return G_TARGET_BLACK_BROWN;
}

const int BASE_SPEED = 55;

float Kp = 9.0f;
float Ki = 0.0f;
float Kd = 1.5f;

const float I_CLAMP = 50.0f;
const int TURN_CLAMP = 50;

float ePrev = 0.0f;
float eInt  = 0.0f;
unsigned long tPrev = 0;

void pidFollowStep(float distCm) {
  float gTarget = getCurrentGTarget();

  float g = (float)Green;
  float e = g - gTarget;

  unsigned long now = millis();
  float dt = (now - tPrev) / 1000.0f;
  if (dt <= 0.0f) dt = 0.02f;
  tPrev = now;

  eInt += e * dt;
  if (eInt > I_CLAMP) eInt = I_CLAMP;
  if (eInt < -I_CLAMP) eInt = -I_CLAMP;

  float de = (e - ePrev) / dt;
  ePrev = e;

  float u = Kp * e + Ki * eInt + Kd * de;

  int turn = (int)u;
  turn = constrain(turn, -TURN_CLAMP, TURN_CLAMP);

  int turnAbs = abs(turn);
  const int MIN_SPEED = 25;
  int base = BASE_SPEED - ((BASE_SPEED - MIN_SPEED) * turnAbs) / TURN_CLAMP;
  base = constrain(base, MIN_SPEED, BASE_SPEED);

  if (gTarget == 21.0f) base = base * 2;

  int leftCmd  = base - turn;
  int rightCmd = base + turn;

  leftCmd  = constrain(leftCmd,  -255, 255);
  rightCmd = constrain(rightCmd, -255, 255);

  driveLR(leftCmd, rightCmd);

  Serial.print(now); Serial.print(",");
  Serial.print(" R="); Serial.print(Red);
  Serial.print(" G="); Serial.print(Green);
  Serial.print(" B="); Serial.print(Blue);
  Serial.print(" -> "); Serial.println(detectColorName());

  Serial.print(distCm, 1); Serial.print(",");
  Serial.print(gTarget, 1); Serial.print(",");
  Serial.print(e, 3); Serial.print(",");
  Serial.print(turn); Serial.print(",");
  Serial.print(leftCmd); Serial.print(",");
  Serial.print(rightCmd); Serial.print(",");
  const char* c = detectColorName();
  Serial.print(c); Serial.print(",");
  Serial.print((int)curLine); Serial.print(",");
  Serial.println("PID");
}

// =======================================================
//        INTERSECTION TURN MODE: spin left until target
// =======================================================
void startIntersectionTurn(TurnTarget tgt) {
  motorsStop();
  delay(250);  // pause at intersection
  turnTarget = tgt;
  lastIntersectionMs = millis();
  mode = MODE_INTERSECTION_TURN;
}

void intersectionTurnStep() {
  spinLeft(SPIN_SPEED);

  if (turnTarget == TARGET_RED && isRedDetected()) {
    motorsStop();
    delay(150);
    curLine = LINE_RED;
    turnTarget = TARGET_NONE;
    mode = MODE_PID;
    return;
  }

  if (turnTarget == TARGET_GREEN && isGreenDetected()) {
    motorsStop();
    delay(150);
    curLine = LINE_GREEN;
    turnTarget = TARGET_NONE;
    mode = MODE_PID;
    return;
  }
}

// =======================================================
//                    SETUP / LOOP
// =======================================================
void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  motorsStop();

  pinMode(s0, OUTPUT);
  pinMode(s1, OUTPUT);
  pinMode(s2, OUTPUT);
  pinMode(s3, OUTPUT);
  pinMode(out, INPUT);

  pinMode(US_TRIG, OUTPUT);
  pinMode(US_ECHO, INPUT);
  digitalWrite(US_TRIG, LOW);

  myServo.attach(SERVO_PIN);
  myServo.write(SERVO_CENTER_DEG);

  digitalWrite(s0, HIGH);
  digitalWrite(s1, HIGH);

  tPrev = millis();

  Serial.println("TIME,R,G,B,DIST_cm,TGT_G,ERR,TURN,L,R,LINE_TYPE,MODE");
  Serial.println("LINE_TYPE: 0=RED, 1=GREEN, 2=BLACK");
}

void loop() {
  GetColors();
  updateLineType();
  float distCm = readUltrasonicCm();

  // ----- Blue stripe trigger (edge detect + latch) -----
  bool blueNow = isBlueDetected();
  if (blueNow && !blueLatched) {
    handleBlueStripeEvent();
    blueLatched = true;
  } else if (!blueNow) {
    blueLatched = false;
  }

  // =======================================================
  //         INTERSECTION DECISION TRIGGERS
  // =======================================================
  unsigned long nowMs = millis();
  bool cooldownOk = (nowMs - lastIntersectionMs) > INTERSECTION_COOLDOWN_MS;

  bool greenNow2 = isGreenDetected();
  bool blackNow2 = isBlackLineDetected();

  // Stage 0: first time at intersection, robot drifts to GREEN -> stop, left turn, resume when sees RED
  if (mode == MODE_PID && cooldownOk && routeStage == STAGE_FIRST_INTERSECTION) {
    if (greenNow2 && !greenLatch2) {
      startIntersectionTurn(TARGET_RED);
      routeStage = STAGE_SECOND_INTERSECTION;
    }
  }

  // Stage 1: returning to intersection, robot goes along BLACK -> stop, left turn, resume when sees GREEN
  if (mode == MODE_PID && cooldownOk && routeStage == STAGE_SECOND_INTERSECTION) {
    if (blackNow2 && !blackLatch2) {
      startIntersectionTurn(TARGET_GREEN);
      routeStage = STAGE_DONE;
    }
  }

  greenLatch2 = greenNow2;
  blackLatch2 = blackNow2;

  // If we're doing the intersection left-turn, do it and skip other logic
  if (mode == MODE_INTERSECTION_TURN) {
    intersectionTurnStep();
    delay(20);
    return;
  }

  // Re-arm hysteresis (avoid)
  if (!obstacleArmed && distCm > OBSTACLE_EXIT_CM) {
    obstacleArmed = true;
  }

  // Trigger avoidance once (only when armed, only from PID)
  if (mode == MODE_PID && obstacleArmed && distCm <= OBSTACLE_ENTER_CM) {
    obstacleArmed = false;
    mode = MODE_AVOID_TURN90;
    avoidStart = millis();
  }

  if (mode == MODE_AVOID_TURN90 || mode == MODE_AVOID_ARC) {
    avoidanceStep(distCm);
  } else {
    pidFollowStep(distCm);
  }

  delay(20);
}
