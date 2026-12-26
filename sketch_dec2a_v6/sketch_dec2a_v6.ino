/*
  =====================================================================
  RAMP CAR - Arduino Uno + L298N + MPU-6050 + 1602 LCD Keypad Shield
  =====================================================================
  WHAT IT DOES
    1. Power on. Press SELECT. Leave the car STILL on the flat start
       (about 3 s: "Calibrating..." -> "Starting..." -> "Moving").
    2. It drives straight (gyro heading hold) and shows the LIVE angle.
       It climbs the ramp (angle goes up, ramp angle shown on the LCD),
       and when the angle comes back down to level (-2 to +2 degrees)
       on the flat after the ramp it stops.
    3. It shows the ramp angle and a 4 s countdown.
    4. It spins 360 degrees (measured by the gyro) on the flat, then stops.

  BUTTONS
    SELECT           = start
    any other button = STOP at any time (press RESET to run again)
    Hold LEFT while switching on = MOTOR TEST (checks wheel directions)

  WIRING
    Motors (ENA side) : ENA -> D3 (PWM), IN1 -> D2,  IN2 -> A3
    Motors (ENB side) : ENB -> D11 (PWM), IN3 -> A1, IN4 -> A2
                        (remove the ENB jumper cap, connect ENB to D11)
    MPU-6050          : SDA -> A4, SCL -> A5, VCC -> 5V, GND -> GND
                        (any mounting direction works, but fix it firmly)
    LCD shield        : LiquidCrystal(8, 9, 4, 5, 6, 7), buttons on A0
  =====================================================================
*/

#include <Wire.h>
#include <LiquidCrystal.h>
#include <math.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- Motor pins (L298N) ----------
// The ENA motors are called "RIGHT" here. If they are really on the
// LEFT of your car, swap the RIGHT_* and LEFT_* pin numbers below.
const uint8_t RIGHT_EN   = 3;    // ENA (PWM)
const uint8_t RIGHT_IN_A = 2;    // IN1
const uint8_t RIGHT_IN_B = A3;   // IN2
const uint8_t LEFT_EN    = 11;   // ENB (PWM)
const uint8_t LEFT_IN_A  = A1;   // IN3
const uint8_t LEFT_IN_B  = A2;   // IN4

// Run the MOTOR TEST (hold LEFT while switching on). If a side goes
// BACKWARD, flip its value here (true <-> false) and test again.
const bool INVERT_RIGHT_MOTOR = true;
const bool INVERT_LEFT_MOTOR  = true;

// ---------- MPU-6050 ----------
const byte MPU_ADDRESS = 0x68;
const float ACCEL_LSB_PER_G = 16384.0;
const float GYRO_LSB_PER_DPS = 16.4;   // +/-2000 dps
const float DEG2RAD = 0.0174533;

// ---------- Speeds (0-255) ----------
// Start equal. If the car stalls on the ramp raise both together.
// If it overshoots the top, lower both.
const int LEFT_SPEED = 255;
const int RIGHT_SPEED = 255;
const int SPIN_SPEED = 240;
const int SPIN_FINAL_SPEED = 170;

// ---------- Start-up ----------
const unsigned long START_STILL_MS   = 1000;   // car must be still this long before calibrating
const unsigned long START_CONFIRM_MS = 1000;   // and still this long after calibrating
const unsigned long STILL_GIVE_UP_MS = 12000;  // never wait longer than this

// ---------- Straight-line (gyro heading hold) ----------
// The sketch checks the direction by itself during the first 2.5 s:
// if the car veers off instead of straightening, it flips the sign once.
const float HEADING_SIGN = 1.0;
const float HEADING_KP = 5.0;
const float HEADING_KD = 0.5;
const float HEADING_KI = 1.0;
const float HEADING_INT_LIMIT = 15.0;
const float MAX_CORRECTION = 90.0;
const unsigned long SIGN_CHECK_MS = 2500;
const float SIGN_CHECK_DEG = 30.0;

// ---------- Ramp logic: FLAT start -> sustained CLIMB -> FLAT top ----------
const float RAMP_ENTER_DEG = 10.0;     // tilt above this = "climbing" (keep BELOW your real ramp angle)
const float TOP_LEVEL_DEG = 2.0;       // tilt at or below this = level (-2 to +2)
const float MIN_CLIMB_SEC = 0.5;       // total climbing time before a flat counts as the top
const float CREST_FRACTION = 0.45;           // angle below this fraction of the ramp angle = going over the crest
const unsigned long CREST_STOP_MS = 800;     // backup: stop this long after the crest even if it keeps rocking
const unsigned long LEVEL_HOLD_MS = 150;     // must stay level this long at the top
const unsigned long DETECT_DELAY_MS = 500;   // ignore the launch jolt
const unsigned long SOFT_START_MS = 600;
const float CREST_SPEED_SCALE = 1.0;   // ease off near the top (1.0 = off)
const unsigned long RUN_TIMEOUT_MS = 30000;  // safety: stop if no top is found in 30 s

// Tilt estimate: gyro does the work, accelerometer only corrects slow drift
const float ACC_TAU_S = 3.0;
const float ACC_LP_TAU_S = 0.15;       // smoothing of the accelerometer-only angle (drift-free level check)
const float ACC_TRUST_BAND = 0.03;

// "Is the car still?" test
const float STILL_ACCEL_DEV = 0.12;    // g (sum over 3 axes)
const float STILL_GYRO_DEV = 20.0;     // deg/s (sum over 3 axes)

// ---------- Pause + spin ----------
const unsigned long PAUSE_MS = 4000;   // stop at the top for 4 seconds
const float SPIN_TARGET_DEG = 360.0;
const float SPIN_STOP_EARLY_DEG = 6.0; // car coasts a little, so stop slightly early
const float SPIN_SLOWDOWN_AT_DEG = 285.0;
const unsigned long SPIN_TIMEOUT_MS = 12000;

// ---------- After the spin ----------
// Drives straight forward this long, then stops. 0 = keep driving until a button is pressed.
const unsigned long FINISH_RUN_MS = 3000;

// ---------- IMU state ----------
float gOffX = 0, gOffY = 0, gOffZ = 0;       // gyro offsets (dps)
float upX = 0, upY = 0, upZ = 1;             // level "up" vector in sensor frame (calibrated)
float ux = 0, uy = 0, uz = 1;                // tracked gravity ("up") vector
float tilt = 0;                              // tilt from level (deg)
float accTilt = 0;                           // accelerometer-only tilt (raw)
float afx = 0, afy = 0, afz = 1;             // low-passed accelerometer vector
float accLP = 0;                             // accelerometer-only tilt (smoothed, never drifts)
float yawRate = 0;                           // deg/s about the up axis
float heading = 0;                           // integrated yaw (deg)
float headingInt = 0;
float headingSign = HEADING_SIGN;
float dtSec = 0;
unsigned long lastUs = 0;
unsigned long lastGoodMs = 0;                // last time the MPU answered

// =====================================================================
//  BUTTONS (LCD keypad shield, A0)
// =====================================================================
// 0 = none, 1 = RIGHT, 2 = UP, 3 = DOWN, 4 = LEFT, 5 = SELECT
int readButton() {
  int v = analogRead(A0);
  if (v < 60)  return 1;
  if (v < 200) return 2;
  if (v < 400) return 3;
  if (v < 600) return 4;
  if (v < 800) return 5;
  return 0;
}

// =====================================================================
//  MOTORS (L298N)
// =====================================================================
void driveSide(uint8_t en, uint8_t inA, uint8_t inB, int s, bool invert) {
  s = constrain(s, -255, 255);
  if (s == 0) {                         // coast
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
    analogWrite(en, 0);
    return;
  }
  bool fwd = (s > 0);
  if (invert) fwd = !fwd;
  digitalWrite(inA, fwd ? HIGH : LOW);
  digitalWrite(inB, fwd ? LOW : HIGH);
  analogWrite(en, abs(s));
}

void driveLeft(int s)  { driveSide(LEFT_EN,  LEFT_IN_A,  LEFT_IN_B,  s, INVERT_LEFT_MOTOR); }
void driveRight(int s) { driveSide(RIGHT_EN, RIGHT_IN_A, RIGHT_IN_B, s, INVERT_RIGHT_MOTOR); }

void stopMotors() {                     // coast
  driveLeft(0);
  driveRight(0);
}

void brake() {                          // active brake
  digitalWrite(LEFT_EN, HIGH);
  digitalWrite(LEFT_IN_A, HIGH);
  digitalWrite(LEFT_IN_B, HIGH);
  digitalWrite(RIGHT_EN, HIGH);
  digitalWrite(RIGHT_IN_A, HIGH);
  digitalWrite(RIGHT_IN_B, HIGH);
  delay(250);
}

// stops everything and shows a message until RESET is pressed
void fatal(const char *l0, const char *l1) {
  brake();
  lcd.clear();
  lcd.print(l0);
  lcd.setCursor(0, 1);
  lcd.print(l1);
  while (true) { }
}

// any button pressed during the run = stop
void checkStop() {
  if (readButton() != 0) fatal("STOPPED", "Press RESET");
}

void waitForSelect() {
  lcd.clear();
  lcd.print("Press SELECT");
  lcd.setCursor(0, 1);
  lcd.print("to start");
  while (readButton() != 5) delay(20);
  while (readButton() != 0) delay(20);  // wait for release
}

// Hold LEFT while switching on: each side runs forward for 2 s (wheels off the ground!)
void motorTest() {
  lcd.clear();
  lcd.print("TEST right(ENA)");
  lcd.setCursor(0, 1);
  lcd.print("should go FWD");
  driveRight(200);
  delay(2000);
  stopMotors();
  delay(1000);

  lcd.clear();
  lcd.print("TEST left(ENB)");
  lcd.setCursor(0, 1);
  lcd.print("should go FWD");
  driveLeft(200);
  delay(2000);
  stopMotors();

  lcd.clear();
  lcd.print("Test done");
  lcd.setCursor(0, 1);
  lcd.print("Press RESET");
  while (true) { }
}

// =====================================================================
//  MPU-6050
// =====================================================================
void writeMPU(byte reg, byte value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
}

bool readIMU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(MPU_ADDRESS, (uint8_t)14, (uint8_t)true);
  if (Wire.available() < 14) return false;

  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    int16_t hi = Wire.read();
    int16_t lo = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }
  ax = v[0] / ACCEL_LSB_PER_G;
  ay = v[1] / ACCEL_LSB_PER_G;
  az = v[2] / ACCEL_LSB_PER_G;
  gx = v[4] / GYRO_LSB_PER_DPS;
  gy = v[5] / GYRO_LSB_PER_DPS;
  gz = v[6] / GYRO_LSB_PER_DPS;
  return true;
}

void normalizeU() {
  float m = sqrt(ux * ux + uy * uy + uz * uz);
  if (m > 0.0001) { ux /= m; uy /= m; uz /= m; }
}

void updateIMU() {
  float ax, ay, az, gx, gy, gz;
  dtSec = 0;
  if (!readIMU(ax, ay, az, gx, gy, gz)) return;
  lastGoodMs = millis();

  unsigned long nowUs = micros();
  float dt = (nowUs - lastUs) / 1000000.0;
  lastUs = nowUs;
  if (dt > 0.2) dt = 0.0;
  dtSec = dt;

  gx -= gOffX; gy -= gOffY; gz -= gOffZ;

  // Turning rate about the car's up axis
  yawRate = gx * upX + gy * upY + gz * upZ;
  heading += yawRate * dt;

  // 1) Rotate the tracked gravity vector with the gyro:  du/dt = -(w x u)
  float wx = gx * DEG2RAD, wy = gy * DEG2RAD, wz = gz * DEG2RAD;
  float cx = wy * uz - wz * uy;
  float cy = wz * ux - wx * uz;
  float cz = wx * uy - wy * ux;
  ux -= cx * dt; uy -= cy * dt; uz -= cz * dt;
  normalizeU();

  // 2) Gently pull it toward the accelerometer, only when the car isn't being jolted
  float mag = sqrt(ax * ax + ay * ay + az * az);
  if (mag > 0.3) {
    float cA = constrain((ax * upX + ay * upY + az * upZ) / mag, -1.0, 1.0);
    accTilt = acos(cA) * 180.0 / PI;
    if (fabs(mag - 1.0) < ACC_TRUST_BAND && dt > 0) {
      float k = dt / ACC_TAU_S;
      ux += k * (ax / mag - ux);
      uy += k * (ay / mag - uy);
      uz += k * (az / mag - uz);
      normalizeU();
    }
  }

  // 3) Smoothed accelerometer-only angle: has NO gyro drift, used to confirm level ground
  if (mag > 0.3 && dt > 0) {
    float a = dt / (ACC_LP_TAU_S + dt);
    afx += a * (ax - afx); afy += a * (ay - afy); afz += a * (az - afz);
    float am = sqrt(afx * afx + afy * afy + afz * afz);
    if (am > 0.3) {
      float cL = constrain((afx * upX + afy * upY + afz * upZ) / am, -1.0, 1.0);
      accLP = acos(cL) * 180.0 / PI;
    }
  }

  float c = constrain(ux * upX + uy * upY + uz * upZ, -1.0, 1.0);
  tilt = acos(c) * 180.0 / PI;
}

// =====================================================================
//  STRAIGHT-LINE DRIVING (gyro heading hold)
// =====================================================================
void driveHeading(float scale) {
  headingInt += heading * dtSec;
  headingInt = constrain(headingInt, -HEADING_INT_LIMIT, HEADING_INT_LIMIT);

  float corr = headingSign * (HEADING_KP * heading + HEADING_KD * yawRate + HEADING_KI * headingInt);
  corr = constrain(corr, -MAX_CORRECTION, MAX_CORRECTION);

  float l = LEFT_SPEED * scale;
  float r = RIGHT_SPEED * scale;
  l += 0.5 * corr;
  r -= 0.5 * corr;
  // at full power one side would clip at 255 and steering would be lost:
  // shift both down instead so the difference between the sides is kept
  float hi = max(l, r);
  if (hi > 255) { l -= hi - 255; r -= hi - 255; }

  driveLeft((int)l);
  driveRight((int)r);
}

// =====================================================================
//  START-UP: wait until the car is set down and still
// =====================================================================
// restartOnMove = true  -> movement just restarts the timer (keep waiting)
// restartOnMove = false -> movement makes it return false (countdown cancelled)
bool holdStill(unsigned long holdMs, const char *line1, bool restartOnMove) {
  lcd.clear();
  lcd.print(line1);

  float mx = 0, my = 0, mz = 0, gmx = 0, gmy = 0, gmz = 0;
  bool have = false;
  int bad = 0;
  int failCount = 0;
  float devA = 0, devG = 0;
  unsigned long beginMs = millis();
  unsigned long stillSince = millis();

  while (true) {
    float ax, ay, az, gx, gy, gz;
    if (!readIMU(ax, ay, az, gx, gy, gz)) {
      failCount++;
      if (failCount > 200) fatal("MPU NOT ANSWERING", "Check SDA/SCL/VCC");
      delay(5);
      continue;
    }
    failCount = 0;

    if (!have) {
      mx = ax; my = ay; mz = az; gmx = gx; gmy = gy; gmz = gz;
      have = true;
    }

    devA = fabs(ax - mx) + fabs(ay - my) + fabs(az - mz);
    devG = fabs(gx - gmx) + fabs(gy - gmy) + fabs(gz - gmz);

    mx += 0.05 * (ax - mx); my += 0.05 * (ay - my); mz += 0.05 * (az - mz);
    gmx += 0.05 * (gx - gmx); gmy += 0.05 * (gy - gmy); gmz += 0.05 * (gz - gmz);

    if (devA > STILL_ACCEL_DEV || devG > STILL_GYRO_DEV) bad++;
    else bad = 0;

    if (bad >= 3) {
      bad = 0;
      if (!restartOnMove) return false;
      stillSince = millis();
      mx = ax; my = ay; mz = az; gmx = gx; gmy = gy; gmz = gz;
    }

    unsigned long held = millis() - stillSince;
    if (held >= holdMs) return true;

    if (restartOnMove && millis() - beginMs > STILL_GIVE_UP_MS) return true;

    delay(10);
  }
}

// Calibrates level + gyro offsets. Returns false if the car moved while calibrating.
bool calibrate() {
  lcd.clear();
  lcd.print("Calibrating...");

  writeMPU(0x6B, 0x00); // wake
  writeMPU(0x1B, 0x18); // gyro +/-2000 dps
  writeMPU(0x1C, 0x00); // accel +/-2g
  delay(100);

  float sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
  float minMag = 9, maxMag = 0;
  float gmin[3] = {999, 999, 999}, gmax[3] = {-999, -999, -999};
  int n = 0;

  for (int i = 0; i < 150; i++) {
    float ax, ay, az, gx, gy, gz;
    if (readIMU(ax, ay, az, gx, gy, gz)) {
      sax += ax; say += ay; saz += az;
      sgx += gx; sgy += gy; sgz += gz;
      float m = sqrt(ax * ax + ay * ay + az * az);
      if (m < minMag) minMag = m;
      if (m > maxMag) maxMag = m;
      float g[3] = {gx, gy, gz};
      for (int k = 0; k < 3; k++) {
        if (g[k] < gmin[k]) gmin[k] = g[k];
        if (g[k] > gmax[k]) gmax[k] = g[k];
      }
      n++;
    }
    delay(4);
  }

  if (n < 120) return false;
  if (maxMag - minMag > 0.15) return false;
  for (int k = 0; k < 3; k++) if (gmax[k] - gmin[k] > 20.0) return false;

  gOffX = sgx / n; gOffY = sgy / n; gOffZ = sgz / n;
  float ax = sax / n, ay = say / n, az = saz / n;
  float m = sqrt(ax * ax + ay * ay + az * az);
  if (m < 0.3) return false;
  upX = ax / m; upY = ay / m; upZ = az / m;

  ux = upX; uy = upY; uz = upZ;
  tilt = 0; accTilt = 0; accLP = 0;
  afx = upX; afy = upY; afz = upZ;
  heading = 0; headingInt = 0;
  lastUs = micros();
  lastGoodMs = millis();
  return true;
}

// Brake, show the ramp angle, 4 second countdown.
void stopAndCountdown(float angle) {
  brake();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Angle is "); lcd.print(angle, 1); lcd.print((char)223);
  unsigned long pauseStart = millis();
  while (millis() - pauseStart < PAUSE_MS) {
    checkStop();
    unsigned long remaining = PAUSE_MS - (millis() - pauseStart);
    lcd.setCursor(0, 1);
    lcd.print("Spin in "); lcd.print((remaining + 999) / 1000); lcd.print("s   ");
    delay(80);
  }
}

// =====================================================================
//  THE RUN: drive, climb, stop on the flat top, pause
//  Returns the measured ramp angle.
// =====================================================================
float climbRamp() {
  lcd.clear();
  lcd.print("Moving");

  heading = 0;
  headingInt = 0;
  lastUs = micros();
  lastGoodMs = millis();

  unsigned long start = millis();
  unsigned long levelSince = 0;
  bool levelTiming = false;
  bool climbed = false;
  bool signFlipped = false;
  float inclineSec = 0;
  float peak = 0;
  float angleSmooth = 0;   // lightly smoothed tilt (ignores short jolts)
  float angleMax = 0;      // ramp angle shown on the LCD
  float topAngle = 0;      // highest smoothed angle once climbing for real
  float accSum = 0;        // accelerometer angle averaged over the steady climb
  int accN = 0;
  unsigned long lastRampLcd = 0;
  bool crestTiming = false;
  unsigned long crestSince = 0;
  unsigned long lastLcd = 0;

  while (true) {
    updateIMU();
    checkStop();
    unsigned long now = millis();   // read AFTER updateIMU

    // safety stops
    if ((long)(now - lastGoodMs) > 400) fatal("MPU LOST", "Motors stopped");
    if (now - start > RUN_TIMEOUT_MS) fatal("NO RAMP TOP FOUND", "Stopped (timeout)");

    // self-check of the heading-hold direction (once, early, on flat ground)
    if (!signFlipped && !climbed && tilt < RAMP_ENTER_DEG &&
        (now - start) < SIGN_CHECK_MS && fabs(heading) > SIGN_CHECK_DEG) {
      headingSign = -headingSign;
      headingInt = 0;
      signFlipped = true;
    }

    float scale = 0.55 + 0.45 * (float)(now - start) / SOFT_START_MS;
    scale = constrain(scale, 0.55, 1.0);
    if (climbed && peak > RAMP_ENTER_DEG && tilt < peak * 0.6) scale = min(scale, CREST_SPEED_SCALE);
    driveHeading(scale);

    // live angle on the LCD while driving (updated 4 times a second)
    if (now - lastLcd > 250) {
      lastLcd = now;
      lcd.setCursor(0, 1);
      lcd.print("Angle ");
      lcd.print(tilt, 1);
      lcd.print((char)223);
      lcd.print(" a");              // a = accelerometer-only angle (cross-check, no drift)
      lcd.print(accLP, 0);
      lcd.print("   ");
    }

    if (now - start >= DETECT_DELAY_MS) {
      angleSmooth += (dtSec / (0.15 + dtSec)) * (tilt - angleSmooth);

      // level = gyro angle OR the drift-free accelerometer angle is within -2..+2
      bool levelNow = (tilt <= TOP_LEVEL_DEG) || (accLP <= TOP_LEVEL_DEG);
      // climbing = gyro angle is high (and, before a climb is confirmed, the accelerometer agrees)
      bool steepNow = (tilt >= RAMP_ENTER_DEG) && (climbed || accLP >= RAMP_ENTER_DEG * 0.5);

      // going over the crest: drift-free angle has fallen well below the ramp angle
      float rampRef = (accN >= 10) ? accSum / accN : topAngle;
      bool crestNow = climbed && rampRef > 0 && accLP < CREST_FRACTION * rampRef;
      if (crestNow) { if (!crestTiming) { crestTiming = true; crestSince = now; } }
      else crestTiming = false;

      if (climbed && crestTiming && now - crestSince >= CREST_STOP_MS) {
        // backup stop: well past the crest but the car is still rocking, so level never held
        float result = (accN >= 10) ? accSum / accN : angleMax;
        stopAndCountdown(result);
        return result;
      } else if (climbed && levelNow) {
        // real climb, then level ground again = flat after the ramp: STOP here
        if (!levelTiming) { levelTiming = true; levelSince = now; }
        if (now - levelSince >= LEVEL_HOLD_MS) {
          float result = (accN >= 10) ? accSum / accN : angleMax;
          stopAndCountdown(result);
          return result;
        }
      } else if (steepNow) {
        // climbing: count the time and remember the steepest angle
        inclineSec += dtSec;
        if (tilt > peak) peak = tilt;
        if (angleSmooth > angleMax) angleMax = angleSmooth;
        levelTiming = false;
        if (inclineSec >= MIN_CLIMB_SEC) {
          if (!climbed) topAngle = angleSmooth;
          climbed = true;
        }
        if (climbed) {
          // ramp angle = accelerometer angle averaged over the steady part of the climb
          if (angleSmooth > topAngle) topAngle = angleSmooth;
          if (angleSmooth > topAngle - 1.0) { accSum += accTilt; accN++; }
        }
      } else if (levelNow) {
        if (!levelTiming) { levelTiming = true; levelSince = now; }
        if (now - levelSince >= LEVEL_HOLD_MS) {
          // level again before a real climb: it was just a bump, forget it
          inclineSec = 0;
          peak = 0;
          angleMax = 0;
        }
      } else {
        levelTiming = false;   // in-between angle
      }
    }

    // ramp angle on the top line once it has been measured ("C" = over the crest)
    if (climbed && accN >= 10 && now - lastRampLcd > 250) {
      lastRampLcd = now;
      lcd.setCursor(0, 0);
      lcd.print("Ramp "); lcd.print(accSum / accN, 1); lcd.print((char)223);
      lcd.print(crestTiming ? " C    " : "      ");
    }

    delay(5);
  }
}

// =====================================================================
//  360 SPIN (measured with the gyro). Returns the measured angle.
// =====================================================================
float spin360() {
  lcd.clear();
  lcd.print("Spinning");

  float turned = 0.0;
  int speed = SPIN_SPEED;
  unsigned long start = millis();
  lastUs = micros();
  lastGoodMs = millis();

  driveLeft(speed);
  driveRight(-speed);

  while (turned < SPIN_TARGET_DEG - SPIN_STOP_EARLY_DEG && millis() - start < SPIN_TIMEOUT_MS) {
    updateIMU();
    checkStop();
    if ((long)(millis() - lastGoodMs) > 400) break;   // MPU lost: stop spinning
    turned += fabs(yawRate) * dtSec;

    int wanted = (turned < SPIN_SLOWDOWN_AT_DEG) ? SPIN_SPEED : SPIN_FINAL_SPEED;
    if (wanted != speed) {
      speed = wanted;
      driveLeft(speed);
      driveRight(-speed);
    }
    delay(2);
  }
  brake();
  heading = 0;
  headingInt = 0;
  return turned;
}

// =====================================================================
//  AFTER THE SPIN: drive straight forward for FINISH_RUN_MS
// =====================================================================
void driveOn() {
  lcd.clear();
  lcd.print("Driving on");

  heading = 0;
  headingInt = 0;
  lastUs = micros();
  lastGoodMs = millis();
  unsigned long t = millis();

  while (FINISH_RUN_MS == 0 || millis() - t < FINISH_RUN_MS) {
    updateIMU();
    checkStop();
    if ((long)(millis() - lastGoodMs) > 400) fatal("MPU LOST", "Motors stopped");
    driveHeading(1.0);
    delay(5);
  }
  brake();
}

// =====================================================================
//  SETUP
// =====================================================================
void setup() {
  // motors OFF from the very first moment
  digitalWrite(LEFT_EN, LOW);
  digitalWrite(RIGHT_EN, LOW);
  digitalWrite(LEFT_IN_A, LOW);
  digitalWrite(LEFT_IN_B, LOW);
  digitalWrite(RIGHT_IN_A, LOW);
  digitalWrite(RIGHT_IN_B, LOW);
  pinMode(LEFT_EN, OUTPUT);
  pinMode(LEFT_IN_A, OUTPUT);
  pinMode(LEFT_IN_B, OUTPUT);
  pinMode(RIGHT_EN, OUTPUT);
  pinMode(RIGHT_IN_A, OUTPUT);
  pinMode(RIGHT_IN_B, OUTPUT);
  stopMotors();

  lcd.begin(16, 2);
  lcd.print("RAMP CAR");

  // hold LEFT while switching on = motor direction test
  if (readButton() == 4) motorTest();

  Wire.begin();
  Wire.setClock(100000);
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);
#endif

  // is the MPU-6050 there?
  Wire.beginTransmission(MPU_ADDRESS);
  if (Wire.endTransmission() != 0) {
    fatal("MPU NOT FOUND", "Check SDA/SCL/VCC");
  }
  writeMPU(0x6B, 0x00);   // wake the MPU so it can be read while waiting
  delay(100);

  waitForSelect();        // SELECT = start

  // Motors stay OFF until the car has been set down and left still.
  bool ready = false;
  while (!ready) {
    holdStill(START_STILL_MS, "Set car down...", true);
    if (!calibrate()) {                          // moved during calibration -> start over
      lcd.clear();
      lcd.print("Moved! Retrying");
      delay(500);
      continue;
    }
    ready = holdStill(START_CONFIRM_MS, "Starting...", false);  // movement cancels it
  }

  float rampAngle = climbRamp(); // drive, climb, stop at the top, 4 second countdown
  float turned = spin360();      // 360 turn, then stop

  brake();                       // after the spin: motors braked and held, nothing else runs
  lcd.clear();
  lcd.print("Ramp "); lcd.print(rampAngle, 1); lcd.print((char)223);
  lcd.setCursor(0, 1);
  lcd.print("Spun "); lcd.print((int)turned); lcd.print((char)223);
}

// =====================================================================
//  AFTER FINISHING: stay stopped
// =====================================================================
void loop() {
}