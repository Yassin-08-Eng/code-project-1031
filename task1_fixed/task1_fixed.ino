/*
  TASK I (fixed) - line following, 120 cm / 3 s stop, strong turns, 90-degree corners
  WHAT CHANGED vs the version you sent:
   1. The WHITE level of each sensor is now learned at the FIRST button press and
      checked again at GO. If either sensor is not over white at GO the run is cancelled.
      (Before, it was learned at GO: starting with one sensor on black made that sensor
       read inverted for the whole run, which is why the car circled / never found corners.)
   2. One sensor black: gentle turn first (inner wheel stopped), then a real in-place
      spin (inner wheel reverses) if it stays black. A 4WD kit cannot turn a corner
      with one wheel stopped at low duty.
   3. After the sensor sees white again it keeps arcing toward the line only briefly
      (ARC_MS), then goes straight. It no longer arcs for 650 ms and drives off.
   4. 90-degree corner (both black): sensor-based spin (not a fixed 1.85 s). If it
      cannot leave the bar it STOPS (it never keeps spinning).
*/
#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);   // LCD keypad shield

// ---------- TASK I SETTINGS ----------
const float TARGET_CM = 120.0;             // stop after this distance
const unsigned long STOP_MS = 3000UL;      // stop for 3 seconds
const int   COUNTDOWN_S = 3;
const float TRACK_END_CM = 0.0;            // 0 = finish when a button is pressed

// Motor driver pins (ENB is tied to 5V)
const int ENA = A5;     // left motor speed
const int IN1 = A4;     // left direction
const int IN2 = A3;
const int IN3 = A1;     // right motor speed (PWM on IN3, IN4 stays LOW)
const int IN4 = A2;

// IR sensors
const int SENS_LEFT  = 2;    // self-built sensor
const int SENS_RIGHT = 11;   // IR Line Tracking Module

// Wheel encoders
const int ENC_LEFT_PIN  = 3;
const int ENC_RIGHT_PIN = 12;
const bool USE_ENCODERS = true;
const float CM_PER_PULSE = 1.02;

// Fallback distance rule (used if encoders give no pulses)
const bool FORCE_FALLBACK = false;
const float REF_CM_PER_SEC_AT_100 = 35.0;

// ---------- SPEEDS (duty %, -100..100) ----------
const int LEFT_FAST  = 60;     // straight line, left (trim if the car drifts)
const int RIGHT_FAST = 60;     // straight line, right
const int MIN_DUTY   = 40;     // wheels never run below this (prevents stalling)

// Turning: one sensor black, other white
const int TURN_SOFT_OUTER = 52;            // gentle phase: outer wheel, inner wheel stopped
const unsigned long SOFT_TURN_MS = 250;    // gentle phase lasts this long, then spin
const int SPIN_OUTER = 55;                 // spin phase: outer wheel forward
const int SPIN_INNER = 42;                 // spin phase: inner wheel reverse

// After the sensor sees white again
const unsigned long ARC_MS = 200;          // keep arcing toward the line this long
const int CAUTION_PCT = 85;                // % of straight speed just after a turn
const int FIND_PCT    = 90;                // % of straight speed before the line was first seen
const unsigned long STRAIGHT_MS = 500;     // no black for this long = full straight speed

// Lost the line
const unsigned long LOST_MS = 1500;
const int SEARCH_SPEED = 48;
const unsigned long SEARCH_MS = 900;

// 90-degree corner (both sensors black)
const unsigned long JUNCTION_MS = 90;      // both black this long = corner
const unsigned long CREEP_MS = 70;         // roll forward a little first
const unsigned long TURN90_MIN_MS = 250;   // spin at least this long
const unsigned long TURN90_MAX_MS = 1500;  // then give up and stop (no endless spinning)
const unsigned long LAST_SIDE_MS = 2500;
// -1 = always LEFT, +1 = always RIGHT, 0 = straight over it, 2 = AUTO (last side seen, else left)
const int JUNCTION_DIR = -1;

// Level each sensor reads over WHITE (learned at the first button press)
bool whiteL = true;
bool whiteR = true;

int leftDuty = 0;
int rightDuty = 0;
int lastDir = 0;
unsigned long lastDirMs = 0;
int speedPct = 100;

volatile long encL = 0, encR = 0;
volatile int8_t dirL = 1, dirR = 1;
volatile uint8_t prevEL = 0, prevER = 0;

bool fallbackActive = FORCE_FALLBACK || !USE_ENCODERS;
float estDistanceCm = 0.0;
unsigned long lastDistMs = 0;
unsigned long noPulseMs = 0;
long lastTotalPulses = 0;

// Straight-line trim
const int   TRIM_MAX = 12;
const float TRIM_KP = 1.5;
const unsigned long TRIM_WINDOW_MS = 400;
float trim = 0.0;
unsigned long trimT0 = 0;
long trimL0 = 0, trimR0 = 0;
bool trimActive = false;

bool onBlack(int pin, bool whiteLevel) {
  return (digitalRead(pin) == HIGH) != whiteLevel;
}

bool buttonDown() { return analogRead(A0) < 800; }

void waitRelease() {
  while (buttonDown()) { }
  delay(50);
}

void stopCar() {
  leftDuty = 0; rightDuty = 0;
  digitalWrite(ENA, LOW);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void encoderService() {
  uint8_t a = digitalRead(ENC_LEFT_PIN);
  uint8_t b = digitalRead(ENC_RIGHT_PIN);
  if (a && !prevEL) encL += dirL;
  if (b && !prevER) encR += dirR;
  prevEL = a;
  prevER = b;
}
ISR(PCINT0_vect) { encoderService(); }
ISR(PCINT2_vect) { encoderService(); }

void pcEnable(uint8_t pin) {
  *digitalPinToPCICR(pin) |= _BV(digitalPinToPCICRbit(pin));
  *digitalPinToPCMSK(pin) |= _BV(digitalPinToPCMSKbit(pin));
}

void resetDistance() {
  noInterrupts();
  encL = 0; encR = 0;
  interrupts();
  estDistanceCm = 0.0;
  lastTotalPulses = 0;
  noPulseMs = 0;
  lastDistMs = millis();
  fallbackActive = FORCE_FALLBACK || !USE_ENCODERS;
  trim = 0.0;
  trimActive = false;
}

void updateDistance() {
  unsigned long now = millis();
  float dtSec = (now - lastDistMs) / 1000.0;
  lastDistMs = now;
  if (dtSec <= 0.0) return;

  long l, r;
  noInterrupts();
  l = encL; r = encR;
  interrupts();

  long totalPulses = abs(l) + abs(r);
  float avgDuty = (abs(leftDuty) + abs(rightDuty)) / 2.0;

  if (avgDuty > 0.0) {
    estDistanceCm += (avgDuty / 100.0) * REF_CM_PER_SEC_AT_100 * dtSec;
    if (totalPulses == lastTotalPulses) {
      noPulseMs += (unsigned long)(dtSec * 1000.0);
      if (USE_ENCODERS && !FORCE_FALLBACK && noPulseMs >= 2500) fallbackActive = true;
    } else {
      noPulseMs = 0;
      lastTotalPulses = totalPulses;
      if (!FORCE_FALLBACK) fallbackActive = false;
    }
  } else {
    noPulseMs = 0;
  }
}

float distanceCm() {
  updateDistance();
  if (fallbackActive) return estDistanceCm;
  noInterrupts();
  long l = encL, r = encR;
  interrupts();
  if (l != 0 && r != 0) return ((l + r) / 2.0) * CM_PER_PULSE;
  else if (l != 0)      return l * CM_PER_PULSE;
  else                  return r * CM_PER_PULSE;
}

void setDrive(int l, int r) {
  updateDistance();
  if (l != 0) {
    l = l * speedPct / 100;
    if (abs(l) < MIN_DUTY) l = (l > 0) ? MIN_DUTY : -MIN_DUTY;
  }
  if (r != 0) {
    r = r * speedPct / 100;
    if (abs(r) < MIN_DUTY) r = (r > 0) ? MIN_DUTY : -MIN_DUTY;
  }
  leftDuty  = constrain(l, -100, 100);
  rightDuty = constrain(r, -100, 100);
  dirL = (leftDuty >= 0) ? 1 : -1;
  dirR = (rightDuty >= 0) ? 1 : -1;
}

void driveStraight() {
  long l, r;
  noInterrupts();
  l = encL; r = encR;
  interrupts();

  unsigned long now = millis();
  if (!trimActive) {
    trimActive = true; trimT0 = now; trimL0 = l; trimR0 = r;
  } else if (now - trimT0 >= TRIM_WINDOW_MS) {
    long dL = l - trimL0, dR = r - trimR0;
    if (dL > 2 && dR > 2) trim += TRIM_KP * (float)(dL - dR);
    else                  trim *= 0.5;
    trim = constrain(trim, (float)-TRIM_MAX, (float)TRIM_MAX);
    trimT0 = now; trimL0 = l; trimR0 = r;
  }
  setDrive(LEFT_FAST - (int)trim, RIGHT_FAST + (int)trim);
}

void motorTick() {
  unsigned long phase = micros() % 5000UL;
  bool onL = phase < (unsigned long)abs(leftDuty)  * 50UL;
  bool onR = phase < (unsigned long)abs(rightDuty) * 50UL;

  digitalWrite(IN1, leftDuty >= 0 ? HIGH : LOW);
  digitalWrite(IN2, leftDuty >= 0 ? LOW  : HIGH);
  digitalWrite(ENA, onL ? HIGH : LOW);

  if (rightDuty >= 0) {
    digitalWrite(IN4, LOW);
    digitalWrite(IN3, onR ? HIGH : LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, onR ? HIGH : LOW);
  }
}

bool runFor(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    motorTick();
    updateDistance();
    if (buttonDown()) return true;
  }
  return false;
}

// Lost the line: sweep toward the last side, then the other way.
// Returns 0 = found, 1 = button pressed, 2 = gave up.
int searchLine() {
  int dir = (lastDir != 0) ? lastDir : -1;
  speedPct = 100;
  for (int sweep = 0; sweep < 2; sweep++) {
    if (dir < 0) setDrive(-SPIN_INNER, SPIN_OUTER);
    else         setDrive(SPIN_OUTER, -SPIN_INNER);
    unsigned long limit = (sweep == 0) ? SEARCH_MS : SEARCH_MS * 2;
    unsigned long t0 = millis();
    while (millis() - t0 < limit) {
      motorTick();
      updateDistance();
      if (buttonDown()) return 1;
      if (onBlack(SENS_LEFT, whiteL) || onBlack(SENS_RIGHT, whiteR)) {
        lastDir = dir; lastDirMs = millis();
        return 0;
      }
    }
    dir = -dir;
  }
  return 2;
}

// 90-degree corner (both sensors black): creep, then spin until the sensors are
// no longer both on the bar. Returns 0 = turned, 1 = button pressed, 2 = gave up.
int pivot90(int dir) {
  speedPct = 100;
  setDrive(LEFT_FAST, RIGHT_FAST);
  if (runFor(CREEP_MS)) return 1;

  if (dir < 0) setDrive(-SPIN_INNER, SPIN_OUTER);
  else         setDrive(SPIN_OUTER, -SPIN_INNER);

  unsigned long t0 = millis();
  while (millis() - t0 < TURN90_MAX_MS) {
    motorTick();
    updateDistance();
    if (buttonDown()) return 1;
    if (millis() - t0 >= TURN90_MIN_MS) {
      bool L = onBlack(SENS_LEFT, whiteL), R = onBlack(SENS_RIGHT, whiteR);
      if (!(L && R)) { lastDir = dir; lastDirMs = millis(); return 0; }
    }
  }
  lastDir = dir; lastDirMs = millis();
  return 2;
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(SENS_LEFT, INPUT);
  pinMode(SENS_RIGHT, INPUT);
  pinMode(ENC_LEFT_PIN, INPUT_PULLUP);
  pinMode(ENC_RIGHT_PIN, INPUT_PULLUP);
  stopCar();
  lcd.begin(16, 2);

  prevEL = digitalRead(ENC_LEFT_PIN);
  prevER = digitalRead(ENC_RIGHT_PIN);
  if (USE_ENCODERS) {
    pcEnable(ENC_LEFT_PIN);
    pcEnable(ENC_RIGHT_PIN);
  }
}

void loop() {
  // ---- Idle: put BOTH sensors over WHITE, then press a button ----
  lcd.clear();
  lcd.print("Both on WHITE");
  unsigned long lastShow = 0;
  while (!buttonDown()) {
    if (millis() - lastShow >= 150) {
      lastShow = millis();
      lcd.setCursor(0, 1);
      lcd.print("L:");
      lcd.print(digitalRead(SENS_LEFT));
      lcd.print(" R:");
      lcd.print(digitalRead(SENS_RIGHT));
      lcd.print("      ");
    }
  }
  waitRelease();

  // ---- Learn the white level NOW (car is still on white) ----
  whiteL = (digitalRead(SENS_LEFT)  == HIGH);
  whiteR = (digitalRead(SENS_RIGHT) == HIGH);
  lcd.clear();
  lcd.print("White: L");
  lcd.print(whiteL);
  lcd.print(" R");
  lcd.print(whiteR);
  delay(800);

  // ---- Countdown (decoded sensor colours are shown so you can verify) ----
  for (int n = COUNTDOWN_S; n >= 1; n--) {
    lcd.clear();
    lcd.print("Starting in ");
    lcd.print(n);
    unsigned long t0 = millis();
    while (millis() - t0 < 1000) {
      lcd.setCursor(0, 1);
      lcd.print(onBlack(SENS_LEFT,  whiteL) ? "L:BLK " : "L:wht ");
      lcd.print(onBlack(SENS_RIGHT, whiteR) ? "R:BLK " : "R:wht ");
      if (buttonDown()) { waitRelease(); return; }
      delay(100);
    }
  }

  // ---- Both sensors must still be on WHITE at GO ----
  if (onBlack(SENS_LEFT, whiteL) || onBlack(SENS_RIGHT, whiteR)) {
    lcd.clear();
    lcd.print("Start on WHITE!");
    lcd.setCursor(0, 1);
    lcd.print("Cancelled");
    delay(1800);
    return;
  }
  lcd.clear();
  lcd.print("GO!");
  delay(300);
  lcd.clear();

  unsigned long start = millis();
  unsigned long lastLcd = 0;
  unsigned long e = 0;
  int state = 0;               // -1 left black, +1 right black, 2 both black, 0 both white
  int lastState = 0;
  unsigned long stateSince = millis();
  lastDir = 0;
  lastDirMs = millis();
  bool seenLine = false;
  bool lostGaveUp = false;
  bool stopDone = false;
  bool autoDone = false;
  bool cornerLockout = false;
  unsigned long lastBlackMs = 0;
  speedPct = 100;
  resetDistance();

  while (!buttonDown()) {
    // ---- Timed stop with countdown ----
    if (!stopDone && distanceCm() >= TARGET_CM) {
      stopCar();
      unsigned long s0 = millis();
      bool aborted = false;
      while (millis() - s0 < STOP_MS) {
        if (buttonDown()) { aborted = true; break; }
        unsigned long te = millis() - start;
        lcd.setCursor(0, 0);
        lcd.print("T:");
        lcd.print(te / 1000.0, 1);
        lcd.print("s D:");
        lcd.print((long)distanceCm());
        lcd.print("cm   ");
        lcd.setCursor(0, 1);
        lcd.print("STOP! go in ");
        lcd.print((STOP_MS - (millis() - s0) + 999) / 1000);
        lcd.print("s ");
        delay(100);
      }
      if (aborted) break;
      stopDone = true;
      lastBlackMs = millis();
      stateSince = millis();
      lastState = 99;
      lastDistMs = millis();
      lcd.clear();
      continue;
    }
    if (stopDone && TRACK_END_CM > 0 && distanceCm() >= TRACK_END_CM) { autoDone = true; break; }

    bool L = onBlack(SENS_LEFT,  whiteL);
    bool R = onBlack(SENS_RIGHT, whiteR);
    bool straight = false;

    state = (L && R) ? 2 : (L ? -1 : (R ? 1 : 0));
    if (state != lastState) { lastState = state; stateSince = millis(); }
    unsigned long held = millis() - stateSince;
    if (state != 2) cornerLockout = false;

    if (state != 0) { seenLine = true; lastBlackMs = millis(); }
    bool cruising = seenLine && state == 0 && (millis() - lastBlackMs > STRAIGHT_MS);

    if (state == -1 || state == 1) {
      // One sensor BLACK, other WHITE -> turn toward the black side.
      // Gentle first (inner wheel stopped), then a real spin (inner wheel reverses).
      lastDir = state;
      lastDirMs = millis();
      speedPct = 100;
      bool soft = held < SOFT_TURN_MS;
      int inner = soft ? 0 : -SPIN_INNER;
      int outer = soft ? TURN_SOFT_OUTER : SPIN_OUTER;
      if (state < 0) setDrive(inner, outer);    // black on the left -> turn left
      else           setDrive(outer, inner);    // black on the right -> turn right
    } else if (state == 2) {
      // Both BLACK: 90-degree corner
      speedPct = CAUTION_PCT;
      if (held < JUNCTION_MS || JUNCTION_DIR == 0) {
        setDrive(LEFT_FAST, RIGHT_FAST);
      } else {
        int jd = JUNCTION_DIR;
        if (jd == 2) jd = (millis() - lastDirMs < LAST_SIDE_MS && lastDir != 0) ? lastDir : -1;
        if (!cornerLockout) {
          int pr = pivot90(jd);
          if (pr == 1) break;                   // button pressed
          if (pr == 2) cornerLockout = true;    // could not leave the bar: stop, don't spin
          lastBlackMs = millis();
          lastState = 99;
        } else {
          setDrive(0, 0);                       // stopped until a sensor sees white
        }
      }
    } else if (!seenLine) {
      speedPct = FIND_PCT;
      driveStraight();
      straight = true;
    } else if (millis() - lastBlackMs > LOST_MS) {
      int r = searchLine();
      if (r == 1) break;
      if (r == 2) { lostGaveUp = true; break; }
      lastBlackMs = millis();
      lastState = 99;
    } else if (cruising) {
      speedPct = 100;
      driveStraight();
      straight = true;
    } else {
      // Line just left the sensors: keep arcing toward it briefly, then straight (slower)
      speedPct = CAUTION_PCT;
      if (millis() - lastBlackMs < ARC_MS && lastDir < 0)      setDrive(0, LEFT_FAST);
      else if (millis() - lastBlackMs < ARC_MS && lastDir > 0) setDrive(LEFT_FAST, 0);
      else                                                     setDrive(LEFT_FAST, RIGHT_FAST);
    }

    if (!straight) trimActive = false;
    motorTick();

    e = millis() - start;
    if (e - lastLcd >= 300) {
      lastLcd = e;
      lcd.setCursor(0, 0);
      lcd.print("T:");
      lcd.print(e / 1000.0, 1);
      lcd.print("s D:");
      lcd.print((long)distanceCm());
      lcd.print("cm  ");
      lcd.setCursor(15, 0);
      lcd.print(!seenLine ? 'F' : (state == 2 ? 'J' : (state != 0 ? 'T' : (cruising ? 'S' : 'C'))));
      lcd.setCursor(0, 1);
      lcd.print(L ? "L:BLK " : "L:wht ");
      lcd.print(R ? "R:BLK " : "R:wht ");
      lcd.print(fallbackActive ? "E" : "C");
    }
  }

  stopCar();
  e = millis() - start;
  float finalD = distanceCm();
  waitRelease();
  lcd.clear();
  lcd.print(lostGaveUp ? "LOST " : (autoDone ? "DONE " : "Time: "));
  lcd.print(e / 1000.0, 1);
  lcd.print(" s");
  lcd.setCursor(0, 1);
  lcd.print("Dist: ");
  lcd.print((long)finalD);
  lcd.print(" cm ");
  lcd.print(fallbackActive ? "EST" : "ENC");

  while (!buttonDown()) { }
  waitRelease();
}
