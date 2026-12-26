/*
  TASK I COMBINED (SKETCH7 + timed stop + start countdown + 90-degree corner)
  PINS: ENA=D3 IN1=D2 IN2=A3 ENB=D11 IN3=A1 IN4=A2 | left sensor D12, right sensor D13 | encoders A4 (left), A5 (right)
  - Car does NOT move at power-on. Press a shield button -> 3-2-1 countdown -> GO.
  - Both sensors white = forward; a sensor on black = turn toward it, slower in turns.
  - After X0 cm (group number x 10) it stops for 2 s (odd group) / 3 s (even group)
    with a countdown on the LCD, then continues.
  - 90-degree corner: both sensors black -> turn toward the side that saw black last.
  - LCD shows time and distance. Press a shield button during the run to finish.
*/
#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);   // LCD keypad shield

// ---------- TASK I SETTINGS ----------
const int   GROUP_NUMBER = 12;                             // <-- PUT YOUR GROUP NUMBER
const float RAMP_OFFSET_CM = 0;                           // distance of the ramp, if the X0 cm is counted after it
const float TARGET_CM = GROUP_NUMBER * 10.0 + RAMP_OFFSET_CM;   // group 3 -> 30 cm, group 20 -> 200 cm
const unsigned long STOP_MS = (GROUP_NUMBER % 2 == 0) ? 3000UL : 2000UL;  // even 3 s, odd 2 s
const int   COUNTDOWN_S = 3;                              // start countdown length
const float TRACK_END_CM = 0;                             // finish automatically at this distance (0 = only when you press a button)

// Motor driver pins (remove the ENB jumper: ENB is wired to D11 now)
const int ENA = 3;      // D3  left motor speed
const int IN1 = 2;      // D2  left direction
const int IN2 = A3;
const int ENB = 11;     // D11 right motor speed
const int IN3 = A1;     // right direction
const int IN4 = A2;

// IR sensors
const int SENS_LEFT  = 12;    // D12
const int SENS_RIGHT = 13;    // D13

// Wheel encoders (A4 and A5 are on the pin-change interrupt group PCINT1)
const int ENC_LEFT_PIN  = A4;
const int ENC_RIGHT_PIN = A5;
const bool USE_ENCODERS = true;   // set to false to switch the encoder interrupts off completely (distance shows 0)
// Distance travelled per encoder pulse (cm). 1.02 is for the standard 65 mm kit wheel
// with a 20-slot disc. If the distance on the LCD is off, scale this value:
// new = old x (real distance / distance shown).
const float CM_PER_PULSE = 1.02;

// Speeds (-100..100 %, negative = reverse). Lower the SLOW values to turn harder.
const int LEFT_FAST  = 50;   // raised: 30-50% is too weak for a 4WD kit to move/turn
const int RIGHT_FAST = 50;   // trim these two if the car drifts on a straight
const int LEFT_SLOW  = -70;  // left wheel while correcting left (negative = reverse). Stronger than the right: left turns were too weak
const int RIGHT_SLOW = -70;  // right wheel while correcting right
const int RIGHT_TURN = 65;   // right wheel speed while turning LEFT
const int LEFT_TURN  = 80;   // left wheel speed while turning RIGHT
// Slight bends: the first MILD_MS of a correction is gentle (inner wheel at MILD_INNER),
// then it switches to the strong correction above. Set MILD_MS = 0 to turn this off.
const unsigned long MILD_MS = 0;       // off by default: turn toward the black side straight away
const int MILD_INNER = 20;
// Slow down when the line is not straight ahead anymore (a sensor sees it, or it was seen
// a moment ago), and creep slowly while looking for the line at the start.
const int TURN_PCT = 50;                   // % of speed while turning toward a sensor that sees the line (slower, more controlled turn)
const int MIN_DUTY = 30;                   // wheels never get less than this (%) when running, so a slow turn can't stall the motors
const int CAUTION_PCT = 75;                // % of normal forward speed while not on a straight line
const int FIND_PCT = 85;                   // % of normal speed while looking for the line
const unsigned long STRAIGHT_MS = 400;     // no sensor on the line for this long = straight again, speed back up
// Lost the line (no sensor on it for LOST_MS): sweep back toward the side where it was last
// seen, then the other way, then give up and stop. On a long straight line this can trigger
// by mistake - if so, raise LOST_MS; the car just re-finds the line and carries on.
const unsigned long LOST_MS = 1500;
const int SEARCH_SPEED = 55;               // spin speed while searching (slow, so the sensors don't skip over the line)
const unsigned long SEARCH_MS = 800;       // first sweep (toward the last-seen side); the second sweep is twice as long
const int PIVOT_SPEED = 65;  // spin-in-place speed (sharp corners / 90-degree turns)
const int ARC_SLOW = 58;     // gentle arc toward the last side the line was seen (curves/circles)

// Timing (ms) - tune on the track
const unsigned long SHARP_MS = 400;        // one sensor black this long = sharp corner -> spin in place
const unsigned long JUNCTION_MS = 150;     // both sensors black this long = 90-degree bar / junction
const unsigned long CREEP_MS = 120;        // drive forward before a 90-degree turn
const unsigned long TURN90_MIN_MS = 250;   // spin at least this long (to leave the old line)
const unsigned long TURN90_MAX_MS = 1500;  // give up spinning after this long

// Both sensors black (90-degree corner):
//   -1 = always turn left, +1 = always turn right, 0 = drive straight over it,
//    2 = AUTO: turn toward the side a sensor saw black last (recommended).
// If AUTO does not know the side, or the turn does not find the line, the car STOPS
// (it never keeps spinning) and moves again as soon as one sensor sees white.
const int JUNCTION_DIR = 2;
const unsigned long LAST_SIDE_MS = 600;    // AUTO only trusts a side seen this recently

// Level each sensor reads over WHITE (learned at start)
bool whiteL = true;
bool whiteR = true;

// Current wheel duties (signed %) and the side the line was last seen on
int leftDuty = 0;
int rightDuty = 0;
int lastDir = 0;             // -1 = line last seen on the left, +1 = on the right
unsigned long lastDirMs = 0; // when lastDir was last updated
int speedPct = 100;          // scales forward speeds (slow-down mode)

// Encoder counters (interrupt driven). Single-channel encoders can't tell
// direction, so pulses are counted with the sign of the motor command.
volatile long encL = 0, encR = 0;
volatile int8_t dirL = 1, dirR = 1;
volatile uint8_t prevEL = 0, prevER = 0;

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
  digitalWrite(ENB, LOW);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

// ---- Encoders (pin-change interrupts) ----
void encoderService() {
  uint8_t a = digitalRead(ENC_LEFT_PIN);
  uint8_t b = digitalRead(ENC_RIGHT_PIN);
  if (a && !prevEL) encL += dirL;
  if (b && !prevER) encR += dirR;
  prevEL = a;
  prevER = b;
}
ISR(PCINT1_vect) { encoderService(); }   // A0-A5 (only A4 and A5 are enabled)

void pcEnable(uint8_t pin) {
  *digitalPinToPCICR(pin) |= _BV(digitalPinToPCICRbit(pin));
  *digitalPinToPCMSK(pin) |= _BV(digitalPinToPCMSKbit(pin));
}

void resetEncoders() {
  noInterrupts();
  encL = 0; encR = 0;
  interrupts();
}

float distanceCm() {
  noInterrupts();
  long l = encL, r = encR;
  interrupts();
  return ((l + r) / 2.0) * CM_PER_PULSE;   // average of both wheels
}

// ---- Straight-line trim: keeps both wheels turning at the same rate ----
const int   TRIM_MAX = 12;                 // max speed correction (%)
const float TRIM_KP = 1.5;                 // % correction per pulse of difference
const unsigned long TRIM_WINDOW_MS = 400;  // compare the wheels over this long
float trim = 0;                            // + = left wheel was faster -> slow left / speed up right
unsigned long trimT0 = 0;
long trimL0 = 0, trimR0 = 0;
bool trimActive = false;

// ---- Drive ----
void setDrive(int l, int r) {
  // speeds are scaled by speedPct (forward and reverse), but never below MIN_DUTY
  l = l * speedPct / 100;
  r = r * speedPct / 100;
  if (l != 0 && abs(l) < MIN_DUTY) l = (l > 0) ? MIN_DUTY : -MIN_DUTY;
  if (r != 0 && abs(r) < MIN_DUTY) r = (r > 0) ? MIN_DUTY : -MIN_DUTY;
  leftDuty = l; rightDuty = r;
  dirL = (l >= 0) ? 1 : -1;
  dirR = (r >= 0) ? 1 : -1;
}

void driveStraight() {
  long l, r;
  noInterrupts(); l = encL; r = encR; interrupts();
  unsigned long now = millis();
  if (!trimActive) {
    trimActive = true; trimT0 = now; trimL0 = l; trimR0 = r;
  } else if (now - trimT0 >= TRIM_WINDOW_MS) {
    long dL = l - trimL0, dR = r - trimR0;
    if (dL > 2 && dR > 2) trim += TRIM_KP * (float)(dL - dR);   // both encoders alive
    else                  trim *= 0.5;                          // encoder missing: fade the trim out
    if (trim >  TRIM_MAX) trim =  TRIM_MAX;
    if (trim < -TRIM_MAX) trim = -TRIM_MAX;
    trimT0 = now; trimL0 = l; trimR0 = r;
  }
  setDrive(LEFT_FAST - (int)trim, RIGHT_FAST + (int)trim);
}

// Software PWM, 5 ms period. Negative duty = wheel runs in reverse.
// Call as often as possible.
void motorTick() {
  unsigned long phase = micros() % 5000UL;
  bool onL = phase < (unsigned long)abs(leftDuty)  * 50UL;
  bool onR = phase < (unsigned long)abs(rightDuty) * 50UL;

  digitalWrite(IN1, leftDuty >= 0 ? HIGH : LOW);
  digitalWrite(IN2, leftDuty >= 0 ? LOW  : HIGH);
  digitalWrite(ENA, onL ? HIGH : LOW);

  digitalWrite(IN3, rightDuty >= 0 ? HIGH : LOW);
  digitalWrite(IN4, rightDuty >= 0 ? LOW  : HIGH);
  digitalWrite(ENB, onR ? HIGH : LOW);
}

// Keep the motors running for ms. Returns true if a button was pressed.
bool runFor(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    motorTick();
    if (buttonDown()) return true;
  }
  return false;
}

// ---- Lost the line: sweep toward where it was last seen, then the other way ----
// Returns 0 = line found, 1 = button pressed, 2 = gave up.
int searchLine() {
  int dir = (lastDir != 0) ? lastDir : -1;     // -1 = left, +1 = right
  speedPct = 100;
  for (int sweep = 0; sweep < 2; sweep++) {
    if (dir < 0) setDrive(-SEARCH_SPEED,  SEARCH_SPEED);
    else         setDrive( SEARCH_SPEED, -SEARCH_SPEED);
    unsigned long limit = (sweep == 0) ? SEARCH_MS : SEARCH_MS * 2;
    unsigned long t0 = millis();
    while (millis() - t0 < limit) {
      motorTick();
      if (buttonDown()) return 1;
      if (onBlack(SENS_LEFT, whiteL) || onBlack(SENS_RIGHT, whiteR)) {
        lastDir = dir;
        return 0;
      }
    }
    dir = -dir;                                // not found: sweep the other way
  }
  return 2;
}

// ---- 90-degree turn: creep forward, spin in place, stop once the sensors are no longer
// both on the bar. dir: -1 = left, +1 = right.
// Returns 0 = turned, 1 = button pressed, 2 = gave up (never left the bar). ----
int pivot90(int dir) {
  speedPct = 100;
  setDrive(LEFT_FAST, RIGHT_FAST);
  if (runFor(CREEP_MS)) return 1;

  if (dir < 0) setDrive(-PIVOT_SPEED,  PIVOT_SPEED);
  else         setDrive( PIVOT_SPEED, -PIVOT_SPEED);

  unsigned long t0 = millis();
  while (millis() - t0 < TURN90_MAX_MS) {
    motorTick();
    if (buttonDown()) return 1;
    bool L = onBlack(SENS_LEFT, whiteL), R = onBlack(SENS_RIGHT, whiteR);
    if (millis() - t0 >= TURN90_MIN_MS && !(L && R)) {   // left the bar
      lastDir = dir; lastDirMs = millis();
      return 0;
    }
  }
  lastDir = dir; lastDirMs = millis();
  return 2;
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(SENS_LEFT, INPUT);
  pinMode(SENS_RIGHT, INPUT);
  pinMode(ENC_LEFT_PIN, INPUT_PULLUP);    // pull-up: a floating pin would trigger endless interrupts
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
  // ---- Idle screen: raw sensor values for testing ----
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

  // ---- Start countdown (the car stays still). Press a button to cancel. ----
  for (int n = COUNTDOWN_S; n >= 1; n--) {
    lcd.clear();
    lcd.print("Starting in ");
    lcd.print(n);
    unsigned long t0 = millis();
    while (millis() - t0 < 1000) {
      lcd.setCursor(0, 1);
      lcd.print("L:");
      lcd.print(digitalRead(SENS_LEFT));
      lcd.print(" R:");
      lcd.print(digitalRead(SENS_RIGHT));
      lcd.print("      ");
      if (buttonDown()) { waitRelease(); return; }   // cancelled -> back to idle screen
      delay(100);
    }
  }

  // ---- Learn the white level of each sensor (both must be over WHITE now) ----
  whiteL = (digitalRead(SENS_LEFT)  == HIGH);
  whiteR = (digitalRead(SENS_RIGHT) == HIGH);
  lcd.clear();
  lcd.print("GO!");
  lcd.setCursor(0, 1);
  lcd.print("White: L");
  lcd.print(whiteL);
  lcd.print(" R");
  lcd.print(whiteR);
  delay(400);

  lcd.clear();

  unsigned long start = millis();
  unsigned long lastLcd = 0;
  unsigned long e = 0;
  int state = 0;               // -1 left black, +1 right black, 2 both black, 0 both white
  int lastState = 0;
  unsigned long stateSince = millis();
  lastDir = 0;
  bool seenLine = false;               // becomes true the first time a sensor sees the line
  bool lostGaveUp = false;             // true if the search failed and the car stopped
  bool stopDone = false;               // the timed stop has happened
  bool autoDone = false;               // finished by TRACK_END_CM
  bool cornerLockout = false;          // a corner turn failed: stay stopped until a sensor sees white
  unsigned long lastBlackMs = 0;       // when a sensor last saw the line
  speedPct = 100;
  resetEncoders();

  // ---- Follow the line until a button is pressed ----
  while (!buttonDown()) {
    // ---- Timed stop after X0 cm, with a countdown on the LCD ----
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
      lastBlackMs = millis();      // do not count the stop as "lost the line"
      stateSince = millis();
      lastState = 99;
      lcd.clear();
      continue;
    }
    if (stopDone && TRACK_END_CM > 0 && distanceCm() >= TRACK_END_CM) { autoDone = true; break; }

    bool L = onBlack(SENS_LEFT,  whiteL);
    bool R = onBlack(SENS_RIGHT, whiteR);

    bool straight = false;     // set when this pass drives straight (for the wheel trim)
    state = (L && R) ? 2 : (L ? -1 : (R ? 1 : 0));
    if (state != lastState) { lastState = state; stateSince = millis(); }
    unsigned long held = millis() - stateSince;

    if (state != 2) cornerLockout = false;
    if (state != 0) { seenLine = true; lastBlackMs = millis(); }
    bool cruising = seenLine && state == 0 && (millis() - lastBlackMs > STRAIGHT_MS);

    if (state == -1 || state == 1) {
      // One sensor black, the other white = line is off to that side: turn toward the
      // black side right away, at a slower speed (TURN_PCT)
      lastDir = state;
      lastDirMs = millis();
      speedPct = TURN_PCT;
      int slow, fast;
      if (held > SHARP_MS) {            // sharp corner: spin in place
        speedPct = 100;
        slow = -PIVOT_SPEED;
        fast =  PIVOT_SPEED;
      } else if (held < MILD_MS) {      // just touched the line: gentle correction
        slow = MILD_INNER;
        fast = (state < 0) ? RIGHT_FAST : LEFT_FAST;
      } else {                          // still on it: strong correction
        slow = (state < 0) ? LEFT_SLOW  : RIGHT_SLOW;
        fast = (state < 0) ? RIGHT_TURN : LEFT_TURN;
      }
      if (state < 0) setDrive(slow, fast);   // line toward the left: steer left
      else           setDrive(fast, slow);   // line toward the right: steer right
    } else if (state == 2) {  // both black: 90-degree corner / bar
      speedPct = CAUTION_PCT;
      if (held < JUNCTION_MS) {
        setDrive(LEFT_FAST, RIGHT_FAST);                 // still rolling onto the bar
      } else if (JUNCTION_DIR == 0) {
        setDrive(LEFT_FAST, RIGHT_FAST);                 // drive straight over it
      } else {
        int jd = JUNCTION_DIR;
        if (jd == 2) jd = (millis() - lastDirMs < LAST_SIDE_MS) ? lastDir : 0;   // AUTO
        if (jd != 0 && !cornerLockout) {
          int pr = pivot90(jd);
          if (pr == 1) break;                            // button pressed
          if (pr == 2) cornerLockout = true;             // never left the bar: stop, don't spin
          lastState = 99;                                // restart the state timer
          lastBlackMs = millis();
        } else {
          setDrive(0, 0);                                // direction unknown / turn failed: STOP
        }
      }
    } else if (!seenLine) {   // FIND: line not found yet -> creep forward slowly until a sensor sees it
      speedPct = FIND_PCT;
      driveStraight(); straight = true;
    } else if (millis() - lastBlackMs > LOST_MS) {   // LOST: sweep back toward where the line was last seen
      int r = searchLine();
      if (r == 1) break;                  // button pressed
      if (r == 2) { lostGaveUp = true; break; }
      lastBlackMs = millis();             // found it again
      lastState = 99;
    } else if (cruising) {    // straight line, centered for a while -> full speed
      speedPct = 100;
      driveStraight(); straight = true;
    } else {                  // line just left the sensors: stay slow and arc toward where it went
      speedPct = CAUTION_PCT;
      if      (lastDir < 0) setDrive(ARC_SLOW, RIGHT_FAST);
      else if (lastDir > 0) setDrive(LEFT_FAST, ARC_SLOW);
      else                  setDrive(LEFT_FAST, RIGHT_FAST);
    }

    if (!straight) trimActive = false;   // trim only compares wheels over uninterrupted straights
    motorTick();

    // display every 300 ms (LCD writes briefly stall the PWM)
    e = millis() - start;
    if (e - lastLcd >= 300) {
      lastLcd = e;
      lcd.setCursor(0, 0);
      lcd.print("T:");
      lcd.print(e / 1000.0, 1);
      lcd.print("s D:");
      lcd.print((long)distanceCm());
      lcd.print("cm  ");
      lcd.setCursor(0, 1);
      lcd.print(L ? "L:BLK " : "L:wht ");
      lcd.print(R ? "R:BLK " : "R:wht ");
      lcd.setCursor(15, 1);
      lcd.print(!seenLine ? 'F' : (state == 2 ? 'J' : (cruising ? 'S' : 'C')));  // F finding, J corner, S straight, C caution
    }
  }

  // ---- Finished ----
  stopCar();
  e = millis() - start;
  waitRelease();
  lcd.clear();
  lcd.print(lostGaveUp ? "LOST " : (autoDone ? "DONE " : "Time: "));
  lcd.print(e / 1000.0, 1);
  lcd.print(" s");
  lcd.setCursor(0, 1);
  lcd.print("Dist: ");
  lcd.print((long)distanceCm());
  lcd.print(" cm");

  while (!buttonDown()) { }
  waitRelease();
}