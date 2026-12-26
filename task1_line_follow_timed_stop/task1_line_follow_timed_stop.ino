/*
  TASK I (v2) - Line following with timed stop & LCD display
  - Two line sensors (left, right). Both WHITE = straight. One sees BLACK = turn toward it.
  - Turns get sharper the longer the sensor keeps seeing black (soft -> pivot).
  - Slow speeds using software PWM on the IN pins (your A1-A5 pins have no hardware PWM).
  - 3-2-1 start countdown (also shows the live sensor readings so you can test them),
    distance-to-stop display, and a countdown during the timed stop.
  Pins marked ASSUMED must be changed to match YOUR wiring.
*/
#include <LiquidCrystal.h>

// ---------- Motor driver (L298N) : GIVEN ----------
const int ENA = A5;
const int IN1 = A4;   // left side
const int IN2 = A3;   // left side
const int IN3 = A1;   // right side
const int IN4 = A2;   // right side
const int ENB = -1;   // ASSUMED: -1 = ENB jumper left on. Else put the pin number.

// ---------- ASSUMED pins ----------
const int IR_L = 10, IR_R = 11;              // line sensors (digital outputs)
const int ENC_L = 2, ENC_R = 3;              // encoder signals (interrupt pins)
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);         // RS, EN, D4, D5, D6, D7 (parallel LCD)

// ---------- Task settings ----------
const int   GROUP_NUMBER = 3;                              // <-- YOUR group number
const float TARGET_CM = GROUP_NUMBER * 10.0;               // group 3 -> 30 cm
const unsigned long STOP_MS = (GROUP_NUMBER % 2 == 0) ? 3000UL : 2000UL;
const float TRACK_END_CM = 0;   // total distance where the run ends. 0 = never ends

// ---------- Speed (0-255). Increase if the car stalls, decrease to go slower ----------
const int SPEED_FWD  = 120;     // both sensors white
const int SPEED_TURN = 100;     // any turn (slower)
const unsigned long SOFT_TURN_MS = 250;   // after this long on black, turn becomes a pivot
const unsigned long START_COUNTDOWN_S = 3;

// ---------- 90 degree corner (both sensors black) ----------
const int  CORNER_DIR = 0;                        // 0 = use the side that saw black last, -1 = always left, +1 = always right
const unsigned long CORNER_PAUSE_MS = 150;        // short stop before turning
const unsigned long CORNER_MIN_PIVOT_MS = 200;    // pivot at least this long (ignores false white)
const unsigned long CORNER_MAX_PIVOT_MS = 1500;   // give up and stop after this long (prevents spinning)
const unsigned long LAST_SIDE_VALID_MS = 500;     // "last side" only counts if seen this recently

// ---------- Calibrate ----------
const bool  BLACK_IS_HIGH = true;     // flip if the LCD shows the wrong colour during countdown
const float PULSES_PER_REV = 20.0;
const float WHEEL_DIAM_CM = 6.5;
const unsigned long PWM_PERIOD_US = 5000;   // software PWM period (200 Hz)

volatile unsigned long pulsesL = 0, pulsesR = 0;
void isrL() { pulsesL++; }
void isrR() { pulsesR++; }

enum State { COUNTDOWN, RUN1, STOPPED, RUN2, FINISHED };
State state = COUNTDOWN;

unsigned long countdownStartMs, startMs, stopStartMs, finishMs, lastLcdMs, turnStartMs;
int lastDir = 0;       // -1 black last seen on the left, +1 on the right
int turnSide = 0;      // current turn direction, 0 = not turning
unsigned long lastDirMs = 0;
bool cornerActive = false, cornerLockout = false;
int cornerSide = 0;
unsigned long cornerStartMs = 0;
float finalCm = 0;

// ---------- Motors (software PWM on the IN pins, EN kept HIGH) ----------
int lDir = 0, rDir = 0, lSpd = 0, rSpd = 0;

void drive(int l, int r) {          // signed speeds: + forward, - backward, 0 stop
  lDir = (l > 0) - (l < 0);  lSpd = abs(l);
  rDir = (r > 0) - (r < 0);  rSpd = abs(r);
}
void updateMotors() {               // call as often as possible
  unsigned long ph = (micros() % PWM_PERIOD_US) * 255UL / PWM_PERIOD_US;
  bool onL = ph < (unsigned long)lSpd;
  bool onR = ph < (unsigned long)rSpd;
  digitalWrite(IN1, lDir > 0 && onL);  digitalWrite(IN2, lDir < 0 && onL);
  digitalWrite(IN3, rDir > 0 && onR);  digitalWrite(IN4, rDir < 0 && onR);
}

bool isBlack(int pin) { return digitalRead(pin) == (BLACK_IS_HIGH ? HIGH : LOW); }

float distanceCm() {
  noInterrupts();
  unsigned long a = pulsesL, b = pulsesR;
  interrupts();
  return ((a + b) / 2.0) / PULSES_PER_REV * PI * WHEEL_DIAM_CM;
}

// ---------- Line following ----------
void turnToward(int side) {
  if (side != turnSide) { turnSide = side; turnStartMs = millis(); }
  lastDir = side;
  lastDirMs = millis();
  bool soft = (millis() - turnStartMs) < SOFT_TURN_MS;
  int inner = soft ? 0 : -SPEED_TURN;      // soft: inner wheels stop; then pivot
  int outer = SPEED_TURN;
  if (side < 0) drive(inner, outer);       // black on left -> turn left
  else          drive(outer, inner);       // black on right -> turn right
}

void followLine() {
  bool l = isBlack(IR_L), r = isBlack(IR_R);
  if (!(l && r)) cornerLockout = false;           // lockout ends once one sensor sees white

  // --- 90 degree corner in progress: pause, then pivot, then hand back ---
  if (cornerActive) {
    unsigned long t = millis() - cornerStartMs;
    if (t < CORNER_PAUSE_MS) { drive(0, 0); return; }
    unsigned long p = t - CORNER_PAUSE_MS;                 // time spent pivoting
    bool lineFound = (p > CORNER_MIN_PIVOT_MS) && !l && !r; // both white = line is between the sensors
    if (lineFound) { cornerActive = false; turnSide = 0; return; }
    if (p > CORNER_MAX_PIVOT_MS) {                          // never found the line: stop, do not spin
      cornerActive = false; cornerLockout = true; drive(0, 0); return;
    }
    if (cornerSide < 0) drive(-SPEED_TURN, SPEED_TURN);     // pivot left
    else                drive(SPEED_TURN, -SPEED_TURN);     // pivot right
    return;
  }

  if (!l && !r)      { drive(SPEED_FWD, SPEED_FWD); turnSide = 0; }   // both white: straight
  else if (l && !r)  { turnToward(-1); }
  else if (r && !l)  { turnToward(1); }
  else {                                                              // both black: 90 degree corner
    int side = CORNER_DIR;
    if (side == 0 && lastDir != 0 && (millis() - lastDirMs) < LAST_SIDE_VALID_MS) side = lastDir;
    if (side != 0 && !cornerLockout) {
      cornerActive = true; cornerSide = side; cornerStartMs = millis();
      drive(0, 0);
    } else {
      drive(0, 0); turnSide = 0;                          // unknown direction or failed turn: STOP
    }
  }
}

// ---------- LCD ----------
void printRow(int row, const char *s) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", s);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

void showLcd() {
  char a[24], b[24];
  unsigned long t = (state == FINISHED) ? finishMs - startMs : millis() - startMs;
  int d = (int)((state == FINISHED) ? finalCm : distanceCm());
  snprintf(a, sizeof(a), "T:%lu.%lus D:%dcm", t / 1000, (t % 1000) / 100, d);

  switch (state) {
    case COUNTDOWN: {
      long left = START_COUNTDOWN_S - (millis() - countdownStartMs) / 1000;
      snprintf(a, sizeof(a), "Starting in %ld", left);
      snprintf(b, sizeof(b), "L:%c R:%c", isBlack(IR_L) ? 'B' : 'W', isBlack(IR_R) ? 'B' : 'W');
      break; }
    case RUN1: {
      int rem = (int)(TARGET_CM - distanceCm()); if (rem < 0) rem = 0;
      if (cornerActive) snprintf(b, sizeof(b), "Corner turn");
      else              snprintf(b, sizeof(b), "Stop in %dcm", rem);
      break; }
    case STOPPED: {
      long rem = (long)STOP_MS - (long)(millis() - stopStartMs); if (rem < 0) rem = 0;
      snprintf(b, sizeof(b), "STOP! go in %lus", (rem + 999) / 1000);
      break; }
    case RUN2:     snprintf(b, sizeof(b), cornerActive ? "Corner turn" : "Continuing..."); break;
    default:       snprintf(b, sizeof(b), "DONE"); break;
  }
  printRow(0, a);
  printRow(1, b);
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  digitalWrite(ENA, HIGH);                       // must be HIGH or that side never turns
  if (ENB >= 0) { pinMode(ENB, OUTPUT); digitalWrite(ENB, HIGH); }
  pinMode(IR_L, INPUT); pinMode(IR_R, INPUT);
  pinMode(ENC_L, INPUT); pinMode(ENC_R, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, RISING);
  Serial.begin(9600);
  lcd.begin(16, 2);
  drive(0, 0);
  countdownStartMs = millis();
}

void loop() {
  updateMotors();

  switch (state) {
    case COUNTDOWN:
      drive(0, 0);
      if (millis() - countdownStartMs >= START_COUNTDOWN_S * 1000UL) {
        noInterrupts(); pulsesL = pulsesR = 0; interrupts();
        startMs = millis();
        state = RUN1;
      }
      break;

    case RUN1:
      followLine();
      if (distanceCm() >= TARGET_CM) {
        drive(0, 0);
        stopStartMs = millis();
        state = STOPPED;
      }
      break;

    case STOPPED:
      drive(0, 0);
      if (millis() - stopStartMs >= STOP_MS) { turnSide = 0; state = RUN2; }
      break;

    case RUN2:
      followLine();
      if (TRACK_END_CM > 0 && distanceCm() >= TRACK_END_CM) {
        drive(0, 0);
        finishMs = millis();
        finalCm = distanceCm();
        state = FINISHED;
      }
      break;

    case FINISHED:
      drive(0, 0);
      break;
  }

  if (millis() - lastLcdMs > 300) {
    lastLcdMs = millis();
    showLcd();
  }
}
