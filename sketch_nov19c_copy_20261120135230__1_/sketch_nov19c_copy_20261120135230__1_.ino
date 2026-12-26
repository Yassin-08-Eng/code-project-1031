#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);   // LCD keypad shield

// Motor driver pins (ENB is tied to 5V)
const int ENA = A5;     // left motor speed
const int IN1 = A4;     // left direction
const int IN2 = A3;
const int IN3 = A1;     // right motor speed (PWM on IN3, IN4 stays LOW)
const int IN4 = A2;

// IR sensors (match these to your wiring)
const int SENS_LEFT  = 2;    // self-built sensor
const int SENS_RIGHT = 11;   // IR Line Tracking Module

// Speeds (0-100 %). Lower the SLOW values to turn harder.
const int LEFT_FAST  = 50;
const int RIGHT_FAST = 30;
const int LEFT_SLOW  = 0;    // left wheel while correcting left
const int RIGHT_SLOW = 0;    // right wheel while correcting right

// Level each sensor reads over WHITE (learned at start)
bool whiteL = true;
bool whiteR = true;

bool onBlack(int pin, bool whiteLevel) {
  return (digitalRead(pin) == HIGH) != whiteLevel;
}

bool buttonDown() { return analogRead(A0) < 800; }

void waitRelease() {
  while (buttonDown()) { }
  delay(50);
}

void stopCar() {
  digitalWrite(ENA, LOW);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(SENS_LEFT, INPUT);
  pinMode(SENS_RIGHT, INPUT);
  stopCar();
  lcd.begin(16, 2);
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

  // ---- Learn the white level of each sensor ----
  lcd.clear();
  lcd.print("Starting...");
  delay(1000);
  whiteL = (digitalRead(SENS_LEFT)  == HIGH);
  whiteR = (digitalRead(SENS_RIGHT) == HIGH);
  lcd.clear();
  lcd.print("White: L");
  lcd.print(whiteL);
  lcd.print(" R");
  lcd.print(whiteR);
  delay(1000);

  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("Time:");

  // Both wheels forward
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN4, LOW);

  unsigned long start = millis();
  unsigned long lastLcd = 0;
  unsigned long e = 0;
  int leftDuty = LEFT_FAST;
  int rightDuty = RIGHT_FAST;

  // ---- Follow the line until a button is pressed ----
  while (!buttonDown()) {
    bool L = onBlack(SENS_LEFT,  whiteL);
    bool R = onBlack(SENS_RIGHT, whiteR);

    if (L && !R) {            // line toward the left: steer left
      leftDuty  = LEFT_SLOW;
      rightDuty = RIGHT_FAST;
    } else if (R && !L) {     // line toward the right: steer right
      leftDuty  = LEFT_FAST;
      rightDuty = RIGHT_SLOW;
    } else {                  // centered: straight
      leftDuty  = LEFT_FAST;
      rightDuty = RIGHT_FAST;
    }

    // software PWM, 5 ms period
    unsigned long phase = micros() % 5000UL;
    digitalWrite(ENA, phase < (unsigned long)leftDuty  * 50UL ? HIGH : LOW);
    digitalWrite(IN3, phase < (unsigned long)rightDuty * 50UL ? HIGH : LOW);

    // display every 250 ms
    e = millis() - start;
    if (e - lastLcd >= 250) {
      lastLcd = e;
      lcd.setCursor(6, 0);
      lcd.print(e / 1000.0, 1);
      lcd.print(" s    ");
      lcd.setCursor(0, 1);
      lcd.print(L ? "L:BLK " : "L:wht ");
      lcd.print(R ? "R:BLK" : "R:wht");
    }
  }

  // ---- Finished ----
  stopCar();
  waitRelease();
  lcd.clear();
  lcd.print("Final time:");
  lcd.setCursor(0, 1);
  lcd.print(e / 1000.0, 1);
  lcd.print(" s");

  while (!buttonDown()) { }
  waitRelease();
}