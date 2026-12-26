/*
  TASK IV - Bluetooth-controlled behaviour (HC-05 + L298N).
  Send single characters from a phone serial-terminal app:
    F = forward   B = backward   L = left   R = right   S = stop
    + = speed up  - = speed down
  EDIT THE PIN BLOCK to match YOUR wiring.
*/
#include <SoftwareSerial.h>

// ---------- PIN BLOCK (edit these) ----------
const int ENA = A5;   // left motors PWM
const int IN1 = A4;
const int IN2 = A3;
const int ENB = 3;   // right motors PWM (must be a PWM pin)
const int IN3 = A1;
const int IN4 = A2;
const int BT_RX = 8;  // Arduino RX <- HC-05 TXD (direct)
const int BT_TX = 13;  // Arduino TX -> HC-05 RXD (THROUGH voltage divider)
// --------------------------------------------

SoftwareSerial bt(BT_RX, BT_TX);
int speedPWM = 150;          // 0-255

void setMotors(int leftDir, int rightDir, int pwmL, int pwmR) {
  digitalWrite(IN1, leftDir > 0);  digitalWrite(IN2, leftDir < 0);
  digitalWrite(IN3, rightDir > 0); digitalWrite(IN4, rightDir < 0);
  analogWrite(ENA, leftDir == 0 ? 0 : pwmL);
  analogWrite(ENB, rightDir == 0 ? 0 : pwmR);
}
void forward(int p)  { setMotors(1, 1, p, p); }
void backward(int p) { setMotors(-1, -1, p, p); }
void turnLeft(int p) { setMotors(-1, 1, p, p); }
void turnRight(int p){ setMotors(1, -1, p, p); }
void stopCar()       { setMotors(0, 0, 0, 0); }

void setup() {
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  Serial.begin(9600);
  bt.begin(9600);          // HC-05 default baud (some are 38400)
  stopCar();
}

void loop() {
  while (bt.available()) {
    char c = toupper(bt.read());
    Serial.println(c);
    switch (c) {
      case 'F': forward(speedPWM);  break;
      case 'B': backward(speedPWM); break;
      case 'L': turnLeft(speedPWM); break;
      case 'R': turnRight(speedPWM);break;
      case 'S': stopCar();          break;
      case '+': speedPWM = min(255, speedPWM + 20); break;
      case '-': speedPWM = max(80,  speedPWM - 20); break;
    }
  }
}
