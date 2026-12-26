/*
  TASK III - Obstacle detection with autonomous response
  (HC-SR04 on servo + L298N). No Bluetooth in this sketch.
  EDIT THE PIN BLOCK to match YOUR wiring.
*/
#include <Servo.h>

// ---------- PIN BLOCK (edit these) ----------
const int ENA = A5;   // left motors PWM
const int IN1 = A4;
const int IN2 = A3;
const int ENB = 3;   // right motors PWM (must be a PWM pin)
const int IN3 = A1;
const int IN4 = A2;
const int TRIG = A0;
const int ECHO = A1;
const int SERVO_PIN = 11;
// --------------------------------------------

Servo scanServo;
int speedPWM = 150;          // 0-255
const int STOP_DIST = 20;    // cm: stop and reroute below this
const int SLOW_DIST = 35;    // cm: slow down below this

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

long readDistanceCm() {
  digitalWrite(TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);   // 10 us trigger
  digitalWrite(TRIG, LOW);
  long t = pulseIn(ECHO, HIGH, 30000UL);             // ~30 ms timeout
  if (t == 0) return 400;                            // nothing in range
  return (long)(0.034 * t / 2.0);                    // speed*time/2
}

long distanceAt(int angle) {
  scanServo.write(angle);
  delay(350);                                        // let servo settle
  return readDistanceCm();
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  scanServo.attach(SERVO_PIN);
  scanServo.write(90);                               // look straight ahead
  Serial.begin(9600);
  stopCar();
  delay(1000);
}

void loop() {
  long d = readDistanceCm();
  Serial.println(d);

  if (d > SLOW_DIST) {
    forward(speedPWM);                               // clear: normal speed
  } else if (d > STOP_DIST) {
    forward(speedPWM * 0.6);                         // approaching: slow down
  } else {
    stopCar();                                       // obstacle: stop
    delay(300);
    long left  = distanceAt(150);
    long right = distanceAt(30);
    scanServo.write(90);
    delay(300);

    backward(speedPWM); delay(300); stopCar();       // small back-off

    if (left > right) turnLeft(speedPWM);            // reroute to clearer side
    else              turnRight(speedPWM);
    delay(450);                                      // TUNE for ~90 deg
    stopCar();
  }
}
