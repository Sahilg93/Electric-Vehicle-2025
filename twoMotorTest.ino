#include <Arduino.h>

// Motor control pins
#define motorPinA 3
#define dirPinA 12
#define brakePinA 9
#define motorPinB 11
#define dirPinB 13
#define brakePinB 8

// Encoder pins
#define encoderAPinA 2
#define encoderAPinB 7
#define encoderBPinA 5
#define encoderBPinB 6

#define buttonPin 4

// Encoder state
volatile long encoderCountA = 0;
volatile long encoderCountB = 0;
bool lastAPinAState = LOW;
volatile bool lastBPinAState = LOW;

// Constants
const float encoderTicksPerMeter = 233.0;  // empirically measured

float targetDistance = 990;  // cm
float stopBuffer = 90;       // **was 65, now 100 cm earlier braking!**
float brakingTarget = targetDistance - stopBuffer;

// PID
float slowdownThreshold = 300;  // **was 100, now 200 ticks ≈ 27 cm buffer**
const int maxSpeed = 255;
const int minSpeed = 80;           // **was 100, allow lower minimum to help braking**
float Kp = 1.2, Ki = 0, Kd = 3.0;  // **added derivative gain for sharper control**
float integral = 0.0, lastError = 0.0;

// Curve correction
const float curveGain = 1.5;
const int maxCorrection = 20;

// Timing
bool motorRunning = false;
unsigned long lastSpeedCheck = 0;
long lastEncoderCountA = 0;
long lastEncoderCountB = 0;

void setup() {
  Serial.begin(1000000);

  pinMode(motorPinA, OUTPUT);
  pinMode(dirPinA, OUTPUT);
  pinMode(brakePinA, OUTPUT);
  pinMode(motorPinB, OUTPUT);
  pinMode(dirPinB, OUTPUT);
  pinMode(brakePinB, OUTPUT);

  pinMode(encoderAPinA, INPUT_PULLUP);
  pinMode(encoderAPinB, INPUT_PULLUP);
  pinMode(encoderBPinA, INPUT_PULLUP);
  pinMode(encoderBPinB, INPUT_PULLUP);
  pinMode(buttonPin, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(encoderAPinA), readEncoderA_ISR, CHANGE);
  PCICR |= (1 << PCIE2);
  PCMSK2 |= (1 << PCINT21) | (1 << PCINT22);

  digitalWrite(brakePinA, HIGH);
  digitalWrite(brakePinB, HIGH);

  Serial.println("System Ready. Press button to start.");
}

void loop() {
  if (digitalRead(buttonPin) == LOW) {
    delay(50);
    while (digitalRead(buttonPin) == LOW)
      ;
    delay(50);
    motorRunning = !motorRunning;

    if (motorRunning) {
      encoderCountA = 0;
      encoderCountB = 0;
      integral = 0;
      lastError = 0;
      brakingTarget = targetDistance - stopBuffer;
      startMotors();
    } else {
      stopMotors();
    }
  }

  float distanceA = (encoderCountA / encoderTicksPerMeter) * 100.0;
  float distanceB = (encoderCountB / encoderTicksPerMeter) * 100.0;
  float avgDistance = (distanceA + distanceB) / 2.0;

  float curveError = distanceA - distanceB;
  float correction = constrain(curveError * curveGain, -maxCorrection, maxCorrection);

  if (motorRunning) {
    float error = brakingTarget - avgDistance;

    if (error <= 0) {
      stopMotors();
      Serial.println("Braking Target Reached. Stopping early for inertia.");
      Serial.print("Final Avg Distance: ");
      Serial.print(avgDistance, 1);
      Serial.println(" cm");
    } else {
      int pidSpeed = maxSpeed;

      if (error <= slowdownThreshold) {
        integral += error;
        float derivative = error - lastError;
        pidSpeed = Kp * error + Ki * integral + Kd * derivative;
        pidSpeed = constrain(pidSpeed, minSpeed, maxSpeed);
        lastError = error;
      }

      int leftSpeed = constrain(pidSpeed - correction, minSpeed, maxSpeed);
      int rightSpeed = constrain(pidSpeed + correction, minSpeed, maxSpeed);

      analogWrite(motorPinA, leftSpeed);
      analogWrite(motorPinB, rightSpeed);
    }
  }

  if (millis() - lastSpeedCheck >= 200) {
    long deltaA = encoderCountA - lastEncoderCountA;
    long deltaB = encoderCountB - lastEncoderCountB;
    float deltaTime = (millis() - lastSpeedCheck) / 1000.0;

    float speedA = ((deltaA / encoderTicksPerMeter) * 100.0) / deltaTime;
    float speedB = ((deltaB / encoderTicksPerMeter) * 100.0) / deltaTime;

    Serial.print("Encoder A: ");
    Serial.print(encoderCountA);
    Serial.print(" | Dist A: ");
    Serial.print(distanceA, 2);
    Serial.print(" cm | Encoder B: ");
    Serial.print(encoderCountB);
    Serial.print(" | Dist B: ");
    Serial.print(distanceB, 2);
    Serial.println(" cm");

    Serial.print("Speed A: ");
    Serial.print(speedA, 2);
    Serial.print(" cm/s | Speed B: ");
    Serial.print(speedB, 2);
    Serial.println(" cm/s");

    lastEncoderCountA = encoderCountA;
    lastEncoderCountB = encoderCountB;
    lastSpeedCheck = millis();
  }
}

// Encoder A ISR
void readEncoderA_ISR() {
  bool currentA = digitalRead(encoderAPinA);
  if (currentA != lastAPinAState && currentA == HIGH) {
    encoderCountA += digitalRead(encoderAPinB) == HIGH ? 1 : -1;
  }
  lastAPinAState = currentA;
}

// Encoder B ISR
ISR(PCINT2_vect) {
  bool currentB = digitalRead(encoderBPinA);
  if (currentB != lastBPinAState && currentB == HIGH) {
    encoderCountB += digitalRead(encoderBPinB) == HIGH ? 1 : -1;
  }
  lastBPinAState = currentB;
}

void startMotors() {
  digitalWrite(brakePinA, LOW);
  digitalWrite(brakePinB, LOW);
  digitalWrite(dirPinA, LOW);
  digitalWrite(dirPinB, HIGH);
  analogWrite(motorPinA, maxSpeed);
  analogWrite(motorPinB, maxSpeed);
  Serial.println("Motors Started at Full Speed");
}

void stopMotors() {
  analogWrite(motorPinA, 0);
  analogWrite(motorPinB, 0);
  delay(10);

  float distanceA = (encoderCountA / encoderTicksPerMeter) * 100.0;
  float distanceB = (encoderCountB / encoderTicksPerMeter) * 100.0;
  float avgDistance = (distanceA + distanceB) / 2.0;

  float overshoot = avgDistance - targetDistance;

  // Increase reverse braking power if overshoot is still high
  int reversePWM = 200;        // Normal reverse braking speed (increased)
  int reverseDuration = 200;   // Default reverse time (increased)
  int reverseRampTime = 1000;  // Longer ramp-down time for smoother stop

  // If large overshoot, increase reverse braking power even more
  if (overshoot > 10.0) {
    reversePWM = 240;        // Stronger reverse braking
    reverseDuration = 300;   // Longer reverse duration
    reverseRampTime = 1200;  // Even longer ramp-down time
  }

  // Apply reverse braking with ramp-down for a smoother stop
  digitalWrite(dirPinA, HIGH);  // Reverse direction
  digitalWrite(dirPinB, LOW);

  for (int pwm = reversePWM; pwm >= 0; pwm -= 20) {  // Gradually decrease speed
    analogWrite(motorPinA, pwm);
    analogWrite(motorPinB, pwm);
    delay(reverseRampTime / (reversePWM / 20));  // Gradually ramp down the motor speed
  }

  analogWrite(motorPinA, 0);  // Stop motors after ramping down
  analogWrite(motorPinB, 0);

  // Brake to prevent further motion
  digitalWrite(brakePinA, HIGH);
  digitalWrite(brakePinB, HIGH);

  motorRunning = false;
  Serial.println("Motors Stopped with Stronger Reverse Braking and Extended Ramp Down");
}