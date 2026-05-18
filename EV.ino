//#include <EnableInterrupt.h>

// Define encoder pins (moved A to pin 2 for interrupts)
#define encoderPinA 2  //  Now on interrupt-capable pin
#define encoderPinB 7  // No interrupt needed for B

// Motor and button pins
#define motorPin 3
#define dirPin 8
#define buttonPin 4

// Encoder variables
volatile long encoderCount = 0;
volatile int lastEncoded = 0;

const float wheelDiameter = 7.5;  
const float wheelCircumference = 3.14159 * wheelDiameter;
const int encoderTicksPerRev = 72;

float targetDistance = 700.0;
long targetEncoderCount = (targetDistance / wheelCircumference) * encoderTicksPerRev;

bool motorRunning = false;
int motorSpeed = 255;

void setup() {
  Serial.begin(115200);

  pinMode(motorPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  pinMode(buttonPin, INPUT_PULLUP);

  pinMode(encoderPinA, INPUT_PULLUP);
  pinMode(encoderPinB, INPUT_PULLUP);

  // Attach interrupt only to Encoder A
  attachInterrupt(digitalPinToInterrupt(encoderPinA), updateEncoder, RISING);

  Serial.println("System Ready. Press button to start.");
}

void loop() {
  if (digitalRead(buttonPin) == LOW) {
    delay(50);
    while (digitalRead(buttonPin) == LOW);
    delay(50);

    motorRunning = !motorRunning;

    if (motorRunning) {
      startMotor();
    } else {
      stopMotor();
    }
  }

  if (motorRunning && abs(encoderCount) >= targetEncoderCount) {
    stopMotor();
    Serial.print("Target reached. Distance: ");
    Serial.print((encoderCount / (float)encoderTicksPerRev) * wheelCircumference);
    Serial.println(" cm.");
  }

  static unsigned long lastPrintTime = 0;
  if (millis() - lastPrintTime > 100) {
    Serial.print("Encoder Count: ");
    Serial.print(encoderCount);
    Serial.print(" | Distance: ");
    Serial.print((encoderCount / (float)encoderTicksPerRev) * wheelCircumference);
    Serial.println(" cm");
    lastPrintTime = millis();
  }
}

void startMotor() {
  digitalWrite(dirPin, HIGH);
  analogWrite(motorPin, motorSpeed);
  delay(5);
  encoderCount = 0;
  Serial.println("Motor Started");
}

void stopMotor() {
  analogWrite(motorPin, 5);
  motorRunning = false;
  Serial.println("Motor Stopped");
}

void updateEncoder() {
  if (digitalRead(encoderPinB) == HIGH) {
    encoderCount--;  // Forward
  } else {
    encoderCount++;  // Reverse
  }
}