#include <Arduino.h>

// Define encoder pins
#define encoderPinA 2  
#define encoderPinB 7  

// Motor control pins
#define motorPin 3  
#define dirPin 12  
#define brakePin 9  
#define buttonPin 4  

// Encoder variables
volatile long encoderCount = 0;

const float wheelDiameter = 7.5;  
const float wheelCircumference = 3.14159 * wheelDiameter;
const int encoderTicksPerRev = 70;

float targetDistance = 400;  
const float deviationRatio = 1.0 / 7.0;  
float lostDistance;
float newTargetDistance;

bool motorRunning = false;

void setup() {
    Serial.begin(1000000);
    pinMode(motorPin, OUTPUT);
    pinMode(dirPin, OUTPUT);
    pinMode(brakePin, OUTPUT);
    pinMode(buttonPin, INPUT_PULLUP);
    pinMode(encoderPinA, INPUT_PULLUP);
    pinMode(encoderPinB, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(encoderPinA), updateEncoder, RISING);
    
    digitalWrite(brakePin, HIGH);
    digitalWrite(dirPin, HIGH);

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

    if (motorRunning && abs(encoderCount) >= (newTargetDistance / wheelCircumference) * encoderTicksPerRev) {
        stopMotor();
        Serial.print("Target reached. Distance: ");
        Serial.print((encoderCount / (float)encoderTicksPerRev) * wheelCircumference);
        Serial.println(" cm.");
    }

    if (motorRunning) {
        adjustSpeed();
    }

    static unsigned long lastPrintTime = 0;
    if (millis() - lastPrintTime > 100) {
        Serial.print("Encoder Count: ");
        Serial.print(encoderCount);
        Serial.print(" | Distance: ");
        Serial.print((encoderCount / (float)encoderTicksPerRev) * wheelCircumference);
        Serial.print(" cm | Lost Distance: ");
        Serial.println(lostDistance);
        lastPrintTime = millis();
    }
}

void startMotor() {
    lostDistance = sqrt(pow(targetDistance, 2) - pow(targetDistance * deviationRatio, 2));
    newTargetDistance = targetDistance + (targetDistance - lostDistance);
    encoderCount = 0;
    
    digitalWrite(brakePin, LOW);  
    digitalWrite(dirPin, HIGH);  
    analogWrite(motorPin, 255);  

    Serial.println("Motor Started at Full Speed");
}

void stopMotor() {
    analogWrite(motorPin, 0);  
    delay(10);  

    // **SLIGHT REVERSING FOR HARD BRAKING**
    digitalWrite(dirPin, LOW);  
    analogWrite(motorPin, 180);  // Reverse at ~70% speed
    delay(100);  // Briefly reverse for braking

    // **FULL STOP**
    analogWrite(motorPin, 0);  
    digitalWrite(brakePin, HIGH);  

    motorRunning = false;
    Serial.println("Motor Stopped with Hard Braking (Slight Reverse Applied)");
}

void updateEncoder() {
    if (digitalRead(encoderPinB) == HIGH) {
        encoderCount++;  
    } else {
        encoderCount--;  
    }
}

void adjustSpeed() {
    float traveledDistance = (encoderCount / (float)encoderTicksPerRev) * wheelCircumference;
    float remainingDistance = newTargetDistance - traveledDistance;
    float slowdownThreshold = max(50, 0.6 * 255);

    if (remainingDistance < slowdownThreshold) {  
        int newSpeed = constrain(map(remainingDistance, 0, slowdownThreshold, 100, 255), 100, 255);
        analogWrite(motorPin, newSpeed);
    } else {
        analogWrite(motorPin, 255);
    }
}