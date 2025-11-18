#include <Arduino.h>

// --- PIN DEFINITIONS ---
const int STBY_PIN = 27;
// Right Motor (A)
const int PWMA = 33, AIN1 = 26, AIN2 = 25; 
// Left Motor (B)
const int PWMB = 14, BIN1 = 13, BIN2 = 12; 

// IR SENSOR PINS (Analog, from left to right)
const int SENSOR_PINS[5] = {39, 34, 35, 32, 36};

// PWM Configuration
const int PWM_FREQ = 5000;       // 5kHz frequency to reduce motor whine
const int PWM_RESOLUTION = 8;    // 8-bit resolution (0-255)
const int PWM_CHANNEL_A = 1;     // Right Motor
const int PWM_CHANNEL_B = 0;     // Left Motor


// --- PID & MOTOR SETTINGS ---
// SAFE STARTING VALUES - Tune these for your desired speed!
float Kp = 16.1;
float Ki = 0.50;
float Kd = 5.0;
int baseSpeed = 145;
const int MAX_SPEED = 255;


// --- GLOBAL VARIABLES ---
// Sensor calibration storage
int sensorMin[5];
int sensorMax[5];

// PID calculation storage
float integral = 0;
float lastError = 0;


// --- MOTOR CONTROL ---
void moveMotors(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  // Left Motor Control
  if (leftSpeed >= 0) {
    digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
    ledcWrite(PWM_CHANNEL_B, leftSpeed);
  } else {
    digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH);
    ledcWrite(PWM_CHANNEL_B, abs(leftSpeed));
  }

  // Right Motor Control
  if (rightSpeed >= 0) {
    digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
    ledcWrite(PWM_CHANNEL_A, rightSpeed);
  } else {
    digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH);
    ledcWrite(PWM_CHANNEL_A, abs(rightSpeed));
  }
}


// --- SENSORS & LOGIC ---
float calculateError() {
    float position = 0;
    int sum = 0;
    bool onLine = false;
    int weights[] = {-2000, -1000, 0, 1000, 2000};

    for (int i = 0; i < 5; i++) {
        long normalized = map(analogRead(SENSOR_PINS[i]), sensorMin[i], sensorMax[i], 0, 1000);
        normalized = constrain(normalized, 0, 1000);
        if (normalized > 200) onLine = true;
        position += (float)normalized * weights[i];
        sum += normalized;
    }

    if (!onLine) return (lastError > 0) ? 2500 : -2500;
    return position / sum;
}

void calibrateSensors() {
  Serial.println("Starting calibration in 3s...");
  delay(3000);

  for (int i = 0; i < 5; i++) {
    sensorMin[i] = 4095;
    sensorMax[i] = 0;
  }
  
  // Part 1: Sweep
  long startTime = millis();
  while(millis() - startTime < 6000) {
    moveMotors((millis() - startTime) % 3000 < 1500 ? -120 : 120, (millis() - startTime) % 3000 < 1500 ? 120 : -120);
    for (int i = 0; i < 5; i++) {
        int reading = analogRead(SENSOR_PINS[i]);
        if (reading < sensorMin[i]) sensorMin[i] = reading;
        if (reading > sensorMax[i]) sensorMax[i] = reading;
    }
  }
  
  // Part 2: Center
  Serial.println("Sweep complete. Centering...");
  startTime = millis();
  while(millis() - startTime < 2000) {
    float error = calculateError();
    float correction = error * 0.15; 
    moveMotors(correction, -correction);
    delay(10);
  }

  moveMotors(0, 0);

  Serial.println("--- Calibration Complete ---");
  for (int i = 0; i < 5; i++) {
    Serial.printf("Sensor %d | Min: %d | Max: %d\n", i + 1, sensorMin[i], sensorMax[i]);
  }
  Serial.println("Robot starting in 2 seconds...");
  delay(2000);
}


// --- MAIN PROGRAM ---
void setup() {
  Serial.begin(115200);

  pinMode(STBY_PIN, OUTPUT);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  digitalWrite(STBY_PIN, HIGH);

  ledcSetup(PWM_CHANNEL_B, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PWMB, PWM_CHANNEL_B);
  ledcSetup(PWM_CHANNEL_A, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PWMA, PWM_CHANNEL_A);

  calibrateSensors();
  
  Serial.println("--- Robot Running ---");
  Serial.println("Send commands to tune: P<val>, I<val>, D<val>, S<val>");
}

void loop() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    char command = toupper(input.charAt(0));
    float value = input.substring(1).toFloat();

    if (command == 'P') { Kp = value; Serial.printf("Set Kp to: %.2f\n", Kp); } 
    else if (command == 'I') { Ki = value; integral = 0; Serial.printf("Set Ki to: %.2f\n", Ki); } 
    else if (command == 'D') { Kd = value; Serial.printf("Set Kd to: %.2f\n", Kd); } 
    else if (command == 'S') { baseSpeed = (int)value; Serial.printf("Set baseSpeed to: %d\n", baseSpeed); }
  }

  float error = calculateError();
  integral += error;
  integral = constrain(integral, -5000, 5000); // Anti-windup
  float derivative = error - lastError;
  lastError = error;

  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
  correction /= 100.0;

  int leftSpeed = baseSpeed + correction;
  int rightSpeed = baseSpeed - correction;

  moveMotors(leftSpeed, rightSpeed);
  
  delay(10);
}
