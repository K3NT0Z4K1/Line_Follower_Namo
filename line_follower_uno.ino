// ============================================================
//  LINE FOLLOWER ROBOT — PID Controller
//  Arduino Uno + 5ch Analog Sensor Array + L298N
// ============================================================

// ---- Motor Driver Pins ----
#define ENA  5    // Left motor speed  (PWM)
#define IN1  6    // Left motor dir A
#define IN2  7    // Left motor dir B
#define IN3  8    // Right motor dir A
#define IN4  9    // Right motor dir B
#define ENB  10   // Right motor speed (PWM)

// ---- Sensor Pins ----
int sensorPins[5] = {A0, A1, A2, A3, A4};

// ---- Sensor Weights ----
// Negative = left of center, Positive = right of center
float weights[5] = {-2.0, -1.0, 0.0, 1.0, 2.0};

// ---- Threshold ----
// Analog value BELOW this = sensor sees black line
// ⚠️ Adjust this based on your sensor test readings!
// Rule: set it halfway between your white value and black value
int threshold = 500;

// ---- PID Gains — TUNE THESE ----
float Kp = 30.0;   // Start here, increase if robot is slow to react
float Ki = 0.0;    // Leave at 0 until robot is running well
float Kd = 20.0;   // Increase if robot oscillates/wiggles too much

// ---- Speed Settings ----
int baseSpeed = 255;   // Normal straight-line speed (0-255)
int maxSpeed  = 255;   // Maximum speed cap per motor (0-255)

// ---- PID State Variables ----
float lastError = 0.0;
float integral  = 0.0;

// ============================================================
void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  Serial.begin(9600);
  Serial.println("Line Follower Starting in 3 seconds...");
  Serial.println("Place robot on the line!");
  delay(3000);  // 3 second delay — place robot on line first
  Serial.println("GO!");
}

// ============================================================
void loop() {
  int   sensorValues[5];
  float weightedSum = 0.0;
  int   activeCount = 0;

  // --- Read all 5 sensors ---
  for (int i = 0; i < 5; i++) {
    sensorValues[i] = analogRead(sensorPins[i]);
    if (sensorValues[i] < threshold) {
      weightedSum += weights[i];
      activeCount++;
    }
  }

  // --- Handle lost line ---
  float error;
  if (activeCount == 0) {
    // No sensor sees the line — spin toward last known direction
    error = (lastError > 0) ? 3.0 : -3.0;
  } else {
    error = weightedSum / activeCount;
  }

  // --- PID Calculation ---
  integral        += error;
  float derivative = error - lastError;
  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
  lastError        = error;

  // --- Apply to motors ---
  int leftSpeed  = baseSpeed + (int)correction;
  int rightSpeed = baseSpeed - (int)correction;

  // Clamp speeds to valid range
  leftSpeed  = constrain(leftSpeed,  0, maxSpeed);
  rightSpeed = constrain(rightSpeed, 0, maxSpeed);

  driveMotors(leftSpeed, rightSpeed);

  // --- Serial debug (comment out during race!) ---
  Serial.print("Map: [ ");
  for (int i = 0; i < 5; i++) {
    Serial.print(sensorValues[i] < threshold ? "* " : "_ ");
  }
  Serial.print("] Err:");
  Serial.print(error, 1);
  Serial.print(" L:");
  Serial.print(leftSpeed);
  Serial.print(" R:");
  Serial.println(rightSpeed);
}

// ============================================================
//  Drive both motors forward with given speeds
// ============================================================
void driveMotors(int leftSpeed, int rightSpeed) {
  // Left motor forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, leftSpeed);

  // Right motor forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, rightSpeed);
}

// ============================================================
//  Stop both motors completely
// ============================================================
void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}
