
/*
  Line Follower Robot - Smooth Track Lock (No U-Turns)
  Fixed: Gentle Hard-Turns, Reduced Kp, Glitch Filtering
*/

// ================= CONFIGURATION TOGGLES =================
bool sensorReadsHighOnBlack = false; // Standard output for fixed digital arrays
bool reverseSteering        = false; 
bool invertLeftMotor        = false; 
bool invertRightMotor       = false; 
// =========================================================

// ---------- PINS ----------
const int sensorPins[5] = {2, 3, 4, 5, 6}; 
int sensorValue[5];

const int ENA = 9;   
const int IN1 = 7;   
const int IN2 = 8;   
const int ENB = 10;  
const int IN3 = 12;  
const int IN4 = 13;  

// ---------- SMOOTH MOTION PARAMETERS ----------
int baseSpeed = 95;    // Cruise speed
int maxSpeed  = 160;   
int minSpeed  = 40;    // Prevents motor stalling

// Tamed PID gains to completely stop shaking
float Kp = 12.0;       
float Kd = 6.0;        

int lastError = 0;
enum RobotState { NORMAL_TRACKING, HARD_LEFT_LOCK, HARD_RIGHT_LOCK };
RobotState currentState = NORMAL_TRACKING;

void driveMotors(int leftSpeed, int rightSpeed);
void readSensors();
int calculateError(int activeCount);

void setup() {
  for (int i = 0; i < 5; i++) {
    pinMode(sensorPins[i], INPUT);
  }
  
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  delay(400);
}

void loop() {
  readSensors();

  int activeCount = 0;
  for (int i = 0; i < 5; i++) {
    activeCount += sensorValue[i];
  }

  // ================= 1. STATE MACHINE FOR SHARP TURNS =================
  
  // Unlock hard turn as soon as middle sensors (S1, S2, S3) catch the line
  if (currentState == HARD_LEFT_LOCK) {
    if (sensorValue[1] == 1 || sensorValue[2] == 1 || sensorValue[3] == 1) { 
      currentState = NORMAL_TRACKING; 
    } else {
      driveMotors(-40, 120); // Smooth left turn (No violent back spins)
      return;
    }
  }

  if (currentState == HARD_RIGHT_LOCK) {
    if (sensorValue[1] == 1 || sensorValue[2] == 1 || sensorValue[3] == 1) { 
      currentState = NORMAL_TRACKING; 
    } else {
      driveMotors(120, -40); // Smooth right turn (No violent back spins)
      return;
    }
  }

  // Trigger hard turns ONLY on outer sensors when middle is off
  if (sensorValue[0] == 1 && sensorValue[2] == 0) {
    currentState = HARD_LEFT_LOCK;
    driveMotors(-40, 120);
    lastError = -4;
    return;
  }

  if (sensorValue[4] == 1 && sensorValue[2] == 0) {
    currentState = HARD_RIGHT_LOCK;
    driveMotors(120, -40);
    lastError = 4;
    return;
  }

  // ================= 2. START BOX / INTERSECTIONS =================
  if (activeCount >= 4) {
    driveMotors(baseSpeed, baseSpeed);
    return;
  }

  // ================= 3. LINE LOST RECOVERY =================
  if (activeCount == 0) {
    if (lastError < 0) {
      driveMotors(-30, 95); // Gentle left sweep
    } else {
      driveMotors(95, -30); // Gentle right sweep
    }
    return;
  }

  // ================= 4. SMOOTH PID TRACKING =================
  int error = calculateError(activeCount);
  if (reverseSteering) error = -error;

  int derivative = error - lastError;
  float correction = (Kp * error) + (Kd * derivative);

  if (error == 0) correction = 0;
  lastError = error;

  int leftSpeed  = baseSpeed + (int)correction;
  int rightSpeed = baseSpeed - (int)correction;

  leftSpeed  = constrain(leftSpeed, -maxSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

  driveMotors(leftSpeed, rightSpeed);
}

void readSensors() {
  for (int i = 0; i < 5; i++) {
    int raw = digitalRead(sensorPins[i]);
    sensorValue[i] = sensorReadsHighOnBlack ? raw : !raw;
  }
}

int calculateError(int activeCount) {
  if (activeCount == 0) return lastError;

  int weights[5] = {-4, -2, 0, 2, 4};
  long weightedSum = 0;

  for (int i = 0; i < 5; i++) {
    if (sensorValue[i] == 1) {
      weightedSum += weights[i];
    }
  }

  return (int)(weightedSum / activeCount);
}

void driveMotors(int leftSpeed, int rightSpeed) {
  if (invertLeftMotor)  leftSpeed  = -leftSpeed;
  if (invertRightMotor) rightSpeed = -rightSpeed;

  if (leftSpeed > 0 && leftSpeed < minSpeed)   leftSpeed = minSpeed;
  if (rightSpeed > 0 && rightSpeed < minSpeed) rightSpeed = minSpeed;

  // Left Motor Control
  if (leftSpeed >= 0) {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
    leftSpeed = -leftSpeed;
  }
  analogWrite(ENA, leftSpeed);

  // Right Motor Control
  if (rightSpeed >= 0) {
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
    rightSpeed = -rightSpeed;
  }
  analogWrite(ENB, rightSpeed);
}
