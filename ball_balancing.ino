#include <Wire.h>
#include <Servo.h>

// ================= MPU6050 =================
#define MPU_ADDR 0x68

// ================= SERVOS =================
Servo servoPitch;   // Forward / Back
Servo servoRoll;    // Left / Right

#define SERVO_PITCH_PIN D5
#define SERVO_ROLL_PIN  D6

// ================= CALIBRATION OFFSETS =================
// FINAL calibrated values (DO NOT CHANGE)
const float pitchOffset = 0.5;
const float rollOffset  = 0.5;

// ================= PID VALUES (SG90 OPTIMIZED) =================
float Kp = 4.8;
float Ki = 0.02;
float Kd = 1.2;

// ================= VARIABLES =================
float pitch = 0, roll = 0;
float lastPitch = 0, lastRoll = 0;
float integralPitch = 0, integralRoll = 0;

float gyroXPitch = 0, gyroYRoll = 0;
float gyroXOffset = 0, gyroYOffset = 0;

unsigned long lastTime;

// Complementary filter
float alpha = 0.98;

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  Wire.begin(D2, D1); // SDA, SCL

  // Wake up MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  // Set accel ±2g
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission(true);

  // Set gyro ±250 dps
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  // Calibrate gyro bias
  calibrateGyro();

  // Attach servos
  servoPitch.attach(SERVO_PITCH_PIN);
  servoRoll.attach(SERVO_ROLL_PIN);

  // Center servos
  servoPitch.write(90);
  servoRoll.write(90);

  delay(1000);
  lastTime = micros();

  Serial.println("Ball Balancing System READY");
}

// ================= LOOP =================
void loop() {

  // -------- TIME --------
  unsigned long now = micros();
  float dt = (now - lastTime) / 1000000.0;
  lastTime = now;

  // -------- READ MPU --------
  int16_t ax, ay, az, gx, gy, gz;
  readMPU(ax, ay, az, gx, gy, gz);

  // Accelerometer angles
  float accelPitch = atan2(ay, az) * 57.2958;
  float accelRoll  = atan2(-ax, az) * 57.2958;

  // Gyro rates
  float gyroPitch = (gx - gyroXOffset) / 131.0;
  float gyroRoll  = (gy - gyroYOffset) / 131.0;

  // Complementary filter
  pitch = alpha * (pitch + gyroPitch * dt) + (1 - alpha) * accelPitch;
  roll  = alpha * (roll  + gyroRoll  * dt) + (1 - alpha) * accelRoll;

  // -------- APPLY FINAL OFFSETS --------
  pitch -= pitchOffset;
  roll  -= rollOffset;

  // -------- PID CONTROL --------
  float errorPitch = -pitch;
  float errorRoll  = -roll;

  // Deadband to stop jitter
  if (abs(errorPitch) < 0.3) errorPitch = 0;
  if (abs(errorRoll)  < 0.3) errorRoll  = 0;

  integralPitch += errorPitch * dt;
  integralRoll  += errorRoll  * dt;

  float dPitch = (pitch - lastPitch) / dt;
  float dRoll  = (roll  - lastRoll)  / dt;

  lastPitch = pitch;
  lastRoll  = roll;

  float outputPitch = (Kp * errorPitch) + (Ki * integralPitch) - (Kd * dPitch);
  float outputRoll  = (Kp * errorRoll)  + (Ki * integralRoll)  - (Kd * dRoll);

  // -------- SERVO OUTPUT --------
  int servoPitchAngle = constrain(90 + outputPitch, 60, 120);
  int servoRollAngle  = constrain(90 + outputRoll,  60, 120);

  servoPitch.write(servoPitchAngle);
  servoRoll.write(servoRollAngle);

  // -------- DEBUG --------
  Serial.print("Pitch: "); Serial.print(pitch, 2);
  Serial.print(" Roll: "); Serial.print(roll, 2);
  Serial.print(" | SP: "); Serial.print(servoPitchAngle);
  Serial.print(" SR: "); Serial.println(servoRollAngle);

  delay(5);
}

// ================= FUNCTIONS =================
void readMPU(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  ax = Wire.read() << 8 | Wire.read();
  ay = Wire.read() << 8 | Wire.read();
  az = Wire.read() << 8 | Wire.read();
  gx = Wire.read() << 8 | Wire.read();
  gy = Wire.read() << 8 | Wire.read();
  gz = Wire.read() << 8 | Wire.read();
}

void calibrateGyro() {
  long gxSum = 0, gySum = 0;
  int samples = 1000;

  Serial.println("Calibrating Gyro... Keep platform still");

  for (int i = 0; i < samples; i++) {
    int16_t gx, gy;
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x43);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, 4, true);

    gx = Wire.read() << 8 | Wire.read();
    gy = Wire.read() << 8 | Wire.read();

    gxSum += gx;
    gySum += gy;
    delay(3);
  }

  gyroXOffset = gxSum / samples;
  gyroYOffset = gySum / samples;

  Serial.println("Gyro Calibration Done");
}
