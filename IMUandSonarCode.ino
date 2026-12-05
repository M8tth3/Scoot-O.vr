#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <RunningMedian.h>
#include <HardwareSerial.h>
#include "DFRobotDFPlayerMini.h"

// MPU6050: SDA GPIO 8, SCL GPIO 9
const int PIN_SONAR_PW  = 7;   // sonar pulse-width pin
const int PIN_MP3_RX    = 4;   // ESP32 RX <- DFPlayer TX
const int PIN_MP3_TX    = 5;   // ESP32 TX -> DFPlayer RX
const int PIN_HAPTICS = 1;
unsigned long hapticStartTime = 0;
bool hapticActive = false;
const unsigned long HAPTIC_DURATION_MS = 3000;

const float SONAR_TRIGGER_IN    = 36;  // trigger if object closer than this (inches)
const float ACCEL_TRIGGER       = 3.0;   // trigger if |accel| exceeds this (m/s^2)
const float VELOCITY_TRIGGER    = 6;   // trigger if |velocity| exceeds this (m/s)
const unsigned long COOLDOWN_MS = 5000;  // minimum time between triggers

HardwareSerial mySoftwareSerial(2);
DFRobotDFPlayerMini myDFPlayer;
unsigned long lastTriggerTime = 0;
bool hasTriggered = false;

Adafruit_MPU6050 mpu; // See MPU pins above
float gyroXoffset, gyroYoffset, gyroZoffset, accelXoffset, accelYoffset, accelZoffset, tOffset;
sensors_event_t a, g, t;
int time_incrementer = 0;

const float driftTolerance = 0.3;
const int medianOf = 5;
RunningMedian accelX = RunningMedian(medianOf);
RunningMedian accelY = RunningMedian(medianOf);
RunningMedian accelZ = RunningMedian(medianOf);
RunningMedian gyroX  = RunningMedian(medianOf);
RunningMedian gyroY  = RunningMedian(medianOf);
RunningMedian gyroZ  = RunningMedian(medianOf);
RunningMedian sonar  = RunningMedian(medianOf);

float velocity_x = 0;
float velocity_y = 0;
float velocity_z = 0;
unsigned long lastTime = 0;

void triggerAudio(const char* reason) {
  if (hasTriggered && (millis() - lastTriggerTime < COOLDOWN_MS)) return;

  hasTriggered = true;
  lastTriggerTime = millis();

  Serial.print(">>> TRIGGERED by: ");
  Serial.println(reason);
  

  digitalWrite(PIN_HAPTICS, HIGH);
  hapticStartTime = millis();
  hapticActive = true;
  myDFPlayer.playLargeFolder(1, 1);
  myDFPlayer.playLargeFolder(1, 1);        
}

void setup() {
  Serial.begin(115200);
  // while (!Serial) delay(10);

  // Power up the audio circuit first, then give it time to settle
  pinMode(PIN_HAPTICS, OUTPUT);
  //digitalWrite(PIN_AUDIO_PWR, HIGH);
  delay(1000);

  // DFPlayer
  mySoftwareSerial.begin(9600, SERIAL_8N1, PIN_MP3_RX, PIN_MP3_TX);
  Serial.println(F("Initializing DFPlayer..."));
  if (!myDFPlayer.begin(mySoftwareSerial)) {
    Serial.println(F("Unable to begin DFPlayer. Check connections, card size (Max 32GB), or format (FAT32)!"));
    while (true) delay(10);
  }
  Serial.println(F("DFPlayer online."));
  delay(1000);
  myDFPlayer.volume(30);  // 0 to 30
  delay(200);

  // MPU6050
  if (!mpu.begin()) {
    Serial.println("MPU6050 not found. Check wiring.");
    while (1) delay(10);
  }
  Serial.println("MPU6050 ready.");

  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  mpu.getEvent(&a, &g, &t);

  accelXoffset = a.acceleration.x;
  accelYoffset = a.acceleration.y;
  accelZoffset = a.acceleration.z;
  gyroXoffset = g.gyro.x;
  gyroYoffset = g.gyro.y;
  gyroZoffset = g.gyro.z;
  tOffset = t.timestamp;

  pinMode(PIN_SONAR_PW, INPUT);
  lastTime = micros();
}

void loop() {
  unsigned long currentTime = micros();
  float dt = (currentTime - lastTime) / 1000000.0;
  lastTime = currentTime;

  // Haptics
  if (hapticActive && (millis() - hapticStartTime >= HAPTIC_DURATION_MS)) {
    digitalWrite(PIN_HAPTICS, LOW);
    hapticActive = false;
  }
  // ----- Sonar -----
  long pulseDuration = pulseIn(PIN_SONAR_PW, HIGH, 30000);
  if (pulseDuration > 0) {                       // 0 = timeout / no reading, ignore it
    sonar.add(pulseDuration / 58.0 / 2.54);
  }

  // ----- IMU -----
  mpu.getEvent(&a, &g, &t);
  accelX.add(a.acceleration.x - accelXoffset);
  accelY.add(a.acceleration.y - accelYoffset);
  accelZ.add(a.acceleration.z - accelZoffset);
  gyroX.add(g.gyro.x - gyroXoffset);
  gyroY.add(g.gyro.y - gyroYoffset);
  gyroZ.add(g.gyro.z - gyroZoffset);

  float ax = accelX.getMedian();
  float ay = accelY.getMedian();
  float az = accelZ.getMedian();

  // Deadband to suppress drift
  if (ax < driftTolerance && ax > -driftTolerance) {accelXoffset = ax; ax = 0;}
  if (ay < driftTolerance && ay > -driftTolerance) {accelYoffset = ay; ay = 0;}
  if (az < driftTolerance && az > -driftTolerance) {accelZoffset = az; az = 0;}

  // Integrate acceleration -> velocity
  velocity_x += ax * dt;
  velocity_y += ay * dt;
  velocity_z += az * dt;

  // Zero velocity if acceleration has been ~0 for over 1 second (stops drift)
  static unsigned long last_velocity_timex = millis();
  static unsigned long last_velocity_timey = millis();
  static unsigned long last_velocity_timez = millis();

  if (ax == 0) {
    if (millis() - last_velocity_timex > 1000) {
      velocity_x = 0;
      last_velocity_timex = millis();
    }
  } else {
    last_velocity_timex = millis();
  }

  if (ay == 0) {
    if (millis() - last_velocity_timey > 1000) {
      velocity_y = 0;
      last_velocity_timey = millis();
    }
  } else {
    last_velocity_timey = millis();
  }

  if (az == 0) {
    if (millis() - last_velocity_timez > 1000) {
      velocity_z = 0;
      last_velocity_timez = millis();
    }
    
  } else {
    last_velocity_timez = millis();
  }

  //Triggering the audio
  if (sonar.getCount() >= medianOf && sonar.getMedian() < SONAR_TRIGGER_IN) { // trigger if close object
    triggerAudio("sonar distance");
  } else if (fabs(ax) > ACCEL_TRIGGER) { // trigger if large acceleration/deceleration
    //triggerAudio("x acceleration");
    Serial.println("acceleration triggered");
  } else if (fabs(velocity_x) > VELOCITY_TRIGGER) { // trigger if high speed
    Serial.print("velocity: "); Serial.println(velocity_x);
    Serial.print("acceleration: "); Serial.println(ax);
    triggerAudio("x velocity");
  } // trigger if less than 1.5 seconds until hitting object
  else if (sonar.getCount() >= medianOf && sonar.getMedian()*0.0254/velocity_x <= 1.5 && velocity_x != 0) 

  if (time_incrementer >= 500) {
    Serial.print("Accel (m/s^2)  X="); Serial.print(ax);
    Serial.print(" Y="); Serial.print(ay);
    Serial.print(" Z="); Serial.println(az);

    Serial.print("Velocity (m/s) X = "); Serial.println(velocity_x);
    Serial.print("Velocity (m/s) Y = "); Serial.println(velocity_y);
    Serial.print("Velocity (m/s) Z = "); Serial.println(velocity_z);

    Serial.print("Gyro  (rad/s)  X="); Serial.print(gyroX.getMedian());
    Serial.print(" Y="); Serial.print(gyroY.getMedian());
    Serial.print(" Z="); Serial.println(gyroZ.getMedian());

    Serial.print("Sonar (in): "); Serial.println(sonar.getMedian());
    Serial.println();
    time_incrementer = 0;
  }

  gyroX.clear();
  gyroY.clear();
  gyroZ.clear();
  time_incrementer += 10;
  delay(10);
}
