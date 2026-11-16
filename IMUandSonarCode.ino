#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

Adafruit_MPU6050 mpu; // imu/mpu SDA GPIO8, SCL GPIO 9
const int pwPin = 7; // sonar pin 7
float gyroXoffset, gyroYoffset, gyroZoffset, accelXoffset, accelYoffset, accelZoffset, tOffset;
sensors_event_t a, g, t;

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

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

  pinMode(pwPin, INPUT);
}

void loop() {
  long pulseDuration = pulseIn(pwPin, HIGH);
  
  mpu.getEvent(&a, &g, &t);

  float accelX = a.acceleration.x - accelXoffset;
  float accelY = a.acceleration.y - accelYoffset;
  float accelZ = a.acceleration.z - accelZoffset;
  float gyroX = g.gyro.x - gyroXoffset;
  float gyroY = g.gyro.y - gyroYoffset;
  float gyroZ = g.gyro.z - gyroZoffset;
  float time = t.timestamp - tOffset;

  // change 0.1 to what makes sense for tolerance for drift
  if (accelX < 0.1 && accelX > -0.1) accelXoffset = a.acceleration.x;
  if (accelY < 0.1 && accelY > -0.1) accelYoffset = a.acceleration.y;
  if (accelZ < 0.1 && accelZ > -0.1) accelZoffset = a.acceleration.z;

  // someone implement velocity calculations

  float distanceIn = pulseDuration / 58.0 / 2.54;

  // rather than printing all this figure out what values need noise output
  Serial.println(time);

  Serial.print("Accel (m/s^2)  X="); Serial.print(accelX);
  Serial.print(" Y="); Serial.print(accelY);
  Serial.print(" Z="); Serial.println(accelZ);

  Serial.print("Gyro  (rad/s)  X="); Serial.print(gyroX);
  Serial.print(" Y="); Serial.print(gyroY);
  Serial.print(" Z="); Serial.println(gyroZ);

  Serial.print("Sonar (in): "); Serial.println(distanceIn);
  Serial.println();

  delay(100);
}
