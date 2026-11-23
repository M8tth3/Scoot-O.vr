#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <RunningMedian.h>

Adafruit_MPU6050 mpu; // imu/mpu SDA GPIO8, SCL GPIO 9
const int pwPin = 7; // sonar pw pin 7
float gyroXoffset, gyroYoffset, gyroZoffset, accelXoffset, accelYoffset, accelZoffset, tOffset;
sensors_event_t a, g, t;
int i;

const float driftTolerance = 0.1;
const float medianOf = 5;
RunningMedian accelX = RunningMedian(medianOf);
RunningMedian accelY = RunningMedian(medianOf);
RunningMedian accelZ = RunningMedian(medianOf);
RunningMedian gyroX = RunningMedian(medianOf);
RunningMedian gyroY = RunningMedian(medianOf);
RunningMedian gyroZ = RunningMedian(medianOf);
RunningMedian sonar = RunningMedian(medianOf);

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
  float time = t.timestamp - tOffset;
  
  for (i=0; i<medianOf; i++) {
    long pulseDuration = pulseIn(pwPin, HIGH);
    mpu.getEvent(&a, &g, &t);
    accelX.add(a.acceleration.x - accelXoffset);
    accelY.add(a.acceleration.y - accelYoffset);
    accelZ.add(a.acceleration.z - accelZoffset);
    gyroX.add(g.gyro.x - gyroXoffset);
    gyroY.add(g.gyro.y - gyroYoffset);
    gyroZ.add(g.gyro.z - gyroZoffset);
    sonar.add(pulseDuration / 58.0 / 2.54);
    delay(100);
  }
  
  // change driftTolerance to what makes sense for tolerance for drift
  if (accelX.getMedian() < driftTolerance && accelX.getMedian() > -driftTolerance) accelXoffset = a.acceleration.x;
  if (accelY.getMedian() < driftTolerance && accelY.getMedian() > -driftTolerance) accelYoffset = a.acceleration.y;
  if (accelZ.getMedian() < driftTolerance && accelZ.getMedian() > -driftTolerance) accelZoffset = a.acceleration.z;

  // someone implement velocity calculations

  // rather than printing all this figure out what values need noise output
  Serial.println(time);

  Serial.print("Accel (m/s^2)  X="); Serial.print(accelX.getMedian());
  Serial.print(" Y="); Serial.print(accelY.getMedian());
  Serial.print(" Z="); Serial.println(accelZ.getMedian());

  Serial.print("Gyro  (rad/s)  X="); Serial.print(gyroX.getMedian());
  Serial.print(" Y="); Serial.print(gyroY.getMedian());
  Serial.print(" Z="); Serial.println(gyroZ.getMedian());

  Serial.print("Sonar (in): "); Serial.println(sonar.getMedian());
  Serial.println();

  accelX.clear();
  accelY.clear();
  accelZ.clear();
  gyroX.clear();
  gyroY.clear();
  gyroZ.clear();
  sonar.clear();

}
