#include <Wire.h>
#include "SparkFun_BNO080_Arduino_Library.h"

BNO080 myIMU1; // Address 0x4B
BNO080 myIMU2; // Address 0x4A

char dataTransmit[100];

float quatI1, quatJ1, quatK1, quatReal1;
float quatI2, quatJ2, quatK2, quatReal2;

void setup()
{
  Serial.begin(115200);
  Serial.println("BNO080 Dual IMU - Gyro Integrated Mode");

  Wire.begin();

  // Initialize IMU1
  if (!myIMU1.begin(0x4B))
  {
    Serial.println("IMU1 not detected!");
    while (1);
  }

  // Initialize IMU2
  if (!myIMU2.begin(0x4A))
  {
    Serial.println("IMU2 not detected!");
    while (1);
  }

  // ORIGINAL MODE (your version)
  myIMU1.enableGyroIntegratedRotationVector(10);
  myIMU2.enableGyroIntegratedRotationVector(10);

  Serial.println("Gyro Integrated Rotation Vector Enabled");
}

void loop()
{
  // Update IMU1
  if (myIMU1.dataAvailable())
  {
    quatI1    = myIMU1.getQuatI();
    quatJ1    = myIMU1.getQuatJ();
    quatK1    = myIMU1.getQuatK();
    quatReal1 = myIMU1.getQuatReal();
  }

  // Update IMU2
  if (myIMU2.dataAvailable())
  {
    quatI2    = myIMU2.getQuatI();
    quatJ2    = myIMU2.getQuatJ();
    quatK2    = myIMU2.getQuatK();
    quatReal2 = myIMU2.getQuatReal();
  }

  // Send both quaternions
  sprintf(dataTransmit,
          "%0.5f,%0.5f,%0.5f,%0.5f,%0.5f,%0.5f,%0.5f,%0.5f\n",
          quatI1, quatJ1, quatK1, quatReal1,
          quatI2, quatJ2, quatK2, quatReal2);

  Serial.print(dataTransmit);
}