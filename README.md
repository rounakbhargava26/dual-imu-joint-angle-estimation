# Dual IMU Joint Angle

This project measures the angle of a robot joint using only two IMUs, one on each link, without any encoder on the joint.

The tricky part is that if you just compare the two IMU readings, the angle changes when you tilt or turn the whole setup, even though the joint itself has not moved. I fixed this with a short calibration step, so the angle stays correct however the setup is held.

![Live view in MATLAB](Images/Demonstration.png)

## How it works

1. Two BNO086 IMUs share one I2C bus on a Teensy 4.1. The Teensy sends their quaternions to MATLAB over serial.
2. Calibration: hold the setup still for a moment to record a reference for each IMU, then move the second link a little to find the joint axis.
3. After that, each IMU reading is taken relative to its own reference. Any rotation of the whole setup affects both IMUs equally and cancels out.
4. MATLAB works out the signed joint angle and draws both links live, along with the 4x4 transform between them.

I checked it by setting the joint to known angles and by rotating the whole setup. The angle stayed the same while the simple method drifted.

## Files

- `Code/TwoBNO086__Quat__SingleTeensy` reads both IMUs and sends the data
- `Code/OneBNO086__EulerAngles__Teensy` is a test sketch for one IMU
- `Code/Final.m` does the calibration, angle calculation and live plot

Robotics course (BITS F441), BITS Pilani (March 2026)
